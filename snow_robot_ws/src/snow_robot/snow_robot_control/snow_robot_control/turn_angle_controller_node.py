import math
import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from .angle_controller import AngleProfileConfig, AngleRateProfile
from .imu_input import ControlImuGuard
from .input_quality import normalized_yaw


def yaw_from_quaternion(orientation):
    return normalized_yaw((orientation.x, orientation.y, orientation.z, orientation.w))


class TurnAngleControllerNode(Node):
    def __init__(self):
        super().__init__("turn_angle_controller_node")

        self.declare_parameter("angle_target_topic", "/turn_angle_target")
        self.declare_parameter("rate_target_topic", "/cmd_vel_target")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("angle_kp", 1.5)
        self.declare_parameter("max_yaw_rate", 0.10)
        self.declare_parameter("min_yaw_rate", 0.025)
        self.declare_parameter("angle_tolerance", math.radians(0.5))
        self.declare_parameter("rate_tolerance", 0.01)
        self.declare_parameter("settle_time", 0.30)
        self.declare_parameter("imu_timeout", 0.20)
        self.declare_parameter("max_duration", 30.0)
        self.declare_parameter("max_target_angle", math.pi)
        self.declare_parameter("zero_hold_time", 0.60)

        angle_target_topic = str(
            self.get_parameter("angle_target_topic").value
        )
        rate_target_topic = str(
            self.get_parameter("rate_target_topic").value
        )
        imu_topic = str(self.get_parameter("imu_topic").value)
        self.control_rate = float(self.get_parameter("control_rate").value)
        self.rate_tolerance = float(
            self.get_parameter("rate_tolerance").value
        )
        self.settle_time = float(self.get_parameter("settle_time").value)
        self.imu_timeout = float(self.get_parameter("imu_timeout").value)
        self.max_duration = float(
            self.get_parameter("max_duration").value
        )
        self.max_target_angle = float(
            self.get_parameter("max_target_angle").value
        )
        zero_hold_time = float(
            self.get_parameter("zero_hold_time").value
        )
        self.zero_hold_cycles = max(
            1,
            math.ceil(zero_hold_time * self.control_rate),
        )

        profile_config = AngleProfileConfig(
            kp=float(self.get_parameter("angle_kp").value),
            max_rate=float(self.get_parameter("max_yaw_rate").value),
            min_rate=float(self.get_parameter("min_yaw_rate").value),
            tolerance=float(
                self.get_parameter("angle_tolerance").value
            ),
        )
        self.profile = AngleRateProfile(profile_config)

        self.rate_publisher = self.create_publisher(
            Twist,
            rate_target_topic,
            10,
        )
        self.remaining_publisher = self.create_publisher(
            Float64,
            "/turn_angle/remaining",
            10,
        )
        self.active_publisher = self.create_publisher(
            Bool,
            "/turn_angle/active",
            10,
        )
        self.status_publisher = self.create_publisher(
            String,
            "/turn_angle/status",
            10,
        )
        self.create_subscription(
            Float64,
            angle_target_topic,
            self.target_callback,
            10,
        )
        self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_service(
            Trigger,
            "/turn_angle/cancel",
            self.cancel_callback,
        )

        self.last_raw_yaw = None
        self.unwrapped_yaw = None
        self.measured_rate = 0.0
        self.last_imu_at = None
        self.target_yaw = None
        self.started_at = None
        self.settle_started_at = None
        self.stop_cycles_remaining = 0
        self.last_status = None
        self.imu_guard = ControlImuGuard(self.imu_timeout)
        self.imu_diagnostic_pub = self.create_publisher(String, "/turn_angle/imu_diagnostics", 10)
        self.create_timer(.5, self.publish_imu_diagnostics)
        self.create_timer(1.0 / self.control_rate, self.control_callback)
        self.publish_status("idle")

    @property
    def active(self):
        return self.target_yaw is not None

    def publish_status(self, status):
        if status == self.last_status:
            return
        message = String()
        message.data = status
        self.status_publisher.publish(message)
        self.last_status = status
        self.get_logger().info(f"Turn-angle state: {status}")

    def publish_zero(self):
        self.rate_publisher.publish(Twist())

    def publish_imu_diagnostics(self):
        value = self.imu_guard.snapshot(self.get_clock().now().nanoseconds, time.monotonic())
        value["controller"] = self.get_name()
        self.imu_diagnostic_pub.publish(String(data=json.dumps(value, allow_nan=False)))

    def imu_callback(self, msg):
        try:
            if msg.orientation_covariance[0] < 0 or msg.angular_velocity_covariance[0] < 0:
                raise ValueError("IMU observation unavailable")
            raw_yaw = yaw_from_quaternion(msg.orientation)
        except ValueError:
            self.imu_guard.reject("invalid_imu_orientation")
            return
        stamp_ns = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        if not self.imu_guard.observe(stamp_ns, self.get_clock().now().nanoseconds,
                                      time.monotonic(), (raw_yaw, msg.angular_velocity.z)):
            return
        if self.last_raw_yaw is None:
            self.unwrapped_yaw = raw_yaw
        else:
            self.unwrapped_yaw += math.atan2(math.sin(raw_yaw-self.last_raw_yaw),
                                            math.cos(raw_yaw-self.last_raw_yaw))
        self.last_raw_yaw = raw_yaw
        self.measured_rate = msg.angular_velocity.z
        self.last_imu_at = self.imu_guard.last_received

    def target_callback(self, msg):
        angle = float(msg.data)
        now = time.monotonic()
        if not math.isfinite(angle):
            self.get_logger().error("Rejected non-finite turn angle")
            return
        if abs(angle) > self.max_target_angle:
            self.get_logger().error(
                f"Rejected turn angle {angle:.3f} rad; limit is "
                f"{self.max_target_angle:.3f} rad"
            )
            return
        if (self.unwrapped_yaw is None or
                self.imu_guard.reason(self.get_clock().now().nanoseconds, now) is not None):
            self.get_logger().error("Rejected turn angle because IMU is unavailable")
            return
        if abs(angle) <= self.profile.config.tolerance:
            self.finish("complete")
            return

        self.target_yaw = self.unwrapped_yaw + angle
        self.started_at = now
        self.settle_started_at = None
        self.stop_cycles_remaining = 0
        self.publish_status("active")
        self.get_logger().info(
            f"Accepted relative turn {math.degrees(angle):.2f} deg"
        )

    def cancel_callback(self, request, response):
        del request
        was_active = self.active
        self.finish("cancelled")
        response.success = was_active
        response.message = (
            "Turn cancelled" if was_active else "No active turn"
        )
        return response

    def finish(self, status):
        self.target_yaw = None
        self.started_at = None
        self.settle_started_at = None
        self.stop_cycles_remaining = self.zero_hold_cycles
        self.publish_zero()
        self.publish_status(status)
        self.publish_imu_diagnostics()

    def publish_state(self, remaining):
        remaining_message = Float64()
        remaining_message.data = float(remaining)
        self.remaining_publisher.publish(remaining_message)
        active_message = Bool()
        active_message.data = self.active
        self.active_publisher.publish(active_message)

    def control_callback(self):
        now = time.monotonic()
        self.imu_guard.control_tick(now)
        if not self.active:
            if self.stop_cycles_remaining > 0:
                self.publish_zero()
                self.stop_cycles_remaining -= 1
            self.publish_state(0.0)
            return

        reason = self.imu_guard.reason(self.get_clock().now().nanoseconds, now)
        if reason is not None:
            self.finish("aborted: imu " + reason)
            return
        if now - self.started_at > self.max_duration:
            self.finish("aborted: duration limit")
            return

        remaining = self.target_yaw - self.unwrapped_yaw
        rate_target = self.profile.command(remaining)
        within_angle = abs(remaining) <= self.profile.config.tolerance
        within_rate = abs(self.measured_rate) <= self.rate_tolerance

        if within_angle and within_rate:
            if self.settle_started_at is None:
                self.settle_started_at = now
            elif now - self.settle_started_at >= self.settle_time:
                self.finish("complete")
                self.publish_state(remaining)
                return
        else:
            self.settle_started_at = None

        command = Twist()
        command.angular.z = rate_target
        self.rate_publisher.publish(command)
        self.publish_state(remaining)


def main(args=None):
    rclpy.init(args=args)
    node = TurnAngleControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            try:
                node.finish("shutdown")
            except Exception:
                # A multi-node launch may invalidate this publisher first.
                pass
        try:
            node.destroy_node()
        except (Exception, KeyboardInterrupt):
            # A launch-wide SIGINT can arrive again during teardown.
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
