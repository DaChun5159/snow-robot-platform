import time
import math
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import Imu

from .controller import ControllerConfig, YawRateController, clamp
from .imu_input import ControlImuGuard


class YawRateControllerNode(Node):
    def __init__(self):
        super().__init__("yaw_rate_controller_node")

        self.declare_parameter("target_topic", "/cmd_vel_target")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("imu_timeout", 0.2)
        self.declare_parameter("feedforward_gain", 1.2)
        self.declare_parameter("kp", 0.8)
        self.declare_parameter("ki", 0.15)
        self.declare_parameter("integral_limit", 0.20)
        self.declare_parameter("max_target_rate", 0.30)
        self.declare_parameter("max_angular_output", 0.35)
        self.declare_parameter("max_angular_acceleration", 0.50)
        self.declare_parameter("max_linear_x", 0.30)

        target_topic = str(self.get_parameter("target_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        control_rate = float(self.get_parameter("control_rate").value)
        self.command_timeout = float(
            self.get_parameter("command_timeout").value
        )
        self.imu_timeout = float(self.get_parameter("imu_timeout").value)
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)

        config = ControllerConfig(
            feedforward_gain=float(
                self.get_parameter("feedforward_gain").value
            ),
            kp=float(self.get_parameter("kp").value),
            ki=float(self.get_parameter("ki").value),
            integral_limit=float(
                self.get_parameter("integral_limit").value
            ),
            max_target_rate=float(
                self.get_parameter("max_target_rate").value
            ),
            max_output=float(
                self.get_parameter("max_angular_output").value
            ),
            max_output_acceleration=float(
                self.get_parameter("max_angular_acceleration").value
            ),
        )
        if control_rate <= 0.0:
            raise ValueError("control_rate must be positive")
        self.controller = YawRateController(config)
        self.target = Twist()
        self.target_received_at = None
        self.imu_received_at = None
        self.measured_yaw_rate = 0.0
        self.last_update = time.monotonic()
        self.last_block_reason = None
        self.imu_guard = ControlImuGuard(self.imu_timeout)

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(Twist, target_topic, self.target_callback, 10)
        self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.imu_diagnostic_pub = self.create_publisher(String, "/yaw_rate/imu_diagnostics", 10)
        self.create_timer(.5, self.publish_imu_diagnostics)
        self.create_timer(1.0 / control_rate, self.control_callback)
        self.get_logger().info(
            f"Yaw-rate controller: {target_topic} + {imu_topic} -> {output_topic}"
        )

    def target_callback(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.target_received_at = None
            self.publish_stop("Invalid target command; publishing zero velocity")
            return
        self.target = msg
        self.target_received_at = time.monotonic()

    def publish_imu_diagnostics(self):
        value = self.imu_guard.snapshot(self.get_clock().now().nanoseconds, time.monotonic())
        value["controller"] = self.get_name()
        self.imu_diagnostic_pub.publish(String(data=json.dumps(value, allow_nan=False)))

    def imu_callback(self, msg):
        if msg.angular_velocity_covariance[0] < 0:
            self.imu_guard.reject("imu_rate_unavailable")
            return
        stamp_ns = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        if not self.imu_guard.observe(stamp_ns, self.get_clock().now().nanoseconds,
                                      time.monotonic(), (msg.angular_velocity.z,)):
            return
        self.measured_yaw_rate = msg.angular_velocity.z
        self.imu_received_at = self.imu_guard.last_received

    def publish_stop(self, reason=None):
        self.controller.reset()
        self.publisher.publish(Twist())
        if reason != self.last_block_reason:
            if reason is not None:
                self.get_logger().warning(reason)
            self.last_block_reason = reason

    def control_callback(self):
        now = time.monotonic()
        dt = clamp(now - self.last_update, 0.001, 0.1)
        self.last_update = now
        self.imu_guard.control_tick(now)

        if (
            self.target_received_at is None
            or now - self.target_received_at > self.command_timeout
        ):
            self.publish_stop("Target command timeout; publishing zero velocity")
            return

        target_is_zero = (
            abs(self.target.linear.x) < 1.0e-6
            and abs(self.target.angular.z) < 1.0e-6
        )
        if target_is_zero:
            self.publish_stop()
            return

        reason = self.imu_guard.reason(self.get_clock().now().nanoseconds, now)
        if reason is not None:
            self.publish_stop("IMU input " + reason + "; publishing zero velocity")
            self.publish_imu_diagnostics()
            return

        command = Twist()
        command.linear.x = clamp(
            self.target.linear.x,
            -self.max_linear_x,
            self.max_linear_x,
        )
        command.angular.z = self.controller.update(
            self.target.angular.z,
            self.measured_yaw_rate,
            dt,
        )
        self.publisher.publish(command)
        self.last_block_reason = None

    def stop(self):
        self.controller.reset()
        for _ in range(5):
            try:
                self.publisher.publish(Twist())
            except Exception:
                # A multi-node launch may invalidate this publisher first.
                break


def main(args=None):
    rclpy.init(args=args)
    node = YawRateControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        try:
            node.destroy_node()
        except (Exception, KeyboardInterrupt):
            # A launch-wide SIGINT can arrive again during teardown.
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
