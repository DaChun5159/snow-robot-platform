import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Trigger

from .controller import clamp
from .heading_controller import HeadingHoldConfig, HeadingHoldController
from .input_quality import measurement_is_fresh, normalized_yaw


def yaw_from_quaternion(orientation):
    return normalized_yaw(
        (orientation.x, orientation.y, orientation.z, orientation.w)
    )


class HeadingHoldControllerNode(Node):
    def __init__(self):
        super().__init__("heading_hold_controller_node")

        self.declare_parameter("target_topic", "/cmd_vel_heading_target")
        self.declare_parameter("output_topic", "/cmd_vel_target")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("imu_timeout", 0.2)
        self.declare_parameter("heading_kp", 1.2)
        self.declare_parameter("yaw_rate_damping", 0.15)
        self.declare_parameter("heading_deadband", math.radians(0.5))
        self.declare_parameter("max_yaw_rate_correction", 0.08)
        self.declare_parameter("max_correction_acceleration", 0.30)
        self.declare_parameter("max_linear_x", 0.30)
        self.declare_parameter("min_linear_speed", 0.005)
        self.declare_parameter("angular_input_tolerance", 0.005)

        target_topic = str(self.get_parameter("target_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        imu_topic = str(self.get_parameter("imu_topic").value)
        control_rate = float(self.get_parameter("control_rate").value)
        self.command_timeout = float(
            self.get_parameter("command_timeout").value
        )
        self.imu_timeout = float(self.get_parameter("imu_timeout").value)
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.min_linear_speed = float(
            self.get_parameter("min_linear_speed").value
        )
        self.angular_input_tolerance = float(
            self.get_parameter("angular_input_tolerance").value
        )
        if control_rate <= 0.0:
            raise ValueError("control_rate must be positive")

        config = HeadingHoldConfig(
            kp=float(self.get_parameter("heading_kp").value),
            kd=float(self.get_parameter("yaw_rate_damping").value),
            deadband=float(self.get_parameter("heading_deadband").value),
            max_correction=float(
                self.get_parameter("max_yaw_rate_correction").value
            ),
            max_correction_acceleration=float(
                self.get_parameter("max_correction_acceleration").value
            ),
        )
        self.controller = HeadingHoldController(config)
        self.target = Twist()
        self.target_received_at = None
        self.target_error_reason = None
        self.imu_received_at = None
        self.imu_error_reason = None
        self.measured_yaw = None
        self.measured_yaw_rate = 0.0
        self.reference_yaw = None
        self.last_update = time.monotonic()
        self.last_status = None

        self.output_publisher = self.create_publisher(Twist, output_topic, 10)
        self.active_publisher = self.create_publisher(
            Bool, "/heading_hold/active", 10
        )
        self.reference_publisher = self.create_publisher(
            Float64, "/heading_hold/reference", 10
        )
        self.error_publisher = self.create_publisher(
            Float64, "/heading_hold/error", 10
        )
        self.correction_publisher = self.create_publisher(
            Float64, "/heading_hold/correction", 10
        )
        self.status_publisher = self.create_publisher(
            String, "/heading_hold/status", 10
        )
        self.create_subscription(
            Twist, target_topic, self.target_callback, 10
        )
        self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_service(
            Trigger, "/heading_hold/reset", self.reset_callback
        )
        self.create_timer(1.0 / control_rate, self.control_callback)
        self.publish_status("idle")
        self.get_logger().info(
            f"Heading hold: {target_topic} + {imu_topic} -> {output_topic}"
        )

    def target_callback(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.target = Twist()
            self.target_received_at = None
            self.target_error_reason = "invalid command"
            return
        self.target = msg
        self.target_received_at = time.monotonic()
        self.target_error_reason = None

    def imu_callback(self, msg):
        stamp_ns = (
            msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        )
        try:
            if (
                msg.orientation_covariance[0] < 0
                or msg.angular_velocity_covariance[0] < 0
            ):
                raise ValueError("IMU observation unavailable")
            if not math.isfinite(msg.angular_velocity.z):
                raise ValueError("Non-finite IMU yaw rate")
            if not measurement_is_fresh(
                stamp_ns,
                self.get_clock().now().nanoseconds,
                self.imu_timeout,
            ):
                raise ValueError("Stale IMU measurement")
            yaw = yaw_from_quaternion(msg.orientation)
        except ValueError:
            self.imu_received_at = None
            self.imu_error_reason = "invalid or stale imu"
            return
        self.measured_yaw = yaw
        self.measured_yaw_rate = float(msg.angular_velocity.z)
        self.imu_received_at = time.monotonic()
        self.imu_error_reason = None

    def publish_status(self, status):
        if status == self.last_status:
            return
        message = String()
        message.data = status
        self.status_publisher.publish(message)
        self.last_status = status
        self.get_logger().info(f"Heading-hold state: {status}")

    def publish_state(self, active, error=0.0, correction=0.0):
        active_message = Bool()
        active_message.data = active
        self.active_publisher.publish(active_message)

        reference_message = Float64()
        reference_message.data = (
            0.0 if self.reference_yaw is None else self.reference_yaw
        )
        self.reference_publisher.publish(reference_message)

        error_message = Float64()
        error_message.data = error
        self.error_publisher.publish(error_message)

        correction_message = Float64()
        correction_message.data = correction
        self.correction_publisher.publish(correction_message)

    def publish_stop(self, status, release_reference=True):
        self.controller.reset()
        if release_reference:
            self.reference_yaw = None
        self.output_publisher.publish(Twist())
        self.publish_state(False)
        self.publish_status(status)

    def reset_callback(self, request, response):
        del request
        was_active = self.reference_yaw is not None
        self.publish_stop("reset")
        response.success = True
        response.message = (
            "Heading reference reset"
            if was_active
            else "Heading hold was already idle"
        )
        return response

    def control_callback(self):
        now = time.monotonic()
        dt = clamp(now - self.last_update, 0.001, 0.1)
        self.last_update = now

        if (
            self.target_received_at is None
            or now - self.target_received_at > self.command_timeout
        ):
            self.publish_stop(
                "blocked: " + (self.target_error_reason or "command timeout")
            )
            return
        if abs(self.target.angular.z) > self.angular_input_tolerance:
            self.publish_stop("blocked: nonzero angular input")
            return
        if abs(self.target.linear.x) < self.min_linear_speed:
            self.publish_stop("idle")
            return
        if (
            self.imu_received_at is None
            or now - self.imu_received_at > self.imu_timeout
            or self.measured_yaw is None
        ):
            self.publish_stop(
                "blocked: " + (self.imu_error_reason or "imu timeout")
            )
            return

        if self.reference_yaw is None:
            self.reference_yaw = self.measured_yaw
            self.controller.reset()
            self.get_logger().info(
                "Locked heading reference at "
                f"{math.degrees(self.reference_yaw):.2f} deg"
            )

        correction, error = self.controller.update(
            self.reference_yaw,
            self.measured_yaw,
            self.measured_yaw_rate,
            dt,
        )
        command = Twist()
        command.linear.x = clamp(
            self.target.linear.x,
            -self.max_linear_x,
            self.max_linear_x,
        )
        command.angular.z = correction
        self.output_publisher.publish(command)
        self.publish_state(True, error, correction)
        self.publish_status("active")

    def stop(self):
        self.controller.reset()
        for _ in range(5):
            try:
                self.output_publisher.publish(Twist())
            except Exception:
                break


def main(args=None):
    rclpy.init(args=args)
    node = HeadingHoldControllerNode()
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
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
