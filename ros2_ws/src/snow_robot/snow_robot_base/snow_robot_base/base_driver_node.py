import math
import time
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from snow_robot_msgs.msg import MotorFeedback, BaseControlState

try:
    import serial
except ImportError:
    serial = None

from .clock_sync import McuClockSynchronizer, estimate_packet_receive_times
from .protocol import Telemetry, TelemetryStreamParser, build_command_frame, build_authority_frame


def quaternion_from_yaw(yaw: float):
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def seconds_to_stamp(seconds: float) -> TimeMsg:
    whole = math.floor(seconds)
    nanoseconds = int(round((seconds - whole) * 1.0e9))
    if nanoseconds >= 1_000_000_000:
        whole += 1
        nanoseconds -= 1_000_000_000
    stamp = TimeMsg()
    stamp.sec = int(whole)
    stamp.nanosec = nanoseconds
    return stamp


class SnowRobotBaseNode(Node):
    def __init__(self) -> None:
        super().__init__("snow_robot_base_node")

        self.declare_parameter("serial_port", "/dev/snow_robot_base")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("enable_motion_commands", False)
        self.declare_parameter("zero_only_commands", False)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("publish_onboard_imu", False)
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("max_linear_x", 1.5)
        self.declare_parameter("max_linear_y", 1.0)
        self.declare_parameter("max_angular_z", 2.0)
        self.declare_parameter("odom_x_scale", 1.0)
        self.declare_parameter("odom_y_scale", 1.0)
        self.declare_parameter("odom_yaw_scale", 1.0)
        self.declare_parameter("motor_current_scale", 1.0)
        self.declare_parameter("mcu_timestamp_transport_delay", 0.003)
        self.declare_parameter("mcu_timestamp_reanchor_threshold", 0.5)
        self.declare_parameter("mcu_timestamp_drift_time_constant", 2.0)

        self.serial_port = str(self.get_parameter("serial_port").value)
        self.baud_rate = int(self.get_parameter("baud_rate").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.enable_motion_commands = bool(
            self.get_parameter("enable_motion_commands").value
        )
        self.zero_only_commands = bool(self.get_parameter("zero_only_commands").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.publish_onboard_imu = bool(
            self.get_parameter("publish_onboard_imu").value
        )
        self.command_timeout = float(self.get_parameter("command_timeout").value)
        self.max_linear_x = float(self.get_parameter("max_linear_x").value)
        self.max_linear_y = float(self.get_parameter("max_linear_y").value)
        self.max_angular_z = float(self.get_parameter("max_angular_z").value)
        self.odom_x_scale = float(self.get_parameter("odom_x_scale").value)
        self.odom_y_scale = float(self.get_parameter("odom_y_scale").value)
        self.odom_yaw_scale = float(self.get_parameter("odom_yaw_scale").value)
        self.motor_current_scale = float(
            self.get_parameter("motor_current_scale").value
        )
        self.mcu_clock = McuClockSynchronizer(
            drift_time_constant_sec=float(
                self.get_parameter("mcu_timestamp_drift_time_constant").value),
            transport_delay_sec=float(
                self.get_parameter("mcu_timestamp_transport_delay").value
            ),
            reanchor_threshold_sec=float(
                self.get_parameter(
                    "mcu_timestamp_reanchor_threshold"
                ).value
            ),
        )

        self.odom_pub = self.create_publisher(Odometry, "/odom/raw", 20)
        self.voltage_pub = self.create_publisher(Float32, "/power/voltage", 10)
        self.current_pub = self.create_publisher(
            Float32MultiArray, "/motor/current", 10
        )
        self.safety_stop_pub = self.create_publisher(Bool, "/base/safety_stop", 10)
        self.motor_feedback_pub = self.create_publisher(MotorFeedback, "/base/motor_feedback", 20)
        self.control_state_pub = self.create_publisher(BaseControlState, "/base/control_state", 20)
        self.imu_pub = self.create_publisher(
            Imu, "/imu/onboard", qos_profile_sensor_data
        )
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_callback, 20)

        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )
        self.parser = TelemetryStreamParser()
        if serial is None and not self.dry_run:
            raise RuntimeError(
                "pyserial is required for hardware mode: "
                "sudo apt install python3-serial"
            )

        self.serial: Optional[object] = None
        self.last_connect_attempt = 0.0
        self.last_command_time = time.monotonic()
        self.watchdog_stopped = True
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_packet_time: Optional[float] = None
        self.telemetry_protocol_version: Optional[int] = None
        self.last_invalid_count = 0
        self.command_block_logged = False
        self.command_armed = False
        self.authority_requested = False
        self.authority_request_time = None
        self.last_feedback_arrival = None
        self.last_feedback_packet = None
        self.create_service(SetBool, '/base/command_authority', self._authority_callback)
        self.create_service(Trigger, '/base/prepare_authority', self._prepare_callback)
        self.last_safety_stop: Optional[bool] = None

        self.create_timer(0.01, self._poll_serial)
        self.create_timer(0.05, self._watchdog)
        if self.dry_run:
            self.get_logger().warning(
                "Dry-run mode: serial I/O and motor commands are disabled"
            )
        else:
            self._open_serial()
            if not self.enable_motion_commands:
                self.get_logger().warning(
                    "Receive-only mode: /cmd_vel and all serial command writes "
                    "are disabled"
                )

    def _open_serial(self) -> None:
        if self.dry_run:
            return
        now = time.monotonic()
        if now - self.last_connect_attempt < 2.0:
            return
        self.last_connect_attempt = now
        try:
            self.serial = serial.Serial(
                self.serial_port, self.baud_rate, timeout=0, write_timeout=0.1
            )
            self.get_logger().info(
                f"Opened {self.serial_port} at {self.baud_rate} bit/s"
            )
        except (serial.SerialException, OSError) as exc:
            self.serial = None
            self.get_logger().warning(
                f"Cannot open {self.serial_port}: {exc}; retrying every 2 s"
            )

    def _close_serial(self) -> None:
        if self.serial is not None:
            try:
                self.serial.close()
            except (serial.SerialException, OSError):
                pass
        self.serial = None
        self.command_armed = False
        self.authority_requested = False
        self.mcu_clock.reset()
        self.last_packet_time = None

    def _write_command(self, vx: float, vy: float, wz: float) -> None:
        if not self.enable_motion_commands or not self.command_armed:
            return
        if self.serial is None or not self.serial.is_open:
            return
        try:
            if self.zero_only_commands:vx = vy = wz = 0.0
            self.serial.write(build_command_frame(vx, vy, wz))
        except (serial.SerialException, serial.SerialTimeoutException, OSError) as exc:
            self.get_logger().error(f"Serial write failed: {exc}")
            self._close_serial()

    def _release_authority(self):
        if self.command_armed:
            self._write_command(0.0, 0.0, 0.0)
        packet = self.last_feedback_packet
        if (self.enable_motion_commands and packet and packet.authority_supported
                and self.serial is not None and self.serial.is_open):
            try:
                self.serial.write(build_authority_frame(False))
            except (serial.SerialException, OSError):
                self._close_serial()
        self.command_armed = False
        self.authority_requested = False
        self.watchdog_stopped = True

    def _prepare_callback(self, request, response):
        packet=self.last_feedback_packet
        if (not self.enable_motion_commands or not packet or not packet.authority_supported
                or not packet.can_takeover_enabled or packet.safety_stop or self.serial is None
                or not self.serial.is_open or self.last_feedback_arrival is None
                or time.monotonic()-self.last_feedback_arrival>.5):
            response.success=False;response.message='Fresh authority-capable feedback in R1 PS2/MCU mode is required';return response
        self._release_authority()
        try:self.serial.write(build_authority_frame(False,prepare=True))
        except (serial.SerialException,OSError) as error:
            self._close_serial();response.success=False;response.message=str(error);return response
        response.success=True;response.message='Prepared with PS2 still in control; awaiting MCU feedback';return response

    def _authority_callback(self, request, response):
        if not request.data:
            self._release_authority()
            response.success = True
            response.message = 'Host authority released; verify MCU control-source feedback'
            return response
        packet = self.last_feedback_packet
        reason = None
        if not self.enable_motion_commands or self.dry_run:
            reason = 'Motion writes are disabled'
        elif packet is None or self.last_feedback_arrival is None or time.monotonic()-self.last_feedback_arrival > .5:
            reason = 'Fresh base feedback is required'
        elif not packet.authority_supported:
            reason = 'Firmware with explicit host authority and PS2 handback is required'
        elif not packet.host_prepared or packet.manual_override:
            reason = 'Operator preparation was cancelled by PS2; a new task is required'
        elif not packet.can_takeover_enabled or packet.safety_stop:
            reason = 'R1 PS2/MCU control must be enabled and base safety stop clear'
        elif self.serial is None or not self.serial.is_open:
            reason = 'Base serial port is not connected'
        if reason:
            response.success = False; response.message = reason; return response
        try:
            self.serial.write(build_authority_frame(True))
        except (serial.SerialException, OSError) as error:
            self._close_serial(); response.success = False; response.message = str(error); return response
        self.authority_requested = True
        self.authority_request_time = time.monotonic()
        self.last_command_time = time.monotonic()
        self.watchdog_stopped = True
        self.command_block_logged = False
        response.success = True
        response.message = 'Requested; actuator commands remain blocked until MCU acknowledgement'
        return response

    def _cmd_vel_callback(self, msg: Twist) -> None:
        if not self.enable_motion_commands:
            if not self.command_block_logged:
                self.get_logger().warning(
                    "Ignored /cmd_vel because enable_motion_commands is false"
                )
                self.command_block_logged = True
            return
        if not self.command_armed:
            return  # Waiting/reference checks must never steal PS2 control.
        vx = max(-self.max_linear_x, min(self.max_linear_x, msg.linear.x))
        vy = max(-self.max_linear_y, min(self.max_linear_y, msg.linear.y))
        wz = max(-self.max_angular_z, min(self.max_angular_z, msg.angular.z))
        self._write_command(vx, vy, wz)
        self.last_command_time = time.monotonic()
        self.watchdog_stopped = False

    def _watchdog(self) -> None:
        if self.dry_run or not self.enable_motion_commands:
            return
        if self.serial is None:
            self._open_serial()
            return
        if (self.authority_requested and not self.command_armed and
                self.authority_request_time is not None and time.monotonic()-self.authority_request_time > 1.0):
            self._release_authority()
            self.get_logger().warning('MCU did not acknowledge host authority; PS2 remains in control')
        if (
            not self.watchdog_stopped
            and time.monotonic() - self.last_command_time > self.command_timeout
        ):
            self._release_authority()
            self.get_logger().warning("cmd_vel timeout: stopped and released host authority to PS2")

    def _poll_serial(self) -> None:
        if self.serial is None or not self.serial.is_open:
            self._open_serial()
            return
        try:
            waiting = self.serial.in_waiting
            if waiting <= 0:
                return
            data = self.serial.read(min(waiting, 4096))
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f"Serial read failed: {exc}")
            self._close_serial()
            return

        packets = self.parser.feed(data)
        batch_receive_time = self.get_clock().now().nanoseconds * 1.0e-9
        receive_times = estimate_packet_receive_times(
            [packet.mcu_time_ms for packet in packets],
            batch_receive_time,
        )
        for packet, receive_time in zip(packets, receive_times):
            self._publish_packet(packet, receive_time)

        if self.parser.invalid_frames != self.last_invalid_count:
            self.last_invalid_count = self.parser.invalid_frames
            self.get_logger().warning(
                f"Rejected serial frames: {self.parser.invalid_frames}"
            )

    def _publish_packet(
        self,
        packet: Telemetry,
        receive_time: Optional[float] = None,
    ) -> None:
        self.last_feedback_packet = packet
        self.last_feedback_arrival = time.monotonic()
        granted = (packet.authority_supported and packet.host_control_active and
                   packet.can_takeover_enabled and packet.control_source == 2 and not packet.manual_override)
        if self.command_armed and not granted:
            self.authority_requested = False
        self.command_armed = bool(self.authority_requested and granted)
        if packet.safety_stop and self.command_armed:
            self._release_authority()
        if receive_time is None:
            receive_time = self.get_clock().now().nanoseconds * 1.0e-9
        if packet.mcu_time_ms is None:
            sample_time = receive_time
        else:
            previous_reanchors = self.mcu_clock.reanchor_count
            sample_time = self.mcu_clock.to_host_time(
                packet.mcu_time_ms, receive_time
            )
            if self.mcu_clock.reanchor_count != previous_reanchors:
                self.get_logger().warning(
                    "Re-anchored MCU timestamp mapping after "
                    f"{self.mcu_clock.last_reanchor_reason}; "
                    "clock correction="
                    f"{self.mcu_clock.last_reanchor_error_sec:+.3f} s"
                )

        if self.last_packet_time is None:
            dt = 0.0
        else:
            dt = sample_time - self.last_packet_time
            if dt < 0.0 or dt > 0.5:
                dt = 0.0
        self.last_packet_time = sample_time

        if packet.protocol_version != self.telemetry_protocol_version:
            self.telemetry_protocol_version = packet.protocol_version
            if packet.protocol_version >= 2:
                self.get_logger().info(
                    "Using timestamped telemetry protocol v2 (MCU clock)"
                )
            else:
                self.get_logger().warning(
                    "Using legacy telemetry protocol v1; odometry is stamped "
                    "at serial reception time"
                )

        vx = packet.vx * self.odom_x_scale
        vy = packet.vy * self.odom_y_scale
        wz = packet.wz * self.odom_yaw_scale

        self.x += (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) * dt
        self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) * dt
        self.yaw = math.atan2(
            math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt)
        )

        stamp = seconds_to_stamp(sample_time)
        qx, qy, qz, qw = quaternion_from_yaw(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[14] = 1.0e6
        odom.pose.covariance[21] = 1.0e6
        odom.pose.covariance[28] = 1.0e6
        odom.pose.covariance[35] = 0.10
        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[7] = 0.10
        odom.twist.covariance[14] = 1.0e6
        odom.twist.covariance[21] = 1.0e6
        odom.twist.covariance[28] = 1.0e6
        odom.twist.covariance[35] = 0.10
        self.odom_pub.publish(odom)

        voltage = Float32()
        voltage.data = float(packet.battery_voltage)
        self.voltage_pub.publish(voltage)

        current = Float32MultiArray()
        current.data = [
            float(packet.left_motor_current_raw * self.motor_current_scale),
            float(packet.right_motor_current_raw * self.motor_current_scale),
        ]
        self.current_pub.publish(current)
        feedback = MotorFeedback()
        feedback.header.stamp = stamp
        feedback.header.frame_id = self.base_frame
        feedback.telemetry_protocol_version = packet.protocol_version
        feedback.mcu_sample_time_valid = packet.mcu_time_ms is not None
        feedback.mcu_sample_time_ms = packet.mcu_time_ms or 0
        feedback.left_current_raw = packet.left_motor_current_raw
        feedback.right_current_raw = packet.right_motor_current_raw
        feedback.battery_voltage = float(packet.battery_voltage)
        feedback.safety_stop = packet.safety_stop
        self.motor_feedback_pub.publish(feedback)
        control_state = BaseControlState()
        control_state.header = feedback.header
        control_state.authority_supported = packet.authority_supported
        control_state.host_control_active = packet.host_control_active
        control_state.host_prepared = packet.host_prepared
        control_state.manual_override = packet.manual_override
        control_state.can_takeover_enabled = packet.can_takeover_enabled
        control_state.control_source = packet.control_source
        self.control_state_pub.publish(control_state)

        safety_stop = Bool()
        safety_stop.data = packet.safety_stop
        self.safety_stop_pub.publish(safety_stop)
        if packet.safety_stop != self.last_safety_stop:
            if packet.safety_stop:
                self.get_logger().warning(
                    "Base safety stop is active; motion commands are blocked by firmware"
                )
            else:
                self.get_logger().info("Base safety stop is clear")
            self.last_safety_stop = packet.safety_stop

        if self.publish_onboard_imu:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = self.imu_frame
            imu.orientation_covariance[0] = -1.0
            imu.angular_velocity.x = packet.gx
            imu.angular_velocity.y = packet.gy
            imu.angular_velocity.z = packet.gz
            imu.linear_acceleration.x = packet.ax
            imu.linear_acceleration.y = packet.ay
            imu.linear_acceleration.z = packet.az
            imu.angular_velocity_covariance[0] = 0.02
            imu.angular_velocity_covariance[4] = 0.02
            imu.angular_velocity_covariance[8] = 0.02
            imu.linear_acceleration_covariance[0] = 0.10
            imu.linear_acceleration_covariance[4] = 0.10
            imu.linear_acceleration_covariance[8] = 0.10
            self.imu_pub.publish(imu)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = self.x
            transform.transform.translation.y = self.y
            transform.transform.translation.z = 0.0
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(transform)

    def destroy_node(self):
        self._release_authority()
        self._close_serial()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SnowRobotBaseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            # ros2 launch can deliver another SIGINT while rclpy is tearing down.
            # The serial stop and close happen before the ROS entities are destroyed.
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
