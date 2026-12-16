"""ROS2 serial driver for the already configured WTRTK-982/4G system."""
import math
import time

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus, TimeReference
from std_msgs.msg import String
from snow_robot_msgs.msg import GnssHeading, GnssStatus
import serial

from .protocol import GnssDecoder, ReceiverState
from .serial_trace import SerialTrace
from .receiver_setup import startup_requests

def stamp_msg(nanoseconds):
    stamp = Time()
    stamp.sec, stamp.nanosec = divmod(int(nanoseconds), 1_000_000_000)
    return stamp

class GnssNode(Node):
    def __init__(self):
        super().__init__("gnss_node")
        defaults = {
            "port": "/dev/serial/by-id/usb-AirM2M_AirM2M_Compo_000000000001-if06",
            "baudrate": 115200,
            "output_rate_hz": 10.0,
            "output_profile": "minimal",
            "antenna_frame": "gnss_antenna",
            "baseline_frame": "gnss_baseline",
            "publish_raw": False,
            "serial_capture_directory": "",
            "serial_capture_max_bytes": 8*1024*1024,
            "stale_timeout_s": 2.5,
            "reconnect_delay_s": 2.0,
            "data_timeout_s": 5.0,
            "gps_utc_leap_seconds": 18,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        if self.get_parameter("use_sim_time").value:
            raise ValueError("Live GNSS serial driver requires system ROS time")
        if self.settings["output_rate_hz"] not in (1.0, 2.0, 5.0, 10.0, 20.0):
            raise ValueError("output_rate_hz must be 1, 2, 5, 10, or 20")
        for key in ("stale_timeout_s", "reconnect_delay_s", "data_timeout_s"):
            if not math.isfinite(self.settings[key]) or self.settings[key] <= 0:
                raise ValueError(key + " must be finite and positive")
        if not self.settings["port"] or self.settings["baudrate"] <= 0:
            raise ValueError("Invalid serial port/baudrate")
        self.setup_requests = startup_requests(self.settings["output_rate_hz"], self.settings["output_profile"])
        self.setup_index = 0
        self.decoder = GnssDecoder(self.settings["gps_utc_leap_seconds"])
        self.state = ReceiverState()
        self.receiver = None
        self.next_connect = 0.0
        self.checksum_failures = 0
        self.malformed_messages = 0
        self.last_version = None
        self.trace = SerialTrace(self.settings["serial_capture_directory"], self.settings["serial_capture_max_bytes"])
        self.trace_warning_logged = False
        self.fix_pub = self.create_publisher(
            NavSatFix, "/gnss/fix", qos_profile_sensor_data)
        self.heading_pub = self.create_publisher(
            GnssHeading, "/gnss/heading", qos_profile_sensor_data)
        self.time_pub = self.create_publisher(
            TimeReference, "/gnss/time_reference", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(GnssStatus, "/gnss/rtk_status", 10)
        self.raw_pub = self.create_publisher(
            String, "/gnss/raw_sentence", qos_profile_sensor_data
        ) if self.settings["publish_raw"] else None
        self.poll_timer = self.create_timer(0.01, self.poll)
        self.status_timer = self.create_timer(0.5, self.publish_status)

    def disconnect(self, reason):
        if self.receiver is not None:
            self.receiver.close()
        self.receiver = None
        self.state.connected = False
        self.publish_status()
        self.next_connect = time.monotonic() + self.settings["reconnect_delay_s"]
        self.get_logger().warning(reason)

    def connect(self, now):
        receiver = serial.Serial(
            port=None, baudrate=self.settings["baudrate"], timeout=0,
            write_timeout=0.5, exclusive=True,
        )
        receiver.dtr = False
        receiver.rts = False
        receiver.port = self.settings["port"]
        try:
            receiver.open()
            # Send at most one bounded request per poll while continuing reads.
            # Do not fill the forwarding board's receive queue during setup.
            self.setup_index = 0
            self.receiver = receiver
            self.checksum_failures += self.decoder.checksum_failures
            self.malformed_messages += self.decoder.malformed_messages
            self.decoder = GnssDecoder(self.settings["gps_utc_leap_seconds"])
            self.state.opened(now)
            self.get_logger().info(
                "Opened GNSS serial port; applying %s output profile at %.1f Hz"
                % (self.settings["output_profile"], self.settings["output_rate_hz"]))
        except (serial.SerialException, OSError) as exc:
            receiver.close()
            self.disconnect("GNSS serial open failed: " + str(exc))

    def poll(self):
        now = time.monotonic()
        if self.receiver is None:
            if now >= self.next_connect:
                self.connect(now)
            return
        try:
            if self.setup_index < len(self.setup_requests):
                request = self.setup_requests[self.setup_index]
                self.receiver.write((request + "\r\n").encode("ascii"))
                self.setup_index += 1
                if self.setup_index == len(self.setup_requests):
                    self.get_logger().info("GNSS current-port output requests sent; no settings saved")
            count = self.receiver.in_waiting
            if count:
                data = self.receiver.read(min(count, 65536))
                received_ns = self.get_clock().now().nanoseconds
                self.trace.record(data, received_ns)
                if self.trace.error and not self.trace_warning_logged:
                    self.get_logger().warning("Raw GNSS capture unavailable: " + self.trace.error)
                    self.trace_warning_logged = True
                for row in self.decoder.feed(data):
                    self.state.update(row, now)
                    if self.raw_pub is not None:
                        self.raw_pub.publish(String(data=row["raw"]))
                    if row["kind"] == "fix":
                        self.publish_fix(row, received_ns)
                    elif row["kind"] == "heading":
                        self.publish_heading(row, received_ns)
                    elif row["kind"] == "version":
                        version = (row["model"], row["firmware"])
                        if version != self.last_version:
                            self.get_logger().info("Receiver %s, firmware %s" % version)
                            self.last_version = version
                    if row["kind"] in ("fix", "heading"):
                        self.publish_status()
            last_data = self.state.last_packet if self.state.last_packet is not None else self.state.opened_at
            if now - last_data > self.settings["data_timeout_s"]:
                self.disconnect("GNSS stream timed out; reopening serial port")
        except (serial.SerialException, OSError) as exc:
            self.disconnect("GNSS serial disconnected: " + str(exc))

    def publish_fix(self, row, received_ns):
        if row["stamp_ns"] is None:
            return
        msg = NavSatFix()
        msg.header.stamp = stamp_msg(row["stamp_ns"])
        msg.header.frame_id = self.settings["antenna_frame"]
        if not row["valid"]:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
        elif row["quality"] in (2, 4, 5):
            msg.status.status = NavSatStatus.STATUS_GBAS_FIX
        else:
            msg.status.status = NavSatStatus.STATUS_FIX
        # GGA does not identify exactly which constellations contributed.
        msg.status.service = 0
        msg.latitude, msg.longitude, msg.altitude = (
            row["latitude"], row["longitude"], row["altitude"])
        # GGA supplies no covariance; never substitute advertised accuracy.
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.fix_pub.publish(msg)
        ref = TimeReference()
        ref.header.stamp = stamp_msg(received_ns)
        ref.header.frame_id = self.settings["antenna_frame"]
        ref.time_ref = msg.header.stamp
        ref.source = "UM982 UTC: satellite date and GGA measurement time"
        self.time_pub.publish(ref)

    def publish_heading(self, row, received_ns):
        if row["stamp_ns"] is None:
            return
        msg = GnssHeading()
        msg.header.stamp = stamp_msg(row["stamp_ns"])
        msg.header.frame_id = self.settings["baseline_frame"]
        msg.received_stamp = stamp_msg(received_ns)
        for key in (
            "valid", "fixed", "solution_status", "position_type",
            "receiver_time_status", "heading", "pitch", "baseline_length",
            "heading_variance", "pitch_variance",
        ):
            setattr(msg, key, row[key])
        msg.satellites_used = row["satellites"]
        self.heading_pub.publish(msg)

    def publish_status(self):
        msg = GnssStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.settings["antenna_frame"]
        for field, sample in (("position_stamp", self.state.last_fix),
                              ("heading_stamp", self.state.last_heading)):
            sample_stamp = sample[0].get("stamp_ns") if sample else None
            setattr(msg, field, stamp_msg(sample_stamp or 0))
        values = self.state.snapshot(time.monotonic(), self.settings["stale_timeout_s"])
        for key, value in values.items():
            setattr(msg, key, value)
        msg.checksum_failures = self.checksum_failures + self.decoder.checksum_failures
        msg.malformed_messages = self.malformed_messages + self.decoder.malformed_messages
        self.status_pub.publish(msg)

    def destroy_node(self):
        self.trace.close(dict(checksum_failures=self.checksum_failures+self.decoder.checksum_failures,
                              malformed_messages=self.malformed_messages+self.decoder.malformed_messages,
                              reconnect_count=max(0,self.state.connections-1)))
        if self.receiver is not None:
            self.receiver.close()
        return super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GnssNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
