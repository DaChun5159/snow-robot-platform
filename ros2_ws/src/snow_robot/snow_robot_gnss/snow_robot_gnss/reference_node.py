"""Planar GNSS vehicle reference with per-sample fix-quality matching."""
from collections import OrderedDict, deque
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Imu
from snow_robot_description.geometry import fixed_transform
from snow_robot_msgs.msg import GnssHeading, GnssStatus
from std_msgs.msg import String
from .reference import ReferenceEngine
from .reference_sync import evaluate_ros_samples

def nanoseconds(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec

class GnssReferenceNode(Node):
    def __init__(self):
        super().__init__('gnss_reference_node')
        defaults = dict(urdf_path='', base_frame='base_footprint',
                        main_mount_frame='gnss_main_mount',
                        aux_mount_frame='gnss_aux_mount', world_frame='gnss_enu',
                        mounting_verified=False, reverse_baseline=False,
                        heading_offset_rad=0., max_pair_dt_s=.075,
                        max_sample_age_s=1., max_differential_age_s=5.,
                        baseline_tolerance_m=.05, max_baseline_pitch_deg=5.,use_imu_pitch_screen=False,max_imu_tilt_deg=5.,max_imu_pair_dt_s=.075,pitch_sigma_multiplier=3.,pitch_mount_tolerance_deg=1.,max_pitch_std_deg=3.,max_pitch_residual_deg=10.,baseline_pitch_sign=0)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        cfg = {key: self.get_parameter(key).value for key in defaults}
        path = cfg.pop('urdf_path') or str(Path(get_package_share_directory(
            'snow_robot_description'))/'urdf'/'snow_robot.urdf')
        self.world_frame = cfg.pop('world_frame')
        base = cfg.pop('base_frame')
        main = fixed_transform(path, base, cfg.pop('main_mount_frame')).translation
        aux = fixed_transform(path, base, cfg.pop('aux_mount_frame')).translation
        self.engine = ReferenceEngine(main, aux, **cfg)
        self.fixes, self.headings = OrderedDict(), OrderedDict()
        self.imus = OrderedDict()
        self.quality = None
        self.qualities = deque(maxlen=64)
        self.quality_received = None
        self.latest_position_stamp = 0
        self.latest_heading_stamp = 0
        self.pose_pub = self.create_publisher(PoseStamped, '/gnss/reference_pose', 20)
        self.status_pub = self.create_publisher(String, '/gnss/reference_status', 10)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/gnss/fix', self.fix_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(GnssHeading, '/gnss/heading', self.heading_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(GnssStatus, '/gnss/rtk_status', self.status_callback, 50)
        self.create_timer(.2, self.tick)
        self.get_logger().info('Planar reference: baseline %.3f m, mounting_verified=%s'
                               % (self.engine.baseline, self.engine.mounting_verified))

    @staticmethod
    def keep(cache, stamp, value):
        cache[stamp] = value
        while len(cache) > 64:
            cache.popitem(last=False)

    def imu_callback(self, msg):
        self.imus[nanoseconds(msg.header.stamp)]=msg
        while len(self.imus)>256:self.imus.popitem(last=False)
        self.attempt()

    def fix_callback(self, msg):
        stamp = nanoseconds(msg.header.stamp)
        self.keep(self.fixes, stamp, msg)
        self.attempt()

    def heading_callback(self, msg):
        stamp = nanoseconds(msg.header.stamp)
        self.keep(self.headings, stamp, msg)
        self.attempt()

    def status_callback(self, msg):
        p, h = nanoseconds(msg.position_stamp), nanoseconds(msg.heading_stamp)
        if p < self.latest_position_stamp or h < self.latest_heading_stamp:
            return  # A delayed status cannot re-authorise an older observation.
        self.latest_position_stamp, self.latest_heading_stamp = p, h
        self.quality = msg
        self.qualities.append(msg)
        self.quality_received = time.monotonic()
        self.attempt()

    def attempt(self):
        self.engine.mounting_verified = bool(self.get_parameter('mounting_verified').value)
        if self.quality is None:
            self.engine.valid, self.engine.reason = False, 'waiting_for_quality'
            return
        if time.monotonic()-self.quality_received > self.engine.max_age:
            self.engine.valid, self.engine.reason = False, 'quality_stream_stale'
            return
        result = evaluate_ros_samples(self.engine, self.fixes, self.headings,
                                      self.qualities, self.get_clock().now().nanoseconds, self.imus)
        if result is not None:
            pose = PoseStamped()
            pose.header.frame_id = self.world_frame
            pose.header.stamp.sec, pose.header.stamp.nanosec = divmod(
                result['stamp_ns'], 1_000_000_000)
            pose.pose.position.x, pose.pose.position.y = result['x'], result['y']
            pose.pose.orientation.z = math.sin(result['yaw']/2)
            pose.pose.orientation.w = math.cos(result['yaw']/2)
            self.pose_pub.publish(pose)

    def tick(self):
        self.attempt()
        e = self.engine
        report = dict(valid=e.valid, reason=e.reason, pitch_screen=e.pitch_diagnostics, frame=self.world_frame,
                      mounting_verified=e.mounting_verified, planar_only=True,
                      expected_baseline_m=e.baseline,
                      last_output_stamp_ns=e.last_stamp,
                      candidate_yaw_rad=e.candidate_yaw,
                      origin_antenna_wgs84=list(e.enu.origin) if e.enu else None,
                      origin_definition='first accepted main-antenna position',
                      covariance_available=False)
        self.status_pub.publish(String(data=json.dumps(report, allow_nan=False)))

def main(args=None):
    rclpy.init(args=args)
    node = GnssReferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
