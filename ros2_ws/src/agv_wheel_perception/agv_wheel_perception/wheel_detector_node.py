"""ROS 2 Humble Wheel Perception Node conforming strictly to agv_interfaces v0.4.0 & topic_contract.yaml.

Produces:
  - /perception/wheel_detections (agv_interfaces/msg/WheelDetectionArray, QoS: best_effort/volatile/depth=1)
  - /control/target_pose         (agv_interfaces/msg/TargetPose, optional when publish_target_pose:=true, QoS: reliable/volatile/depth=1)
Services:
  - /perception/reset_axle_lock  (std_srvs/srv/Trigger)
"""
import math

from agv_interfaces.msg import (
    DataQuality,
    TargetPose,
    WheelDetection,
    WheelDetectionArray,
    WheelIdentity,
)
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from .detector_core import AxleTargetTracker, DetectorConfig, LidarMounting


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def plus_seconds(stamp, seconds: float):
    total_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    total_ns += int(round(seconds * 1_000_000_000))
    out = type(stamp)()
    out.sec = total_ns // 1_000_000_000
    out.nanosec = total_ns % 1_000_000_000
    return out


class WheelDetectorNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__('agv_wheel_perception', parameter_overrides=parameter_overrides)

        # Lidar mounting in REP-103 base_link
        lidar = LidarMounting(
            x_lidar_m=float(self.declare_parameter('x_lidar_m', 0.0).value),
            y_lidar_m=float(self.declare_parameter('y_lidar_m', 0.0).value),
            yaw_lidar_rad=float(self.declare_parameter('yaw_lidar_rad', 0.0).value),
            range_min_m=float(self.declare_parameter('range_min_m', 0.12).value),
            range_max_m=float(self.declare_parameter('range_max_m', 5.50).value),
            enable_self_filter=bool(self.declare_parameter('enable_self_filter', True).value),
            self_filter_half_length_m=float(
                self.declare_parameter('self_filter_half_length_m', 0.80).value
            ),
            self_filter_half_width_m=float(
                self.declare_parameter('self_filter_half_width_m', 0.70).value
            ),
        )
        cfg = DetectorConfig(
            cluster_gap_m=float(self.declare_parameter('cluster_gap_m', 0.12).value),
            min_cluster_points=int(self.declare_parameter('min_cluster_points', 6).value),
            max_cluster_span_m=float(self.declare_parameter('max_cluster_span_m', 0.65).value),
            tire_scan_radius_m=float(self.declare_parameter('tire_scan_radius_m', 0.19).value),
            radius_min_m=float(self.declare_parameter('radius_min_m', 0.10).value),
            radius_max_m=float(self.declare_parameter('radius_max_m', 0.36).value),
            radius_prior_weight=float(self.declare_parameter('radius_prior_weight', 0.25).value),
            fit_rms_max_m=float(self.declare_parameter('fit_rms_max_m', 0.025).value),
            track_min_m=float(self.declare_parameter('track_min_m', 1.30).value),
            track_max_m=float(self.declare_parameter('track_max_m', 1.90).value),
            max_entry_yaw_rad=float(self.declare_parameter('max_entry_yaw_rad', 0.85).value),
            odom_gate_m=float(self.declare_parameter('odom_gate_m', 0.40).value),
            confirm_frames=int(self.declare_parameter('confirm_frames', 4).value),
            odom_filter_alpha=float(self.declare_parameter('odom_filter_alpha', 0.30).value),
        )
        axle_index = int(self.declare_parameter('axle_index', 0).value)
        self.scan_topic = str(self.declare_parameter('scan_topic', '/scan').value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/control/odom').value)
        self.wheel_topic = str(self.declare_parameter('wheel_topic', '/perception/wheel_detections').value)
        self.target_topic = str(self.declare_parameter('target_topic', '/control/target_pose').value)
        self.publish_target_pose = bool(self.declare_parameter('publish_target_pose', False).value)
        self.validity_s = float(self.declare_parameter('validity_s', 0.35).value)
        self.source_name = str(self.declare_parameter('source_name', 'agv_wheel_perception').value)

        self.tracker = AxleTargetTracker(lidar=lidar, cfg=cfg, axle_index=axle_index)
        self.latest_odom: tuple[float, float, float] | None = None
        self.det_seq = 0
        self.target_seq = 0

        # Exact QoS profiles from agv_interfaces/config/topic_contract.yaml
        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        control_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(LaserScan, self.scan_topic, self._on_scan, perception_qos)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, control_qos)
        self.pub_wheels = self.create_publisher(WheelDetectionArray, self.wheel_topic, perception_qos)
        self.pub_target = (
            self.create_publisher(TargetPose, self.target_topic, control_qos)
            if self.publish_target_pose
            else None
        )
        self.create_service(Trigger, '/perception/reset_axle_lock', self._on_reset)
        self.get_logger().info(
            f'agv_wheel_perception started (scan={self.scan_topic} -> {self.wheel_topic}, '
            f'publish_target_pose={self.publish_target_pose})'
        )

    def _on_reset(self, _req: Trigger.Request, res: Trigger.Response):
        self.tracker.reset()
        res.success = True
        res.message = 'axle_lock_reset'
        return res

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.latest_odom = (float(p.x), float(p.y), yaw_from_quat(msg.pose.pose.orientation))

    def _on_scan(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges), dtype=float) * msg.angle_increment
        info = self.tracker.update(ranges, angles, self.latest_odom)

        stamp = msg.header.stamp
        valid_until = plus_seconds(stamp, self.validity_s)

        arr = WheelDetectionArray()
        arr.header.stamp = stamp
        arr.header.frame_id = 'base_link'
        arr.sequence = self.det_seq
        self.det_seq += 1

        rms_max = max(self.tracker.cfg.fit_rms_max_m, 1e-4)
        for idx, w in enumerate(info['wheels_b']):
            det = WheelDetection()
            side = 'left' if w.lateral_index < 0 else ('right' if w.lateral_index > 0 else f'cand_{idx}')
            axle_tag = 'front' if w.axle_index == 0 else f'axle{w.axle_index}'
            det.wheel = WheelIdentity(
                instance_id=f'{axle_tag}_{side}',
                axle_index=int(w.axle_index),
                lateral_index=int(w.lateral_index),
            )
            det.center = Point(x=float(w.cx_b), y=float(w.cy_b), z=0.0)
            det.covariance_valid = False
            det.radius = float(w.radius_m)
            conf = max(0.0, min(1.0, 1.0 - w.rms_m / rms_max))
            det.quality = DataQuality(
                status=DataQuality.STATUS_GOOD if info['pair_found'] else DataQuality.STATUS_DEGRADED,
                confidence=float(conf),
                completeness=1.0 if info['pair_found'] else 0.5,
                flags=DataQuality.FLAG_NONE if info['pair_found'] else DataQuality.FLAG_INCOMPLETE,
                valid_until=valid_until,
                source=self.source_name,
                reason='' if info['pair_found'] else 'unpaired_wheel_candidate',
            )
            arr.detections.append(det)

        if info['pair_found']:
            arr_conf = max(0.0, min(1.0, 1.0 - info['fit_rms_m'] / rms_max))
            arr.quality = DataQuality(
                status=DataQuality.STATUS_GOOD,
                confidence=float(arr_conf),
                completeness=1.0,
                flags=DataQuality.FLAG_NONE,
                valid_until=valid_until,
                source=self.source_name,
                reason='',
            )
        elif info['num_circles'] > 0:
            arr.quality = DataQuality(
                status=DataQuality.STATUS_DEGRADED,
                confidence=0.4,
                completeness=0.5,
                flags=DataQuality.FLAG_INCOMPLETE,
                valid_until=valid_until,
                source=self.source_name,
                reason='partial_wheel_observation',
            )
        else:
            arr.quality = DataQuality(
                status=DataQuality.STATUS_INVALID,
                confidence=0.0,
                completeness=0.0,
                flags=DataQuality.FLAG_INCOMPLETE,
                valid_until=valid_until,
                source=self.source_name,
                reason='no_wheel_circles_detected',
            )
        self.pub_wheels.publish(arr)

        if self.pub_target is not None and info['target_odom'] is not None:
            mx_o, my_o, psi_o = info['target_odom']
            tgt = TargetPose()
            tgt.header.stamp = stamp
            tgt.header.frame_id = 'odom'
            tgt.target_frame_id = 'base_link'
            tgt.sequence = self.target_seq
            self.target_seq += 1
            tgt.valid_until = valid_until
            tgt.target_pose.pose.position.x = float(mx_o)
            tgt.target_pose.pose.position.y = float(my_o)
            tgt.target_pose.pose.orientation.z = math.sin(0.5 * psi_o)
            tgt.target_pose.pose.orientation.w = math.cos(0.5 * psi_o)
            tgt.covariance_valid = False
            tgt.quality = DataQuality(
                status=DataQuality.STATUS_GOOD if info['confirmed'] else DataQuality.STATUS_DEGRADED,
                confidence=float(arr.quality.confidence),
                completeness=1.0 if info['confirmed'] else float(info['confirm_count']) / max(1, self.tracker.cfg.confirm_frames),
                flags=DataQuality.FLAG_NONE if info['confirmed'] else DataQuality.FLAG_LOW_CONFIDENCE,
                valid_until=valid_until,
                source=self.source_name,
                reason='' if info['confirmed'] else 'confirming_static_axle_lock',
            )
            self.pub_target.publish(tgt)


def main(args=None):
    rclpy.init(args=args)
    node = WheelDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
