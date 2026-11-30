"""ROS 2 Humble Vehicle Pose Estimator conforming to agv_interfaces v0.4.0 & topic_contract.yaml.

Bridges perception -> localization -> mission_manager:
  - Subscribes: /perception/wheel_detections (WheelDetectionArray, best_effort/volatile/depth=1)
  - Subscribes: /control/odom                (Odometry, reliable/volatile/depth=1)
  - Publishes:  /localization/vehicle_pose   (VehiclePose, reliable/volatile/depth=1)
  - Publishes:  /mission/target_pose         (PoseStamped, optional when publish_mission_target:=true)
  - Service:    /localization/reset_vehicle_pose (std_srvs/srv/Trigger)
"""
import math
from typing import Optional

from agv_interfaces.msg import DataQuality, VehiclePose, WheelDetectionArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from .detector_core import wrap_angle
from .wheel_detector_node import plus_seconds, yaw_from_quat


def estimate_axle_pose_in_body(
    detections,
    axle_index: int = 0,
    track_min_m: float = 1.30,
    track_max_m: float = 1.90,
) -> Optional[tuple[float, float, float, float, float]]:
    """Extract (mx_b, my_b, psi_b, track_width_m, confidence) from paired left/right WheelDetections."""
    left_det = None
    right_det = None
    for det in detections:
        if det.wheel.axle_index != axle_index:
            continue
        if det.quality.status == DataQuality.STATUS_INVALID:
            continue
        if det.wheel.lateral_index < 0 and left_det is None:
            left_det = det
        elif det.wheel.lateral_index > 0 and right_det is None:
            right_det = det
    if left_det is None or right_det is None:
        return None

    lx, ly = float(left_det.center.x), float(left_det.center.y)
    rx, ry = float(right_det.center.x), float(right_det.center.y)
    dist = math.hypot(lx - rx, ly - ry)
    if not (track_min_m <= dist <= track_max_m):
        return None

    # In REP-103 (x forward, y left, z up): vector from right -> left points along +y_vehicle.
    # Therefore vehicle forward +x_vehicle = (+y_vehicle) x (+z) = (uy, -ux) where u = (left - right)/dist.
    ux = (lx - rx) / dist
    uy = (ly - ry) / dist
    fx, fy = uy, -ux
    psi_b = math.atan2(fy, fx)
    mx_b = 0.5 * (lx + rx)
    my_b = 0.5 * (ly + ry)
    conf = min(float(left_det.quality.confidence), float(right_det.quality.confidence))
    return mx_b, my_b, psi_b, dist, conf


class VehiclePoseEstimatorNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__('agv_vehicle_pose_estimator', parameter_overrides=parameter_overrides)

        self.wheel_topic = str(self.declare_parameter('wheel_topic', '/perception/wheel_detections').value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/control/odom').value)
        self.vehicle_pose_topic = str(
            self.declare_parameter('vehicle_pose_topic', '/localization/vehicle_pose').value
        )
        self.mission_target_topic = str(
            self.declare_parameter('mission_target_topic', '/mission/target_pose').value
        )
        self.publish_mission_target = bool(
            self.declare_parameter('publish_mission_target', False).value
        )
        self.standoff_distance_m = float(self.declare_parameter('standoff_distance_m', 0.0).value)
        self.axle_index = int(self.declare_parameter('axle_index', 0).value)
        self.track_min_m = float(self.declare_parameter('track_min_m', 1.30).value)
        self.track_max_m = float(self.declare_parameter('track_max_m', 1.90).value)
        self.confirm_frames = int(self.declare_parameter('confirm_frames', 3).value)
        self.ema_alpha = float(self.declare_parameter('ema_alpha', 0.30).value)
        self.odom_gate_m = float(self.declare_parameter('odom_gate_m', 0.45).value)
        self.validity_s = float(self.declare_parameter('validity_s', 0.50).value)
        self.child_frame_id = str(self.declare_parameter('child_frame_id', 'vehicle_base_link').value)
        self.source_name = str(self.declare_parameter('source_name', 'agv_vehicle_pose_estimator').value)

        self.latest_odom: Optional[tuple[float, float, float]] = None
        self.locked = False
        self.confirm_count = 0
        self.filt_x = 0.0
        self.filt_y = 0.0
        self.filt_yaw = 0.0
        self.last_conf = 0.0
        self.seq = 0

        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(WheelDetectionArray, self.wheel_topic, self._on_wheels, perception_qos)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, reliable_qos)
        self.pub_vehicle_pose = self.create_publisher(VehiclePose, self.vehicle_pose_topic, reliable_qos)
        self.pub_mission_target = (
            self.create_publisher(PoseStamped, self.mission_target_topic, reliable_qos)
            if self.publish_mission_target
            else None
        )
        self.create_service(Trigger, '/localization/reset_vehicle_pose', self._on_reset)
        self.get_logger().info(
            f'agv_vehicle_pose_estimator ready ({self.wheel_topic} -> {self.vehicle_pose_topic}, '
            f'publish_mission_target={self.publish_mission_target})'
        )

    def reset_lock(self):
        self.locked = False
        self.confirm_count = 0
        self.filt_x = 0.0
        self.filt_y = 0.0
        self.filt_yaw = 0.0
        self.last_conf = 0.0

    def _on_reset(self, _req: Trigger.Request, res: Trigger.Response):
        self.reset_lock()
        res.success = True
        res.message = 'vehicle_pose_reset'
        return res

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.latest_odom = (float(p.x), float(p.y), yaw_from_quat(msg.pose.pose.orientation))

    def _on_wheels(self, msg: WheelDetectionArray):
        stamp = msg.header.stamp
        valid_until = plus_seconds(stamp, self.validity_s)

        if self.latest_odom is None:
            self._publish_invalid(stamp, valid_until, 'missing_odometry')
            return

        if msg.quality.status == DataQuality.STATUS_INVALID:
            # topic_contract.yaml quality_policy.localization: reject invalid measurements
            self._publish_invalid(stamp, valid_until, 'rejected_invalid_wheel_detections')
            return

        est = estimate_axle_pose_in_body(
            msg.detections,
            axle_index=self.axle_index,
            track_min_m=self.track_min_m,
            track_max_m=self.track_max_m,
        )
        if est is None:
            self._publish_invalid(stamp, valid_until, 'no_valid_left_right_wheel_pair')
            return

        mx_b, my_b, psi_b, _track, det_conf = est
        ox, oy, oyaw = self.latest_odom
        c, s = math.cos(oyaw), math.sin(oyaw)
        meas_x = ox + c * mx_b - s * my_b
        meas_y = oy + s * mx_b + c * my_b
        meas_yaw = wrap_angle(oyaw + psi_b)

        degraded_input = msg.quality.status == DataQuality.STATUS_DEGRADED
        alpha = (0.5 * self.ema_alpha) if degraded_input else self.ema_alpha

        if not self.locked:
            self.filt_x = meas_x
            self.filt_y = meas_y
            self.filt_yaw = meas_yaw
            self.locked = True
            self.confirm_count = 1
        else:
            jump = math.hypot(meas_x - self.filt_x, meas_y - self.filt_y)
            if jump > self.odom_gate_m:
                self._publish_degraded(stamp, valid_until, 'measurement_outside_odom_gate')
                return
            dyaw = wrap_angle(meas_yaw - self.filt_yaw)
            self.filt_x = (1.0 - alpha) * self.filt_x + alpha * meas_x
            self.filt_y = (1.0 - alpha) * self.filt_y + alpha * meas_y
            self.filt_yaw = wrap_angle(self.filt_yaw + alpha * dyaw)
            self.confirm_count += 1

        self.last_conf = max(0.0, min(1.0, min(det_conf, float(msg.quality.confidence))))
        confirmed = self.confirm_count >= max(1, self.confirm_frames)

        out = VehiclePose()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = self.child_frame_id
        out.sequence = self.seq
        self.seq += 1
        out.pose.pose.position.x = float(self.filt_x)
        out.pose.pose.position.y = float(self.filt_y)
        out.pose.pose.orientation.z = math.sin(0.5 * self.filt_yaw)
        out.pose.pose.orientation.w = math.cos(0.5 * self.filt_yaw)
        out.covariance_valid = False

        if confirmed and not degraded_input:
            out.quality = DataQuality(
                status=DataQuality.STATUS_GOOD,
                confidence=float(self.last_conf),
                completeness=1.0,
                flags=DataQuality.FLAG_NONE,
                valid_until=valid_until,
                source=self.source_name,
                reason='',
            )
        else:
            reason = 'degraded_wheel_input' if degraded_input else 'confirming_vehicle_pose'
            out.quality = DataQuality(
                status=DataQuality.STATUS_DEGRADED,
                confidence=float(self.last_conf * (0.7 if degraded_input else 1.0)),
                completeness=min(1.0, float(self.confirm_count) / max(1, self.confirm_frames)),
                flags=DataQuality.FLAG_LOW_CONFIDENCE,
                valid_until=valid_until,
                source=self.source_name,
                reason=reason,
            )
        self.pub_vehicle_pose.publish(out)

        if self.pub_mission_target is not None and out.quality.status == DataQuality.STATUS_GOOD:
            tgt = PoseStamped()
            tgt.header.stamp = stamp
            tgt.header.frame_id = 'odom'
            tgt.pose.position.x = float(self.filt_x - self.standoff_distance_m * math.cos(self.filt_yaw))
            tgt.pose.position.y = float(self.filt_y - self.standoff_distance_m * math.sin(self.filt_yaw))
            tgt.pose.orientation.z = math.sin(0.5 * self.filt_yaw)
            tgt.pose.orientation.w = math.cos(0.5 * self.filt_yaw)
            self.pub_mission_target.publish(tgt)

    def _publish_degraded(self, stamp, valid_until, reason: str):
        out = VehiclePose()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = self.child_frame_id
        out.sequence = self.seq
        self.seq += 1
        out.pose.pose.position.x = float(self.filt_x)
        out.pose.pose.position.y = float(self.filt_y)
        out.pose.pose.orientation.z = math.sin(0.5 * self.filt_yaw)
        out.pose.pose.orientation.w = math.cos(0.5 * self.filt_yaw)
        out.covariance_valid = False
        out.quality = DataQuality(
            status=DataQuality.STATUS_DEGRADED,
            confidence=float(self.last_conf * 0.5),
            completeness=0.5,
            flags=DataQuality.FLAG_LOW_CONFIDENCE,
            valid_until=valid_until,
            source=self.source_name,
            reason=reason,
        )
        self.pub_vehicle_pose.publish(out)

    def _publish_invalid(self, stamp, valid_until, reason: str):
        out = VehiclePose()
        out.header.stamp = stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = self.child_frame_id
        out.sequence = self.seq
        self.seq += 1
        out.covariance_valid = False
        out.quality = DataQuality(
            status=DataQuality.STATUS_INVALID,
            confidence=0.0,
            completeness=0.0,
            flags=DataQuality.FLAG_INCOMPLETE,
            valid_until=valid_until,
            source=self.source_name,
            reason=reason,
        )
        self.pub_vehicle_pose.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = VehiclePoseEstimatorNode()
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
