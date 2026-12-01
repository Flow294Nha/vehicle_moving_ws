"""ROS 2 Humble STM32 Chassis Driver & Safety Supervisor Node (mock + serial architecture).

Strictly conforms to agv_interfaces v0.4.0 & topic_contract.yaml:
  Subscribes:
    - /control/command   (agv_interfaces/msg/WheelCommand, reliable/volatile/depth=1)
  Publishes:
    - /chassis/feedback  (agv_interfaces/msg/ChassisFeedback, reliable/volatile/depth=1)
    - /control/odom      (nav_msgs/msg/Odometry, reliable/volatile/depth=1)
    - /safety/status     (agv_interfaces/msg/SafetyStatus, reliable/volatile/depth=1)
    - /lifting/status    (agv_interfaces/msg/LiftingStatus, reliable/transient_local/depth=1)
  Services:
    - /safety/trigger_estop (std_srvs/srv/Trigger)
    - /safety/reset_estop   (std_srvs/srv/Trigger)
"""
import math
import time

from agv_interfaces.msg import (
    ChassisFeedback,
    DataQuality,
    LiftingStatus,
    SafetyFault,
    SafetyStatus,
    WheelCommand,
)
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from .protocol import CommandFrame
from .safety_supervisor import SafetySupervisor
from .transport import MockChassisTransport


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _plus_seconds(stamp, seconds: float) -> Time:
    total_ns = _stamp_ns(stamp) + int(round(seconds * 1_000_000_000))
    out = Time()
    out.sec = total_ns // 1_000_000_000
    out.nanosec = total_ns % 1_000_000_000
    return out


def _float_to_time(seconds: float) -> Time:
    total_ns = max(0, int(round(seconds * 1_000_000_000)))
    out = Time()
    out.sec = total_ns // 1_000_000_000
    out.nanosec = total_ns % 1_000_000_000
    return out


class Stm32ChassisDriverNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__('stm32_chassis_driver', parameter_overrides=parameter_overrides)

        self.transport_mode = str(self.declare_parameter('transport_mode', 'mock').value)
        self.serial_port = str(self.declare_parameter('serial_port', '/dev/ttyUSB0').value)
        self.wheel_radius_m = float(self.declare_parameter('wheel_radius_m', 0.04).value)
        self.wheel_track_m = float(self.declare_parameter('wheel_track_m', 0.27).value)
        self.command_timeout_s = float(self.declare_parameter('command_timeout_s', 0.25).value)
        self.mcu_timeout_s = float(self.declare_parameter('mcu_timeout_s', 0.25).value)
        self.max_sample_skew_s = float(self.declare_parameter('max_sample_skew_s', 0.05).value)
        self.update_rate_hz = float(self.declare_parameter('update_rate_hz', 50.0).value)

        if self.transport_mode == 'mock':
            self.transport = MockChassisTransport(
                wheel_radius_m=self.wheel_radius_m,
                wheel_track_m=self.wheel_track_m,
            )
        else:
            raise RuntimeError(
                f'Unsupported transport_mode={self.transport_mode!r}; '
                f'serial transport awaits finalized STM32 firmware protocol on {self.serial_port}'
            )

        self.safety = SafetySupervisor(
            mcu_timeout_s=self.mcu_timeout_s,
            max_sample_skew_s=self.max_sample_skew_s,
        )

        self._latest_cmd: WheelCommand | None = None
        self._latest_cmd_rx_s: float | None = None
        self._last_odom_s: float | None = None
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_yaw = 0.0

        self._cmd_seq = 0
        self._fb_seq = 0
        self._safety_seq = 0
        self._lift_seq = 0
        self._last_lift_state: int | None = None

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        transient_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(WheelCommand, '/control/command', self._on_command, reliable_qos)
        self.pub_feedback = self.create_publisher(ChassisFeedback, '/chassis/feedback', reliable_qos)
        self.pub_odom = self.create_publisher(Odometry, '/control/odom', reliable_qos)
        self.pub_safety = self.create_publisher(SafetyStatus, '/safety/status', reliable_qos)
        self.pub_lifting = self.create_publisher(LiftingStatus, '/lifting/status', transient_qos)

        self.create_service(Trigger, '/safety/trigger_estop', self._on_trigger_estop)
        self.create_service(Trigger, '/safety/reset_estop', self._on_reset_estop)

        self.create_timer(1.0 / max(1.0, self.update_rate_hz), self._on_timer)
        self.get_logger().info(
            f'stm32_chassis_driver ready (mode={self.transport_mode}, '
            f'r={self.wheel_radius_m:.3f}m, track={self.wheel_track_m:.3f}m)'
        )

    def _on_command(self, msg: WheelCommand):
        values = (
            msg.left_wheel_velocity,
            msg.right_wheel_velocity,
            msg.steering_angle,
            msg.max_steering_velocity,
        )
        if msg.header.frame_id != 'base_link' or not all(math.isfinite(v) for v in values):
            return
        if msg.kinematics_status == WheelCommand.KINEMATICS_UNREACHABLE:
            self._latest_cmd = None
            return
        now_ns = _stamp_ns(self.get_clock().now().to_msg())
        valid_ns = _stamp_ns(msg.valid_until)
        if valid_ns > 0 and valid_ns <= now_ns:
            self._latest_cmd = None
            return
        self._latest_cmd = msg
        self._latest_cmd_rx_s = time.monotonic()

    def _on_trigger_estop(self, _req: Trigger.Request, res: Trigger.Response):
        self.transport.set_hw_estop(True)
        self.safety.trigger_estop()
        res.success = True
        res.message = 'emergency_stop_latched'
        return res

    def _on_reset_estop(self, _req: Trigger.Request, res: Trigger.Response):
        # Clear simulated switch input first when in mock mode, then verify reset conditions
        if self.transport_mode == 'mock':
            self.transport.set_hw_estop(False)
            self.safety.clear_estop_input()
        ok, msg = self.safety.request_reset(time.monotonic())
        res.success = ok
        res.message = msg
        return res

    def _on_timer(self):
        now_mono = time.monotonic()
        stamp = self.get_clock().now().to_msg()

        # 1. Step/read MCU telemetry first and update safety supervisor
        snap = self.transport.step_and_read(now_mono)
        skew_s = 0.0
        if snap is not None:
            skew_s = abs(snap.drive_stamp_s - snap.steering_stamp_s)
            self.safety.observe_telemetry(
                rx_time_s=snap.rx_time_s,
                hw_estop_active=snap.raw.hw_estop_active,
                mcu_fault_code=snap.raw.fault_code,
                sample_skew_s=skew_s,
            )

        safety_snap = self.safety.evaluate(now_mono)
        self._publish_safety(stamp, safety_snap)

        # 2. Enforce safety & command freshness before transmitting wheel command
        cmd_fresh = (
            self._latest_cmd is not None
            and self._latest_cmd_rx_s is not None
            and (now_mono - self._latest_cmd_rx_s) <= self.command_timeout_s
        )
        if cmd_fresh and self._latest_cmd is not None:
            valid_ns = _stamp_ns(self._latest_cmd.valid_until)
            if valid_ns > 0 and valid_ns <= _stamp_ns(stamp):
                cmd_fresh = False

        self._cmd_seq += 1
        if safety_snap.motion_permitted and cmd_fresh and self._latest_cmd is not None:
            frame = CommandFrame(
                sequence=self._cmd_seq,
                left_wheel_velocity=float(self._latest_cmd.left_wheel_velocity),
                right_wheel_velocity=float(self._latest_cmd.right_wheel_velocity),
                steering_angle=float(self._latest_cmd.steering_angle),
                max_steering_velocity=float(self._latest_cmd.max_steering_velocity),
                enable_drive=True,
            )
        else:
            frame = CommandFrame(
                sequence=self._cmd_seq,
                left_wheel_velocity=0.0,
                right_wheel_velocity=0.0,
                steering_angle=snap.raw.steering_angle if snap is not None else 0.0,
                max_steering_velocity=0.0,
                enable_drive=False,
            )
        self.transport.send_command(frame)

        # 3. Publish feedback, odometry, and lifting status when telemetry is available
        if snap is not None:
            self._publish_feedback_and_odom(stamp, now_mono, snap, skew_s)
            self._publish_lifting(stamp, snap)

    def _publish_safety(self, stamp, safety_snap):
        msg = SafetyStatus()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.sequence = self._safety_seq
        self._safety_seq += 1
        msg.safety_state = int(safety_snap.safety_state)
        msg.emergency_stop = bool(safety_snap.emergency_stop)
        msg.emergency_stop_latched = bool(safety_snap.emergency_stop_latched)
        msg.motion_permitted = bool(safety_snap.motion_permitted)
        msg.reset_required = bool(safety_snap.reset_required)
        msg.fault_code = int(safety_snap.fault_code)
        for f in safety_snap.active_faults:
            sf = SafetyFault()
            sf.fault_code = int(f.fault_code)
            sf.severity = int(f.severity)
            sf.source = f.source
            sf.description = f.description
            msg.active_faults.append(sf)
        msg.quality = DataQuality(
            status=DataQuality.STATUS_GOOD,
            confidence=1.0,
            completeness=1.0,
            flags=DataQuality.FLAG_NONE,
            valid_until=_plus_seconds(stamp, 0.25),
            source='stm32_chassis_driver',
            reason='',
        )
        self.pub_safety.publish(msg)

    def _publish_feedback_and_odom(self, stamp, now_mono: float, snap, skew_s: float):
        raw = snap.raw
        skew_bad = skew_s > self.max_sample_skew_s
        fb = ChassisFeedback()
        fb.header.stamp = stamp
        fb.header.frame_id = 'base_link'
        fb.sequence = self._fb_seq
        self._fb_seq += 1
        now_ros_s = _stamp_ns(stamp) * 1e-9
        fb.drive_sample_stamp = stamp
        fb.steering_sample_stamp = _float_to_time(max(0.0, now_ros_s - skew_s))
        fb.drive_feedback_valid = True
        fb.left_wheel_velocity = float(raw.left_wheel_velocity)
        fb.right_wheel_velocity = float(raw.right_wheel_velocity)
        fb.left_wheel_position = float(raw.left_wheel_position)
        fb.right_wheel_position = float(raw.right_wheel_position)
        fb.steering_feedback_valid = True
        fb.steering_angle = float(raw.steering_angle)
        fb.steering_velocity = float(raw.steering_velocity)
        fb.drive_enabled = bool(raw.drive_enabled)
        fb.steering_enabled = bool(raw.steering_enabled)
        fb.fault_code = int(raw.fault_code)
        fb.quality = DataQuality(
            status=DataQuality.STATUS_DEGRADED if skew_bad else DataQuality.STATUS_GOOD,
            confidence=0.5 if skew_bad else 1.0,
            completeness=1.0,
            flags=DataQuality.FLAG_TIME_SKEW if skew_bad else DataQuality.FLAG_NONE,
            valid_until=_plus_seconds(stamp, 0.25),
            source='stm32_chassis_driver',
            reason='excess_sample_skew' if skew_bad else '',
        )
        self.pub_feedback.publish(fb)

        # Integrate planar odometry in odom -> base_link (REP-103)
        dt = 0.0 if self._last_odom_s is None else max(0.0, min(0.2, now_mono - self._last_odom_s))
        self._last_odom_s = now_mono
        v_lin = self.wheel_radius_m * 0.5 * (raw.left_wheel_velocity + raw.right_wheel_velocity)
        v_ang = self.wheel_radius_m * (raw.right_wheel_velocity - raw.left_wheel_velocity) / self.wheel_track_m
        self._odom_x += v_lin * math.cos(self._odom_yaw) * dt
        self._odom_y += v_lin * math.sin(self._odom_yaw) * dt
        self._odom_yaw = math.atan2(
            math.sin(self._odom_yaw + v_ang * dt),
            math.cos(self._odom_yaw + v_ang * dt),
        )

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(self._odom_x)
        odom.pose.pose.position.y = float(self._odom_y)
        odom.pose.pose.orientation.z = math.sin(0.5 * self._odom_yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * self._odom_yaw)
        odom.twist.twist.linear.x = float(v_lin)
        odom.twist.twist.angular.z = float(v_ang)
        self.pub_odom.publish(odom)

    def _publish_lifting(self, stamp, snap):
        if self._last_lift_state == snap.raw.lifting_state and self._lift_seq > 0:
            return
        self._last_lift_state = snap.raw.lifting_state
        msg = LiftingStatus()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.sequence = self._lift_seq
        self._lift_seq += 1
        msg.state = int(snap.raw.lifting_state)
        msg.height_valid = True
        msg.height = float(snap.raw.lifting_height_m)
        msg.target_height_valid = False
        msg.load_valid = False
        msg.limits_valid = True
        msg.lower_limit = 0.0
        msg.upper_limit = 0.12
        msg.at_lower_limit = snap.raw.lifting_height_m <= 0.002
        msg.at_upper_limit = snap.raw.lifting_height_m >= 0.118
        msg.fault_code = 0
        msg.quality = DataQuality(
            status=DataQuality.STATUS_GOOD,
            confidence=1.0,
            completeness=1.0,
            flags=DataQuality.FLAG_NONE,
            valid_until=_plus_seconds(stamp, 1.0),
            source='stm32_chassis_driver',
            reason='',
        )
        self.pub_lifting.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Stm32ChassisDriverNode()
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
