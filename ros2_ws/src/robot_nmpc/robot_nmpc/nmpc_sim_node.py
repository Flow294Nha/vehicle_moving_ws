#!/usr/bin/env python3
"""Run the project NMPC controller through the shared AGV interfaces."""

import math
import sys
import time

from agv_interfaces.msg import (
    ChassisFeedback,
    ControllerStatus,
    DataQuality,
    MotionCommand,
    TargetPose as TargetPoseMessage,
    WheelCommand,
)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401

from robot_nmpc.interface_adapter import (
    actuator_to_body_motion,
    plus_seconds,
    stamp_seconds,
    yaw_from_quaternion,
)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def bool_parameter(value):
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


class NmpcSimNode(Node):
    """Convert shared state messages to NMPC state and publish WheelCommand."""

    def __init__(self):
        super().__init__("nmpc_sim_node")

        nmpc_root = str(self.declare_parameter("nmpc_root", "").value)
        if nmpc_root:
            sys.path.insert(0, nmpc_root)

        from nmpc_controller import (
            ActuatorCmd as NmpcCommand,
            NmpcController,
            RobotState,
            TargetPose,
            load_physics,
            load_temporary,
        )

        self._RobotState = RobotState
        self._TargetPose = TargetPose
        self._NmpcCommand = NmpcCommand
        profile = str(self.declare_parameter("controller_profile", "temporary").value)
        self.params = load_physics() if profile == "physics" else load_temporary()
        self.controller = NmpcController(self.params)
        self.get_logger().info("NMPC profile: %s" % profile)

        self.target = TargetPose(
            float(self.declare_parameter("target_x", 3.0).value),
            float(self.declare_parameter("target_y", 0.0).value),
            float(self.declare_parameter("target_theta", 0.0).value),
        )
        self.controller.set_target(self.target)

        self.state_timeout = float(self.declare_parameter("state_timeout", 0.5).value)
        self.goal_position_tolerance = float(
            self.declare_parameter("goal_position_tolerance", 0.02).value
        )
        self.goal_heading_tolerance = float(
            self.declare_parameter("goal_heading_tolerance", 0.05).value
        )
        self.goal_settle_time = float(
            self.declare_parameter("goal_settle_time", 0.5).value
        )
        self.command_ttl_s = float(
            self.declare_parameter("command_ttl_s", 0.15).value
        )
        if not math.isfinite(self.command_ttl_s) or self.command_ttl_s <= 0.0:
            raise ValueError("command_ttl_s must be finite and positive")
        self.controller_name = str(
            self.declare_parameter("controller_name", "nmpc").value
        )
        self.command_frame_id = str(
            self.declare_parameter("command_frame_id", "base_link").value
        )

        self.target_topic = str(
            self.declare_parameter("target_topic", "/control/target_pose").value
        )
        self.odometry_topic = str(
            self.declare_parameter("odometry_topic", "/control/odom").value
        )
        self.feedback_topic = str(
            self.declare_parameter(
                "chassis_feedback_topic", "/chassis/feedback"
            ).value
        )
        self.controller_status_topic = str(
            self.declare_parameter(
                "controller_status_topic", "/control/active_controller"
            ).value
        )
        self.command_topic = str(
            self.declare_parameter("command_topic", "/control/nmpc_command").value
        )
        self.legacy_target_topic = str(
            self.declare_parameter("legacy_target_topic", "/target_pose").value
        )
        self.legacy_odometry_topic = str(
            self.declare_parameter("legacy_odometry_topic", "/odom").value
        )
        self.legacy_joint_states_topic = str(
            self.declare_parameter(
                "legacy_joint_states_topic", "/joint_states"
            ).value
        )
        self.require_controller_status = bool_parameter(
            self.declare_parameter("require_controller_status", False).value
        )

        wait_for_target = self.declare_parameter("wait_for_target", False).value
        self.wait_for_target = bool_parameter(wait_for_target)
        self._target_received = not self.wait_for_target
        self.stop_on_solver_failure = bool_parameter(
            self.declare_parameter("stop_on_solver_failure", False).value
        )
        self.status_log_period = int(
            self.declare_parameter("status_log_period", 20).value
        )

        self._odom = None
        self._odom_frame = None
        self._odom_rx_time = None
        self._steering_angle = None
        self._steering_rx_time = None
        self._controller_status = None
        self._controller_status_rx_time = None
        self._target_valid_until_s = None
        self._last_target_sequence = None
        self._reached = False
        self._goal_candidate_time = None
        self._step_count = 0
        self._command_sequence = 0
        self._last_solver_status = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            TargetPoseMessage, self.target_topic, self._on_target, 10
        )
        if self.legacy_target_topic and self.legacy_target_topic != self.target_topic:
            self.create_subscription(
                PoseStamped, self.legacy_target_topic, self._on_legacy_target, 10
            )
        self.create_subscription(Odometry, self.odometry_topic, self._on_odom, 20)
        if (
            self.legacy_odometry_topic
            and self.legacy_odometry_topic != self.odometry_topic
        ):
            self.create_subscription(
                Odometry, self.legacy_odometry_topic, self._on_odom, 20
            )
        self.create_subscription(
            ChassisFeedback, self.feedback_topic, self._on_chassis_feedback, 20
        )
        if (
            self.legacy_joint_states_topic
            and self.legacy_joint_states_topic != self.feedback_topic
        ):
            self.create_subscription(
                JointState,
                self.legacy_joint_states_topic,
                self._on_joints,
                20,
            )
        self.create_subscription(
            ControllerStatus,
            self.controller_status_topic,
            self._on_controller_status,
            10,
        )

        self.command_pub = self.create_publisher(
            WheelCommand, self.command_topic, 10
        )
        self.reached_pub = self.create_publisher(Bool, "/nmpc/reached", 10)
        self.solver_status_pub = self.create_publisher(
            String, "/nmpc/solver_status", 10
        )
        self.reset_srv = self.create_service(Trigger, "/nmpc/reset", self._on_reset)

        self.timer = self.create_timer(self.params.Ts, self._on_timer)
        self.get_logger().info(
            "NMPC interface ready: %s -> %s, state=%s + %s"
            % (
                self.target_topic,
                self.command_topic,
                self.odometry_topic,
                self.feedback_topic,
            )
        )
        self.get_logger().info(
            "NMPC target=(%.3f, %.3f, %.3f), Ts=%.3f, N=%d, b=%.3f, a=%.3f"
            % (
                self.target.x,
                self.target.y,
                self.target.theta,
                self.params.Ts,
                self.params.N,
                self.params.b,
                self.params.a,
            )
        )

    def _on_odom(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        values = (
            position.x,
            position.y,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning("Ignored non-finite odometry")
            return
        self._odom = (position.x, position.y, yaw_from_quaternion(orientation))
        self._odom_frame = msg.header.frame_id
        self._odom_rx_time = time.monotonic()

    def _on_joints(self, msg):
        try:
            index = msg.name.index("steering_joint")
        except ValueError:
            return
        if index >= len(msg.position) or not math.isfinite(msg.position[index]):
            return
        self._steering_angle = float(msg.position[index])
        self._steering_rx_time = time.monotonic()

    def _on_chassis_feedback(self, msg):
        if not msg.steering_feedback_valid:
            return
        if msg.quality.status not in (
            DataQuality.STATUS_GOOD,
            DataQuality.STATUS_DEGRADED,
        ):
            return
        if not math.isfinite(msg.steering_angle):
            return
        self._steering_angle = float(msg.steering_angle)
        self._steering_rx_time = time.monotonic()

    def _on_controller_status(self, msg):
        self._controller_status = msg
        self._controller_status_rx_time = time.monotonic()

    def _on_legacy_target(self, msg):
        self._apply_target(
            pose=msg.pose,
            frame_id=msg.header.frame_id,
            valid_until=None,
            quality=None,
            sequence=None,
            source="legacy " + self.legacy_target_topic,
        )

    def _on_target(self, msg):
        if (
            self._last_target_sequence is not None
            and msg.sequence < self._last_target_sequence
        ):
            self.get_logger().warning(
                "Ignored out-of-order target sequence %d (last %d)"
                % (msg.sequence, self._last_target_sequence)
            )
            return
        self._last_target_sequence = msg.sequence
        self._apply_target(
            pose=msg.target_pose.pose,
            frame_id=msg.header.frame_id,
            valid_until=msg.valid_until,
            quality=msg.quality,
            sequence=msg.sequence,
            source=msg.quality.source or self.target_topic,
        )

    def _target_message_valid(self, valid_until, quality):
        now_s = stamp_seconds(self.get_clock().now().to_msg())
        if valid_until is not None:
            valid_until_s = stamp_seconds(valid_until)
            if valid_until_s > 0.0 and now_s >= valid_until_s:
                self.get_logger().warning("Rejected expired target")
                return False
        if quality is not None and quality.status not in (
            DataQuality.STATUS_GOOD,
            DataQuality.STATUS_DEGRADED,
        ):
            self.get_logger().warning(
                "Rejected target quality status %d" % quality.status
            )
            return False
        return True

    def _target_pose_in_odom(self, pose, frame_id):
        if self._odom_frame is None or not frame_id:
            return None
        if frame_id == self._odom_frame:
            return pose
        target = PoseStamped()
        target.header.frame_id = frame_id
        target.pose = pose
        try:
            return self.tf_buffer.transform(
                target, self._odom_frame, timeout=Duration(seconds=0.1)
            ).pose
        except (TransformException, LookupError):
            return None

    def _apply_target(
        self,
        pose,
        frame_id,
        valid_until,
        quality,
        sequence,
        source,
    ):
        if not self._target_message_valid(valid_until, quality):
            return
        target_pose = self._target_pose_in_odom(pose, frame_id)
        if target_pose is None:
            self.get_logger().warning(
                "Target frame %r cannot be transformed to %r"
                % (frame_id, self._odom_frame)
            )
            return
        new_target = self._TargetPose(
            target_pose.position.x,
            target_pose.position.y,
            yaw_from_quaternion(target_pose.orientation),
        )
        same_target = (
            abs(new_target.x - self.target.x) < 1e-6
            and abs(new_target.y - self.target.y) < 1e-6
            and abs(wrap_angle(new_target.theta - self.target.theta)) < 1e-6
        )
        self.target = new_target
        self.controller.set_target(new_target)
        self._target_received = True
        valid_until_s = stamp_seconds(valid_until) if valid_until is not None else 0.0
        self._target_valid_until_s = valid_until_s if valid_until_s > 0.0 else None
        if not same_target:
            self._reached = False
            self.reached_pub.publish(Bool(data=False))
            self._goal_candidate_time = None
            self.get_logger().info(
                "New target from %s (sequence=%s): (%.4f, %.4f, %.4f)"
                % (
                    source,
                    str(sequence),
                    self.target.x,
                    self.target.y,
                    self.target.theta,
                )
            )

    def _on_reset(self, request, response):
        self.controller.reset()
        self._reached = False
        self.reached_pub.publish(Bool(data=False))
        self._goal_candidate_time = None
        self._target_received = not self.wait_for_target
        self._step_count = 0
        self._last_solver_status = None
        self._publish_stop()
        response.success = True
        response.message = "NMPC episode state reset"
        self.get_logger().info(response.message)
        return response

    def _state_is_fresh(self, now):
        return (
            self._odom is not None
            and self._steering_angle is not None
            and now - self._odom_rx_time <= self.state_timeout
            and now - self._steering_rx_time <= self.state_timeout
        )

    def _controller_authorization(self, now):
        status = self._controller_status
        switch_id = status.switch_id if status is not None else 0
        if not self.require_controller_status:
            return True, switch_id
        if (
            status is None
            or self._controller_status_rx_time is None
            or now - self._controller_status_rx_time > self.state_timeout
        ):
            return False, None
        if status.quality.status not in (
            DataQuality.STATUS_GOOD,
            DataQuality.STATUS_DEGRADED,
        ):
            return False, None
        authorized = (
            status.state == ControllerStatus.STATE_ACTIVE
            and status.active_controller == ControllerStatus.CONTROLLER_NMPC
            and status.motion_mode == MotionCommand.MOTION_MODE_PRECISE_ALIGNMENT
        )
        return authorized, status.switch_id if authorized else None

    def _publish_wheel_command(self, cmd, switch_id):
        msg = WheelCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame_id
        msg.sequence = self._command_sequence
        self._command_sequence += 1
        msg.switch_id = int(switch_id)
        msg.source_motion_sequence = self._command_sequence - 1
        msg.valid_until = plus_seconds(msg.header.stamp, self.command_ttl_s)
        msg.kinematics_status = WheelCommand.KINEMATICS_OK
        msg.left_wheel_velocity = float(cmd.w_L)
        msg.right_wheel_velocity = float(cmd.w_R)
        msg.steering_angle = (
            self._steering_angle + float(cmd.u_delta) * self.params.Ts
            if self._steering_angle is not None
            else 0.0
        )
        msg.max_steering_velocity = float(self.params.u_delta_max)
        self.command_pub.publish(msg)

    def _publish_command(self, cmd):
        authorized, switch_id = self._controller_authorization(time.monotonic())
        if authorized:
            self._publish_wheel_command(cmd, switch_id)

    def _publish_stop(self):
        self._publish_command(self._NmpcCommand(0.0, 0.0, 0.0))

    def _target_has_expired(self):
        if self._target_valid_until_s is None:
            return False
        return (
            stamp_seconds(self.get_clock().now().to_msg())
            >= self._target_valid_until_s
        )

    def _on_timer(self):
        now = time.monotonic()
        if not self._target_received:
            self._publish_stop()
            self._warn_throttled("Waiting for a target on " + self.target_topic)
            return
        if self._target_has_expired():
            self._publish_stop()
            self._target_received = False
            self._warn_throttled(
                "Target expired; waiting for a new target on " + self.target_topic
            )
            return
        if not self._state_is_fresh(now):
            self._publish_stop()
            self._warn_throttled(
                "Waiting for fresh %s and %s"
                % (self.odometry_topic, self.feedback_topic)
            )
            return
        authorized, switch_id = self._controller_authorization(now)
        if not authorized:
            self._publish_stop()
            self._warn_throttled(
                "Waiting for active NMPC ownership on "
                + self.controller_status_topic
            )
            return

        state = self._RobotState(
            self._odom[0],
            self._odom[1],
            self._odom[2],
            self._steering_angle,
        )
        position_error = math.hypot(state.x - self.target.x, state.y - self.target.y)
        heading_error = abs(wrap_angle(state.theta - self.target.theta))

        if self._reached:
            self._publish_stop()
            return

        if position_error < self.goal_position_tolerance and (
            heading_error < self.goal_heading_tolerance
        ):
            if self._goal_candidate_time is None:
                self._goal_candidate_time = now
            self._publish_stop()
            if now - self._goal_candidate_time >= self.goal_settle_time:
                self.get_logger().info(
                    "Target reached and settled: position_error=%.4f m, "
                    "heading_error=%.4f rad"
                    % (position_error, heading_error)
                )
                self._reached = True
                self.reached_pub.publish(Bool(data=True))
            return
        self._goal_candidate_time = None

        solve_start = time.monotonic()
        cmd = self.controller.step(state)
        solve_ms = (time.monotonic() - solve_start) * 1000.0
        self._publish_wheel_command(cmd, switch_id)
        self._step_count += 1

        status = self.controller.last["status"] if self.controller.last else "unknown"
        status_message = String()
        status_message.data = status
        self.solver_status_pub.publish(status_message)
        if status != self._last_solver_status:
            self.get_logger().info("NMPC solver status: %s" % status)
            self._last_solver_status = status
        if (
            self.stop_on_solver_failure
            and status
            not in ("Solve_Succeeded", "Solved_To_Acceptable_Level")
        ):
            self._publish_stop()
            return

        if self._step_count % max(1, self.status_log_period) == 0:
            self.get_logger().info(
                "state=(%.3f, %.3f, %.3f, %.3f) err=(%.3f m, %.3f rad) "
                "cmd=(%.3f, %.3f, %.3f) solve=%.1f ms"
                % (
                    state.x,
                    state.y,
                    state.theta,
                    state.delta,
                    position_error,
                    heading_error,
                    cmd.w_L,
                    cmd.w_R,
                    cmd.u_delta,
                    solve_ms,
                )
            )

    def _warn_throttled(self, message):
        if not hasattr(self, "_last_state_warning"):
            self._last_state_warning = 0.0
        now = time.monotonic()
        if now - self._last_state_warning > 2.0:
            self.get_logger().warning(message)
            self._last_state_warning = now


def main(args=None):
    rclpy.init(args=args)
    node = NmpcSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
