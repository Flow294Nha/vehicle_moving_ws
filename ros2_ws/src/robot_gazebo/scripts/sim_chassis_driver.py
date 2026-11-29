#!/usr/bin/env python3
"""Canonical WheelCommand driver and feedback adapter for Gazebo Classic."""

import math
import time

from agv_interfaces.msg import ChassisFeedback, DataQuality, WheelCommand
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def plus_duration(stamp, seconds):
    result = type(stamp)()
    total_ns = stamp_ns(stamp) + int(seconds * 1_000_000_000)
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class SimChassisDriver(Node):
    """Translate the canonical command into Gazebo I/O and publish feedback."""

    def __init__(self):
        super().__init__("sim_chassis_driver")
        self.model_name = str(
            self.declare_parameter("model_name", "moving_agv").value
        )
        self.wheel_radius = float(
            self.declare_parameter("wheel_radius", 0.04).value
        )
        self.wheel_track = float(
            self.declare_parameter("wheel_track", 0.27).value
        )
        self.command_timeout_s = float(
            self.declare_parameter("command_timeout_s", 0.30).value
        )
        self.manual_steering_min = float(
            self.declare_parameter("manual_steering_min", -math.pi).value
        )
        self.manual_steering_max = float(
            self.declare_parameter("manual_steering_max", math.pi).value
        )
        self.odom_frame = str(
            self.declare_parameter("odom_frame", "odom").value
        )
        self.base_frame = str(
            self.declare_parameter("base_frame", "base_link").value
        )
        self.gazebo_base_frame = str(
            self.declare_parameter("gazebo_base_frame", "base_footprint").value
        )
        self.publish_legacy_odom = bool(
            self.declare_parameter("publish_legacy_odom", True).value
        )
        if self.wheel_radius <= 0.0 or self.wheel_track <= 0.0:
            raise ValueError("wheel_radius and wheel_track must be positive")
        if self.command_timeout_s <= 0.0:
            raise ValueError("command_timeout_s must be positive")
        if self.manual_steering_min >= self.manual_steering_max:
            raise ValueError(
                "manual_steering_min must be less than manual_steering_max"
            )

        command_topic = str(
            self.declare_parameter(
                "command_topic", "/control/command"
            ).value
        )
        feedback_topic = str(
            self.declare_parameter(
                "feedback_topic", "/chassis/feedback"
            ).value
        )
        odom_topic = str(
            self.declare_parameter(
                "odometry_topic", "/control/odom"
            ).value
        )

        self._command = None
        self._command_rx_s = None
        self._last_switch_id = -1
        self._last_sequence = -1
        self._steering_target = 0.0
        self._manual_steering_active = False
        self._last_tick_s = time.monotonic()
        self._feedback_sequence = 0

        self.drive_pub = self.create_publisher(Twist, "cmd_drive", 10)
        self.steering_pub = self.create_publisher(
            Float64, "steering_target", 10
        )
        self.feedback_pub = self.create_publisher(
            ChassisFeedback, feedback_topic, 10
        )
        self.odom_pub = self.create_publisher(
            Odometry, odom_topic, 20
        )
        self.legacy_odom_pub = (
            self.create_publisher(Odometry, "odom", 20)
            if self.publish_legacy_odom
            else None
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            WheelCommand, command_topic, self._on_command, 10
        )
        self.create_subscription(
            JointState, "joint_states", self._on_joint_state, 20
        )
        self.create_subscription(
            ModelStates, "model_states", self._on_model_states, 20
        )
        self.create_subscription(Empty, "sim/reset", self._on_reset, 10)
        self.create_subscription(
            Float64,
            "sim/manual_steering/target",
            self._on_manual_steering_target,
            10,
        )
        self.create_service(
            Trigger,
            "/sim/manual_steering/disable",
            self._on_disable_manual_steering,
        )
        self.create_timer(1.0 / 50.0, self._on_timer)
        self.get_logger().info(
            "Canonical Gazebo driver ready: %s -> cmd_drive/steering_target"
            % command_topic
        )

    def _on_command(self, message):
        if self._manual_steering_active:
            return
        if (
            message.switch_id < self._last_switch_id
            or (
                message.switch_id == self._last_switch_id
                and message.sequence <= self._last_sequence
            )
        ):
            return
        values = (
            message.left_wheel_velocity,
            message.right_wheel_velocity,
            message.steering_angle,
            message.max_steering_velocity,
        )
        now_ns = stamp_ns(self.get_clock().now().to_msg())
        if (
            message.header.frame_id != "base_link"
            or not all(math.isfinite(value) for value in values)
            or stamp_ns(message.valid_until) <= now_ns
            or message.kinematics_status
            == WheelCommand.KINEMATICS_UNREACHABLE
        ):
            self._command = WheelCommand()
            self._command.header.frame_id = "base_link"
            self._command.switch_id = message.switch_id
            self._command.sequence = message.sequence
            self._command.kinematics_status = (
                WheelCommand.KINEMATICS_UNREACHABLE
            )
            self._command.max_steering_velocity = 0.0
            self._command_rx_s = time.monotonic()
            return
        self._last_switch_id = message.switch_id
        self._last_sequence = message.sequence
        self._command = message
        self._command_rx_s = time.monotonic()

    def _command_active(self):
        return (
            self._command is not None
            and self._command_rx_s is not None
            and time.monotonic() - self._command_rx_s
            <= self.command_timeout_s
            and self._command.kinematics_status
            != WheelCommand.KINEMATICS_UNREACHABLE
        )

    def _on_reset(self, _message):
        self._command = None
        self._command_rx_s = None
        self._manual_steering_active = False
        self._steering_target = 0.0
        self.drive_pub.publish(Twist())
        self.steering_pub.publish(Float64(data=0.0))

    def _on_manual_steering_target(self, message):
        if not math.isfinite(message.data):
            return
        target = clamp(
            wrap_angle(float(message.data)),
            self.manual_steering_min,
            self.manual_steering_max,
        )
        self._manual_steering_active = True
        self._command = None
        self._command_rx_s = None
        self._steering_target = target
        self.drive_pub.publish(Twist())
        self.steering_pub.publish(Float64(data=target))
        self.get_logger().info(
            "Manual steering active: target=%.4f rad (%.2f deg)"
            % (target, math.degrees(target))
        )

    def _on_disable_manual_steering(self, _request, response):
        self._manual_steering_active = False
        self._command = None
        self._command_rx_s = None
        response.success = True
        response.message = "Manual steering disabled"
        self.get_logger().info(response.message)
        return response

    def _on_timer(self):
        now = time.monotonic()
        dt = clamp(now - self._last_tick_s, 0.0, 0.1)
        self._last_tick_s = now
        drive = Twist()
        if self._manual_steering_active:
            self.drive_pub.publish(drive)
            self.steering_pub.publish(Float64(data=self._steering_target))
            return
        if self._command_active():
            drive.linear.x = self.wheel_radius * (
                self._command.left_wheel_velocity
                + self._command.right_wheel_velocity
            ) / 2.0
            drive.angular.z = self.wheel_radius * (
                self._command.right_wheel_velocity
                - self._command.left_wheel_velocity
            ) / self.wheel_track
            max_step = (
                self._command.max_steering_velocity * dt
            )
            error = wrap_angle(
                self._command.steering_angle - self._steering_target
            )
            if abs(error) <= max_step:
                self._steering_target += error
            elif max_step > 0.0:
                self._steering_target += math.copysign(max_step, error)
        self.drive_pub.publish(drive)
        self.steering_pub.publish(Float64(data=self._steering_target))

    def _on_joint_state(self, message):
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        required = (
            "left_drive_wheel_joint",
            "right_drive_wheel_joint",
            "steering_joint",
        )
        if not all(name in positions for name in required):
            return
        stamp = self.get_clock().now().to_msg()
        feedback = ChassisFeedback()
        feedback.header.stamp = stamp
        feedback.header.frame_id = "base_link"
        feedback.sequence = self._feedback_sequence
        self._feedback_sequence += 1
        feedback.drive_sample_stamp = stamp
        feedback.steering_sample_stamp = stamp
        feedback.drive_feedback_valid = True
        feedback.steering_feedback_valid = True
        feedback.left_wheel_position = float(
            positions["left_drive_wheel_joint"]
        )
        feedback.right_wheel_position = float(
            positions["right_drive_wheel_joint"]
        )
        feedback.left_wheel_velocity = float(
            velocities.get("left_drive_wheel_joint", 0.0)
        )
        feedback.right_wheel_velocity = float(
            velocities.get("right_drive_wheel_joint", 0.0)
        )
        feedback.steering_angle = float(positions["steering_joint"])
        feedback.steering_velocity = float(
            velocities.get("steering_joint", 0.0)
        )
        feedback.drive_enabled = self._command_active()
        feedback.steering_enabled = self._command_active()
        feedback.fault_code = 0
        feedback.quality.status = DataQuality.STATUS_GOOD
        feedback.quality.confidence = 1.0
        feedback.quality.completeness = 1.0
        feedback.quality.valid_until = plus_duration(stamp, 0.5)
        feedback.quality.source = "gazebo"
        self.feedback_pub.publish(feedback)

    def _on_model_states(self, message):
        try:
            index = message.name.index(self.model_name)
        except ValueError:
            return
        pose = message.pose[index]
        twist = message.twist[index]
        stamp = self.get_clock().now().to_msg()

        selected = Odometry()
        selected.header.stamp = stamp
        selected.header.frame_id = self.odom_frame
        selected.child_frame_id = self.base_frame
        selected.pose.pose = pose
        selected.pose.pose.position.z = 0.0
        selected.twist.twist = twist
        self.odom_pub.publish(selected)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.gazebo_base_frame
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

        if self.legacy_odom_pub is not None:
            legacy = Odometry()
            legacy.header.stamp = stamp
            legacy.header.frame_id = self.odom_frame
            legacy.child_frame_id = self.gazebo_base_frame
            legacy.pose.pose = pose
            legacy.pose.pose.position.z = 0.0
            legacy.twist.twist = twist
            self.legacy_odom_pub.publish(legacy)


def main(args=None):
    rclpy.init(args=args)
    node = SimChassisDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
