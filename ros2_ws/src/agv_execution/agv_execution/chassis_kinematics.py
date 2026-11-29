#!/usr/bin/env python3
"""Convert the selected body MotionCommand into WheelCommand exactly once."""

import math
import time

from agv_interfaces.msg import MotionCommand, WheelCommand
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from agv_execution.logic import inverse_differential_steering


class ChassisKinematics(Node):
    def __init__(self):
        super().__init__("chassis_kinematics")
        self.wheel_radius = float(
            self.declare_parameter("wheel_radius", 0.04).value
        )
        self.wheel_track = float(
            self.declare_parameter("wheel_track", 0.27).value
        )
        self.steering_center_offset = float(
            self.declare_parameter("steering_center_offset", 0.15).value
        )
        self.max_wheel_velocity = float(
            self.declare_parameter("max_wheel_velocity", 12.0).value
        )
        self.steering_limit = float(
            self.declare_parameter("steering_limit", 0.0).value
        )
        self.steering_velocity_limit = float(
            self.declare_parameter("steering_velocity_limit", 0.5).value
        )
        self.command_timeout_s = float(
            self.declare_parameter("command_timeout_s", 0.25).value
        )
        self.command_ttl_s = float(
            self.declare_parameter("command_ttl_s", 0.15).value
        )
        if min(
            self.wheel_radius,
            self.wheel_track,
            self.max_wheel_velocity,
            self.steering_velocity_limit,
        ) <= 0.0 or self.steering_limit < 0.0 or not math.isfinite(
            self.steering_center_offset
        ):
            raise ValueError(
                "Chassis geometry and motion limits must be positive; "
                "steering_limit=0 disables the angle limit"
            )

        self.motion = None
        self.motion_wall = None
        self.sequence = 0
        self.create_subscription(
            MotionCommand, "/control/command", self._on_motion, 10
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 20
        )
        self.command_pub = self.create_publisher(
            WheelCommand, "/chassis/wheel_command", 10
        )
        self.create_timer(0.02, self._on_timer)
        self.get_logger().info(
            "Chassis kinematics ready: r=%.3f b=%.3f" %
            (self.wheel_radius, self.wheel_track)
        )

    def _on_motion(self, message):
        self.motion = message
        self.motion_wall = time.monotonic()

    def _on_joints(self, _message):
        return

    def _on_timer(self):
        message = self.motion
        if (
            message is None
            or self.motion_wall is None
            or time.monotonic() - self.motion_wall > self.command_timeout_s
            or message.motion_mode == MotionCommand.MOTION_MODE_STOP
        ):
            self._publish_stop(message)
            return
        steering, left, right, status = inverse_differential_steering(
            message.vx,
            message.vy,
            message.wz,
            self.wheel_radius,
            self.wheel_track,
            self.steering_limit,
            self.max_wheel_velocity,
            self.steering_center_offset,
        )
        steering_velocity_limit = self.steering_velocity_limit
        if message.steering_override_valid:
            values = (
                message.steering_angle_target,
                message.steering_velocity_limit,
            )
            if not all(math.isfinite(value) for value in values):
                steering = 0.0
                left = 0.0
                right = 0.0
                status = "unreachable"
            else:
                steering = float(message.steering_angle_target)
                steering_velocity_limit = float(
                    message.steering_velocity_limit
                )
                if steering_velocity_limit < 0.0:
                    left = 0.0
                    right = 0.0
                    status = "unreachable"
        command = WheelCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.sequence = self.sequence
        self.sequence += 1
        command.switch_id = message.switch_id
        command.source_motion_sequence = message.sequence
        command.valid_until = self._plus_duration(
            command.header.stamp, self.command_ttl_s
        )
        command.kinematics_status = {
            "ok": WheelCommand.KINEMATICS_OK,
            "limited": WheelCommand.KINEMATICS_LIMITED,
            "unreachable": WheelCommand.KINEMATICS_UNREACHABLE,
        }[status]
        command.left_wheel_velocity = left
        command.right_wheel_velocity = right
        command.steering_angle = steering
        command.max_steering_velocity = steering_velocity_limit
        self.command_pub.publish(command)

    def _publish_stop(self, source):
        command = WheelCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.sequence = self.sequence
        self.sequence += 1
        command.switch_id = source.switch_id if source is not None else 0
        command.source_motion_sequence = source.sequence if source is not None else 0
        command.valid_until = self._plus_duration(
            command.header.stamp, self.command_ttl_s
        )
        command.kinematics_status = WheelCommand.KINEMATICS_OK
        command.max_steering_velocity = self.steering_velocity_limit
        self.command_pub.publish(command)

    @staticmethod
    def _plus_duration(stamp, seconds):
        result = type(stamp)()
        total_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        total_ns += int(seconds * 1_000_000_000)
        result.sec = total_ns // 1_000_000_000
        result.nanosec = total_ns % 1_000_000_000
        return result


def main(args=None):
    rclpy.init(args=args)
    node = ChassisKinematics()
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
