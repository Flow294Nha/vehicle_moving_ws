#!/usr/bin/env python3
"""Fan out one validated WheelCommand to the sim and/or real driver branch."""

import copy
import math
import time

from agv_interfaces.msg import SafetyStatus, WheelCommand
import rclpy
from rclpy.node import Node

from agv_execution.logic import VALID_EXECUTION_MODES, command_targets


class CommandDispatcher(Node):
    """The sole fanout point for the canonical chassis wheel command."""

    def __init__(self):
        super().__init__("agv_command_dispatcher")
        self.mode = str(self.declare_parameter("execution_mode", "sim_only").value)
        if self.mode not in VALID_EXECUTION_MODES:
            raise ValueError(
                f"execution_mode must be one of {VALID_EXECUTION_MODES}, got {self.mode}"
            )

        self.require_safety = bool(
            self.declare_parameter("require_safety", False).value
        )
        self.safety_timeout_s = float(
            self.declare_parameter("safety_timeout_s", 0.5).value
        )
        self.command_timeout_s = float(
            self.declare_parameter("command_timeout_s", 0.25).value
        )
        input_topic = str(
            self.declare_parameter(
                "command_topic", "/chassis/wheel_command"
            ).value
        )
        sim_topic = str(
            self.declare_parameter(
                "sim_command_topic", "/sim/chassis/wheel_command"
            ).value
        )
        real_topic = str(
            self.declare_parameter(
                "real_command_topic", "/real/chassis/wheel_command"
            ).value
        )
        safety_topic = str(
            self.declare_parameter("safety_status_topic", "/safety/status").value
        )

        self._last_command_wall = None
        self._last_forwarded = None
        self._last_switch_id = -1
        self._last_source_sequence = -1
        self._dispatch_sequence = 0
        self._safety = None
        self._safety_wall = None
        self._last_denial = ""
        self._last_denial_wall = 0.0

        self._command_publishers = {}
        if "sim" in command_targets(self.mode):
            self._command_publishers["sim"] = self.create_publisher(
                WheelCommand, sim_topic, 10
            )
        if "real" in command_targets(self.mode):
            self._command_publishers["real"] = self.create_publisher(
                WheelCommand, real_topic, 10
            )

        self.create_subscription(
            WheelCommand, input_topic, self._on_command, 10
        )
        if self.require_safety:
            self.create_subscription(
                SafetyStatus, safety_topic, self._on_safety, 10
            )
        self.create_timer(0.05, self._watchdog)
        self.get_logger().info(
            "WheelCommand dispatch ready: mode=%s input=%s outputs=%s safety_required=%s"
            % (
                self.mode,
                input_topic,
                ",".join(sorted(self._command_publishers)),
                self.require_safety,
            )
        )

    def _on_safety(self, message):
        self._safety = message
        self._safety_wall = time.monotonic()

    def _on_command(self, message):
        if (
            message.switch_id < self._last_switch_id
            or (
                message.switch_id == self._last_switch_id
                and message.sequence <= self._last_source_sequence
            )
        ):
            self._deny("Ignored stale WheelCommand")
            return
        self._last_command_wall = time.monotonic()
        safe = self._validate_and_shape(message)
        if safe is None:
            stop = self._stop_from(message, "Invalid or unsafe WheelCommand")
            self._publish(stop)
            self._deny("Invalid or unsafe WheelCommand")
            return
        self._last_switch_id = message.switch_id
        self._last_source_sequence = message.sequence
        output = copy.deepcopy(safe)
        output.sequence = self._dispatch_sequence
        self._dispatch_sequence += 1
        self._publish(output)
        self._last_forwarded = output

    def _publish(self, command):
        for publisher in self._command_publishers.values():
            publisher.publish(command)

    def _validate_and_shape(self, message):
        if self.require_safety and not self._safety_permits_motion():
            return self._stop_from(message, "Safety status denies motion")
        if message.header.frame_id != "base_link":
            return None
        if message.kinematics_status not in (
            WheelCommand.KINEMATICS_OK,
            WheelCommand.KINEMATICS_LIMITED,
            WheelCommand.KINEMATICS_UNREACHABLE,
        ):
            return None
        values = (
            message.left_wheel_velocity,
            message.right_wheel_velocity,
            message.steering_angle,
            message.max_steering_velocity,
        )
        if not all(math.isfinite(value) for value in values):
            return None
        if message.valid_until.sec == 0 and message.valid_until.nanosec == 0:
            return None
        if self._stamp_ns(message.valid_until) <= self._now_ns():
            return None
        if (
            message.kinematics_status == WheelCommand.KINEMATICS_UNREACHABLE
            or message.max_steering_velocity < 0.0
        ):
            return self._stop_from(message, "Kinematics command is unreachable")
        return message

    def _safety_permits_motion(self):
        if self._safety is None or self._safety_wall is None:
            return False
        if time.monotonic() - self._safety_wall > self.safety_timeout_s:
            return False
        return bool(
            self._safety.motion_permitted
            and not self._safety.emergency_stop
        )

    def _stop_from(self, source, reason):
        command = WheelCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.sequence = self._dispatch_sequence
        self._dispatch_sequence += 1
        command.switch_id = source.switch_id
        command.source_motion_sequence = source.source_motion_sequence
        command.valid_until = self.get_clock().now().to_msg()
        command.valid_until.nanosec += 100_000_000
        if command.valid_until.nanosec >= 1_000_000_000:
            command.valid_until.sec += 1
            command.valid_until.nanosec -= 1_000_000_000
        command.kinematics_status = WheelCommand.KINEMATICS_UNREACHABLE
        command.left_wheel_velocity = 0.0
        command.right_wheel_velocity = 0.0
        command.steering_angle = 0.0
        command.max_steering_velocity = 0.0
        self._deny(reason)
        return command

    def _watchdog(self):
        if self._last_command_wall is None:
            return
        if time.monotonic() - self._last_command_wall > self.command_timeout_s:
            source = self._last_forwarded
            self._last_command_wall = None
            self._last_forwarded = None
            self._deny("WheelCommand input timed out")
            if source is not None:
                self._publish(
                    self._stop_from(source, "WheelCommand input timed out")
                )

    def _deny(self, reason):
        now = time.monotonic()
        if reason != self._last_denial or now - self._last_denial_wall >= 2.0:
            self.get_logger().warning(reason)
            self._last_denial = reason
            self._last_denial_wall = now

    def _now_ns(self):
        stamp = self.get_clock().now().to_msg()
        return self._stamp_ns(stamp)

    @staticmethod
    def _stamp_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def main(args=None):
    rclpy.init(args=args)
    node = CommandDispatcher()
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
