#!/usr/bin/env python3
"""Arbitrate one active DWB or NMPC MotionCommand producer."""

import math
import time

from agv_interfaces.msg import ControllerStatus, DataQuality, MotionCommand
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from agv_execution.logic import VALID_CONTROLLERS


class MotionSelector(Node):
    def __init__(self):
        super().__init__("motion_selector")
        initial = str(self.declare_parameter("active_controller", "dwb").value)
        if initial not in VALID_CONTROLLERS:
            raise ValueError(f"active_controller must be one of {VALID_CONTROLLERS}")
        self.command_timeout_s = float(
            self.declare_parameter("command_timeout_s", 0.25).value
        )
        self.command_ttl_s = float(
            self.declare_parameter("command_ttl_s", 0.15).value
        )
        self.active = initial
        self.switch_id = 1
        self.sequence = 0
        self.latest = {"dwb": None, "nmpc": None}
        self.latest_wall = {"dwb": None, "nmpc": None}
        self._last_status_wall = 0.0

        self.command_pub = self.create_publisher(
            MotionCommand, "/control/command", 10
        )
        self.status_pub = self.create_publisher(
            ControllerStatus, "/control/active_controller", 10
        )
        self.create_subscription(
            MotionCommand,
            "/control/nav_command",
            lambda msg: self._on_proposal("dwb", msg),
            10,
        )
        self.create_subscription(
            MotionCommand,
            "/control/nmpc_command",
            lambda msg: self._on_proposal("nmpc", msg),
            10,
        )
        self.create_service(Trigger, "/control/select_dwb", self._select_dwb)
        self.create_service(Trigger, "/control/select_nmpc", self._select_nmpc)
        self.create_timer(0.05, self._on_timer)
        self._publish_status()
        self.get_logger().info(
            "Motion selector active=%s switch_id=%d" % (self.active, self.switch_id)
        )

    def _on_proposal(self, source, message):
        if source != self.active:
            return
        if not self._valid(message):
            return
        self.latest[source] = message
        self.latest_wall[source] = time.monotonic()

    def _valid(self, message):
        if message.header.frame_id != "base_link":
            return False
        if message.source_controller != self.active:
            return False
        if message.switch_id != self.switch_id:
            return False
        if not all(math.isfinite(value) for value in (message.vx, message.vy, message.wz)):
            return False
        if self._stamp_ns(message.valid_until) <= self._now_ns():
            return False
        return True

    def _on_timer(self):
        now = time.monotonic()
        message = self.latest[self.active]
        updated = self.latest_wall[self.active]
        if (
            message is None
            or updated is None
            or now - updated > self.command_timeout_s
        ):
            self._publish_stop()
        else:
            output = MotionCommand()
            output.header.stamp = self.get_clock().now().to_msg()
            output.header.frame_id = "base_link"
            output.sequence = self.sequence
            self.sequence += 1
            output.switch_id = self.switch_id
            output.valid_until = self._plus_duration(
                output.header.stamp, self.command_ttl_s
            )
            output.motion_mode = message.motion_mode
            output.vx = message.vx
            output.vy = message.vy
            output.wz = message.wz
            output.steering_override_valid = message.steering_override_valid
            output.steering_angle_target = message.steering_angle_target
            output.steering_velocity_limit = message.steering_velocity_limit
            output.source_controller = self.active
            self.command_pub.publish(output)
        if now - self._last_status_wall >= 0.10:
            self._publish_status()

    def _publish_stop(self):
        command = MotionCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.sequence = self.sequence
        self.sequence += 1
        command.switch_id = self.switch_id
        command.valid_until = self._plus_duration(
            command.header.stamp, self.command_ttl_s
        )
        command.motion_mode = MotionCommand.MOTION_MODE_STOP
        command.source_controller = self.active
        self.command_pub.publish(command)

    def _select_dwb(self, _request, response):
        self._select("dwb")
        response.success = True
        response.message = "dwb selected"
        return response

    def _select_nmpc(self, _request, response):
        self._select("nmpc")
        response.success = True
        response.message = "nmpc selected"
        return response

    def _select(self, source):
        if source == self.active:
            return
        self._publish_stop()
        self.active = source
        self.switch_id += 1
        self.latest = {"dwb": None, "nmpc": None}
        self.latest_wall = {"dwb": None, "nmpc": None}
        self._publish_status()

    def _publish_status(self):
        self._last_status_wall = time.monotonic()
        status = ControllerStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = "base_link"
        status.sequence = self.sequence
        status.switch_id = self.switch_id
        controller = (
            ControllerStatus.CONTROLLER_DWB
            if self.active == "dwb"
            else ControllerStatus.CONTROLLER_NMPC
        )
        status.active_controller = controller
        status.target_controller = controller
        status.previous_controller = ControllerStatus.CONTROLLER_NONE
        status.state = ControllerStatus.STATE_ACTIVE
        status.motion_mode = (
            MotionCommand.MOTION_MODE_PRECISE_ALIGNMENT
            if self.active == "nmpc"
            else MotionCommand.MOTION_MODE_NORMAL_NAVIGATION
        )
        status.switched_at = status.header.stamp
        status.quality.status = DataQuality.STATUS_GOOD
        status.quality.source = "motion_selector"
        self.status_pub.publish(status)

    def _now_ns(self):
        return self._stamp_ns(self.get_clock().now().to_msg())

    @staticmethod
    def _stamp_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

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
    node = MotionSelector()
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
