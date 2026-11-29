#!/usr/bin/env python3
"""Select exactly one sim or real feedback source for the controller."""

import time

from agv_interfaces.msg import ChassisFeedback
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

from agv_execution.logic import VALID_EXECUTION_MODES, feedback_source_is_valid


class FeedbackSelector(Node):
    """Prevent sim and real state from being mixed in one control loop."""

    def __init__(self):
        super().__init__("agv_feedback_selector")
        self.mode = str(self.declare_parameter("execution_mode", "sim_only").value)
        self.active_source = str(
            self.declare_parameter("active_feedback_source", "sim").value
        )
        if self.mode not in VALID_EXECUTION_MODES:
            raise ValueError(f"Unsupported execution_mode: {self.mode}")
        if not feedback_source_is_valid(self.mode, self.active_source):
            raise ValueError(
                "active_feedback_source must be 'sim' or 'real'"
            )
        self.feedback_timeout_s = float(
            self.declare_parameter("feedback_timeout_s", 0.5).value
        )
        self.odom_timeout_s = float(
            self.declare_parameter("odom_timeout_s", 0.5).value
        )
        self.strict_frames = bool(
            self.declare_parameter("strict_frames", True).value
        )

        feedback_topic = str(
            self.declare_parameter("feedback_topic", "/chassis/feedback").value
        )
        odom_topic = str(
            self.declare_parameter("odometry_topic", "/control/odom").value
        )
        source_prefix = "/sim" if self.active_source == "sim" else "/real"
        source_feedback_topic = f"{source_prefix}/chassis/feedback"
        source_odom_topic = f"{source_prefix}/control/odom"

        self.feedback_pub = self.create_publisher(
            ChassisFeedback, feedback_topic, 10
        )
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self._last_feedback_wall = None
        self._last_odom_wall = None
        self.create_subscription(
            ChassisFeedback,
            source_feedback_topic,
            self._on_feedback,
            10,
        )
        self.create_subscription(
            Odometry,
            source_odom_topic,
            self._on_odom,
            10,
        )
        self.create_timer(0.2, self._watchdog)
        self.get_logger().info(
            "Feedback selector ready: mode=%s source=%s feedback=%s odom=%s"
            % (
                self.mode,
                self.active_source,
                source_feedback_topic,
                source_odom_topic,
            )
        )

    def _on_feedback(self, message):
        if self.strict_frames and message.header.frame_id != "base_link":
            self.get_logger().warning(
                "Rejected ChassisFeedback frame %r; expected base_link"
                % message.header.frame_id,
                throttle_duration_sec=2.0,
            )
            return
        self._last_feedback_wall = time.monotonic()
        self.feedback_pub.publish(message)

    def _on_odom(self, message):
        if self.strict_frames and (
            message.header.frame_id != "odom"
            or message.child_frame_id != "base_link"
        ):
            self.get_logger().warning(
                "Rejected odometry frames %r -> %r; expected odom -> base_link"
                % (message.header.frame_id, message.child_frame_id),
                throttle_duration_sec=2.0,
            )
            return
        self._last_odom_wall = time.monotonic()
        self.odom_pub.publish(message)

    def _watchdog(self):
        now = time.monotonic()
        if (
            self._last_feedback_wall is not None
            and now - self._last_feedback_wall > self.feedback_timeout_s
        ):
            self.get_logger().warning(
                "Selected ChassisFeedback source is stale",
                throttle_duration_sec=2.0,
            )
        if (
            self._last_odom_wall is not None
            and now - self._last_odom_wall > self.odom_timeout_s
        ):
            self.get_logger().warning(
                "Selected odometry source is stale",
                throttle_duration_sec=2.0,
            )


def main(args=None):
    rclpy.init(args=args)
    node = FeedbackSelector()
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
