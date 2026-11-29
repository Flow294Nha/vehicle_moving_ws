"""Publish a simulated target through the shared TargetPose interface."""

import math

from agv_interfaces.msg import DataQuality, TargetPose
import rclpy
from rclpy.node import Node


def plus_seconds(stamp, seconds):
    total_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    total_ns += int(round(seconds * 1_000_000_000))
    result = type(stamp)()
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class AlignmentTargetSim(Node):
    def __init__(self):
        super().__init__("alignment_target_sim")
        self.target_x = float(self.declare_parameter("target_x", 0.662).value)
        self.target_y = float(self.declare_parameter("target_y", 0.0).value)
        self.target_yaw = float(
            self.declare_parameter("target_yaw", 0.0).value
        )
        self.stable = bool(
            self.declare_parameter("tire_center_stable", True).value
        )
        self.frame_id = str(self.declare_parameter("frame_id", "map").value)
        self.target_frame_id = str(
            self.declare_parameter("target_frame_id", "base_link").value
        )
        self.target_topic = str(
            self.declare_parameter(
                "target_topic", "/control/target_pose"
            ).value
        )
        self.validity_s = float(
            self.declare_parameter("validity_s", 0.5).value
        )
        self.publish_rate_hz = float(
            self.declare_parameter("publish_rate_hz", 20.0).value
        )
        self.sequence = 0
        self.publisher = self.create_publisher(
            TargetPose, self.target_topic, 10
        )
        self.create_timer(1.0 / self.publish_rate_hz, self._publish)
        self.get_logger().info(
            "Publishing simulated alignment target (%.3f, %.3f, %.3f) on %s"
            % (
                self.target_x,
                self.target_y,
                self.target_yaw,
                self.target_topic,
            )
        )

    def _publish(self):
        msg = TargetPose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.target_frame_id = self.target_frame_id
        msg.sequence = self.sequence
        self.sequence += 1
        msg.valid_until = plus_seconds(msg.header.stamp, self.validity_s)
        msg.target_pose.pose.position.x = self.target_x
        msg.target_pose.pose.position.y = self.target_y
        msg.target_pose.pose.orientation.z = math.sin(self.target_yaw / 2.0)
        msg.target_pose.pose.orientation.w = math.cos(self.target_yaw / 2.0)
        msg.covariance_valid = False
        msg.quality.status = (
            DataQuality.STATUS_GOOD
            if self.stable
            else DataQuality.STATUS_INVALID
        )
        msg.quality.confidence = 1.0
        msg.quality.completeness = 1.0
        msg.quality.source = "alignment_target_sim"
        msg.quality.reason = (
            "stable simulated target"
            if self.stable
            else "simulated target is not stable"
        )
        msg.quality.valid_until = msg.valid_until
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AlignmentTargetSim()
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
