#!/usr/bin/env python3
"""Select a parked-vehicle front or rear staging target on demand."""

import math

from agv_interfaces.msg import DataQuality, TargetPose
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from agv_perimeter_nmpc.geometry import compute_candidate


def plus_seconds(stamp, seconds):
    total_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    total_ns += int(round(seconds * 1_000_000_000))
    result = type(stamp)()
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class InteractiveTargetNode(Node):
    """Keep publishing the selected target until it is completed or cleared."""

    def __init__(self):
        super().__init__("interactive_staging_target")

        self.vehicle_x = float(self.declare_parameter("vehicle_x", -0.888).value)
        self.vehicle_y = float(self.declare_parameter("vehicle_y", 0.0).value)
        self.vehicle_yaw = float(self.declare_parameter("vehicle_yaw", 0.0).value)
        self.vehicle_length = float(
            self.declare_parameter("vehicle_length", 4.676).value
        )
        self.vehicle_width = float(
            self.declare_parameter("vehicle_width", 1.848).value
        )
        self.agv_length = float(self.declare_parameter("agv_length", 1.50).value)
        self.agv_width = float(self.declare_parameter("agv_width", 1.28).value)
        self.staging_gap = float(
            self.declare_parameter("staging_gap", 0.80).value
        )
        self.target_topic = str(
            self.declare_parameter(
                "target_topic", "/control/target_pose"
            ).value
        )
        self.target_frame_id = str(
            self.declare_parameter("target_frame_id", "base_link").value
        )
        self.target_ttl_s = float(
            self.declare_parameter("target_ttl_s", 1.0).value
        )
        self.publish_period_s = float(
            self.declare_parameter("publish_period_s", 0.20).value
        )
        initial_side = str(self.declare_parameter("initial_side", "").value)

        if self.target_ttl_s <= 0.0:
            raise ValueError("target_ttl_s must be positive")
        if self.publish_period_s <= 0.0:
            raise ValueError("publish_period_s must be positive")

        self.candidates = {
            side: compute_candidate(
                side,
                self.vehicle_x,
                self.vehicle_y,
                self.vehicle_yaw,
                self.vehicle_length,
                self.vehicle_width,
                self.agv_length,
                self.agv_width,
                self.staging_gap,
            )
            for side in ("front", "rear")
        }
        for side, candidate in self.candidates.items():
            if not candidate.footprint_clear:
                raise ValueError(
                    "Computed %s staging footprint intersects the parked vehicle"
                    % side
                )

        self.selected_side = ""
        self.target_sequence = 0
        self.target_pub = self.create_publisher(
            TargetPose, self.target_topic, 10
        )
        self.reset_client = self.create_client(Trigger, "/nmpc/reset")
        self.create_service(
            Trigger,
            "/perimeter/select_front",
            lambda request, response: self._on_select(
                "front", request, response
            ),
        )
        self.create_service(
            Trigger,
            "/perimeter/select_rear",
            lambda request, response: self._on_select(
                "rear", request, response
            ),
        )
        self.create_service(
            Trigger, "/perimeter/clear_target", self._on_clear
        )
        self.create_timer(self.publish_period_s, self._publish_selected)

        if initial_side in self.candidates:
            self.selected_side = initial_side
        elif initial_side:
            raise ValueError("initial_side must be front, rear, or empty")

        self.get_logger().info(
            "Interactive staging ready: /perimeter/select_front, "
            "/perimeter/select_rear, /perimeter/clear_target"
        )

    def _on_select(self, side, request, response):
        del request
        candidate = self.candidates[side]
        self.selected_side = side
        reset_requested = False
        if self.reset_client.service_is_ready():
            self.reset_client.call_async(Trigger.Request())
            reset_requested = True
        self._publish_target()
        response.success = True
        response.message = (
            "%s target selected: x=%.3f y=%.3f yaw=%.3f; reset_requested=%s"
            % (
                side,
                candidate.x,
                candidate.y,
                candidate.yaw,
                str(reset_requested).lower(),
            )
        )
        self.get_logger().info(response.message)
        return response

    def _on_clear(self, request, response):
        del request
        self.selected_side = ""
        if self.reset_client.service_is_ready():
            self.reset_client.call_async(Trigger.Request())
            response.success = True
            response.message = "Target cleared; NMPC reset requested"
        else:
            response.success = False
            response.message = "Target cleared, but /nmpc/reset is unavailable"
        self.get_logger().info(response.message)
        return response

    def _publish_selected(self):
        if self.selected_side:
            self._publish_target()

    def _publish_target(self):
        candidate = self.candidates[self.selected_side]
        message = TargetPose()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.target_frame_id = self.target_frame_id
        message.sequence = self.target_sequence
        self.target_sequence += 1
        message.valid_until = plus_seconds(
            message.header.stamp, self.target_ttl_s
        )
        message.target_pose.pose.position.x = candidate.x
        message.target_pose.pose.position.y = candidate.y
        message.target_pose.pose.orientation.z = math.sin(
            candidate.yaw / 2.0
        )
        message.target_pose.pose.orientation.w = math.cos(
            candidate.yaw / 2.0
        )
        message.covariance_valid = False
        message.quality.status = DataQuality.STATUS_GOOD
        message.quality.confidence = 1.0
        message.quality.completeness = 1.0
        message.quality.source = "interactive_staging_target"
        message.quality.reason = "operator selected %s staging pose" % (
            self.selected_side
        )
        message.quality.valid_until = message.valid_until
        self.target_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = InteractiveTargetNode()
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
