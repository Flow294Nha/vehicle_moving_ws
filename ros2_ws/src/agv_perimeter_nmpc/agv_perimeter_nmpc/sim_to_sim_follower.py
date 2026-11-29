#!/usr/bin/env python3
"""Request a NavFn path and follow it in the local contact-physics simulator."""

import math
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_yaw(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class SimToSimFollower(Node):
    def __init__(self):
        super().__init__("sim_to_sim_follower")
        self.target_x = float(self.declare_parameter("target_x", 5.8).value)
        self.target_y = float(self.declare_parameter("target_y", 1.9).value)
        self.target_yaw = float(self.declare_parameter("target_yaw", 0.0).value)
        self.odom_topic = str(self.declare_parameter("odom_topic", "/odom").value)
        self.command_topic = str(
            self.declare_parameter("command_topic", "/cmd_vel").value
        )
        self.planner_id = str(self.declare_parameter("planner_id", "GridBased").value)
        self.max_linear_velocity = float(
            self.declare_parameter("max_linear_velocity", 0.16).value
        )
        self.max_angular_velocity = float(
            self.declare_parameter("max_angular_velocity", 0.35).value
        )
        self.lookahead_distance = float(
            self.declare_parameter("lookahead_distance", 0.45).value
        )
        self.goal_position_tolerance = float(
            self.declare_parameter("goal_position_tolerance", 0.25).value
        )
        self.goal_yaw_tolerance = float(
            self.declare_parameter("goal_yaw_tolerance", 0.30).value
        )
        self.timeout_s = float(self.declare_parameter("timeout_s", 120.0).value)

        self.pose = None
        self.path = []
        self.started = time.monotonic()
        self.plan_requested = False
        self.plan_pending = False
        self.finished = False
        self.last_status = self.started

        self.action_client = ActionClient(
            self, ComputePathToPose, "/compute_path_to_pose"
        )
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 20)
        self.command_pub = self.create_publisher(Twist, self.command_topic, 10)
        self.create_timer(0.05, self._on_timer)
        self.get_logger().info(
            "Sim-to-sim follower target=(%.3f, %.3f, %.3f)"
            % (self.target_x, self.target_y, self.target_yaw)
        )

    def _on_odom(self, message):
        pose = message.pose.pose
        self.pose = (
            pose.position.x,
            pose.position.y,
            quaternion_yaw(pose.orientation),
        )

    def _request_plan(self):
        if self.plan_pending:
            return
        if not self.action_client.wait_for_server(timeout_sec=0.0):
            return
        self.plan_pending = True
        self.plan_requested = True
        x, y, yaw = self.pose
        goal = ComputePathToPose.Goal()
        goal.start = PoseStamped()
        goal.start.header.frame_id = "map"
        goal.start.pose.position.x = x
        goal.start.pose.position.y = y
        goal.start.pose.orientation.z = math.sin(yaw / 2.0)
        goal.start.pose.orientation.w = math.cos(yaw / 2.0)
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = "map"
        goal.goal.pose.position.x = self.target_x
        goal.goal.pose.position.y = self.target_y
        goal.goal.pose.orientation.z = math.sin(self.target_yaw / 2.0)
        goal.goal.pose.orientation.w = math.cos(self.target_yaw / 2.0)
        goal.planner_id = self.planner_id
        goal.use_start = True
        self.action_client.send_goal_async(goal).add_done_callback(
            self._on_goal_response
        )
        self.get_logger().info(
            "Requesting NavFn path from (%.3f, %.3f) to (%.3f, %.3f)"
            % (x, y, self.target_x, self.target_y)
        )

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.plan_pending = False
            self.get_logger().error("ComputePathToPose goal rejected")
            return
        goal_handle.get_result_async().add_done_callback(self._on_plan_result)

    def _on_plan_result(self, future):
        self.plan_pending = False
        response = future.result()
        if response is None or response.status != 4:
            self.get_logger().error("ComputePathToPose did not succeed")
            return
        path = response.result.path.poses
        self.path = [
            (
                pose.pose.position.x,
                pose.pose.position.y,
                quaternion_yaw(pose.pose.orientation),
            )
            for pose in path
        ]
        self.get_logger().info(
            "NavFn path received: %d poses, end=(%.3f, %.3f)"
            % (
                len(self.path),
                self.path[-1][0] if self.path else float("nan"),
                self.path[-1][1] if self.path else float("nan"),
            )
        )

    def _publish_stop(self):
        self.command_pub.publish(Twist())

    def _on_timer(self):
        if self.finished:
            return
        now = time.monotonic()
        if now - self.started > self.timeout_s:
            self._publish_stop()
            self.finished = True
            self.get_logger().error("Sim-to-sim route timed out")
            return
        if self.pose is None:
            return
        if not self.path:
            if not self.plan_requested or (
                not self.plan_pending and now - self.started > 5.0
            ):
                self._request_plan()
            return

        x, y, yaw = self.pose
        goal_x, goal_y, goal_yaw = self.path[-1]
        goal_distance = math.hypot(goal_x - x, goal_y - y)
        if goal_distance <= self.goal_position_tolerance:
            yaw_error = wrap(self.target_yaw - yaw)
            if abs(yaw_error) <= self.goal_yaw_tolerance:
                self._publish_stop()
                self.finished = True
                self.get_logger().info(
                    "RESULT: reached target pose x=%.3f y=%.3f yaw=%.3f"
                    % (x, y, yaw)
                )
                return
            command = Twist()
            command.angular.z = clamp(
                0.35 * yaw_error,
                -0.15,
                0.15,
            )
            self.command_pub.publish(command)
            return

        # Near the goal, track the endpoint directly instead of a path carrot.
        # This avoids circling when the remaining path is shorter than the
        # configured lookahead distance.
        if goal_distance <= 0.30:
            heading_error = wrap(math.atan2(goal_y - y, goal_x - x) - yaw)
            command = Twist()
            if abs(heading_error) >= 0.15:
                command.angular.z = clamp(
                    0.45 * heading_error, -0.12, 0.12
                )
            else:
                command.linear.x = min(0.05, max(0.02, 0.5 * goal_distance))
            self.command_pub.publish(command)
            return

        nearest = min(
            range(len(self.path)),
            key=lambda index: math.hypot(
                self.path[index][0] - x, self.path[index][1] - y
            ),
        )
        target = self.path[-1]
        for point in self.path[nearest + 1 :]:
            if math.hypot(point[0] - x, point[1] - y) >= self.lookahead_distance:
                target = point
                break

        heading_error = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        command = Twist()
        command.angular.z = clamp(
            1.1 * heading_error,
            -self.max_angular_velocity,
            self.max_angular_velocity,
        )
        if abs(heading_error) < 0.45:
            command.linear.x = min(
                self.max_linear_velocity,
                max(0.04, 0.8 * goal_distance),
            )
        self.command_pub.publish(command)

        if now - self.last_status >= 2.0:
            self.get_logger().info(
                "track pose=(%.2f, %.2f, %.2f) target=(%.2f, %.2f) "
                "error=%.2f cmd=(%.2f, %.2f)"
                % (
                    x,
                    y,
                    yaw,
                    target[0],
                    target[1],
                    heading_error,
                    command.linear.x,
                    command.angular.z,
                )
            )
            self.last_status = now


def main(args=None):
    rclpy.init(args=args)
    node = SimToSimFollower()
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
