#!/usr/bin/env python3
"""Reset the contact simulation and controller for repeated episodes."""

import math
import random
import threading
import time

from agv_interfaces.msg import (
    DataQuality,
    TargetPose as TargetPoseMessage,
)
import rclpy
from gazebo_msgs.msg import ContactsState, EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, PoseWithCovariance, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from robot_msgs.srv import ResetEpisode
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Empty as EmptySrv, Trigger


def yaw_to_quaternion(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def plus_duration(stamp, seconds):
    result = type(stamp)()
    total_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    total_ns += int(seconds * 1_000_000_000)
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class EpisodeManager(Node):
    def __init__(self):
        super().__init__("episode_manager")
        callback_group = ReentrantCallbackGroup()

        self.model_name = str(self.declare_parameter("model_name", "moving_agv").value)
        self.auto_start = bool(self.declare_parameter("auto_start", True).value)
        self.auto_reset = bool(self.declare_parameter("auto_reset", True).value)
        self.auto_reset_delay = float(
            self.declare_parameter("auto_reset_delay", 0.8).value
        )
        self.reset_world_each_episode = bool(
            self.declare_parameter("reset_world_each_episode", True).value
        )
        self.collision_reset_enabled = bool(
            self.declare_parameter("collision_reset_enabled", True).value
        )
        self.collision_min_depth = float(
            self.declare_parameter("collision_min_depth", 0.0).value
        )
        self.tire_contact_topics = [
            str(topic) for topic in self.declare_parameter(
                "tire_contact_topics",
                ["/tire_contacts/left", "/tire_contacts/right"],
            ).value
        ]
        self.goal_position_tolerance = float(
            self.declare_parameter("goal_position_tolerance", 0.03).value
        )
        self.goal_heading_tolerance = float(
            self.declare_parameter("goal_heading_tolerance", 0.06).value
        )
        self.goal_settle_time = float(
            self.declare_parameter("goal_settle_time", 0.5).value
        )
        self.max_episode_duration = float(
            self.declare_parameter("max_episode_duration", 20.0).value
        )
        self.target_topic = str(
            self.declare_parameter("target_topic", "/control/target_pose").value
        )
        self.odometry_topic = str(
            self.declare_parameter("odometry_topic", "/control/odom").value
        )
        self.workspace_x_min = float(
            self.declare_parameter("workspace_x_min", -1.0).value
        )
        self.workspace_x_max = float(
            self.declare_parameter("workspace_x_max", 5.5).value
        )
        self.workspace_y_min = float(
            self.declare_parameter("workspace_y_min", -2.0).value
        )
        self.workspace_y_max = float(
            self.declare_parameter("workspace_y_max", 2.0).value
        )

        self.default_spawn = (
            float(self.declare_parameter("spawn_x", 4.35).value),
            float(self.declare_parameter("spawn_y", 0.55).value),
            float(self.declare_parameter("spawn_z", 0.003).value),
            float(self.declare_parameter("spawn_yaw", -2.75).value),
        )
        self.default_target = (
            float(self.declare_parameter("target_x", 3.0).value),
            float(self.declare_parameter("target_y", 0.0).value),
            float(self.declare_parameter("target_yaw", 0.0).value),
        )
        self.randomize_spawn = bool(
            self.declare_parameter("randomize_spawn", True).value
        )
        self.spawn_x_min = float(self.declare_parameter("spawn_x_min", 3.8).value)
        self.spawn_x_max = float(self.declare_parameter("spawn_x_max", 4.8).value)
        self.spawn_y_min = float(self.declare_parameter("spawn_y_min", -0.9).value)
        self.spawn_y_max = float(self.declare_parameter("spawn_y_max", 0.9).value)
        self.spawn_yaw_jitter = float(
            self.declare_parameter("spawn_yaw_jitter", 0.15).value
        )
        seed = int(self.declare_parameter("seed", 0).value)
        self.rng = random.Random(seed)

        self._reset_lock = threading.Lock()
        self._started = False
        self._episode_active = False
        self._episode_index = 0
        self._episode_start_time = None
        self._goal_candidate_time = None
        self._auto_reset_due = None
        self._nmpc_reached = False
        self._last_odom = None
        self._target = self.default_target
        self._collision_reset_requested = False
        self._collision_reset_in_progress = False
        self._collision_ignore_until = 0.0
        self._target_sequence = 0

        self._state_client = self.create_client(
            SetEntityState, "/set_entity_state", callback_group=callback_group
        )
        self._reset_world_client = self.create_client(
            EmptySrv, "/reset_world", callback_group=callback_group
        )
        self._nmpc_reset_client = self.create_client(
            Trigger, "/nmpc/reset", callback_group=callback_group
        )

        self._target_pub = self.create_publisher(
            TargetPoseMessage, self.target_topic, 10
        )
        self._reset_pub = self.create_publisher(Empty, "/sim/reset", 10)
        self.create_subscription(
            Odometry,
            self.odometry_topic,
            self._on_odom,
            20,
            callback_group=callback_group,
        )
        self.create_subscription(
            Bool, "/nmpc/reached", self._on_nmpc_reached, 10,
            callback_group=callback_group,
        )
        for topic in self.tire_contact_topics:
            self.create_subscription(
                ContactsState,
                topic,
                self._on_tire_contact,
                20,
                callback_group=callback_group,
            )
        self.create_service(
            ResetEpisode,
            "/sim/reset_episode",
            self._on_reset_service,
            callback_group=callback_group,
        )
        self.create_timer(0.1, self._on_timer, callback_group=callback_group)

        self.get_logger().info(
            "Episode manager ready; reset service: /sim/reset_episode; "
            "collision reset %s"
            % ("enabled" if self.collision_reset_enabled else "disabled")
        )

    def _services_ready(self):
        return (
            self._state_client.service_is_ready()
            and self._nmpc_reset_client.service_is_ready()
            and (
                not self.reset_world_each_episode
                or self._reset_world_client.service_is_ready()
            )
        )

    @staticmethod
    def _wait_future(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise TimeoutError("service call timed out")
        return future.result()

    def _publish_target(self):
        tx, ty, tyaw = self._target
        msg = TargetPoseMessage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.target_frame_id = "base_link"
        msg.sequence = self._target_sequence
        self._target_sequence += 1
        msg.valid_until = plus_duration(
            msg.header.stamp, self.max_episode_duration + 5.0
        )
        msg.target_pose = PoseWithCovariance()
        msg.target_pose.pose.position.x = tx
        msg.target_pose.pose.position.y = ty
        qz, qw = yaw_to_quaternion(tyaw)
        msg.target_pose.pose.orientation.z = qz
        msg.target_pose.pose.orientation.w = qw
        msg.quality.status = DataQuality.STATUS_GOOD
        msg.quality.confidence = 1.0
        msg.quality.completeness = 1.0
        msg.quality.valid_until = msg.valid_until
        msg.quality.source = "episode_manager"
        self._target_pub.publish(msg)

    def _set_entity_state(self, spawn):
        x, y, z, yaw = spawn
        qz, qw = yaw_to_quaternion(yaw)
        request = SetEntityState.Request()
        request.state = EntityState()
        request.state.name = self.model_name
        request.state.pose = Pose()
        request.state.pose.position.x = x
        request.state.pose.position.y = y
        request.state.pose.position.z = z
        request.state.pose.orientation.z = qz
        request.state.pose.orientation.w = qw
        request.state.twist = Twist()
        request.state.reference_frame = "world"

        future = self._state_client.call_async(request)
        response = self._wait_future(future, 3.0)
        if not response.success:
            raise RuntimeError("Gazebo rejected set_entity_state")

    def _reset_episode(self, spawn, target, reason):
        with self._reset_lock:
            self._episode_active = False
            self._nmpc_reached = False
            self._goal_candidate_time = None
            self._auto_reset_due = None
            self._reset_pub.publish(Empty())

            try:
                if self.reset_world_each_episode:
                    future = self._reset_world_client.call_async(EmptySrv.Request())
                    self._wait_future(future, 3.0)
                self._set_entity_state(spawn)
            except Exception as exc:
                return False, "failed to reset model state: %s" % exc

            try:
                future = self._nmpc_reset_client.call_async(Trigger.Request())
                nmpc_response = self._wait_future(future, 3.0)
                if not nmpc_response.success:
                    return False, "NMPC reset failed: " + nmpc_response.message
            except Exception as exc:
                return False, "failed to reset NMPC: %s" % exc

            # Let the reset_world joint/velocity cleanup finish before enabling NMPC.
            self._target = target
            self._episode_index += 1
            self._episode_active = True
            self._episode_start_time = time.monotonic()
            self._collision_ignore_until = time.monotonic() + 0.5
            self._publish_target()
            tx, ty, tyaw = target
            self.get_logger().info(
                "Episode %d reset (%s): spawn=(%.3f, %.3f, %.3f, %.3f), "
                "target=(%.3f, %.3f, %.3f)"
                % (
                    self._episode_index,
                    reason,
                    spawn[0],
                    spawn[1],
                    spawn[2],
                    spawn[3],
                    tx,
                    ty,
                    tyaw,
                )
            )
            return True, "episode %d started" % self._episode_index

    def _random_spawn(self):
        if not self.randomize_spawn:
            return self.default_spawn
        x = self.rng.uniform(self.spawn_x_min, self.spawn_x_max)
        y = self.rng.uniform(self.spawn_y_min, self.spawn_y_max)
        yaw = self.default_target[2] + self.rng.uniform(
            -self.spawn_yaw_jitter, self.spawn_yaw_jitter
        )
        return x, y, self.default_spawn[2], yaw

    def _on_reset_service(self, request, response):
        spawn = (
            float(request.spawn_x),
            float(request.spawn_y),
            float(request.spawn_z),
            float(request.spawn_yaw),
        )
        target = (
            float(request.target_x),
            float(request.target_y),
            float(request.target_yaw),
        )
        if not all(math.isfinite(value) for value in spawn + target):
            response.success = False
            response.message = "spawn and target values must be finite"
            return response
        response.success, response.message = self._reset_episode(
            spawn, target, "service request"
        )
        return response

    def _on_odom(self, msg):
        self._last_odom = msg

    def _on_nmpc_reached(self, msg):
        self._nmpc_reached = bool(msg.data)
        if self._nmpc_reached and self._episode_active:
            self._episode_active = False
            if self.auto_reset and self._auto_reset_due is None:
                self._auto_reset_due = time.monotonic() + self.auto_reset_delay
                self.get_logger().info(
                    "Episode %d complete; next reset in %.2f s"
                    % (self._episode_index, self.auto_reset_delay)
                )
            else:
                self.get_logger().info(
                    "Episode %d complete; automatic reset disabled"
                    % self._episode_index
                )

    def _on_tire_contact(self, msg):
        if (
            not self.collision_reset_enabled
            or self._collision_reset_in_progress
            or self._collision_reset_requested
            or time.monotonic() < self._collision_ignore_until
            or not self._episode_active
        ):
            return

        robot_contacts = []
        for state in msg.states:
            names = (state.collision1_name, state.collision2_name)
            if not any(self.model_name in name for name in names):
                continue
            depth = max(state.depths) if state.depths else 0.0
            if depth >= self.collision_min_depth:
                robot_contacts.append((names, depth))

        if not robot_contacts:
            return

        self._collision_reset_requested = True
        self._episode_active = False
        self._goal_candidate_time = None
        self._reset_pub.publish(Empty())
        collision1, collision2 = robot_contacts[0][0]
        self.get_logger().error(
            "Episode %d tire collision detected (%s <-> %s); immediate reset"
            % (self._episode_index, collision1, collision2)
        )

    def _on_timer(self):
        if not self._services_ready():
            return

        if self._collision_reset_requested:
            self._collision_reset_requested = False
            self._collision_reset_in_progress = True
            try:
                spawn = self._random_spawn()
                success, message = self._reset_episode(
                    spawn, self.default_target, "tire collision"
                )
                if not success:
                    self.get_logger().error(
                        "Tire collision reset failed: %s" % message
                    )
            finally:
                self._collision_reset_in_progress = False
                self._collision_ignore_until = time.monotonic() + 0.5
            return

        if self.auto_start and not self._started and self._last_odom is not None:
            # Prevent overlapping timer callbacks from issuing duplicate resets.
            self._started = True
            success, message = self._reset_episode(
                self.default_spawn, self.default_target, "automatic startup"
            )
            if not success:
                self._started = False
                self.get_logger().warning(
                    "Automatic startup reset not ready; retrying: %s" % message
                )
            return

        if (
            self._auto_reset_due is not None
            and time.monotonic() >= self._auto_reset_due
        ):
            spawn = self._random_spawn()
            self._reset_episode(spawn, self.default_target, "automatic")
            return

        if not self._episode_active or self._last_odom is None:
            return

        now = time.monotonic()
        p = self._last_odom.pose.pose.position
        outside_workspace = (
            p.x < self.workspace_x_min
            or p.x > self.workspace_x_max
            or p.y < self.workspace_y_min
            or p.y > self.workspace_y_max
        )
        timed_out = (
            self._episode_start_time is not None
            and now - self._episode_start_time > self.max_episode_duration
        )
        if outside_workspace or timed_out:
            reason = "workspace bounds" if outside_workspace else "episode timeout"
            self._episode_active = False
            self._auto_reset_due = (
                now + self.auto_reset_delay if self.auto_reset else None
            )
            self._reset_pub.publish(Empty())
            self.get_logger().error(
                "Episode %d safety reset (%s): state=(%.3f, %.3f)"
                % (self._episode_index, reason, p.x, p.y)
            )
            return

        q = self._last_odom.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        tx, ty, tyaw = self._target
        position_error = math.hypot(p.x - tx, p.y - ty)
        heading_error = abs(wrap_angle(yaw - tyaw))

        if (
            position_error < self.goal_position_tolerance
            and heading_error < self.goal_heading_tolerance
        ):
            if self._goal_candidate_time is None:
                self._goal_candidate_time = now
            if (
                self.auto_reset
                and self._auto_reset_due is None
                and now - self._goal_candidate_time >= self.goal_settle_time
            ):
                self._episode_active = False
                self._auto_reset_due = now + self.auto_reset_delay
                self.get_logger().info(
                    "Episode %d complete; next reset in %.2f s"
                    % (self._episode_index, self.auto_reset_delay)
                )
        else:
            self._goal_candidate_time = None


def main(args=None):
    rclpy.init(args=args)
    node = EpisodeManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
