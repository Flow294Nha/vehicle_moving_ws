"""Mission Manager behavior tree."""

import math
import time

from action_msgs.msg import GoalStatus
from agv_interfaces.msg import ControllerStatus, DataQuality, TargetPose
from agv_interfaces.srv import SetControlMode
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from missionmanager.behavior_tree import (
    Action,
    ReactiveSelector,
    Sequence,
    Status,
)


MISSION_IDLE = 0
MISSION_MANUAL = 1
MISSION_CRUISING = 2
MISSION_TASK = 3
MISSION_EXECUTING = 4


def plus_seconds(stamp, seconds):
    result = Time()
    total_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    total_ns += int(seconds * 1_000_000_000)
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class MissionManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager")
        self.mission_mode = MISSION_IDLE
        self.target_pose = None
        self.odom = None
        self.odom_rx_s = None
        self.arbiter_status = None
        self.arbiter_rx_s = None
        self.nmpc_reached = False

        self._mode_future = None
        self._mode_pending = None
        self._mode_request_sent_s = None
        self._nav_goal_future = None
        self._nav_handle = None
        self._nav_result_future = None
        self._nmpc_target_sent = False
        self._nmpc_sequence = 0

        self.mode_client = self.create_client(
            SetControlMode, "/control/set_control_mode"
        )
        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose"
        )
        self.target_pub = self.create_publisher(
            TargetPose, "/control/target_pose", 10
        )
        self.create_subscription(
            PoseStamped, "/mission/target_pose", self._on_target, 10
        )
        self.create_subscription(
            ControllerStatus,
            "/control/active_controller",
            self._on_status,
            10,
        )
        self.create_subscription(Odometry, "/control/odom", self._on_odom, 20)
        self.create_subscription(Bool, "/nmpc/reached", self._on_reached, 10)

        for name, mission_mode in (
            ("idle", MISSION_IDLE),
            ("manual", MISSION_MANUAL),
            ("cruising", MISSION_CRUISING),
            ("task", MISSION_TASK),
        ):
            self.create_service(
                Trigger,
                f"/mission/enter_{name}",
                self._mode_service_callback(mission_mode),
            )

        self.tree = ReactiveSelector(
            [
                self._guard(
                    MISSION_MANUAL,
                    SetControlMode.Request.MODE_MANUAL,
                    self._ensure_mode(SetControlMode.Request.MODE_MANUAL),
                ),
                self._guard(
                    MISSION_EXECUTING,
                    SetControlMode.Request.MODE_NMPC,
                    Sequence(
                        [
                            self._ensure_mode(
                                SetControlMode.Request.MODE_NMPC
                            ),
                            self._publish_nmpc_target(),
                            self._wait_nmpc_reached(),
                        ]
                    ),
                ),
                self._guard(
                    MISSION_TASK,
                    SetControlMode.Request.MODE_NAV,
                    Sequence(
                        [
                            self._ensure_mode(SetControlMode.Request.MODE_NAV),
                            self._navigate_to_target(stay_running=False),
                            self._task_ready(),
                        ]
                    ),
                ),
                self._guard(
                    MISSION_CRUISING,
                    SetControlMode.Request.MODE_NAV,
                    Sequence(
                        [
                            self._ensure_mode(SetControlMode.Request.MODE_NAV),
                            self._navigate_to_target(stay_running=True),
                        ]
                    ),
                ),
                self._guard(
                    MISSION_IDLE,
                    SetControlMode.Request.MODE_STOP,
                    self._ensure_mode(SetControlMode.Request.MODE_STOP),
                ),
            ]
        )
        self.create_timer(0.10, self._on_timer)
        self.get_logger().info("Mission Manager behavior tree ready")

    def _on_target(self, msg):
        self.target_pose = msg

    def _on_status(self, msg):
        self.arbiter_status = msg
        self.arbiter_rx_s = time.monotonic()

    def _on_odom(self, msg):
        self.odom = msg
        self.odom_rx_s = time.monotonic()

    def _on_reached(self, msg):
        self.nmpc_reached = bool(msg.data)

    def _mode_service_callback(self, mission_mode):
        def callback(_request, response):
            self.mission_mode = mission_mode
            self._reset_step_state()
            response.success = True
            response.message = "mode accepted"
            self.get_logger().info("Requested mission mode: %d" % mission_mode)
            return response

        return callback

    def _reset_step_state(self):
        self._mode_future = None
        self._mode_request_sent_s = None
        self._nmpc_target_sent = False
        self.nmpc_reached = False
        self._nav_goal_future = None
        if self._nav_handle is not None:
            self._nav_handle.cancel_goal_async()
        self._nav_handle = None
        self._nav_result_future = None

    def _guard(self, mission_mode, arbiter_mode, behavior):
        node = self

        class ModeGuard(Action):
            def update(self):
                return (
                    Status.SUCCESS
                    if node.mission_mode == mission_mode
                    else Status.FAILURE
                )

        return Sequence([ModeGuard(), behavior])

    def _ensure_mode(self, arbiter_mode):
        node = self

        class EnsureMode(Action):
            def update(self):
                controller = {
                    SetControlMode.Request.MODE_STOP:
                        ControllerStatus.CONTROLLER_NONE,
                    SetControlMode.Request.MODE_MANUAL:
                        ControllerStatus.CONTROLLER_MANUAL,
                    SetControlMode.Request.MODE_NAV:
                        ControllerStatus.CONTROLLER_DWB,
                    SetControlMode.Request.MODE_NMPC:
                        ControllerStatus.CONTROLLER_NMPC,
                }[arbiter_mode]
                if node._mode_confirmed(arbiter_mode, controller):
                    return Status.SUCCESS
                if node._mode_transitioning_to(controller):
                    return Status.RUNNING
                node._request_mode(arbiter_mode)
                return Status.RUNNING

        return EnsureMode()

    def _publish_nmpc_target(self):
        node = self

        class PublishTarget(Action):
            def update(self):
                if node.target_pose is None:
                    return Status.RUNNING
                if not node._nmpc_target_sent:
                    node._send_nmpc_target(node.target_pose)
                    node._nmpc_target_sent = True
                return Status.SUCCESS

        return PublishTarget()

    def _wait_nmpc_reached(self):
        node = self

        class WaitReached(Action):
            def update(self):
                if node.nmpc_reached and node._stopped():
                    node.mission_mode = MISSION_CRUISING
                    node._reset_step_state()
                    return Status.SUCCESS
                return Status.RUNNING

        return WaitReached()

    def _task_ready(self):
        node = self

        class TaskReady(Action):
            def update(self):
                if node._stopped():
                    node.mission_mode = MISSION_EXECUTING
                    node._reset_step_state()
                    return Status.SUCCESS
                return Status.RUNNING

        return TaskReady()

    def _navigate_to_target(self, stay_running):
        node = self

        class Navigate(Action):
            def update(self):
                if node.target_pose is None:
                    return Status.RUNNING
                if node._nav_handle is None:
                    if node._nav_goal_future is None:
                        if not node.nav_client.server_is_ready():
                            return Status.RUNNING
                        goal = NavigateToPose.Goal()
                        goal.pose = node.target_pose
                        node._nav_goal_future = node.nav_client.send_goal_async(goal)
                        return Status.RUNNING
                    if not node._nav_goal_future.done():
                        return Status.RUNNING
                    node._nav_handle = node._nav_goal_future.result()
                    node._nav_goal_future = None
                    if node._nav_handle is None or not node._nav_handle.accepted:
                        return Status.FAILURE
                    node._nav_result_future = node._nav_handle.get_result_async()
                if node._nav_result_future is not None and node._nav_result_future.done():
                    result = node._nav_result_future.result()
                    node._nav_handle = None
                    node._nav_result_future = None
                    if result.status != GoalStatus.STATUS_SUCCEEDED:
                        return Status.FAILURE
                    return (
                        Status.RUNNING if stay_running else Status.SUCCESS
                    )
                return Status.RUNNING

        return Navigate()

    def _request_mode(self, arbiter_mode):
        if self._mode_future is not None:
            if not self._mode_future.done():
                if (
                    self._mode_request_sent_s is not None
                    and time.monotonic() - self._mode_request_sent_s < 1.0
                ):
                    return
            self._mode_future = None
            self._mode_request_sent_s = None
        if not self.mode_client.service_is_ready():
            return
        request = SetControlMode.Request()
        request.mode = arbiter_mode
        request.reason = "mission behavior tree"
        self._mode_pending = arbiter_mode
        self._mode_request_sent_s = time.monotonic()
        self._mode_future = self.mode_client.call_async(request)

    def _mode_transitioning_to(self, controller):
        if (
            self.arbiter_status is None
            or self.arbiter_rx_s is None
            or time.monotonic() - self.arbiter_rx_s > 0.5
        ):
            return False
        return (
            self.arbiter_status.state == ControllerStatus.STATE_TRANSITIONING
            and self.arbiter_status.target_controller == controller
        )

    def _mode_confirmed(self, arbiter_mode, controller):
        if self._mode_future is not None:
            if not self._mode_future.done():
                return False
            response = self._mode_future.result()
            self._mode_future = None
            if not response.accepted:
                self.get_logger().warning(
                    "SetControlMode rejected: %s" % response.message
                )
        if (
            self.arbiter_status is None
            or self.arbiter_rx_s is None
            or time.monotonic() - self.arbiter_rx_s > 0.5
        ):
            return False
        state = self.arbiter_status.state
        state_ok = state == ControllerStatus.STATE_ACTIVE
        if arbiter_mode == SetControlMode.Request.MODE_STOP:
            state_ok = state in (
                ControllerStatus.STATE_ACTIVE,
                ControllerStatus.STATE_STOPPED,
            )
        return (
            state_ok
            and self.arbiter_status.active_controller == controller
        )

    def _stopped(self):
        if self.odom is None or self.odom_rx_s is None:
            return False
        if time.monotonic() - self.odom_rx_s > 0.5:
            return False
        twist = self.odom.twist.twist
        linear = math.hypot(twist.linear.x, twist.linear.y)
        return linear <= 0.03 and abs(twist.angular.z) <= 0.05

    def _send_nmpc_target(self, pose):
        msg = TargetPose()
        msg.header = pose.header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.target_frame_id = pose.header.frame_id
        msg.sequence = self._nmpc_sequence
        self._nmpc_sequence += 1
        msg.valid_until = plus_seconds(msg.header.stamp, 60.0)
        msg.target_pose.pose = pose.pose
        msg.covariance_valid = False
        msg.quality.status = DataQuality.STATUS_GOOD
        msg.quality.confidence = 1.0
        msg.quality.completeness = 1.0
        msg.quality.valid_until = msg.valid_until
        msg.quality.source = "mission_manager"
        self.target_pub.publish(msg)

    def _on_timer(self):
        self.tree.tick()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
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
