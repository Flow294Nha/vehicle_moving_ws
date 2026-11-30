"""End-to-end multi-node ROS 2 integration test (no Gazebo required).

Verifies the complete software pipeline across 6 real nodes:
  LaserScan -> WheelDetectorNode -> VehiclePoseEstimatorNode -> MissionManagerNode
            -> NavigateToPose (mock action server) + DwbMotionAdapter / ManualMotionAdapter
            -> real C++ agv_arbiter -> /control/command
"""
import math
import os
import subprocess
import threading
import time

from agv_interfaces.msg import (
    ControllerStatus,
    DataQuality,
    TargetPose,
    VehiclePose,
    WheelCommand,
)
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from agv_wheel_perception.vehicle_pose_estimator import VehiclePoseEstimatorNode
from agv_wheel_perception.wheel_detector_node import WheelDetectorNode


def _make_scan(stamp_sec: int) -> LaserScan:
    n = 720
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    dx, dy = np.cos(angles), np.sin(angles)
    ranges = np.full(n, float('inf'), dtype=float)
    for cx, cy, r in ((2.6, 0.8, 0.19), (2.6, -0.8, 0.19)):
        b = dx * cx + dy * cy
        disc = b * b - (cx * cx + cy * cy - r * r)
        hit = disc >= 0.0
        t = b[hit] - np.sqrt(disc[hit])
        ok = (t > 0.1) & (t < 8.0)
        idx = np.where(hit)[0][ok]
        ranges[idx] = np.minimum(ranges[idx], t[ok])

    msg = LaserScan()
    msg.header.stamp.sec = stamp_sec
    msg.header.frame_id = 'laser'
    msg.angle_min = -math.pi
    msg.angle_max = math.pi - (2.0 * math.pi / n)
    msg.angle_increment = 2.0 * math.pi / n
    msg.range_min = 0.10
    msg.range_max = 10.0
    msg.ranges = [float(v) for v in ranges]
    return msg


def test_full_perception_to_arbiter_pipeline(monkeypatch):
    mission_mod = pytest.importorskip('missionmanager.mission_node')
    dwb_mod = pytest.importorskip('motion_controller.dwb_motion_adapter')
    manual_mod = pytest.importorskip('motion_controller.manual_motion_adapter')

    monkeypatch.setenv('ROS_DOMAIN_ID', '74')
    proc_env = os.environ.copy()
    proc_env['ROS_DOMAIN_ID'] = '74'

    arbiter_proc = subprocess.Popen(
        ['ros2', 'run', 'agv_arbiter', 'arbiter_node'],
        env=proc_env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    rclpy.init()
    executor = SingleThreadedExecutor()
    nav_executor = SingleThreadedExecutor()
    stop_nav_thread = threading.Event()
    nav_thread = None
    nodes = []
    nav_mock = None
    try:
        detector = WheelDetectorNode()
        estimator = VehiclePoseEstimatorNode(
            parameter_overrides=[
                Parameter('publish_mission_target', Parameter.Type.BOOL, True),
                Parameter('standoff_distance_m', Parameter.Type.DOUBLE, 0.40),
                Parameter('confirm_frames', Parameter.Type.INTEGER, 2),
            ]
        )
        mission = mission_mod.MissionManagerNode()
        dwb = dwb_mod.DwbMotionAdapter()
        manual = manual_mod.ManualMotionAdapter()
        harness = Node('e2e_pipeline_harness')
        nav_mock = Node('e2e_nav_action_mock')
        nodes = [detector, estimator, mission, dwb, manual, harness]

        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        vehicle_poses: list[VehiclePose] = []
        nmpc_targets: list[TargetPose] = []
        final_cmds: list[WheelCommand] = []
        arbiter_states: list[ControllerStatus] = []
        nav_goals_received = []

        pub_scan = harness.create_publisher(LaserScan, '/scan', perception_qos)
        pub_odom = harness.create_publisher(Odometry, '/control/odom', reliable_qos)
        pub_dwb_vel = harness.create_publisher(Twist, 'cmd_vel', 10)
        pub_manual_vel = harness.create_publisher(Twist, '/manual/cmd_vel', 10)
        pub_nmpc_reached = harness.create_publisher(Bool, '/nmpc/reached', 10)

        harness.create_subscription(
            VehiclePose, '/localization/vehicle_pose', vehicle_poses.append, reliable_qos
        )
        harness.create_subscription(
            TargetPose, '/control/target_pose', nmpc_targets.append, 10
        )
        harness.create_subscription(
            WheelCommand, '/control/command', final_cmds.append, 10
        )
        harness.create_subscription(
            ControllerStatus, '/control/active_controller', arbiter_states.append, 10
        )

        cli_task = harness.create_client(Trigger, '/mission/enter_task')
        cli_manual = harness.create_client(Trigger, '/mission/enter_manual')

        nav_allow_finish = threading.Event()

        def _exec_nav(goal_handle):
            nav_goals_received.append(goal_handle.request.pose)
            nav_allow_finish.wait(timeout=3.0)
            goal_handle.succeed()
            return NavigateToPose.Result()

        nav_server = ActionServer(nav_mock, NavigateToPose, '/navigate_to_pose', _exec_nav)
        assert nav_server is not None

        for n in nodes:
            executor.add_node(n)
        nav_executor.add_node(nav_mock)

        def _spin_nav():
            while not stop_nav_thread.is_set() and rclpy.ok():
                nav_executor.spin_once(timeout_sec=0.02)

        nav_thread = threading.Thread(target=_spin_nav, daemon=True)
        nav_thread.start()

        def spin_until(predicate, timeout_s=5.0, step_cb=None, step_period_s=0.05):
            deadline = time.monotonic() + timeout_s
            next_step = 0.0
            while time.monotonic() < deadline:
                now_t = time.monotonic()
                if step_cb is not None and now_t >= next_step:
                    step_cb()
                    next_step = now_t + step_period_s
                executor.spin_once(timeout_sec=0.01)
                if predicate():
                    return True
            return predicate()

        def pub_zero_odom():
            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = 0.5
            odom.pose.pose.position.y = 0.0
            odom.pose.pose.orientation.w = 1.0
            pub_odom.publish(odom)

        # 1. Wait for real C++ agv_arbiter to come online and publish status
        assert spin_until(lambda: len(arbiter_states) > 0, timeout_s=6.0), 'agv_arbiter did not start'
        assert cli_task.wait_for_service(timeout_sec=2.0)
        assert cli_manual.wait_for_service(timeout_sec=2.0)

        # 2. Feed LiDAR scans + odom -> VehiclePose STATUS_GOOD & /mission/target_pose populated
        scan_idx = {'k': 1}
        def feed_perception():
            pub_zero_odom()
            if scan_idx['k'] <= 6:
                pub_scan.publish(_make_scan(100 + scan_idx['k']))
                scan_idx['k'] += 1

        assert spin_until(
            lambda: (
                len(vehicle_poses) > 0
                and vehicle_poses[-1].quality.status == DataQuality.STATUS_GOOD
                and mission.target_pose is not None
            ),
            timeout_s=5.0,
            step_cb=feed_perception,
        ), 'perception -> vehicle_pose -> mission.target_pose failed'

        # Expected vehicle midpoint (0.5 + 2.6, 0) = (3.1, 0), target with 0.40 m standoff = (2.7, 0)
        assert math.hypot(mission.target_pose.pose.position.x - 2.7, mission.target_pose.pose.position.y) < 0.03

        # 3. Enter TASK mode -> arbiter switches to DWB, Nav2 receives goal, DWB cmd_vel reaches /control/command
        fut_task = cli_task.call_async(Trigger.Request())
        assert spin_until(lambda: fut_task.done(), timeout_s=2.0, step_cb=pub_zero_odom)
        assert fut_task.result().success is True

        def drive_dwb():
            pub_zero_odom()
            tw = Twist()
            tw.linear.x = 0.20
            pub_dwb_vel.publish(tw)

        assert spin_until(
            lambda: (
                len(nav_goals_received) >= 1
                and any(c.left_wheel_velocity > 4.0 and c.right_wheel_velocity > 4.0 for c in final_cmds)
            ),
            timeout_s=5.0,
            step_cb=drive_dwb,
        ), (
            f'TASK mode DWB -> arbiter -> /control/command failed: '
            f'nav_goals={len(nav_goals_received)}, '
            f'final_cmds={len(final_cmds)}, '
            f'max_l={max((c.left_wheel_velocity for c in final_cmds), default=0.0):.2f}, '
            f'last_status={(arbiter_states[-1].active_controller, arbiter_states[-1].state, arbiter_states[-1].switch_id) if arbiter_states else None}, '
            f'mission_mode={mission.mission_mode}, '
            f'dwb_state={(dwb._state.active_controller, dwb._state.state, dwb._state.switch_id) if dwb._state else None}, '
            f'nav_ready={mission.nav_client.server_is_ready()}'
        )

        # 4. Finish Nav2 -> MissionManager auto-transitions to EXECUTING (NMPC) and publishes /control/target_pose
        nav_allow_finish.set()
        assert spin_until(
            lambda: (
                mission.mission_mode == mission_mod.MISSION_EXECUTING
                and len(nmpc_targets) >= 1
                and arbiter_states[-1].active_controller == ControllerStatus.CONTROLLER_NMPC
                and arbiter_states[-1].state == ControllerStatus.STATE_ACTIVE
            ),
            timeout_s=5.0,
            step_cb=pub_zero_odom,
        ), 'TASK -> EXECUTING (NMPC) handoff failed'
        assert nmpc_targets[-1].quality.status == DataQuality.STATUS_GOOD

        # 5. Simulate NMPC reached -> returns to CRUISING
        def finish_nmpc():
            pub_zero_odom()
            pub_nmpc_reached.publish(Bool(data=True))

        assert spin_until(
            lambda: mission.mission_mode == mission_mod.MISSION_CRUISING,
            timeout_s=3.0,
            step_cb=finish_nmpc,
        ), 'EXECUTING -> CRUISING transition failed'

        # 6. Manual takeover interrupts automatic mode -> ManualMotionAdapter -> arbiter -> /control/command
        final_cmds.clear()
        fut_manual = cli_manual.call_async(Trigger.Request())
        assert spin_until(lambda: fut_manual.done(), timeout_s=2.0, step_cb=pub_zero_odom)
        assert fut_manual.result().success is True

        def drive_manual():
            pub_zero_odom()
            tw = Twist()
            tw.linear.x = -0.12
            pub_manual_vel.publish(tw)

        assert spin_until(
            lambda: (
                arbiter_states[-1].active_controller == ControllerStatus.CONTROLLER_MANUAL
                and arbiter_states[-1].state == ControllerStatus.STATE_ACTIVE
                and any(c.left_wheel_velocity < -2.0 and c.right_wheel_velocity < -2.0 for c in final_cmds)
            ),
            timeout_s=5.0,
            step_cb=drive_manual,
        ), 'MANUAL mode takeover -> arbiter -> /control/command failed'
    finally:
        stop_nav_thread.set()
        nav_allow_finish.set()
        if nav_thread is not None:
            nav_thread.join(timeout=2.0)
        nav_executor.shutdown()
        executor.shutdown()
        if nav_mock is not None:
            nav_mock.destroy_node()
        for n in nodes:
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        arbiter_proc.terminate()
        try:
            arbiter_proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            arbiter_proc.kill()
