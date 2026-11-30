import time

from agv_interfaces.msg import ControllerStatus, WheelCommand
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from motion_controller.manual_motion_adapter import (
    ManualMotionAdapter,
    twist_to_wheel_velocities,
)


def test_twist_to_wheel_velocities_deadband_and_clamping():
    left, right, status = twist_to_wheel_velocities(0.005, -0.005, 0.04, 0.27, 6.0)
    assert left == 0.0 and right == 0.0 and status == WheelCommand.KINEMATICS_OK

    left, right, status = twist_to_wheel_velocities(1.0, 0.0, 0.04, 0.27, 6.0)
    assert left == 6.0 and right == 6.0 and status == WheelCommand.KINEMATICS_LIMITED


def test_manual_motion_adapter_respects_active_controller_and_switch_id(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "73")
    rclpy.init()
    adapter = None
    harness = None
    executor = SingleThreadedExecutor()
    try:
        adapter = ManualMotionAdapter()
        harness = Node("manual_adapter_test_harness")

        cmds: list[WheelCommand] = []
        pub_twist = harness.create_publisher(Twist, "/manual/cmd_vel", 10)
        pub_status = harness.create_publisher(
            ControllerStatus, "/control/active_controller", 10
        )
        harness.create_subscription(
            WheelCommand, "/control/manual_command", cmds.append, 10
        )

        executor.add_node(adapter)
        executor.add_node(harness)

        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)

        # While controller is DWB, manual twist must NOT emit /control/manual_command
        st = ControllerStatus()
        st.state = ControllerStatus.STATE_ACTIVE
        st.active_controller = ControllerStatus.CONTROLLER_DWB
        st.switch_id = 3
        pub_status.publish(st)

        tw = Twist()
        tw.linear.x = 0.16
        tw.angular.z = 0.0
        pub_twist.publish(tw)
        for _ in range(6):
            executor.spin_once(timeout_sec=0.03)
        assert len(cmds) == 0

        # Switch to MANUAL with switch_id=4 -> emits matching WheelCommand
        st.active_controller = ControllerStatus.CONTROLLER_MANUAL
        st.switch_id = 4
        pub_status.publish(st)
        for _ in range(3):
            executor.spin_once(timeout_sec=0.02)
        pub_twist.publish(tw)

        deadline = time.monotonic() + 1.5
        while len(cmds) < 1 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

        assert len(cmds) >= 1
        cmd = cmds[-1]
        assert cmd.header.frame_id == "base_link"
        assert cmd.switch_id == 4
        assert cmd.kinematics_status == WheelCommand.KINEMATICS_OK
        assert abs(cmd.left_wheel_velocity - 4.0) < 1e-6
        assert abs(cmd.right_wheel_velocity - 4.0) < 1e-6
    finally:
        executor.shutdown()
        if harness is not None:
            harness.destroy_node()
        if adapter is not None:
            adapter.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
