import time

from agv_interfaces.msg import (
    ChassisFeedback,
    DataQuality,
    LiftingStatus,
    SafetyStatus,
    WheelCommand,
)
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from agv_chassis_driver.protocol import (
    CommandFrame,
    RawTelemetry,
    pack_telemetry,
    pack_wheel_command,
    unpack_telemetry,
    unpack_wheel_command,
)
from agv_chassis_driver.safety_supervisor import (
    FAULT_HW_ESTOP,
    FAULT_MCU_COMM_TIMEOUT,
    FAULT_SAMPLE_SKEW,
    SafetySupervisor,
)
from agv_chassis_driver.stm32_driver_node import Stm32ChassisDriverNode


def test_protocol_crc_roundtrip_and_corruption_rejection():
    cmd = CommandFrame(
        sequence=42,
        left_wheel_velocity=5.5,
        right_wheel_velocity=6.25,
        steering_angle=-0.35,
        max_steering_velocity=0.8,
        enable_drive=True,
    )
    raw_cmd = pack_wheel_command(cmd)
    got_cmd = unpack_wheel_command(raw_cmd)
    assert got_cmd.sequence == 42
    assert abs(got_cmd.left_wheel_velocity - 5.5) < 1e-5
    assert abs(got_cmd.right_wheel_velocity - 6.25) < 1e-5
    assert got_cmd.enable_drive is True

    bad_cmd = bytearray(raw_cmd)
    bad_cmd[6] ^= 0xFF
    with pytest.raises(ValueError):
        unpack_wheel_command(bytes(bad_cmd))

    tel = RawTelemetry(
        sequence=9,
        left_wheel_velocity=2.0,
        right_wheel_velocity=2.0,
        left_wheel_position=10.5,
        right_wheel_position=10.5,
        steering_angle=0.1,
        steering_velocity=0.0,
        drive_enabled=True,
        steering_enabled=True,
        hw_estop_active=False,
        fault_code=0,
        lifting_state=1,
        lifting_height_m=0.02,
    )
    raw_tel = pack_telemetry(tel)
    got_tel = unpack_telemetry(raw_tel)
    assert got_tel.sequence == 9
    assert got_tel.drive_enabled is True
    assert got_tel.hw_estop_active is False


def test_safety_supervisor_estop_latching_comm_timeout_and_skew():
    sup = SafetySupervisor(mcu_timeout_s=0.25, max_sample_skew_s=0.05)

    # Before first telemetry -> comm timeout denies motion
    snap = sup.evaluate(1.0)
    assert snap.motion_permitted is False
    assert snap.fault_code == FAULT_MCU_COMM_TIMEOUT

    # Healthy telemetry -> NORMAL, motion permitted
    sup.observe_telemetry(rx_time_s=1.0, hw_estop_active=False, mcu_fault_code=0, sample_skew_s=0.01)
    snap = sup.evaluate(1.1)
    assert snap.safety_state == SafetySupervisor.STATE_NORMAL
    assert snap.motion_permitted is True

    # Excess sample skew -> WARNING, motion denied
    sup.observe_telemetry(rx_time_s=1.2, hw_estop_active=False, mcu_fault_code=0, sample_skew_s=0.08)
    snap = sup.evaluate(1.25)
    assert snap.safety_state == SafetySupervisor.STATE_WARNING
    assert snap.fault_code == FAULT_SAMPLE_SKEW
    assert snap.motion_permitted is False

    # Hardware e-stop latches even after physical input clears
    sup.observe_telemetry(rx_time_s=1.3, hw_estop_active=True, mcu_fault_code=0, sample_skew_s=0.0)
    snap = sup.evaluate(1.35)
    assert snap.safety_state == SafetySupervisor.STATE_EMERGENCY_STOP_LATCHED
    assert snap.emergency_stop_latched is True
    assert snap.reset_required is True
    assert snap.fault_code == FAULT_HW_ESTOP
    ok, _ = sup.request_reset(1.35)
    assert ok is False

    # Clearing physical switch alone MUST NOT clear latch
    sup.observe_telemetry(rx_time_s=1.4, hw_estop_active=False, mcu_fault_code=0, sample_skew_s=0.0)
    snap = sup.evaluate(1.45)
    assert snap.emergency_stop_latched is True
    assert snap.motion_permitted is False

    # Authorized reset after fault clears restores NORMAL
    ok, _ = sup.request_reset(1.45)
    assert ok is True
    snap = sup.evaluate(1.46)
    assert snap.safety_state == SafetySupervisor.STATE_NORMAL
    assert snap.motion_permitted is True


def test_stm32_driver_node_mock_drive_and_estop_ros2(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '75')
    rclpy.init()
    driver = None
    harness = None
    executor = SingleThreadedExecutor()
    try:
        driver = Stm32ChassisDriverNode()
        harness = Node('chassis_driver_test_harness')

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        transient_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        feedbacks: list[ChassisFeedback] = []
        odoms: list[Odometry] = []
        safeties: list[SafetyStatus] = []
        liftings: list[LiftingStatus] = []

        pub_cmd = harness.create_publisher(WheelCommand, '/control/command', reliable_qos)
        harness.create_subscription(ChassisFeedback, '/chassis/feedback', feedbacks.append, reliable_qos)
        harness.create_subscription(Odometry, '/control/odom', odoms.append, reliable_qos)
        harness.create_subscription(SafetyStatus, '/safety/status', safeties.append, reliable_qos)
        harness.create_subscription(LiftingStatus, '/lifting/status', liftings.append, transient_qos)
        cli_estop = harness.create_client(Trigger, '/safety/trigger_estop')
        cli_reset = harness.create_client(Trigger, '/safety/reset_estop')

        executor.add_node(driver)
        executor.add_node(harness)

        def spin_until(pred, timeout_s=3.0, step_cb=None):
            deadline = time.monotonic() + timeout_s
            next_step = 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if step_cb is not None and now >= next_step:
                    step_cb()
                    next_step = now + 0.04
                executor.spin_once(timeout_sec=0.01)
                if pred():
                    return True
            return pred()

        assert spin_until(lambda: len(safeties) > 0 and len(liftings) > 0)
        assert safeties[-1].safety_state == SafetyStatus.STATE_NORMAL
        assert safeties[-1].motion_permitted is True
        assert liftings[-1].state == LiftingStatus.STATE_IDLE

        # Drive forward at 5.0 rad/s (0.20 m/s) -> verify odom advances
        def send_drive():
            cmd = WheelCommand()
            cmd.header.stamp = harness.get_clock().now().to_msg()
            cmd.header.frame_id = 'base_link'
            cmd.valid_until.sec = cmd.header.stamp.sec + 1
            cmd.kinematics_status = WheelCommand.KINEMATICS_OK
            cmd.left_wheel_velocity = 5.0
            cmd.right_wheel_velocity = 5.0
            cmd.max_steering_velocity = 0.5
            pub_cmd.publish(cmd)

        assert spin_until(
            lambda: len(odoms) > 0 and odoms[-1].pose.pose.position.x > 0.03,
            timeout_s=3.0,
            step_cb=send_drive,
        )
        assert feedbacks[-1].quality.status == DataQuality.STATUS_GOOD

        # Trigger emergency stop -> latched stop halts wheels even while commands keep arriving
        assert cli_estop.wait_for_service(timeout_sec=1.0)
        fut = cli_estop.call_async(Trigger.Request())
        assert spin_until(lambda: fut.done())
        assert fut.result().success is True

        assert spin_until(
            lambda: (
                safeties[-1].safety_state == SafetyStatus.STATE_EMERGENCY_STOP_LATCHED
                and safeties[-1].motion_permitted is False
                and abs(feedbacks[-1].left_wheel_velocity) < 1e-6
            ),
            timeout_s=2.0,
            step_cb=send_drive,
        )

        # Authorized reset restores STATE_NORMAL
        assert cli_reset.wait_for_service(timeout_sec=1.0)
        fut_r = cli_reset.call_async(Trigger.Request())
        assert spin_until(lambda: fut_r.done())
        assert fut_r.result().success is True
        assert spin_until(lambda: safeties[-1].safety_state == SafetyStatus.STATE_NORMAL)
    finally:
        executor.shutdown()
        if harness is not None:
            harness.destroy_node()
        if driver is not None:
            driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
