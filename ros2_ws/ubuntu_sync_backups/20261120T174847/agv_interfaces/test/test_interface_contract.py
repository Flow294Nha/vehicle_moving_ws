from pathlib import Path

from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import PoseStamped
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header

from agv_interfaces.action import AlignToPose, RunMission
from agv_interfaces.msg import (
    AlignmentTarget,
    DriveCommand,
    MotionCommand,
    MotionControlState,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_cmake_registers_current_actions_and_messages():
    cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
    actions = sorted(path.name for path in (PACKAGE_ROOT / "action").glob("*.action"))
    messages = sorted(path.name for path in (PACKAGE_ROOT / "msg").glob("*.msg"))
    assert actions == ["AlignToPose.action", "RunMission.action"]
    assert messages == [
        "AlignmentTarget.msg",
        "DriveCommand.msg",
        "MotionCommand.msg",
        "MotionControlState.msg",
    ]
    for action in actions:
        assert f'"action/{action}"' in cmake
    for message in messages:
        assert f'"msg/{message}"' in cmake
    assert not (PACKAGE_ROOT / "srv").exists()


def test_run_mission_goal_carries_vehicle_pose_snapshot():
    goal = RunMission.Goal(
        mission_id="mission-1",
        vehicle_pose=PoseStamped(),
    )
    assert goal.mission_id == "mission-1"
    assert goal.vehicle_pose.header.frame_id == ""
    assert RunMission.Goal.get_fields_and_field_types() == {
        "mission_id": "string",
        "vehicle_pose": "geometry_msgs/PoseStamped",
    }
    assert RunMission.Result.get_fields_and_field_types() == {
        "result_code": "uint8",
        "message": "string",
    }
    assert RunMission.Feedback.get_fields_and_field_types() == {
        "stage": "uint8",
        "detail": "string",
    }
    assert RunMission.Result.RESULT_SUCCEEDED == 0
    assert RunMission.Result.RESULT_CANCELED == 5
    assert RunMission.Feedback.STAGE_PRECISE_ALIGNING == 4


def test_align_to_pose_requires_explicit_tolerance_and_timeout():
    goal = AlignToPose.Goal(
        target_pose=PoseStamped(),
        position_tolerance=0.02,
        yaw_tolerance=0.05,
        timeout=Duration(sec=20),
    )
    assert goal.position_tolerance == pytest.approx(0.02)
    assert goal.yaw_tolerance == pytest.approx(0.05)
    assert goal.timeout.sec == 20
    assert AlignToPose.Result.get_fields_and_field_types() == {
        "result_code": "uint8",
        "final_position_error": "double",
        "final_yaw_error": "double",
        "stopped": "boolean",
        "message": "string",
    }
    assert AlignToPose.Feedback.get_fields_and_field_types() == {
        "phase": "uint8",
        "position_error": "double",
        "yaw_error": "double",
        "detail": "string",
    }
    assert AlignToPose.Feedback.PHASE_WAITING_FOR_CONTROL == 1
    assert AlignToPose.Feedback.PHASE_TRACKING == 2
    assert AlignToPose.Feedback.PHASE_HOLDING == 3
    assert AlignToPose.Result.RESULT_SUCCEEDED == 0
    assert AlignToPose.Result.RESULT_SOLVER_FAILURE == 5


def test_align_result_explicitly_requires_stopped_confirmation():
    result = AlignToPose.Result(
        result_code=AlignToPose.Result.RESULT_SUCCEEDED,
        stopped=True,
    )
    assert result.result_code == 0
    assert result.stopped


def test_motion_command_is_shared_by_dwb_and_nmpc():
    command = MotionCommand(
        header=Header(frame_id="base_footprint"),
        sequence=3,
        switch_id=7,
        valid_until=Time(sec=100),
        source_controller=MotionCommand.SOURCE_NMPC,
        left_wheel_velocity=1.0,
        right_wheel_velocity=1.2,
        steering_rate=0.1,
    )
    assert command.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "sequence": "uint64",
        "switch_id": "uint64",
        "valid_until": "builtin_interfaces/Time",
        "source_controller": "uint8",
        "left_wheel_velocity": "double",
        "right_wheel_velocity": "double",
        "steering_rate": "double",
    }
    assert MotionCommand.SOURCE_DWB == 1
    assert MotionCommand.SOURCE_NMPC == 2
    assert command.source_controller == 2


def test_drive_command_is_the_single_actuator_facing_type():
    command = DriveCommand(
        header=Header(frame_id="base_footprint"),
        sequence=4,
        switch_id=7,
        source_motion_sequence=3,
        valid_until=Time(sec=100),
        source_controller=DriveCommand.SOURCE_NMPC,
        left_wheel_velocity=1.0,
        right_wheel_velocity=1.2,
        steering_angle_target=0.1,
        steering_velocity_limit=0.5,
    )
    assert command.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "sequence": "uint64",
        "switch_id": "uint64",
        "source_motion_sequence": "uint64",
        "valid_until": "builtin_interfaces/Time",
        "source_controller": "uint8",
        "left_wheel_velocity": "double",
        "right_wheel_velocity": "double",
        "steering_angle_target": "double",
        "steering_velocity_limit": "double",
    }
    assert command.source_motion_sequence == 3
    assert DriveCommand.SOURCE_DWB == MotionCommand.SOURCE_DWB
    assert DriveCommand.SOURCE_NMPC == MotionCommand.SOURCE_NMPC


def test_alignment_target_exposes_stability_without_confidence():
    target = AlignmentTarget(
        target_pose=PoseStamped(),
        sequence=5,
        tire_center_stable=True,
    )
    assert target.get_fields_and_field_types() == {
        "target_pose": "geometry_msgs/PoseStamped",
        "sequence": "uint64",
        "tire_center_stable": "boolean",
    }
    assert target.tire_center_stable
    assert not hasattr(target, "confidence")


def test_motion_control_state_publishes_source_and_switch_generation():
    state = MotionControlState(
        header=Header(frame_id="base_footprint"),
        sequence=6,
        switch_id=3,
        active_controller=MotionControlState.SOURCE_NMPC,
        state=MotionControlState.STATE_PRECISION,
    )
    assert state.get_fields_and_field_types() == {
        "header": "std_msgs/Header",
        "sequence": "uint64",
        "switch_id": "uint64",
        "active_controller": "uint8",
        "state": "uint8",
    }
    assert MotionControlState.SOURCE_NONE == 0
    assert MotionControlState.SOURCE_DWB == MotionCommand.SOURCE_DWB
    assert MotionControlState.SOURCE_NMPC == MotionCommand.SOURCE_NMPC
    assert MotionControlState.STATE_NAV == 1
    assert MotionControlState.STATE_PREPARING_PRECISION == 2
    assert MotionControlState.STATE_PRECISION == 3
    assert MotionControlState.STATE_STOPPED == 4


@pytest.mark.parametrize(
    ("message", "message_type"),
    (
        (
            RunMission.Goal(
                mission_id="mission-cdr",
                vehicle_pose=PoseStamped(),
            ),
            RunMission.Goal,
        ),
        (
            RunMission.Feedback(
                stage=RunMission.Feedback.STAGE_PRECISE_ALIGNING,
                detail="tracking",
            ),
            RunMission.Feedback,
        ),
        (
            RunMission.Result(
                result_code=RunMission.Result.RESULT_SUCCEEDED,
                message="completed",
            ),
            RunMission.Result,
        ),
        (
            AlignToPose.Goal(
                target_pose=PoseStamped(),
                position_tolerance=0.02,
                yaw_tolerance=0.05,
                timeout=Duration(sec=20),
            ),
            AlignToPose.Goal,
        ),
        (
            AlignToPose.Feedback(
                phase=AlignToPose.Feedback.PHASE_HOLDING,
                position_error=0.01,
                yaw_error=0.01,
            ),
            AlignToPose.Feedback,
        ),
        (
            AlignToPose.Result(
                result_code=AlignToPose.Result.RESULT_SUCCEEDED,
                stopped=True,
            ),
            AlignToPose.Result,
        ),
        (
            MotionCommand(
                header=Header(frame_id="base_footprint"),
                sequence=3,
                switch_id=7,
                valid_until=Time(sec=100),
                source_controller=MotionCommand.SOURCE_NMPC,
                left_wheel_velocity=1.0,
                right_wheel_velocity=1.2,
                steering_rate=0.1,
            ),
            MotionCommand,
        ),
        (
            DriveCommand(
                header=Header(frame_id="base_footprint"),
                sequence=4,
                switch_id=7,
                source_motion_sequence=3,
                valid_until=Time(sec=100),
                source_controller=DriveCommand.SOURCE_NMPC,
                left_wheel_velocity=1.0,
                right_wheel_velocity=1.2,
                steering_angle_target=0.1,
                steering_velocity_limit=0.5,
            ),
            DriveCommand,
        ),
        (
            AlignmentTarget(
                target_pose=PoseStamped(),
                sequence=5,
                tire_center_stable=True,
            ),
            AlignmentTarget,
        ),
        (
            MotionControlState(
                header=Header(frame_id="base_footprint"),
                sequence=6,
                switch_id=3,
                active_controller=MotionControlState.SOURCE_NMPC,
                state=MotionControlState.STATE_PRECISION,
            ),
            MotionControlState,
        ),
    ),
)
def test_action_components_round_trip_through_cdr(message, message_type):
    restored = deserialize_message(serialize_message(message), message_type)
    assert isinstance(restored, message_type)
