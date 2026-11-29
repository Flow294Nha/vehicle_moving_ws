from pathlib import Path
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point, Pose
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header
import yaml

import agv_interfaces.msg as agv_msg
from agv_interfaces.msg import (
    ChassisFeedback,
    ControllerStatus,
    DataQuality,
    MotionCommand,
    ReferenceTrajectory,
    ReferenceTrajectoryPoint,
    SafetyStatus,
    TargetPose,
    WheelCommand,
    WheelDetection,
    WheelDetectionArray,
    WheelIdentity,
)
from agv_interfaces.srv import SetControlMode


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def load_contract():
    path = PACKAGE_ROOT / 'config' / 'topic_contract.yaml'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_topic_contract_matches_source_messages():
    contract = load_contract()
    assert contract['interface_version'] == '0.4.0'
    assert len(contract['topics']) == 13
    assert contract['execution_contract']['canonical_command'] == {
        'name': '/chassis/wheel_command',
        'type': 'agv_interfaces/msg/WheelCommand',
    }
    assert contract['execution_contract']['feedback_policy'] == (
        'exactly_one_active_source'
    )

    source_messages = {
        f'agv_interfaces/msg/{path.stem}'
        for path in (PACKAGE_ROOT / 'msg').glob('*.msg')
    }
    contract_messages = {
        topic['type']
        for topic in contract['topics'].values()
        if topic['type'].startswith('agv_interfaces/msg/')
    }
    assert contract_messages <= source_messages
    assert len(source_messages) == 15
    cmake = (PACKAGE_ROOT / 'CMakeLists.txt').read_text(encoding='utf-8')
    for path in (PACKAGE_ROOT / 'msg').glob('*.msg'):
        assert f'"msg/{path.name}"' in cmake
    assert '"srv/SetControlMode.srv"' in cmake
    assert contract['topics']['vehicle_odometry']['type'] == 'nav_msgs/msg/Odometry'
    assert contract['topics']['vehicle_odometry']['frame_contract'] == {
        'pose_frame': 'odom',
        'twist_frame': 'base_link',
    }
    assert contract['topics']['safety_status']['qos']['durability'] == 'volatile'
    assert contract['topics']['chassis_feedback']['time_policy'][
        'max_sample_skew_parameter'
    ] == 'feedback.max_sample_skew_s'
    assert {
        'good', 'degraded', 'invalid_or_stale'
    } <= set(contract['quality_policy']['nmpc'])


def test_package_version_matches_contract():
    package_xml = ET.parse(PACKAGE_ROOT / 'package.xml')
    version = package_xml.getroot().findtext('version')
    assert version == load_contract()['interface_version']


def test_motion_and_chassis_interfaces_are_separate():
    header = Header(frame_id='base_link', stamp=Time(sec=100))
    expiry = Time(sec=101)

    motion = MotionCommand(
        header=header,
        sequence=1,
        switch_id=7,
        valid_until=expiry,
        motion_mode=MotionCommand.MOTION_MODE_PRECISE_ALIGNMENT,
        vx=0.4,
        vy=0.1,
        wz=0.2,
        source_controller='nmpc',
        steering_override_valid=True,
        steering_angle_target=0.15,
        steering_velocity_limit=0.5,
    )
    wheel = WheelCommand(
        header=header,
        sequence=2,
        switch_id=7,
        source_motion_sequence=1,
        valid_until=expiry,
        kinematics_status=WheelCommand.KINEMATICS_OK,
        left_wheel_velocity=1.2,
        right_wheel_velocity=1.0,
        steering_angle=0.15,
        max_steering_velocity=0.5,
    )
    feedback = ChassisFeedback(
        header=header,
        sequence=3,
        drive_sample_stamp=header.stamp,
        steering_sample_stamp=header.stamp,
        drive_feedback_valid=True,
        left_wheel_velocity=1.19,
        right_wheel_velocity=1.01,
        steering_feedback_valid=True,
        steering_angle=0.14,
        steering_velocity=0.04,
        drive_enabled=True,
        steering_enabled=True,
    )
    status = ControllerStatus(
        header=header,
        sequence=4,
        switch_id=7,
        active_controller=ControllerStatus.CONTROLLER_NMPC,
        target_controller=ControllerStatus.CONTROLLER_NMPC,
        previous_controller=ControllerStatus.CONTROLLER_DWB,
        state=ControllerStatus.STATE_ACTIVE,
        motion_mode=MotionCommand.MOTION_MODE_PRECISE_ALIGNMENT,
    )

    assert not hasattr(motion, 'wheels')
    assert not hasattr(agv_msg, 'VehicleOdometry')
    assert not hasattr(agv_msg, 'WheelState')
    assert not hasattr(wheel, 'drive_enabled')
    assert not hasattr(wheel, 'steering_enabled')
    assert motion.switch_id == wheel.switch_id == status.switch_id
    assert motion.steering_override_valid
    assert motion.steering_angle_target == 0.15
    assert feedback.steering_feedback_valid
    assert status.target_controller == ControllerStatus.CONTROLLER_NMPC
    assert ControllerStatus.CONTROLLER_MANUAL == 4
    assert SetControlMode.Request.MODE_STOP == 0
    assert SetControlMode.Request.MODE_MANUAL == 1
    assert SetControlMode.Request.MODE_NAV == 2
    assert SetControlMode.Request.MODE_NMPC == 3


def test_kinematics_configuration_contract():
    path = PACKAGE_ROOT / 'config' / 'chassis_kinematics.yaml'
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    chassis = config['chassis']

    assert config['schema_version'] == 1
    assert config['frames'] == {'odom': 'odom', 'base': 'base_link'}
    assert chassis['wheel_radius_m'] == 0.04
    assert chassis['wheel_width_m'] == 0.08
    assert chassis['wheel_outer_span_m'] == 0.35
    assert chassis['wheel_track_m'] == 0.27
    assert chassis['steering_center_x_m'] is None
    assert chassis['steering_center_y_m'] is None
    assert config['steering']['mechanical_zero_rad'] is None
    assert config['steering']['max_angular_velocity_radps'] is None
    assert config['drive']['max_wheel_angular_velocity_radps'] is None
    assert config['feedback']['max_sample_skew_s'] is None
    assert config['feedback']['timeout_s'] is None


def test_safety_emergency_stop_is_latched():
    safety = SafetyStatus(
        header=Header(frame_id='base_link', stamp=Time(sec=100)),
        sequence=1,
        safety_state=SafetyStatus.STATE_EMERGENCY_STOP_LATCHED,
        emergency_stop=True,
        emergency_stop_latched=True,
        motion_permitted=False,
        reset_required=True,
        fault_code=42,
    )

    assert not safety.motion_permitted
    assert safety.emergency_stop_latched
    assert safety.reset_required
    assert safety.fault_code == 42


def test_quality_detection_trajectory_and_cdr_round_trip():
    quality = DataQuality(
        status=DataQuality.STATUS_GOOD,
        confidence=0.92,
        completeness=1.0,
        source='test',
        valid_until=Time(sec=100),
    )
    wheel = WheelIdentity(
        instance_id='front_left',
        axle_index=0,
        lateral_index=-1,
    )
    detection = WheelDetection(
        wheel=wheel,
        center=Point(x=1.0, y=0.5, z=0.0),
        radius=0.3,
        quality=quality,
    )
    detections = WheelDetectionArray(
        header=Header(frame_id='camera_link', stamp=Time(sec=99)),
        sequence=1,
        detections=[detection],
        quality=quality,
    )
    trajectory = ReferenceTrajectory(
        header=Header(frame_id='map', stamp=Time(sec=99)),
        target_frame_id='base_link',
        sequence=2,
        valid_until=Time(sec=102),
        points=[
            ReferenceTrajectoryPoint(
                time_from_start=Duration(sec=0),
                pose=Pose(),
                vx=0.3,
                vy=0.0,
                wz=0.1,
            ),
            ReferenceTrajectoryPoint(
                time_from_start=Duration(sec=1),
                pose=Pose(),
                vx=0.3,
                vy=0.0,
                wz=0.1,
            ),
        ],
        quality=quality,
    )
    target = TargetPose(
        header=Header(frame_id='map', stamp=Time(sec=99)),
        target_frame_id='base_link',
        sequence=3,
        valid_until=Time(sec=102),
        quality=quality,
    )
    odom = Odometry(
        header=Header(frame_id='odom'),
        child_frame_id='base_link',
    )

    for message, message_type in (
        (detections, WheelDetectionArray),
        (trajectory, ReferenceTrajectory),
        (target, TargetPose),
        (odom, Odometry),
    ):
        restored = deserialize_message(serialize_message(message), message_type)
        assert isinstance(restored, message_type)

    assert trajectory.points[0].time_from_start.sec == 0
    assert trajectory.points[1].time_from_start.sec == 1
    assert odom.header.frame_id == 'odom'
    assert odom.child_frame_id == 'base_link'
