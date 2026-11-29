import math

import pytest

from robot_nmpc.interface_adapter import actuator_to_body_motion


def test_forward_motion_conversion():
    vx, vy, wz = actuator_to_body_motion(2.0, 2.0, 0.05, 0.16)
    assert math.isclose(vx, 0.1)
    assert vy == 0.0
    assert math.isclose(wz, 0.0)


def test_differential_yaw_conversion():
    vx, _, wz = actuator_to_body_motion(1.0, 3.0, 0.05, 0.16)
    assert math.isclose(vx, 0.1)
    assert math.isclose(wz, 0.625)


def test_steering_and_offset_are_preserved_in_body_twist():
    vx, vy, wz = actuator_to_body_motion(
        1.0, 1.0, 0.05, 0.16, steering_angle_rad=0.3,
        steering_center_offset_m=0.15,
    )
    assert math.isclose(vx, 0.05 * math.cos(0.3))
    assert math.isclose(vy, 0.05 * math.sin(0.3))
    assert math.isclose(wz, 0.0)


def test_invalid_parameters_fail_closed():
    with pytest.raises(ValueError):
        actuator_to_body_motion(1.0, 1.0, 0.0, 0.16)
