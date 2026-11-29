import math

import pytest

from agv_execution.logic import (
    command_targets,
    feedback_source_is_valid,
    inverse_differential_steering,
)


def test_execution_modes_fan_out_to_expected_drivers():
    assert command_targets("sim_only") == ("sim",)
    assert command_targets("real_only") == ("real",)
    assert command_targets("shadow") == ("sim", "real")


def test_unknown_execution_mode_is_rejected():
    with pytest.raises(ValueError):
        command_targets("both_implicitly")


def test_one_feedback_source_is_selected():
    assert feedback_source_is_valid("sim_only", "sim")
    assert feedback_source_is_valid("real_only", "real")
    assert feedback_source_is_valid("shadow", "real")
    assert not feedback_source_is_valid("sim_only", "real")
    assert not feedback_source_is_valid("real_only", "sim")
    assert not feedback_source_is_valid("sim_only", "mixed")


def test_forward_motion_produces_equal_wheel_speeds():
    steering, left, right, status = inverse_differential_steering(
        0.2, 0.0, 0.0, 0.04, 0.27, 1.0, 12.0
    )
    assert steering == 0.0
    assert left == right == 5.0
    assert status == "ok"


def test_yaw_rate_produces_differential_wheel_speeds():
    _, left, right, status = inverse_differential_steering(
        0.0, 0.0, 1.0, 0.04, 0.27, 1.0, 12.0
    )
    assert left < 0.0 < right
    assert status == "ok"


def test_zero_steering_limit_allows_lateral_motion():
    steering, left, right, status = inverse_differential_steering(
        0.0, 0.1, 0.0, 0.04, 0.27, 0.0, 12.0
    )
    assert steering == pytest.approx(1.5707963267948966)
    assert left == right == pytest.approx(2.5)
    assert status == "ok"


def test_center_offset_is_restored_when_inverting_body_twist():
    delta = 0.3
    radius = 0.04
    track = 0.27
    offset = 0.15
    left_input = 1.0
    right_input = 3.0
    wheel_linear = radius * (left_input + right_input) / 2.0
    yaw_rate = radius * (right_input - left_input) / track
    vx = wheel_linear * math.cos(delta)
    vy = wheel_linear * math.sin(delta) - offset * yaw_rate

    steering, left, right, status = inverse_differential_steering(
        vx,
        vy,
        yaw_rate,
        radius,
        track,
        0.0,
        12.0,
        offset,
    )

    assert steering == pytest.approx(delta)
    assert left == pytest.approx(left_input)
    assert right == pytest.approx(right_input)
    assert status == "ok"


def test_reverse_diagonal_motion_keeps_requested_direction():
    steering, left, right, status = inverse_differential_steering(
        -0.1, 0.1, 0.0, 0.04, 0.27, 0.0, 12.0, 0.15
    )
    wheel_linear = 0.04 * (left + right) / 2.0
    reconstructed_vy = wheel_linear * math.sin(steering)
    assert wheel_linear * math.cos(steering) == pytest.approx(-0.1)
    assert reconstructed_vy == pytest.approx(0.1)
    assert status == "ok"
