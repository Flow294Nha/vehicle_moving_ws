"""math_utils 单元测试。

Windows 上直接跑（不需要 ROS）：
    python -m pytest ros2_ws/src/robot_utils/test -q
"""
import math

import pytest

from robot_utils.math_utils import (
    clamp,
    normalize_to_range,
    quaternion_from_yaw,
    wrap_to_pi,
    yaw_from_quaternion,
)


def test_clamp_basic():
    assert clamp(5.0, 0.0, 1.0) == 1.0
    assert clamp(-5.0, 0.0, 1.0) == 0.0
    assert clamp(0.5, 0.0, 1.0) == 0.5


def test_clamp_rejects_inverted_range():
    with pytest.raises(ValueError):
        clamp(1.0, 2.0, 0.0)


@pytest.mark.parametrize(
    "angle, expected",
    [
        (0.0, 0.0),
        (math.pi, math.pi),
        (-math.pi, math.pi),
        (3.0 * math.pi, math.pi),
        (-3.0 * math.pi, math.pi),
        (2.0 * math.pi + 0.1, 0.1),
    ],
)
def test_wrap_to_pi(angle, expected):
    assert wrap_to_pi(angle) == pytest.approx(expected, abs=1e-9)


def test_wrap_to_pi_stays_in_range():
    for i in range(-1000, 1001):
        angle = i * 0.37
        wrapped = wrap_to_pi(angle)
        assert -math.pi < wrapped <= math.pi


def test_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 2.9):
        x, y, z, w = quaternion_from_yaw(yaw)
        assert yaw_from_quaternion(x, y, z, w) == pytest.approx(yaw, abs=1e-9)


def test_normalize_to_range():
    assert normalize_to_range(9.0, 9.0, 12.6) == 0.0
    assert normalize_to_range(12.6, 9.0, 12.6) == 1.0
    assert normalize_to_range(10.8, 9.0, 12.6) == pytest.approx(0.5)
    assert normalize_to_range(20.0, 9.0, 12.6) == 1.0  # 超上界被夹住
