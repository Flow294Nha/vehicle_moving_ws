import math

import pytest

from agv_perimeter_nmpc.geometry import compute_candidate
from agv_perimeter_nmpc.planner import plan_path


def test_front_and_rear_are_symmetric_and_clear():
    kwargs = dict(
        vehicle_x=-0.888,
        vehicle_y=0.0,
        vehicle_yaw=0.0,
        vehicle_length=4.676,
        vehicle_width=1.848,
        agv_length=1.50,
        agv_width=1.28,
        staging_gap=0.80,
    )
    front = compute_candidate("front", **kwargs)
    rear = compute_candidate("rear", **kwargs)
    assert front.x == pytest.approx(3.0)
    assert rear.x == pytest.approx(-4.776)
    assert front.y == pytest.approx(0.0)
    assert rear.y == pytest.approx(0.0)
    assert front.footprint_clear
    assert rear.footprint_clear
    assert front.future_entry_requires_reverse
    assert not rear.future_entry_requires_reverse


def test_rotated_vehicle_uses_same_heading():
    candidate = compute_candidate(
        "front",
        vehicle_x=0.0,
        vehicle_y=0.0,
        vehicle_yaw=math.pi / 2.0,
        vehicle_length=4.0,
        vehicle_width=2.0,
        agv_length=1.0,
        agv_width=1.0,
        staging_gap=0.5,
    )
    assert candidate.x == pytest.approx(0.0, abs=1e-9)
    assert candidate.y == pytest.approx(3.0)
    assert candidate.yaw == pytest.approx(math.pi / 2.0)
    assert candidate.footprint_clear


def test_classic_planner_routes_around_vehicle_for_rear_goal():
    profile = {
        "vehicle": {
            "x": -0.888,
            "y": 0.0,
            "yaw": 0.0,
            "length": 4.676,
            "width": 1.848,
        },
        "agv": {"length": 1.50, "width": 1.28},
        "staging_gap": 0.80,
    }
    front = plan_path(profile, (4.252576, 7.207205), (3.0, 0.0), clearance=0.80)
    rear = plan_path(profile, (4.252576, 7.207205), (-4.776, 0.0), clearance=0.80)
    assert front.path[-1] == pytest.approx((3.0, 0.0))
    assert rear.path[-1] == pytest.approx((-4.776, 0.0))
    assert len(rear.path) >= 3
    assert rear.as_dict()["path_length_m"] > front.as_dict()["path_length_m"]
