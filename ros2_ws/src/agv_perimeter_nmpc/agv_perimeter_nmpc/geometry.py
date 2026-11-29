"""Planar exterior staging geometry ported from the Jazzy handoff."""

from dataclasses import dataclass
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rectangle(x, y, yaw, length, width):
    values = (x, y, yaw, length, width)
    if not all(math.isfinite(value) for value in values) or length <= 0.0 or width <= 0.0:
        raise ValueError("Finite pose and positive rectangle dimensions required")
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return [
        (
            x + cosine * longitudinal - sine * lateral,
            y + sine * longitudinal + cosine * lateral,
        )
        for longitudinal, lateral in (
            (-length / 2.0, -width / 2.0),
            (length / 2.0, -width / 2.0),
            (length / 2.0, width / 2.0),
            (-length / 2.0, width / 2.0),
        )
    ]


def overlap(first, second):
    for polygon in (first, second):
        for start, end in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (start[1] - end[1], end[0] - start[0])
            first_projection = [x * axis[0] + y * axis[1] for x, y in first]
            second_projection = [x * axis[0] + y * axis[1] for x, y in second]
            if max(first_projection) < min(second_projection) - 1e-10:
                return False
            if max(second_projection) < min(first_projection) - 1e-10:
                return False
    return True


@dataclass(frozen=True)
class StagingCandidate:
    side: str
    x: float
    y: float
    yaw: float
    future_entry_requires_reverse: bool
    footprint_clear: bool

    def as_dict(self):
        return {
            "side": self.side,
            "x": self.x,
            "y": self.y,
            "yaw": self.yaw,
            "future_entry_requires_reverse": self.future_entry_requires_reverse,
            "footprint_clear": self.footprint_clear,
        }


def compute_candidate(
    side,
    vehicle_x,
    vehicle_y,
    vehicle_yaw,
    vehicle_length,
    vehicle_width,
    agv_length,
    agv_width,
    staging_gap,
):
    if side not in ("front", "rear"):
        raise ValueError("side must be front or rear")
    numeric = (
        vehicle_x,
        vehicle_y,
        vehicle_yaw,
        vehicle_length,
        vehicle_width,
        agv_length,
        agv_width,
        staging_gap,
    )
    if not all(math.isfinite(value) for value in numeric):
        raise ValueError("All staging geometry values must be finite")
    if min(vehicle_length, vehicle_width, agv_length, agv_width) <= 0.0:
        raise ValueError("Vehicle and AGV dimensions must be positive")
    if staging_gap <= 0.0:
        raise ValueError("staging_gap must be positive")

    sign = 1.0 if side == "front" else -1.0
    offset = vehicle_length / 2.0 + agv_length / 2.0 + staging_gap
    x = vehicle_x + sign * offset * math.cos(vehicle_yaw)
    y = vehicle_y + sign * offset * math.sin(vehicle_yaw)
    yaw = wrap(vehicle_yaw)
    agv_polygon = rectangle(x, y, yaw, agv_length, agv_width)
    vehicle_polygon = rectangle(
        vehicle_x, vehicle_y, vehicle_yaw, vehicle_length, vehicle_width
    )
    return StagingCandidate(
        side=side,
        x=x,
        y=y,
        yaw=yaw,
        future_entry_requires_reverse=side == "front",
        footprint_clear=not overlap(agv_polygon, vehicle_polygon),
    )
