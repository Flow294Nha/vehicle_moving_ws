"""Pure execution-mode selection helpers."""

import math


VALID_EXECUTION_MODES = ("sim_only", "real_only", "shadow")
VALID_FEEDBACK_SOURCES = ("sim", "real")
VALID_CONTROLLERS = ("dwb", "nmpc")


def command_targets(mode):
    """Return the driver branches that receive WheelCommand."""
    if mode == "sim_only":
        return ("sim",)
    if mode == "real_only":
        return ("real",)
    if mode == "shadow":
        return ("sim", "real")
    raise ValueError(f"Unsupported execution mode: {mode}")


def feedback_source_is_valid(mode, active_source):
    """Validate that the selected feedback source is unambiguous and allowed."""
    if active_source not in VALID_FEEDBACK_SOURCES:
        return False
    allowed_sources = {
        "sim_only": ("sim",),
        "real_only": ("real",),
        "shadow": ("sim", "real"),
    }
    return active_source in allowed_sources.get(mode, ())


def inverse_differential_steering(
    vx,
    vy,
    wz,
    wheel_radius,
    wheel_track,
    steering_limit,
    max_wheel_velocity,
    steering_center_offset=0.0,
):
    """Return steering and wheel speeds for a forward-offset wheel pair.

    The incoming twist is defined at the AGV geometric center. The steering
    center is ``steering_center_offset`` ahead of that point, so its lateral
    velocity is ``vy + offset * wz``.
    """
    group_vy = vy + steering_center_offset * wz
    if abs(group_vy) <= 1e-9:
        requested_steering = 0.0
        group_forward = vx
    elif vx < 0.0:
        requested_steering = math.atan2(-group_vy, -vx)
        group_forward = -math.hypot(vx, group_vy)
    else:
        requested_steering = math.atan2(group_vy, vx)
        group_forward = math.hypot(vx, group_vy)
    if steering_limit > 0.0:
        steering = max(-steering_limit, min(steering_limit, requested_steering))
    else:
        steering = requested_steering
    limited = (
        steering_limit > 0.0
        and not math.isclose(steering, requested_steering, abs_tol=1e-9)
    )
    if limited:
        return steering, 0.0, 0.0, "unreachable"

    differential = wz * wheel_track / 2.0
    left = (group_forward - differential) / wheel_radius
    right = (group_forward + differential) / wheel_radius
    for value in (left, right):
        if abs(value) > max_wheel_velocity:
            limited = True
    left = max(-max_wheel_velocity, min(max_wheel_velocity, left))
    right = max(-max_wheel_velocity, min(max_wheel_velocity, right))
    return steering, left, right, "limited" if limited else "ok"
