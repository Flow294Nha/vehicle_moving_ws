"""Pure conversion helpers for the NMPC ROS 2 interface boundary."""

import math


def plus_seconds(stamp, seconds):
    """Return a new builtin_interfaces/Time advanced by ``seconds``."""
    if not math.isfinite(seconds) or seconds < 0.0:
        raise ValueError("seconds must be finite and non-negative")
    total_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    total_ns += int(round(seconds * 1_000_000_000))
    result = type(stamp)()
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


def stamp_seconds(stamp):
    """Convert a builtin_interfaces/Time-like object to seconds."""
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def yaw_from_quaternion(quaternion):
    """Extract planar yaw from a quaternion."""
    siny_cosp = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy_cosp = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny_cosp, cosy_cosp)


def actuator_to_body_motion(
    left_wheel_rad_s,
    right_wheel_rad_s,
    wheel_radius_m,
    wheel_track_m,
    steering_angle_rad=0.0,
    steering_center_offset_m=0.0,
):
    """Map NMPC wheel commands to the shared MotionCommand body twist.

    The steering-rate component is preserved separately by NmpcSimNode through
    MotionCommand.steering_angle_target. This helper converts only the wheel
    velocities and current wheel-group orientation into the body twist.
    """
    values = (
        float(left_wheel_rad_s),
        float(right_wheel_rad_s),
        float(wheel_radius_m),
        float(wheel_track_m),
        float(steering_angle_rad),
        float(steering_center_offset_m),
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("wheel command and chassis parameters must be finite")
    left, right, radius, track, steering_angle, steering_offset = values
    if radius <= 0.0 or track <= 0.0:
        raise ValueError("wheel radius and track must be positive")

    wheel_linear = radius * (right + left) / 2.0
    wz = radius * (right - left) / track
    vx = wheel_linear * math.cos(steering_angle)
    vy = wheel_linear * math.sin(steering_angle) - steering_offset * wz
    return vx, vy, wz
