import math

import numpy as np

from agv_wheel_perception.detector_core import (
    AxleTargetTracker,
    DetectorConfig,
    LidarMounting,
    detect_tire_circles_in_body,
)


def _raycast_circles(
    angles: np.ndarray,
    circles_sensor: list[tuple[float, float, float]],
    max_range: float = 8.0,
) -> np.ndarray:
    """Exact 2D ray-circle intersection in sensor frame for deterministic unit tests."""
    ranges = np.full(len(angles), np.inf, dtype=float)
    dx = np.cos(angles)
    dy = np.sin(angles)
    for cx, cy, r in circles_sensor:
        # |t * d - c|^2 = r^2  =>  t^2 - 2 (d.c) t + (|c|^2 - r^2) = 0
        b = dx * cx + dy * cy
        c_val = cx * cx + cy * cy - r * r
        disc = b * b - c_val
        hit = disc >= 0.0
        if not np.any(hit):
            continue
        t = b[hit] - np.sqrt(disc[hit])
        valid = (t > 0.05) & (t < max_range)
        idx = np.where(hit)[0][valid]
        ranges[idx] = np.minimum(ranges[idx], t[valid])
    return ranges


def test_detect_two_tires_and_pair_in_odom():
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    # Vehicle front axle centered at (2.2, 0.15) in base_link, heading 0.12 rad, track 1.60 m, tire r=0.19 m
    mx_true, my_true, psi_true = 2.20, 0.15, 0.12
    half_track = 0.80
    r_true = 0.19
    # Left wheel is along +normal (-sin(psi), cos(psi)), right wheel along -normal
    lx = mx_true - half_track * math.sin(psi_true)
    ly = my_true + half_track * math.cos(psi_true)
    rx = mx_true + half_track * math.sin(psi_true)
    ry = my_true - half_track * math.cos(psi_true)

    ranges = _raycast_circles(angles, [(lx, ly, r_true), (rx, ry, r_true)])
    lidar = LidarMounting(x_lidar_m=0.0, y_lidar_m=0.0, yaw_lidar_rad=0.0)
    cfg = DetectorConfig(confirm_frames=3)
    wheels = detect_tire_circles_in_body(ranges, angles, lidar, cfg)
    assert len(wheels) == 2

    tracker = AxleTargetTracker(lidar=lidar, cfg=cfg, axle_index=0)
    odom_pose = (1.5, -0.8, 0.45)
    info = {}
    for _ in range(4):
        info = tracker.update(ranges, angles, odom_pose=odom_pose)

    assert info['pair_found'] is True
    assert info['locked'] is True
    assert info['confirmed'] is True
    assert abs(info['track_width_m'] - 1.60) < 0.03
    assert len(info['wheels_b']) == 2
    assert [w.lateral_index for w in info['wheels_b']] == [-1, 1]

    # Verify odom-frame target pose accuracy
    ox, oy, oyaw = odom_pose
    c, s = math.cos(oyaw), math.sin(oyaw)
    exp_mx_o = ox + c * mx_true - s * my_true
    exp_my_o = oy + s * mx_true + c * my_true
    exp_psi_o = math.atan2(math.sin(oyaw + psi_true), math.cos(oyaw + psi_true))
    got_mx_o, got_my_o, got_psi_o = info['target_odom']
    assert math.hypot(got_mx_o - exp_mx_o, got_my_o - exp_my_o) < 0.02
    ang_err = abs(math.atan2(math.sin(got_psi_o - exp_psi_o), math.cos(got_psi_o - exp_psi_o)))
    assert ang_err < math.radians(2.0)


def test_lidar_mounting_offset_and_reset():
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    lidar = LidarMounting(x_lidar_m=0.60, y_lidar_m=-0.05, yaw_lidar_rad=0.10)
    cfg = DetectorConfig(confirm_frames=2)

    # Target wheels in base_link: (2.60, +0.75) and (2.60, -0.85) -> midpoint (2.60, -0.05), track 1.60 m
    wheels_b = [(2.60, 0.75, 0.19), (2.60, -0.85, 0.19)]
    c, s = math.cos(-lidar.yaw_lidar_rad), math.sin(-lidar.yaw_lidar_rad)
    circles_sensor = []
    for bx, by, r in wheels_b:
        dx, dy = bx - lidar.x_lidar_m, by - lidar.y_lidar_m
        circles_sensor.append((c * dx - s * dy, s * dx + c * dy, r))

    ranges = _raycast_circles(angles, circles_sensor)
    tracker = AxleTargetTracker(lidar=lidar, cfg=cfg)
    info = tracker.update(ranges, angles, odom_pose=(0.0, 0.0, 0.0))
    assert info['pair_found'] is True
    mx, my, psi = info['target_odom']
    assert math.hypot(mx - 2.60, my - (-0.05)) < 0.02
    assert abs(psi) < math.radians(2.0)

    tracker.reset()
    assert tracker.locked is False
    assert tracker.confirmed is False


def test_empty_scan_returns_no_detections():
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    ranges = np.full(len(angles), np.inf, dtype=float)
    tracker = AxleTargetTracker(LidarMounting(), DetectorConfig())
    info = tracker.update(ranges, angles, odom_pose=(0.0, 0.0, 0.0))
    assert info['pair_found'] is False
    assert info['num_circles'] == 0
    assert info['target_odom'] is None


def test_self_footprint_filter_rejects_own_chassis_and_keeps_external_tires():
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    # Include fake self-hits on the AGV's own servo housing (0.30, 0.0) and rear corner (-0.65, 0.50)
    # alongside two unoccluded external front tires at (2.20, +0.80) and (2.20, -0.80).
    circles = [
        (0.30, 0.0, 0.05),
        (-0.65, 0.50, 0.12),
        (2.20, 0.80, 0.19),
        (2.20, -0.80, 0.19),
    ]
    ranges = _raycast_circles(angles, circles)
    lidar = LidarMounting(
        range_min_m=0.10,
        enable_self_filter=True,
        self_filter_half_length_m=0.80,
        self_filter_half_width_m=0.70,
    )
    wheels = detect_tire_circles_in_body(ranges, angles, lidar, DetectorConfig())
    assert len(wheels) == 2
    assert all(w.cx_b > 1.5 for w in wheels)
