"""Pure-Python 2D LiDAR tire-circle fitting and static axle midpoint/heading tracker.

Transforms raw LiDAR returns from sensor frame into REP-103 `base_link` (x forward, y left, z up),
fits tire cross-section circles via bounded soft-L1 nonlinear least squares, pairs left/right tires
belonging to the target axle, and maintains an odom-frame EMA-filtered static target pose.
"""
from dataclasses import dataclass
import math
from typing import Optional

import numpy as np
from scipy.optimize import least_squares


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class LidarMounting:
    x_lidar_m: float = 0.0
    y_lidar_m: float = 0.0
    yaw_lidar_rad: float = 0.0
    range_min_m: float = 0.12
    range_max_m: float = 5.50
    enable_self_filter: bool = True
    self_filter_half_length_m: float = 0.80
    self_filter_half_width_m: float = 0.70


@dataclass(frozen=True)
class DetectorConfig:
    cluster_gap_m: float = 0.12
    min_cluster_points: int = 6
    max_cluster_span_m: float = 0.65
    tire_scan_radius_m: float = 0.19
    radius_min_m: float = 0.10
    radius_max_m: float = 0.36
    radius_prior_weight: float = 0.25
    fit_rms_max_m: float = 0.025
    track_min_m: float = 1.30
    track_max_m: float = 1.90
    max_entry_yaw_rad: float = 0.85
    odom_gate_m: float = 0.40
    confirm_frames: int = 4
    odom_filter_alpha: float = 0.30


@dataclass(frozen=True)
class DetectedWheel:
    cx_b: float
    cy_b: float
    radius_m: float
    rms_m: float
    lateral_index: int = 0   # -1 left, +1 right, 0 unpaired
    axle_index: int = 0      # 0 front, 1 rear


def cluster_scan_points(points_b: np.ndarray, gap_m: float, min_pts: int) -> list[np.ndarray]:
    """Split ordered 2D scan points into Euclidean clusters, handling 360-deg wrap-around."""
    if len(points_b) < min_pts:
        return []
    diffs = np.linalg.norm(np.diff(points_b, axis=0), axis=1)
    splits = np.where(diffs > gap_m)[0] + 1
    clusters = [c for c in np.split(points_b, splits) if len(c) > 0]
    if len(clusters) > 1:
        wrap_dist = float(np.linalg.norm(clusters[0][0] - clusters[-1][-1]))
        if wrap_dist <= gap_m:
            clusters[0] = np.vstack([clusters[-1], clusters[0]])
            clusters.pop()
    return [c for c in clusters if len(c) >= min_pts]


def fit_tire_circle(
    pts_b: np.ndarray,
    lidar_origin_b: np.ndarray,
    r_nominal: float,
    r_min: float,
    r_max: float,
    prior_weight: float,
    rms_max: float,
) -> Optional[tuple[float, float, float, float]]:
    """Fit a convex tire cross-section circle (cx, cy, r, rms) to a single cluster in base_link."""
    span = float(np.linalg.norm(pts_b[-1] - pts_b[0]))
    bbox_diag = float(np.hypot(*(pts_b.max(axis=0) - pts_b.min(axis=0))))
    if max(span, bbox_diag) < 0.06:
        return None

    mean_pt = pts_b.mean(axis=0)
    ray_dir = mean_pt - lidar_origin_b
    ray_norm = float(np.linalg.norm(ray_dir))
    if ray_norm < 1e-4:
        return None
    ray_dir = ray_dir / ray_norm
    init = np.array(
        [
            mean_pt[0] + r_nominal * ray_dir[0],
            mean_pt[1] + r_nominal * ray_dir[1],
            r_nominal,
        ],
        dtype=float,
    )

    x_pts = pts_b[:, 0]
    y_pts = pts_b[:, 1]

    def residual(params):
        cx, cy, r = params
        radial = np.hypot(x_pts - cx, y_pts - cy) - r
        if prior_weight > 0.0:
            return np.append(radial, prior_weight * (r - r_nominal))
        return radial

    sol = least_squares(
        residual,
        init,
        bounds=([-np.inf, -np.inf, r_min], [np.inf, np.inf, r_max]),
        loss='soft_l1',
        f_scale=0.015,
        max_nfev=60,
    )
    if not sol.success:
        return None
    cx, cy, r = map(float, sol.x)
    # Reject concave/inverted fits whose center lies in front of the visible arc
    if float(np.dot(np.array([cx, cy]) - mean_pt, ray_dir)) <= 0.02:
        return None
    point_res = np.hypot(x_pts - cx, y_pts - cy) - r
    rms = float(np.sqrt(np.mean(point_res * point_res)))
    if rms > rms_max:
        return None
    return cx, cy, r, rms


def detect_tire_circles_in_body(
    ranges: np.ndarray,
    angles: np.ndarray,
    lidar: LidarMounting,
    cfg: DetectorConfig,
) -> list[DetectedWheel]:
    """Detect all candidate tire circles in REP-103 base_link."""
    valid = np.isfinite(ranges) & (ranges > lidar.range_min_m) & (ranges < lidar.range_max_m)
    if not np.any(valid):
        return []

    rv = ranges[valid]
    av = angles[valid] + lidar.yaw_lidar_rad
    pts_b = np.column_stack([
        lidar.x_lidar_m + rv * np.cos(av),
        lidar.y_lidar_m + rv * np.sin(av),
    ])
    if lidar.enable_self_filter:
        outside_body = (
            (np.abs(pts_b[:, 0]) > lidar.self_filter_half_length_m)
            | (np.abs(pts_b[:, 1]) > lidar.self_filter_half_width_m)
        )
        pts_b = pts_b[outside_body]
        if len(pts_b) < cfg.min_cluster_points:
            return []

    clusters = cluster_scan_points(pts_b, cfg.cluster_gap_m, cfg.min_cluster_points)
    lidar_origin_b = np.array([lidar.x_lidar_m, lidar.y_lidar_m], dtype=float)
    wheels: list[DetectedWheel] = []
    for cl in clusters:
        bbox = cl.max(axis=0) - cl.min(axis=0)
        if float(np.hypot(bbox[0], bbox[1])) > cfg.max_cluster_span_m:
            continue
        fitted = fit_tire_circle(
            cl,
            lidar_origin_b=lidar_origin_b,
            r_nominal=cfg.tire_scan_radius_m,
            r_min=cfg.radius_min_m,
            r_max=cfg.radius_max_m,
            prior_weight=cfg.radius_prior_weight,
            rms_max=cfg.fit_rms_max_m,
        )
        if fitted is not None:
            wheels.append(DetectedWheel(fitted[0], fitted[1], fitted[2], fitted[3]))
    return wheels


class AxleTargetTracker:
    """Pairs detected left/right tires and maintains an odom-locked EMA-filtered axle target."""

    def __init__(self, lidar: LidarMounting, cfg: DetectorConfig, axle_index: int = 0):
        self.lidar = lidar
        self.cfg = cfg
        self.axle_index = int(axle_index)
        self.locked = False
        self.confirm_count = 0
        self.filt_mx_o = 0.0
        self.filt_my_o = 0.0
        self.filt_psi_o = 0.0
        self.last_track_width_m = 0.0
        self.last_fit_rms_m = 0.0
        self.last_paired_wheels_b: list[DetectedWheel] = []

    @property
    def confirmed(self) -> bool:
        return self.locked and self.confirm_count >= self.cfg.confirm_frames

    def reset(self):
        self.locked = False
        self.confirm_count = 0
        self.filt_mx_o = 0.0
        self.filt_my_o = 0.0
        self.filt_psi_o = 0.0
        self.last_track_width_m = 0.0
        self.last_fit_rms_m = 0.0
        self.last_paired_wheels_b = []

    @staticmethod
    def body_to_odom(bx: float, by: float, odom_pose: tuple[float, float, float]) -> tuple[float, float]:
        ox, oy, oyaw = odom_pose
        c, s = math.cos(oyaw), math.sin(oyaw)
        return ox + c * bx - s * by, oy + s * bx + c * by

    def update(
        self,
        ranges: np.ndarray,
        angles: np.ndarray,
        odom_pose: Optional[tuple[float, float, float]] = None,
    ) -> dict:
        wheels = detect_tire_circles_in_body(ranges, angles, self.lidar, self.cfg)
        ox, oy, oyaw = odom_pose if odom_pose is not None else (0.0, 0.0, 0.0)

        candidates = []
        for i in range(len(wheels)):
            for j in range(i + 1, len(wheels)):
                w1, w2 = wheels[i], wheels[j]
                dist = math.hypot(w2.cx_b - w1.cx_b, w2.cy_b - w1.cy_b)
                if not (self.cfg.track_min_m <= dist <= self.cfg.track_max_m):
                    continue
                mx_b = 0.5 * (w1.cx_b + w2.cx_b)
                my_b = 0.5 * (w1.cy_b + w2.cy_b)
                ax = (w2.cx_b - w1.cx_b) / dist
                ay = (w2.cy_b - w1.cy_b) / dist
                nx, ny = -ay, ax
                if nx < 0.0:
                    nx, ny = -nx, -ny
                psi_b = math.atan2(ny, nx)
                mx_o, my_o = self.body_to_odom(mx_b, my_b, (ox, oy, oyaw))
                psi_o = wrap_angle(oyaw + psi_b)
                candidates.append((w1, w2, mx_b, my_b, psi_b, mx_o, my_o, psi_o, dist, max(w1.rms_m, w2.rms_m)))

        chosen = None
        if candidates:
            if not self.locked or odom_pose is None:
                valid_entry = [c for c in candidates if abs(c[4]) <= self.cfg.max_entry_yaw_rad]
                if valid_entry:
                    chosen = min(valid_entry, key=lambda c: math.hypot(c[2], c[3]))
            else:
                gated = [
                    c for c in candidates
                    if math.hypot(c[5] - self.filt_mx_o, c[6] - self.filt_my_o) <= self.cfg.odom_gate_m
                ]
                if gated:
                    chosen = min(
                        gated,
                        key=lambda c: math.hypot(c[5] - self.filt_mx_o, c[6] - self.filt_my_o),
                    )

        paired_wheels_b: list[DetectedWheel] = []
        if chosen is not None:
            w1, w2, _, _, psi_b, mx_o, my_o, psi_o, dist, rms = chosen
            # Assign left (-1) vs right (+1) relative to target axle forward heading psi_b (REP-103: +y is left)
            c_p, s_p = math.cos(psi_b), math.sin(psi_b)
            lat1 = -s_p * (w1.cx_b - 0.5 * (w1.cx_b + w2.cx_b)) + c_p * (w1.cy_b - 0.5 * (w1.cy_b + w2.cy_b))
            if lat1 >= 0.0:
                left_w, right_w = w1, w2
            else:
                left_w, right_w = w2, w1
            paired_wheels_b = [
                DetectedWheel(left_w.cx_b, left_w.cy_b, left_w.radius_m, left_w.rms_m, lateral_index=-1, axle_index=self.axle_index),
                DetectedWheel(right_w.cx_b, right_w.cy_b, right_w.radius_m, right_w.rms_m, lateral_index=1, axle_index=self.axle_index),
            ]
            if odom_pose is not None:
                alpha = self.cfg.odom_filter_alpha
                if not self.locked:
                    self.filt_mx_o = mx_o
                    self.filt_my_o = my_o
                    self.filt_psi_o = psi_o
                    self.locked = True
                    self.confirm_count = 1
                else:
                    dpsi = wrap_angle(psi_o - self.filt_psi_o)
                    if abs(dpsi) > 0.5 * math.pi:
                        psi_o = wrap_angle(psi_o + math.pi)
                        dpsi = wrap_angle(psi_o - self.filt_psi_o)
                    self.filt_mx_o = (1.0 - alpha) * self.filt_mx_o + alpha * mx_o
                    self.filt_my_o = (1.0 - alpha) * self.filt_my_o + alpha * my_o
                    self.filt_psi_o = wrap_angle(self.filt_psi_o + alpha * dpsi)
                    self.confirm_count += 1
            self.last_track_width_m = dist
            self.last_fit_rms_m = rms
            self.last_paired_wheels_b = paired_wheels_b
        else:
            self.last_paired_wheels_b = wheels

        return {
            'locked': self.locked,
            'confirmed': self.confirmed,
            'confirm_count': self.confirm_count,
            'num_circles': len(wheels),
            'pair_found': chosen is not None,
            'wheels_b': paired_wheels_b if paired_wheels_b else wheels,
            'target_odom': (self.filt_mx_o, self.filt_my_o, self.filt_psi_o) if self.locked else None,
            'track_width_m': self.last_track_width_m,
            'fit_rms_m': self.last_fit_rms_m,
        }
