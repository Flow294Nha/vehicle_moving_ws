#!/usr/bin/env python3
"""Stage 0 Live 3D->2D Height Slicer & 2-Frame Causal Tracker Node (ROS 2 Humble / Jazzy).

Zero external apt dependencies (only standard rclpy, sensor_msgs, std_msgs, numpy).
Designed for center-mounted Unitree 4D LiDAR L2 (`unilidar_sdk2` publishing `/unilidar/cloud`):
  1. Subscribes to `/unilidar/cloud` (PointCloud2), height-slices [z_min, z_max] into 360-bin
     `/scan` (LaserScan) preserving exact `header.stamp` and `frame_id`.
  2. In a separate `/scan` subscription callback (actual tracker receive callback):
     - Records exact wall-clock `slice_rx_stamp` and exact `slice_header_stamp`;
     - Learns static background ranges during the first `bg_calib_sec` (default 4.0 s, matching
       the 5 s empty-background window in Stage 0 short-bag protocol);
     - Clusters foreground residuals (`r < bg - 0.12 m`, eps = 0.40 m, min_beams = 3);
     - Runs 2-frame spatial-association multi-track confirmation (`R_gate = 0.35 + 2.5*dt`, N_c = 2)
       with azimuth-coverage awareness so half-revolution `cloud_scan_num = 18` packets on the
       opposite hemisphere do NOT falsely reset a track;
     - Publishes JSON events to `/tracker/confirm_events` (`std_msgs/msg/String`) compatible with
       `check_stage0_bag.py` strict online verification.

Usage on Jetson (Ubuntu 22.04 · ROS 2 Humble):
    source /opt/ros/humble/setup.bash
    python3 stage0_slice_and_track_node.py --z-min 0.05 --z-max 1.00 --bg-calib-sec 4.0
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import String


_PF_DTYPES: Dict[int, str] = {
    1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8",
}


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _unpack_xyz(msg: PointCloud2) -> np.ndarray:
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return np.zeros((0, 3), dtype=np.float64)
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in ("x", "y", "z")):
        return np.zeros((0, 3), dtype=np.float64)
    endian = ">" if msg.is_bigendian else "<"
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [endian + _PF_DTYPES[fields[k].datatype] for k in ("x", "y", "z")],
        "offsets": [int(fields[k].offset) for k in ("x", "y", "z")],
        "itemsize": int(msg.point_step),
    })
    arr = np.frombuffer(memoryview(msg.data), dtype=dtype, count=n_pts)
    xyz = np.column_stack((arr["x"].astype(np.float64), arr["y"].astype(np.float64), arr["z"].astype(np.float64)))
    return xyz[np.isfinite(xyz).all(axis=1)]


def _cluster_xy(pts: np.ndarray, eps: float, min_pts: int) -> List[Tuple[float, float, int]]:
    n = pts.shape[0]
    if n < min_pts:
        return []
    visited = np.zeros(n, dtype=bool)
    clusters: List[Tuple[float, float, int]] = []
    for i in range(n):
        if visited[i]:
            continue
        queue = [i]
        visited[i] = True
        members = []
        while queue:
            cur = queue.pop()
            members.append(cur)
            d = np.hypot(pts[:, 0] - pts[cur, 0], pts[:, 1] - pts[cur, 1])
            for nb in np.where((d <= eps) & (~visited))[0]:
                visited[nb] = True
                queue.append(int(nb))
        if len(members) >= min_pts:
            c = pts[members]
            clusters.append((float(np.mean(c[:, 0])), float(np.mean(c[:, 1])), len(members)))
    return clusters


@dataclass
class _Track:
    track_id: int
    x: float
    y: float
    last_rx_t: float
    n_points: int
    consecutive_frames: int
    confirmed: bool


class Stage0SliceAndTrackNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("stage0_slice_and_track_node")
        self.declare_parameter("cloud_topic", args.cloud_topic)
        self.declare_parameter("scan_topic", args.scan_topic)
        self.declare_parameter("tracker_topic", args.tracker_topic)
        self.declare_parameter("z_min", float(args.z_min))
        self.declare_parameter("z_max", float(args.z_max))
        self.declare_parameter("range_min", float(args.range_min))
        self.declare_parameter("range_max", float(args.range_max))
        self.declare_parameter("n_bins", int(args.n_bins))
        self.declare_parameter("bg_calib_sec", float(args.bg_calib_sec))
        self.declare_parameter("bg_residual_margin", float(args.bg_margin))
        self.declare_parameter("cluster_eps", float(args.eps))
        self.declare_parameter("min_beams", int(args.min_beams))
        self.declare_parameter("confirm_frames", int(args.confirm_frames))

        self.cloud_topic = str(self.get_parameter("cloud_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.tracker_topic = str(self.get_parameter("tracker_topic").value)
        self.z_min = float(self.get_parameter("z_min").value)
        self.z_max = float(self.get_parameter("z_max").value)
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)
        self.n_bins = int(self.get_parameter("n_bins").value)
        self.bg_calib_sec = float(self.get_parameter("bg_calib_sec").value)
        self.bg_margin = float(self.get_parameter("bg_residual_margin").value)
        self.cluster_eps = float(self.get_parameter("cluster_eps").value)
        self.min_beams = int(self.get_parameter("min_beams").value)
        self.confirm_frames = int(self.get_parameter("confirm_frames").value)

        self.angle_min = -math.pi
        self.angle_inc = (2.0 * math.pi) / self.n_bins
        self.angle_max = self.angle_min + (self.n_bins - 1) * self.angle_inc

        # Background calibration state (learned during initial empty-background period)
        self._bg_start_t: Optional[float] = None
        self._bg_calibrated: bool = (self.bg_calib_sec <= 0.0)
        self._bg_samples: List[List[float]] = [[] for _ in range(self.n_bins)]
        self._bg_ranges = np.full(self.n_bins, np.inf, dtype=np.float64)

        # Multi-track state
        self._next_track_id = 1
        self._tracks: List[_Track] = []
        self._cloud_count = 0
        self._scan_count = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_scan = self.create_publisher(LaserScan, self.scan_topic, qos)
        self.pub_tracker = self.create_publisher(String, self.tracker_topic, qos)
        self.sub_cloud = self.create_subscription(PointCloud2, self.cloud_topic, self._on_cloud, qos)
        self.sub_scan = self.create_subscription(LaserScan, self.scan_topic, self._on_scan, qos)

        self.get_logger().info(
            f"Stage0SliceAndTrackNode ready: {self.cloud_topic} -> {self.scan_topic} "
            f"(z=[{self.z_min:.2f}, {self.z_max:.2f}]m) -> {self.tracker_topic} "
            f"(bg_calib={self.bg_calib_sec:.1f}s, min_beams={self.min_beams}, N_c={self.confirm_frames})"
        )

    def _on_cloud(self, msg: PointCloud2) -> None:
        self._cloud_count += 1
        xyz = _unpack_xyz(msg)
        ranges = np.full(self.n_bins, np.inf, dtype=np.float32)

        if xyz.shape[0] > 0:
            z_ok = (xyz[:, 2] >= self.z_min) & (xyz[:, 2] <= self.z_max)
            pts = xyz[z_ok]
            if pts.shape[0] > 0:
                r = np.hypot(pts[:, 0], pts[:, 1])
                r_ok = (r >= self.range_min) & (r <= self.range_max)
                pts = pts[r_ok]
                r = r[r_ok]
                if r.size > 0:
                    ang = np.arctan2(pts[:, 1], pts[:, 0])
                    bins = np.floor((ang - self.angle_min) / self.angle_inc).astype(np.int32)
                    bins = np.clip(bins, 0, self.n_bins - 1)
                    # Nearest valid range per angular bin
                    np.minimum.at(ranges, bins, r.astype(np.float32))

        scan = LaserScan()
        scan.header.stamp = msg.header.stamp
        scan.header.frame_id = msg.header.frame_id or "unilidar_lidar"
        scan.angle_min = float(self.angle_min)
        scan.angle_max = float(self.angle_max)
        scan.angle_increment = float(self.angle_inc)
        scan.time_increment = 0.0
        scan.scan_time = 0.0
        scan.range_min = float(self.range_min)
        scan.range_max = float(self.range_max)
        scan.ranges = ranges.tolist()
        self.pub_scan.publish(scan)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan_count += 1
        slice_rx_t = self.get_clock().now().nanoseconds * 1e-9
        slice_hdr_t = _stamp_to_sec(msg.header.stamp)
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        n = ranges.size
        if n == 0:
            return
        angles = float(msg.angle_min) + np.arange(n, dtype=np.float64) * float(msg.angle_increment)
        valid = np.isfinite(ranges) & (ranges >= max(float(msg.range_min), 1e-3)) & (ranges <= float(msg.range_max))

        # Phase 1: Learn static background during initial empty-background seconds
        if not self._bg_calibrated:
            if self._bg_start_t is None:
                self._bg_start_t = slice_rx_t
                self.get_logger().info(f"Learning empty static background for {self.bg_calib_sec:.1f} s (keep target hidden)...")
            if n == self.n_bins:
                for idx in np.where(valid)[0]:
                    self._bg_samples[int(idx)].append(float(ranges[idx]))
            if (slice_rx_t - self._bg_start_t) >= self.bg_calib_sec:
                for i in range(self.n_bins):
                    if self._bg_samples[i]:
                        # Conservative 15th percentile so slight jitter on walls never leaks into foreground
                        self._bg_ranges[i] = float(np.percentile(self._bg_samples[i], 15))
                self._bg_calibrated = True
                n_bg = int(np.sum(np.isfinite(self._bg_ranges)))
                self.get_logger().info(f"Static background calibrated ({n_bg}/{self.n_bins} angular bins). Tracking ACTIVE.")
            return

        # Phase 2: Foreground residual extraction (r < bg_range - bg_margin)
        if n == self.n_bins:
            bg_ref = self._bg_ranges
        else:
            bg_ref = np.full(n, np.inf, dtype=np.float64)

        fg_mask = valid & (ranges < (bg_ref - self.bg_margin))
        fg_r = ranges[fg_mask]
        fg_a = angles[fg_mask]
        fg_xy = np.column_stack((fg_r * np.cos(fg_a), fg_r * np.sin(fg_a))) if fg_r.size > 0 else np.zeros((0, 2))
        clusters = _cluster_xy(fg_xy, eps=self.cluster_eps, min_pts=self.min_beams)

        # Azimuth bins that had ANY valid return in this packet (detects half-rev cloud_scan_num=18 coverage!)
        covered_angles = angles[valid]

        def _azimuth_covered(tx: float, ty: float) -> bool:
            if covered_angles.size == 0:
                return False
            ta = math.atan2(ty, tx)
            diff = np.abs(np.arctan2(np.sin(covered_angles - ta), np.cos(covered_angles - ta)))
            return bool(np.min(diff) <= math.radians(18.0))

        # Associate clusters to existing tracks (nearest neighbor within R_gate = 0.35 + 2.5*dt)
        matched_tracks = set()
        matched_clusters = set()
        updated_tracks: List[_Track] = []

        for ti, trk in enumerate(self._tracks):
            dt = max(slice_rx_t - trk.last_rx_t, 0.0)
            r_gate = 0.35 + 2.5 * dt
            best_ci = -1
            best_d = r_gate
            for ci, (cx, cy, cn) in enumerate(clusters):
                if ci in matched_clusters:
                    continue
                d = math.hypot(cx - trk.x, cy - trk.y)
                if d <= best_d:
                    best_d = d
                    best_ci = ci
            if best_ci >= 0:
                cx, cy, cn = clusters[best_ci]
                matched_tracks.add(ti)
                matched_clusters.add(best_ci)
                streak = trk.consecutive_frames + 1
                updated_tracks.append(
                    _Track(
                        track_id=trk.track_id,
                        x=cx,
                        y=cy,
                        last_rx_t=slice_rx_t,
                        n_points=cn,
                        consecutive_frames=streak,
                        confirmed=(streak >= self.confirm_frames),
                    )
                )
            else:
                # If this packet only scanned the OPPOSITE hemisphere (half-rev cloud_scan_num=18)
                # and track is still fresh (< 0.45 s), preserve it without resetting!
                if (not _azimuth_covered(trk.x, trk.y)) and (dt <= 0.45):
                    updated_tracks.append(trk)
                # Otherwise track was missed on a covering sweep (or timed out) -> drop (reset streak)

        # Spawn new tentative tracks for unmatched clusters
        for ci, (cx, cy, cn) in enumerate(clusters):
            if ci in matched_clusters:
                continue
            tid = self._next_track_id
            self._next_track_id += 1
            updated_tracks.append(
                _Track(
                    track_id=tid,
                    x=cx,
                    y=cy,
                    last_rx_t=slice_rx_t,
                    n_points=cn,
                    consecutive_frames=1,
                    confirmed=(1 >= self.confirm_frames),
                )
            )

        self._tracks = updated_tracks
        pub_t = self.get_clock().now().nanoseconds * 1e-9

        if self._tracks:
            payload = {
                "stamp": round(pub_t, 6),
                "slice_rx_stamp": round(slice_rx_t, 6),
                "slice_header_stamp": round(slice_hdr_t, 6),
                "frame_id": msg.header.frame_id or "unilidar_lidar",
                "bg_calibrated": True,
                "tracks": [
                    {
                        "track_id": str(t.track_id),
                        "event": "confirmed" if t.confirmed else "tentative",
                        "confirmed": bool(t.confirmed),
                        "x": round(t.x, 4),
                        "y": round(t.y, 4),
                        "n_points": int(t.n_points),
                        "consecutive_frames": int(t.consecutive_frames),
                    }
                    for t in self._tracks
                ],
            }
            self.pub_tracker.publish(String(data=json.dumps(payload)))


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Stage 0 Live 3D->2D Slicer & 2-Frame Tracker Node")
    p.add_argument("--cloud-topic", default="/unilidar/cloud")
    p.add_argument("--scan-topic", default="/scan")
    p.add_argument("--tracker-topic", default="/tracker/confirm_events")
    p.add_argument("--z-min", type=float, default=0.05)
    p.add_argument("--z-max", type=float, default=1.00)
    p.add_argument("--range-min", type=float, default=0.05)
    p.add_argument("--range-max", type=float, default=15.0)
    p.add_argument("--n-bins", type=int, default=360)
    p.add_argument("--bg-calib-sec", type=float, default=4.0, help="Initial empty-background learning seconds (0 to disable)")
    p.add_argument("--bg-margin", type=float, default=0.12)
    p.add_argument("--eps", type=float, default=0.40)
    p.add_argument("--min-beams", type=int, default=3)
    p.add_argument("--confirm-frames", type=int, default=2)
    return p


def main() -> int:
    args, ros_args = build_parser().parse_known_args()
    rclpy.init(args=ros_args)
    node = Stage0SliceAndTrackNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
