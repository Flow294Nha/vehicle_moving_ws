#!/usr/bin/env python3
"""Stage 0 Offline Short-Bag Inspector & Bench Analyzer for Center-Mounted Unitree 4D LiDAR L2.

Strictly read-only on bags and existing repo files. Verifies:
1. Bag topics, PointCloud2 per-point `time` & `ring` fields, TF presence, and system-clock alignment.
2. True per-azimuth revisit period T_revisit measured directly from per-point timestamps
   (does NOT assume 5.55 Hz or half-revolution packaging).
3. Per-mark emergence chain on ONE common timebase:
      target mark -> earliest raw 3D point -> slice retention -> online tracker confirmation
   Explicitly preserves and flags:
      - RAW_VISIBLE_SLICE_DROPPED
      - SLICE_VISIBLE_NEVER_CONFIRMED
   Strictly distinguishes online tracker confirmation from optional OFFLINE_REPLAY_ONLY confirmation.
4. Strictly separates `farthest detected mark` from `continuous sightline s_clear_real`
   (stopping at the first occluded/unretained/unconfirmed gap from the conflict-zone entry outward).
5. Reference-backed self-occlusion polar map: NEVER labels an empty azimuth sector as chassis-occluded
   unless a known reference wall/target was confirmed present in that azimuth sector.

Run inside WSL Ubuntu-24.04 with ROS 2 Jazzy sourced:
    source /opt/ros/jazzy/setup.bash
    python3 check_stage0_bag.py --bag <bag_dir> --marks-csv <marks.csv> --meta-yaml <meta.yaml> --out-dir <out_dir>
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    sys.stderr.write(
        "ERROR: ROS 2 Python packages (rosbag2_py / rclpy / rosidl_runtime_py) not found.\n"
        "Please run inside WSL Ubuntu-24.04 after: source /opt/ros/jazzy/setup.bash\n"
        f"Details: {exc}\n"
    )
    sys.exit(2)


# ROS 2 sensor_msgs/msg/PointField datatype -> numpy dtype
_PF_DTYPES: Dict[int, str] = {
    1: "i1",  # INT8
    2: "u1",  # UINT8
    3: "i2",  # INT16
    4: "u2",  # UINT16
    5: "i4",  # INT32
    6: "u4",  # UINT32
    7: "f4",  # FLOAT32
    8: "f8",  # FLOAT64
}


@dataclass
class MarkSpec:
    stance_id: str
    trial_id: str
    mark_id: str
    s_cross_lane_m: float
    target_x_sensor_m: float
    target_y_sensor_m: float
    target_radius_m: float
    t_start_s: float
    t_end_s: float
    motion_mode: str = "static_step"
    notes: str = ""
    time_source: str = "csv"


@dataclass
class RawFrameSummary:
    msg_index: int
    bag_t_s: float
    header_t_s: float
    frame_id: str
    n_points: int
    points_xyz: np.ndarray        # (N, 3) float64
    point_t_abs: np.ndarray       # (N,) float64 absolute timestamp [s]
    point_ring: Optional[np.ndarray]  # (N,) int32 or None
    time_mode: str                # "relative_s" | "relative_ns" | "absolute_s" | "header_only"


@dataclass
class SliceFrameSummary:
    msg_index: int
    bag_t_s: float
    header_t_s: float
    available_t_s: float          # Rosbag receipt proxy (bag_t_s); NEVER inferred from header+scan_time
    scan_time_s: float
    frame_id: str
    msg_type: str
    points_xy: np.ndarray         # (M, 2) float64 in slice frame


@dataclass
class TrackerConfirmEvent:
    msg_index: int
    bag_t_s: float
    event_t_s: float
    source: str                   # "online_topic" | "offline_replay"
    track_id: str
    frame_id: str
    x: Optional[float]
    y: Optional[float]
    confirmed: bool
    n_points: Optional[int] = None
    consecutive_frames: Optional[int] = None
    slice_rx_stamp_s: Optional[float] = None      # Direct tracker-side slice callback receive timestamp
    slice_header_stamp_s: Optional[float] = None  # Exact header.stamp of the slice processed by tracker
    raw_payload: str = ""


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )


def _make_se3(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = _quat_to_rot(qx, qy, qz, qw)
    T[:3, 3] = [tx, ty, tz]
    return T


def _inv_se3(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4, dtype=np.float64)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


class TfGraph:
    """Lightweight offline SE(3) TF resolver built from /tf and /tf_static."""

    def __init__(self) -> None:
        # (parent, child) -> list of (t_s, T_parent_from_child)
        self.static_edges: Dict[Tuple[str, str], np.ndarray] = {}
        self.dynamic_edges: Dict[Tuple[str, str], List[Tuple[float, np.ndarray]]] = {}

    @staticmethod
    def _norm(frame: str) -> str:
        return frame.strip().lstrip("/")

    def add_transform(self, tr: Any, is_static: bool) -> None:
        parent = self._norm(tr.header.frame_id)
        child = self._norm(tr.child_frame_id)
        t_s = stamp_to_sec(tr.header.stamp)
        T = _make_se3(
            float(tr.transform.translation.x),
            float(tr.transform.translation.y),
            float(tr.transform.translation.z),
            float(tr.transform.rotation.x),
            float(tr.transform.rotation.y),
            float(tr.transform.rotation.z),
            float(tr.transform.rotation.w),
        )
        if is_static:
            self.static_edges[(parent, child)] = T
        else:
            self.dynamic_edges.setdefault((parent, child), []).append((t_s, T))

    def _edge_at(self, parent: str, child: str, t_s: float) -> Optional[np.ndarray]:
        if (parent, child) in self.static_edges:
            return self.static_edges[(parent, child)]
        seq = self.dynamic_edges.get((parent, child))
        if not seq:
            return None
        # Nearest in time (static chassis bench; reject if > 1.0 s stale)
        best_t, best_T = min(seq, key=lambda x: abs(x[0] - t_s))
        if abs(best_t - t_s) > 1.0:
            return None
        return best_T

    def lookup(self, target_frame: str, source_frame: str, t_s: float) -> Optional[np.ndarray]:
        """Return 4x4 T_target_from_source such that p_target = T @ p_source, or None if unreachable."""
        tgt = self._norm(target_frame)
        src = self._norm(source_frame)
        if not tgt or not src or tgt == src:
            return np.eye(4, dtype=np.float64)

        # Build undirected adjacency list of all known edges
        adj: Dict[str, List[Tuple[str, bool]]] = {}
        all_keys = set(self.static_edges.keys()) | set(self.dynamic_edges.keys())
        for p, c in all_keys:
            adj.setdefault(p, []).append((c, True))   # p <- c uses T_p_c
            adj.setdefault(c, []).append((p, False))  # c <- p uses inv(T_p_c)

        # BFS from tgt to src; accumulate T_tgt_from_cur
        queue: List[Tuple[str, np.ndarray]] = [(tgt, np.eye(4, dtype=np.float64))]
        visited = {tgt}
        while queue:
            cur, T_tgt_cur = queue.pop(0)
            for nb, forward in adj.get(cur, []):
                if nb in visited:
                    continue
                T_edge = self._edge_at(cur, nb, t_s) if forward else self._edge_at(nb, cur, t_s)
                if T_edge is None:
                    continue
                T_step = T_edge if forward else _inv_se3(T_edge)
                T_next = T_tgt_cur @ T_step
                if nb == src:
                    return T_next
                visited.add(nb)
                queue.append((nb, T_next))
        return None

    def transform_xy(self, target_frame: str, source_frame: str, x: float, y: float, t_s: float) -> Optional[Tuple[float, float]]:
        T = self.lookup(target_frame, source_frame, t_s)
        if T is None:
            return None
        p = T @ np.array([x, y, 0.0, 1.0], dtype=np.float64)
        return float(p[0]), float(p[1])


def stamp_to_sec(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def detect_storage_id(bag_path: Path) -> str:
    meta_file = bag_path / "metadata.yaml"
    if meta_file.is_file():
        try:
            meta = yaml.safe_load(meta_file.read_text(encoding="utf-8"))
            sid = meta.get("rosbag2_bagfile_information", {}).get("storage_identifier")
            if sid:
                return str(sid)
        except Exception:
            pass
    if any(bag_path.glob("*.mcap")):
        return "mcap"
    return "sqlite3"


def unpack_pointcloud2(msg: Any, header_t_s: float) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray], str, Dict[str, Any]]:
    """Fast NumPy unpacker for arbitrary PointCloud2 layout (including Unitree L2 x,y,z,intensity,ring,time)."""
    fields = {f.name: f for f in msg.fields}
    field_names = list(fields.keys())
    n_pts = int(msg.width) * int(msg.height)
    meta = {
        "fields": field_names,
        "point_step": int(msg.point_step),
        "is_bigendian": bool(msg.is_bigendian),
    }
    if n_pts == 0 or not msg.data:
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0,), dtype=np.float64), None, "empty", meta

    endian = ">" if msg.is_bigendian else "<"
    names = []
    formats = []
    offsets = []
    for want in ("x", "y", "z", "time", "t", "timestamp", "ring", "intensity"):
        if want in fields and fields[want].datatype in _PF_DTYPES:
            f = fields[want]
            names.append(want)
            formats.append(endian + _PF_DTYPES[f.datatype])
            offsets.append(int(f.offset))

    if not all(k in names for k in ("x", "y", "z")):
        return np.zeros((0, 3), dtype=np.float64), np.zeros((0,), dtype=np.float64), None, "missing_xyz", meta

    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": int(msg.point_step)})
    buf = memoryview(msg.data)
    arr = np.frombuffer(buf, dtype=dtype, count=n_pts)

    xyz = np.column_stack((arr["x"].astype(np.float64), arr["y"].astype(np.float64), arr["z"].astype(np.float64)))
    finite_mask = np.isfinite(xyz).all(axis=1)
    xyz = xyz[finite_mask]

    ring_arr: Optional[np.ndarray] = None
    if "ring" in names:
        ring_arr = arr["ring"][finite_mask].astype(np.int32)

    time_col = None
    for cand in ("time", "t", "timestamp"):
        if cand in names:
            time_col = cand
            break

    if time_col is None or xyz.shape[0] == 0:
        t_abs = np.full((xyz.shape[0],), header_t_s, dtype=np.float64)
        return xyz, t_abs, ring_arr, "header_only", meta

    raw_t = arr[time_col][finite_mask].astype(np.float64)
    med_abs = float(np.nanmedian(np.abs(raw_t)))
    if med_abs > 1e14:
        # Epoch nanoseconds
        t_abs = raw_t * 1e-9
        t_mode = "absolute_ns"
    elif med_abs > 1e8:
        # Epoch seconds
        t_abs = raw_t
        t_mode = "absolute_s"
    elif med_abs > 1e4:
        # Relative nanoseconds within scan
        t_abs = header_t_s + raw_t * 1e-9
        t_mode = "relative_ns"
    else:
        # Relative seconds within scan (Unitree L2 standard float `time`)
        t_abs = header_t_s + raw_t
        t_mode = "relative_s"

    return xyz, t_abs, ring_arr, t_mode, meta


def unpack_laserscan(msg: Any) -> np.ndarray:
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    if ranges.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    angles = float(msg.angle_min) + np.arange(ranges.size, dtype=np.float64) * float(msg.angle_increment)
    rmin = max(float(msg.range_min), 1e-3)
    rmax = float(msg.range_max) if float(msg.range_max) > rmin else 100.0
    valid = np.isfinite(ranges) & (ranges >= rmin) & (ranges <= rmax)
    r = ranges[valid]
    a = angles[valid]
    return np.column_stack((r * np.cos(a), r * np.sin(a)))


def parse_online_tracker_message(msg: Any, msg_type: str, msg_idx: int, bag_t_s: float) -> List[TrackerConfirmEvent]:
    """Parse online tracker confirmation/track messages in common ROS 2 formats."""
    events: List[TrackerConfirmEvent] = []
    if msg_type == "std_msgs/msg/String":
        text = str(msg.data).strip()
        if not text:
            return events
        try:
            obj = json.loads(text)
        except json.JSONDecodeError:
            # Fallback simple keyword check
            if "confirm" in text.lower():
                events.append(
                    TrackerConfirmEvent(
                        msg_index=msg_idx,
                        bag_t_s=bag_t_s,
                        event_t_s=bag_t_s,
                        source="online_topic",
                        track_id="text",
                        frame_id="",
                        x=None,
                        y=None,
                        confirmed=True,
                        raw_payload=text,
                    )
                )
            return events

        def _extract_item(
            item: Dict[str, Any],
            default_t: float,
            default_frame: str = "",
            default_slice_rx: Optional[float] = None,
            default_slice_hdr: Optional[float] = None,
        ) -> Optional[TrackerConfirmEvent]:
            ev_name = str(item.get("event", item.get("state", ""))).lower()
            is_conf = bool(item.get("confirmed", False)) or ("confirm" in ev_name)
            t_val = item.get("stamp", item.get("t_confirm_s", item.get("timestamp", default_t)))
            t_ev = float(t_val) if t_val is not None else default_t
            x_val = item.get("x", item.get("x_sensor", None))
            y_val = item.get("y", item.get("y_sensor", None))
            frm = str(item.get("frame_id", default_frame) or "").strip()
            srx_val = item.get("slice_rx_stamp", item.get("slice_callback_stamp", default_slice_rx))
            shdr_val = item.get("slice_header_stamp", item.get("scan_header_stamp", default_slice_hdr))
            return TrackerConfirmEvent(
                msg_index=msg_idx,
                bag_t_s=bag_t_s,
                event_t_s=t_ev,
                source="online_topic",
                track_id=str(item.get("track_id", item.get("id", ""))).strip(),
                frame_id=frm,
                x=float(x_val) if x_val is not None else None,
                y=float(y_val) if y_val is not None else None,
                confirmed=is_conf,
                n_points=int(item["n_points"]) if "n_points" in item and item["n_points"] is not None else None,
                consecutive_frames=int(item["consecutive_frames"]) if "consecutive_frames" in item and item["consecutive_frames"] is not None else None,
                slice_rx_stamp_s=float(srx_val) if srx_val is not None else None,
                slice_header_stamp_s=float(shdr_val) if shdr_val is not None else None,
                raw_payload=text[:240],
            )

        if isinstance(obj, dict):
            top_t = float(obj.get("stamp", obj.get("header_stamp", bag_t_s)))
            top_frame = str(obj.get("frame_id", "") or "").strip()
            top_srx = obj.get("slice_rx_stamp", obj.get("slice_callback_stamp", None))
            top_shdr = obj.get("slice_header_stamp", obj.get("scan_header_stamp", None))
            if "tracks" in obj and isinstance(obj["tracks"], list):
                for trk in obj["tracks"]:
                    if isinstance(trk, dict):
                        ev = _extract_item(trk, top_t, top_frame, top_srx, top_shdr)
                        if ev is not None:
                            events.append(ev)
            elif "obstacles" in obj and isinstance(obj["obstacles"], list):
                for trk in obj["obstacles"]:
                    if isinstance(trk, dict):
                        ev = _extract_item(trk, top_t, top_frame, top_srx, top_shdr)
                        if ev is not None:
                            events.append(ev)
            else:
                ev = _extract_item(obj, top_t, top_frame, top_srx, top_shdr)
                if ev is not None:
                    events.append(ev)
        elif isinstance(obj, list):
            for item in obj:
                if isinstance(item, dict):
                    ev = _extract_item(item, bag_t_s, "")
                    if ev is not None:
                        events.append(ev)
        return events

    if msg_type == "visualization_msgs/msg/MarkerArray":
        for m in getattr(msg, "markers", []):
            if getattr(m, "action", 0) == 0:  # ADD
                t_ev = stamp_to_sec(m.header.stamp) if hasattr(m, "header") else bag_t_s
                if t_ev <= 0.0:
                    t_ev = bag_t_s
                frm = str(getattr(getattr(m, "header", None), "frame_id", "") or "").strip()
                events.append(
                    TrackerConfirmEvent(
                        msg_index=msg_idx,
                        bag_t_s=bag_t_s,
                        event_t_s=t_ev,
                        source="online_topic",
                        track_id=f"{getattr(m, 'ns', 'm')}:{getattr(m, 'id', 0)}",
                        frame_id=frm,
                        x=float(m.pose.position.x),
                        y=float(m.pose.position.y),
                        confirmed=True,
                    )
                )
        return events

    # Generic ROS 2 message reflection fallback
    top_t = stamp_to_sec(msg.header.stamp) if hasattr(msg, "header") else bag_t_s
    if top_t <= 0.0:
        top_t = bag_t_s
    top_frm = str(getattr(getattr(msg, "header", None), "frame_id", "") or "").strip()
    for attr in ("tracks", "obstacles", "detections"):
        if hasattr(msg, attr):
            for idx, item in enumerate(getattr(msg, attr)):
                is_conf = bool(getattr(item, "confirmed", True))
                x_val = getattr(item, "x", None)
                y_val = getattr(item, "y", None)
                if x_val is None and hasattr(item, "pose"):
                    p = item.pose.position if hasattr(item.pose, "position") else item.pose.pose.position
                    x_val, y_val = float(p.x), float(p.y)
                events.append(
                    TrackerConfirmEvent(
                        msg_index=msg_idx,
                        bag_t_s=bag_t_s,
                        event_t_s=top_t,
                        source="online_topic",
                        track_id=str(getattr(item, "id", idx)),
                        frame_id=top_frm,
                        x=float(x_val) if x_val is not None else None,
                        y=float(y_val) if y_val is not None else None,
                        confirmed=is_conf,
                    )
                )
            break
    return events


def run_offline_replay_tracker(
    slice_frames: Sequence[SliceFrameSummary],
    roi_x: float,
    roi_y: float,
    roi_radius: float,
    t_start: float,
    t_end: float,
    min_beams: int = 3,
    confirm_frames: int = 2,
    eps_cluster: float = 0.40,
) -> Optional[TrackerConfirmEvent]:
    """Explicitly labeled OFFLINE_REPLAY_ONLY 2-frame spatial tracker on sliced scan within ROI.

    Matches v3_brake_fix parameters: >= 3 points per cluster, eps = 0.40 m, R_gate = 0.35 + 2.5*dt,
    consecutive N_c = 2 frames. NEVER conflated with online tracker confirmation.
    """
    prev_centroid: Optional[np.ndarray] = None
    prev_t: Optional[float] = None
    streak = 0

    for sf in slice_frames:
        if sf.available_t_s < t_start - 0.005 or sf.available_t_s > t_end + 0.25:
            continue
        if sf.points_xy.shape[0] == 0:
            prev_centroid, prev_t, streak = None, None, 0
            continue
        d2 = (sf.points_xy[:, 0] - roi_x) ** 2 + (sf.points_xy[:, 1] - roi_y) ** 2
        pts = sf.points_xy[d2 <= roi_radius ** 2]
        if pts.shape[0] < min_beams:
            prev_centroid, prev_t, streak = None, None, 0
            continue

        # Simple Euclidean single-linkage clustering (eps = 0.40 m) inside ROI
        visited = np.zeros(pts.shape[0], dtype=bool)
        best_cluster: Optional[np.ndarray] = None
        for i in range(pts.shape[0]):
            if visited[i]:
                continue
            queue = [i]
            visited[i] = True
            members = []
            while queue:
                cur = queue.pop()
                members.append(cur)
                dists = np.hypot(pts[:, 0] - pts[cur, 0], pts[:, 1] - pts[cur, 1])
                for nb in np.where((dists <= eps_cluster) & (~visited))[0]:
                    visited[nb] = True
                    queue.append(int(nb))
            if len(members) >= min_beams:
                c_pts = pts[members]
                if best_cluster is None or c_pts.shape[0] > best_cluster.shape[0]:
                    best_cluster = c_pts

        if best_cluster is None:
            prev_centroid, prev_t, streak = None, None, 0
            continue

        centroid = np.mean(best_cluster, axis=0)
        if prev_centroid is not None and prev_t is not None:
            dt = max(sf.header_t_s - prev_t, 0.0)
            r_gate = 0.35 + 2.5 * dt
            if float(np.hypot(*(centroid - prev_centroid))) <= r_gate and dt <= 0.60:
                streak += 1
            else:
                streak = 1
        else:
            streak = 1
        prev_centroid = centroid
        prev_t = sf.header_t_s

        if streak >= confirm_frames:
            return TrackerConfirmEvent(
                msg_index=sf.msg_index,
                bag_t_s=sf.bag_t_s,
                event_t_s=sf.available_t_s,
                source="offline_replay",
                track_id="offline_replay_0",
                frame_id=sf.frame_id,
                x=float(centroid[0]),
                y=float(centroid[1]),
                confirmed=True,
                n_points=int(best_cluster.shape[0]),
                consecutive_frames=streak,
            )
    return None


def measure_azimuth_revisit(
    raw_frames: Sequence[RawFrameSummary],
    bin_deg: float = 5.0,
    same_pass_gap_s: float = 0.04,
    min_range_m: float = 0.05,
) -> Dict[str, Any]:
    """Measure true per-azimuth revisit period directly from per-point timestamps."""
    n_bins = int(round(360.0 / bin_deg))
    bin_times: List[List[float]] = [[] for _ in range(n_bins)]

    for rf in raw_frames:
        if rf.points_xyz.shape[0] == 0:
            continue
        r = np.hypot(rf.points_xyz[:, 0], rf.points_xyz[:, 1])
        valid = r >= min_range_m
        if not np.any(valid):
            continue
        az_deg = np.degrees(np.arctan2(rf.points_xyz[valid, 1], rf.points_xyz[valid, 0]))
        b_idx = np.floor((az_deg + 180.0) / bin_deg).astype(np.int32)
        b_idx = np.clip(b_idx, 0, n_bins - 1)
        t_vals = rf.point_t_abs[valid]
        for b in np.unique(b_idx):
            # Take per-frame median timestamp inside this azimuth bin to reduce memory
            bin_times[int(b)].append(float(np.median(t_vals[b_idx == b])))

    all_revisits: List[float] = []
    per_bin_median = np.full(n_bins, np.nan, dtype=np.float64)
    per_bin_p95 = np.full(n_bins, np.nan, dtype=np.float64)
    per_bin_count = np.zeros(n_bins, dtype=np.int32)

    for b in range(n_bins):
        ts = sorted(bin_times[b])
        if len(ts) < 2:
            continue
        # Merge timestamps belonging to the same horizontal pass (gap < same_pass_gap_s)
        pass_centers: List[float] = []
        grp = [ts[0]]
        for t in ts[1:]:
            if (t - grp[-1]) < same_pass_gap_s:
                grp.append(t)
            else:
                pass_centers.append(float(np.mean(grp)))
                grp = [t]
        pass_centers.append(float(np.mean(grp)))

        if len(pass_centers) < 2:
            continue
        dts = np.diff(np.asarray(pass_centers, dtype=np.float64))
        # Reject huge dropout gaps (> 1.5 s) from nominal revisit statistics, but track separately
        normal_dts = dts[dts <= 1.5]
        if normal_dts.size > 0:
            per_bin_median[b] = float(np.median(normal_dts))
            per_bin_p95[b] = float(np.percentile(normal_dts, 95))
            per_bin_count[b] = int(normal_dts.size)
            all_revisits.extend(normal_dts.tolist())

    az_centers = -180.0 + (np.arange(n_bins) + 0.5) * bin_deg
    if all_revisits:
        arr = np.asarray(all_revisits, dtype=np.float64)
        summary = {
            "bin_deg": bin_deg,
            "n_intervals": int(arr.size),
            "n_active_bins": int(np.sum(per_bin_count > 0)),
            "median_s": float(np.median(arr)),
            "mean_s": float(np.mean(arr)),
            "p05_s": float(np.percentile(arr, 5)),
            "p95_s": float(np.percentile(arr, 95)),
            "min_s": float(np.min(arr)),
            "max_s": float(np.max(arr)),
            "effective_hz_median": float(1.0 / np.median(arr)) if np.median(arr) > 0 else 0.0,
            "az_centers_deg": az_centers.tolist(),
            "per_bin_median_s": [None if np.isnan(v) else float(v) for v in per_bin_median],
            "per_bin_p95_s": [None if np.isnan(v) else float(v) for v in per_bin_p95],
        }
    else:
        summary = {
            "bin_deg": bin_deg,
            "n_intervals": 0,
            "n_active_bins": 0,
            "median_s": None,
            "effective_hz_median": None,
            "az_centers_deg": az_centers.tolist(),
            "per_bin_median_s": [None] * n_bins,
            "per_bin_p95_s": [None] * n_bins,
        }
    return summary


def evaluate_self_occlusion(
    raw_frames: Sequence[RawFrameSummary],
    ref_cfg: Dict[str, Any],
    z_min: float,
    z_max: float,
    bin_deg: float = 5.0,
) -> Dict[str, Any]:
    """Reference-backed self-occlusion azimuth map.

    NEVER labels an empty azimuth bin as chassis-occluded unless `enabled=True` AND
    the bin lies inside `ref_azimuth_sectors_deg` where a known reference wall/target exists.
    """
    n_bins = int(round(360.0 / bin_deg))
    az_centers = -180.0 + (np.arange(n_bins) + 0.5) * bin_deg
    enabled = bool(ref_cfg.get("enabled", False))
    r_ref_min = float(ref_cfg.get("ref_range_min_m", 1.20))
    r_ref_max = float(ref_cfg.get("ref_range_max_m", 3.00))
    r_chassis_max = float(ref_cfg.get("chassis_max_radius_m", 1.05))
    ref_sectors = ref_cfg.get("ref_azimuth_sectors_deg", [])

    probed_mask = np.zeros(n_bins, dtype=bool)
    if enabled:
        for sec in ref_sectors:
            lo, hi = float(sec[0]), float(sec[1])
            probed_mask |= (az_centers >= lo) & (az_centers <= hi)

    ref_hits = np.zeros(n_bins, dtype=np.int32)
    near_hits = np.zeros(n_bins, dtype=np.int32)
    any_hits = np.zeros(n_bins, dtype=np.int32)

    for rf in raw_frames:
        if rf.points_xyz.shape[0] == 0:
            continue
        z_ok = (rf.points_xyz[:, 2] >= z_min) & (rf.points_xyz[:, 2] <= z_max)
        pts = rf.points_xyz[z_ok]
        if pts.shape[0] == 0:
            continue
        r = np.hypot(pts[:, 0], pts[:, 1])
        az = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
        b_idx = np.clip(np.floor((az + 180.0) / bin_deg).astype(np.int32), 0, n_bins - 1)
        np.add.at(any_hits, b_idx, 1)
        ref_mask = (r >= r_ref_min) & (r <= r_ref_max)
        near_mask = (r >= 0.05) & (r <= r_chassis_max)
        np.add.at(ref_hits, b_idx[ref_mask], 1)
        np.add.at(near_hits, b_idx[near_mask], 1)

    labels: List[str] = []
    occluded_sectors_deg: List[Tuple[float, float]] = []
    in_occ = False
    occ_start = 0.0
    for i in range(n_bins):
        if not probed_mask[i]:
            lbl = "UNPROBED_NO_REF"
        elif ref_hits[i] >= 3:
            lbl = "CLEAR_REF_HIT"
        elif near_hits[i] >= 3:
            lbl = "CHASSIS_OCCLUDED_NEAR_HIT"
        else:
            lbl = "CHASSIS_OCCLUDED_SHADOW"
        labels.append(lbl)

        is_occ = lbl.startswith("CHASSIS_OCCLUDED")
        if is_occ and not in_occ:
            in_occ = True
            occ_start = az_centers[i] - 0.5 * bin_deg
        elif (not is_occ) and in_occ:
            in_occ = False
            occluded_sectors_deg.append((round(occ_start, 1), round(az_centers[i - 1] + 0.5 * bin_deg, 1)))
    if in_occ:
        occluded_sectors_deg.append((round(occ_start, 1), round(az_centers[-1] + 0.5 * bin_deg, 1)))

    return {
        "reference_enabled": enabled,
        "ref_range_m": [r_ref_min, r_ref_max],
        "chassis_max_radius_m": r_chassis_max,
        "z_band_m": [z_min, z_max],
        "bin_deg": bin_deg,
        "az_centers_deg": az_centers.tolist(),
        "labels": labels,
        "ref_hits": ref_hits.tolist(),
        "near_hits": near_hits.tolist(),
        "any_hits": any_hits.tolist(),
        "occluded_sectors_deg": occluded_sectors_deg,
    }


def load_marks_csv(path: Path) -> List[MarkSpec]:
    marks: List[MarkSpec] = []
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if not row or not row.get("mark_id"):
                continue
            marks.append(
                MarkSpec(
                    stance_id=row.get("stance_id", "").strip(),
                    trial_id=row.get("trial_id", "").strip(),
                    mark_id=row["mark_id"].strip(),
                    s_cross_lane_m=float(row["s_cross_lane_m"]),
                    target_x_sensor_m=float(row["target_x_sensor_m"]),
                    target_y_sensor_m=float(row["target_y_sensor_m"]),
                    target_radius_m=float(row.get("target_radius_m", 0.30)),
                    t_start_s=float(row.get("t_start_s", 0.0) or 0.0),
                    t_end_s=float(row.get("t_end_s", 0.0) or 0.0),
                    motion_mode=row.get("motion_mode", "static_step").strip(),
                    notes=row.get("notes", "").strip(),
                )
            )
    return marks


def compute_continuous_vs_farthest(mark_rows: Sequence[Dict[str, Any]], flag_key: str) -> Dict[str, Any]:
    """Strictly separate farthest detected mark from continuous sightline s_clear_real."""
    # Sort ascending by s_cross_lane_m (closest to conflict entry first)
    ordered = sorted(mark_rows, key=lambda r: float(r["s_cross_lane_m"]))
    farthest_s = 0.0
    farthest_mark: Optional[str] = None
    for r in ordered:
        if r.get(flag_key):
            farthest_s = float(r["s_cross_lane_m"])
            farthest_mark = str(r["mark_id"])

    continuous_s = 0.0
    continuous_mark: Optional[str] = None
    first_gap_mark: Optional[str] = None
    first_gap_s: Optional[float] = None
    for r in ordered:
        if r.get(flag_key):
            continuous_s = float(r["s_cross_lane_m"])
            continuous_mark = str(r["mark_id"])
        else:
            first_gap_mark = str(r["mark_id"])
            first_gap_s = float(r["s_cross_lane_m"])
            break

    return {
        "s_clear_continuous_m": round(continuous_s, 4),
        "continuous_last_mark": continuous_mark,
        "first_occluded_gap_mark": first_gap_mark,
        "first_occluded_gap_s_m": round(first_gap_s, 4) if first_gap_s is not None else None,
        "s_farthest_detected_m": round(farthest_s, 4),
        "farthest_detected_mark": farthest_mark,
        "has_near_occlusion_gap": bool(farthest_s > continuous_s + 1e-6),
    }


def make_mark_matrix_plot(
    mark_results: Sequence[Dict[str, Any]],
    sightline_summary: Dict[str, Dict[str, Any]],
    out_png: Path,
    confirm_label: str,
) -> None:
    if not mark_results:
        return
    ordered = sorted(mark_results, key=lambda r: float(r["s_cross_lane_m"]))
    n = len(ordered)
    mat = np.zeros((3, n), dtype=np.float64)
    annots = [["" for _ in range(n)] for _ in range(3)]

    for j, r in enumerate(ordered):
        raw_ok = bool(r["raw_hit"])
        slc_ok = bool(r["slice_retained"])
        cnf_ok = bool(r["confirmed_primary"])
        mat[0, j] = 1.0 if raw_ok else 0.0
        mat[1, j] = 1.0 if slc_ok else (0.35 if raw_ok else 0.0)  # highlight slice-drop
        mat[2, j] = 1.0 if cnf_ok else (0.35 if slc_ok else 0.0)  # highlight never-confirmed
        annots[0][j] = f"{r['raw_pts_first_frame']}p\n(med {r['raw_pts_median_per_frame']:.0f})" if raw_ok else "0"
        annots[1][j] = f"{r['slice_pts_first_frame']}p" if slc_ok else ("DROP!" if raw_ok else "0")
        if cnf_ok and r["dt_raw_to_confirm_primary_s"] is not None:
            annots[2][j] = f"+{r['dt_raw_to_confirm_primary_s']*1000:.0f}ms"
        elif slc_ok:
            annots[2][j] = "NO CNF"
        else:
            annots[2][j] = "-"

    fig, ax = plt.subplots(figsize=(max(7.2, 1.35 * n), 4.0), dpi=160)
    cmap = matplotlib.colors.ListedColormap(["#ecf0f1", "#f39c12", "#27ae60"])
    bounds = [-0.1, 0.2, 0.6, 1.1]
    norm = matplotlib.colors.BoundaryNorm(bounds, cmap.N)
    ax.imshow(mat, aspect="auto", cmap=cmap, norm=norm)

    for i in range(3):
        for j in range(n):
            fg = "white" if mat[i, j] >= 0.6 else ("#2c3e50" if mat[i, j] < 0.2 else "#1a1a1a")
            ax.text(j, i, annots[i][j], ha="center", va="center", fontsize=8.5, fontweight="bold", color=fg)

    xlabels = [f"{r['mark_id']}\ns={r['s_cross_lane_m']:.2f}m" for r in ordered]
    ax.set_xticks(range(n))
    ax.set_xticklabels(xlabels, fontsize=8.5)
    ax.set_yticks([0, 1, 2])
    ax.set_yticklabels(["Raw 3D Hit", "Slice Retained", f"Confirmed\n({confirm_label})"], fontsize=9, fontweight="bold")
    ax.set_xticks(np.arange(-0.5, n, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, 3, 1), minor=True)
    ax.grid(which="minor", color="white", linestyle="-", linewidth=2.0)
    ax.tick_params(which="minor", bottom=False, left=False)

    s_raw = sightline_summary["raw"]
    s_slc = sightline_summary["slice"]
    s_cnf = sightline_summary["confirmed"]
    subtitle = (
        f"Continuous s_clear / Farthest:  "
        f"Raw {s_raw['s_clear_continuous_m']:.2f}/{s_raw['s_farthest_detected_m']:.2f}m | "
        f"Slice {s_slc['s_clear_continuous_m']:.2f}/{s_slc['s_farthest_detected_m']:.2f}m | "
        f"Confirm {s_cnf['s_clear_continuous_m']:.2f}/{s_cnf['s_farthest_detected_m']:.2f}m"
    )
    ax.set_title(f"Stage 0 Target Mark Chain (Green=Pass, Orange=Drop/Unconfirmed, Gray=Occluded)\n{subtitle}", fontsize=8.4)
    plt.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def make_revisit_and_occlusion_plot(
    revisit: Dict[str, Any],
    occlusion: Dict[str, Any],
    out_png: Path,
) -> None:
    fig = plt.figure(figsize=(11.0, 4.4), dpi=160)
    ax1 = fig.add_subplot(1, 2, 1)
    az = np.asarray(revisit["az_centers_deg"], dtype=np.float64)
    med = np.asarray([np.nan if v is None else v for v in revisit["per_bin_median_s"]], dtype=np.float64)
    p95 = np.asarray([np.nan if v is None else v for v in revisit["per_bin_p95_s"]], dtype=np.float64)
    ax1.plot(az, med * 1000.0, color="#2980b9", lw=1.6, label="Measured median T_revisit")
    ax1.plot(az, p95 * 1000.0, color="#e67e22", lw=1.0, ls="--", label="Measured p95 T_revisit")
    ax1.axhline(1000.0 / 5.55, color="#7f8c8d", ls=":", lw=1.3, label="Ref 1/5.55 Hz (180.2 ms)")
    finite_ms = np.concatenate([med[np.isfinite(med)], p95[np.isfinite(p95)]]) * 1000.0
    if finite_ms.size > 0:
        lo_ms = max(0.0, float(np.min(finite_ms)) - 15.0)
        hi_ms = float(np.max(finite_ms)) + 15.0
        ax1.set_ylim(lo_ms, hi_ms)
    ax1.ticklabel_format(axis="y", useOffset=False, style="plain")
    ax1.set_xlabel("Sensor Azimuth [deg]")
    ax1.set_ylabel("Azimuth Revisit Interval [ms]")
    ax1.set_xlim(-180, 180)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8)
    med_txt = f"{revisit['median_s']*1000:.1f} ms ({revisit['effective_hz_median']:.2f} Hz)" if revisit["median_s"] else "N/A"
    ax1.set_title(f"Measured Per-Azimuth Revisit Period\nOverall median = {med_txt}")

    ax2 = fig.add_subplot(1, 2, 2, projection="polar")
    occ_az = np.radians(np.asarray(occlusion["az_centers_deg"], dtype=np.float64))
    width = np.radians(float(occlusion["bin_deg"]))
    color_map = {
        "CLEAR_REF_HIT": "#27ae60",
        "CHASSIS_OCCLUDED_NEAR_HIT": "#e74c3c",
        "CHASSIS_OCCLUDED_SHADOW": "#c0392b",
        "UNPROBED_NO_REF": "#bdc3c7",
    }
    colors = [color_map.get(lbl, "#bdc3c7") for lbl in occlusion["labels"]]
    radii = [1.0 if lbl != "UNPROBED_NO_REF" else 0.55 for lbl in occlusion["labels"]]
    ax2.bar(occ_az, radii, width=width, bottom=0.0, color=colors, edgecolor="none", alpha=0.88)
    ax2.set_theta_zero_location("N")
    ax2.set_theta_direction(-1)
    ax2.set_yticks([])
    handles = [
        matplotlib.patches.Patch(color="#27ae60", label="Clear (known ref hit)"),
        matplotlib.patches.Patch(color="#e74c3c", label="Chassis occluded (ref-backed)"),
        matplotlib.patches.Patch(color="#bdc3c7", label="Unprobed (no known ref)"),
    ]
    ax2.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, -0.28), ncol=1, fontsize=7.8)
    ref_status = "Ref-backed ON" if occlusion["reference_enabled"] else "NO KNOWN REF (unprobed)"
    ax2.set_title(f"Self-Occlusion Map ({ref_status})\n0 deg = sensor +X forward", pad=12, fontsize=9.2)

    plt.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def inspect_stage0_bag(args: argparse.Namespace) -> int:
    bag_path = Path(args.bag).resolve()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    meta_cfg: Dict[str, Any] = {}
    if args.meta_yaml:
        meta_cfg = yaml.safe_load(Path(args.meta_yaml).read_text(encoding="utf-8")) or {}

    drv_cfg = meta_cfg.get("driver_and_slicer_runtime", {})
    raw_topic = args.raw_topic or drv_cfg.get("raw_cloud_topic", "/unilidar/cloud")
    slice_topic = args.slice_topic or drv_cfg.get("slice_topic", "/scan")
    tracker_topic = args.tracker_topic or drv_cfg.get("tracker_event_topic", "/tracker/confirm_events")
    mark_topic = args.mark_topic or drv_cfg.get("mark_event_topic", "/stage0/mark_event")
    slice_z_min = float(args.slice_z_min if args.slice_z_min is not None else drv_cfg.get("slice_z_min_m", 0.05))
    slice_z_max = float(args.slice_z_max if args.slice_z_max is not None else drv_cfg.get("slice_z_max_m", 1.00))

    storage_id = args.storage_id or detect_storage_id(bag_path)
    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=storage_id)
    conv_opts = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    reader.open(storage_opts, conv_opts)

    topic_types: Dict[str, str] = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topic_counts: Dict[str, int] = {name: 0 for name in topic_types}

    msg_cls_cache: Dict[str, Any] = {}
    def _get_cls(tname: str) -> Any:
        if tname not in msg_cls_cache:
            msg_cls_cache[tname] = get_message(tname)
        return msg_cls_cache[tname]

    raw_frames: List[RawFrameSummary] = []
    slice_frames: List[SliceFrameSummary] = []
    online_events: List[TrackerConfirmEvent] = []
    tf_edges: Dict[str, int] = {}
    tf_static_edges: Dict[str, int] = {}
    tf_graph = TfGraph()
    inbag_mark_events: Dict[str, List[Tuple[float, str]]] = {}

    raw_schema: Optional[Dict[str, Any]] = None
    raw_transport_lags: List[float] = []      # bag_t_s - header_t_s (positive = normal transport delay)
    slice_transport_lags: List[float] = []
    tracker_transport_lags: List[float] = []
    t_bag_min: Optional[float] = None
    t_bag_max: Optional[float] = None

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t_bag_s = float(t_ns) * 1e-9
        t_bag_min = t_bag_s if t_bag_min is None else min(t_bag_min, t_bag_s)
        t_bag_max = t_bag_s if t_bag_max is None else max(t_bag_max, t_bag_s)
        topic_counts[topic] = topic_counts.get(topic, 0) + 1
        mtype = topic_types.get(topic, "")

        if topic == raw_topic and mtype == "sensor_msgs/msg/PointCloud2":
            msg = deserialize_message(data, _get_cls(mtype))
            h_t = stamp_to_sec(msg.header.stamp)
            raw_transport_lags.append(t_bag_s - h_t)
            xyz, t_abs, ring_arr, t_mode, pmeta = unpack_pointcloud2(msg, h_t)
            if raw_schema is None:
                raw_schema = {**pmeta, "time_mode": t_mode, "frame_id": msg.header.frame_id}
            raw_frames.append(
                RawFrameSummary(
                    msg_index=len(raw_frames),
                    bag_t_s=t_bag_s,
                    header_t_s=h_t,
                    frame_id=msg.header.frame_id,
                    n_points=int(xyz.shape[0]),
                    points_xyz=xyz,
                    point_t_abs=t_abs,
                    point_ring=ring_arr,
                    time_mode=t_mode,
                )
            )
        elif topic == slice_topic:
            msg = deserialize_message(data, _get_cls(mtype))
            h_t = stamp_to_sec(msg.header.stamp) if hasattr(msg, "header") else t_bag_s
            scan_time_s = 0.0
            if mtype == "sensor_msgs/msg/LaserScan":
                pts_xy = unpack_laserscan(msg)
                scan_time_s = max(float(getattr(msg, "scan_time", 0.0) or 0.0), 0.0)
                # NEVER infer availability from header.stamp + scan_time (scan_time is inter-scan period,
                # not tracker arrival time). Default strictly to rosbag receipt time (explicitly tagged
                # `bag_rx_proxy` unless tracker logs direct callback receipt `slice_rx_stamp`).
                avail_t = t_bag_s
            elif mtype == "sensor_msgs/msg/PointCloud2":
                xyz_s, _, _, _, _ = unpack_pointcloud2(msg, h_t)
                pts_xy = xyz_s[:, :2]
                avail_t = t_bag_s
            else:
                pts_xy = np.zeros((0, 2), dtype=np.float64)
                avail_t = t_bag_s
            slice_transport_lags.append(t_bag_s - h_t)
            slice_frames.append(
                SliceFrameSummary(
                    msg_index=len(slice_frames),
                    bag_t_s=t_bag_s,
                    header_t_s=h_t,
                    available_t_s=avail_t,
                    scan_time_s=scan_time_s,
                    frame_id=getattr(getattr(msg, "header", None), "frame_id", ""),
                    msg_type=mtype,
                    points_xy=pts_xy,
                )
            )
        elif topic == tracker_topic:
            msg = deserialize_message(data, _get_cls(mtype))
            evs = parse_online_tracker_message(msg, mtype, topic_counts[topic] - 1, t_bag_s)
            for ev in evs:
                tracker_transport_lags.append(t_bag_s - ev.event_t_s)
            online_events.extend(evs)
        elif topic in ("/tf", "/tf_static") and mtype == "tf2_msgs/msg/TFMessage":
            msg = deserialize_message(data, _get_cls(mtype))
            is_static = (topic == "/tf_static")
            target_map = tf_static_edges if is_static else tf_edges
            for tr in msg.transforms:
                edge = f"{tr.header.frame_id} -> {tr.child_frame_id}"
                target_map[edge] = target_map.get(edge, 0) + 1
                tf_graph.add_transform(tr, is_static=is_static)
        elif topic == mark_topic and mtype == "std_msgs/msg/String":
            msg = deserialize_message(data, _get_cls(mtype))
            try:
                obj = json.loads(str(msg.data))
                mid = str(obj["mark_id"]).strip()
                act = str(obj.get("action", "enter")).strip().lower()
                t_ev = float(obj.get("stamp", t_bag_s))
                inbag_mark_events.setdefault(mid, []).append((t_ev, act))
            except Exception:
                pass

    # --- 1. Topic, field, TF connectivity & clock integrity checks ---
    bag_dur_s = (t_bag_max - t_bag_min) if (t_bag_min is not None and t_bag_max is not None) else 0.0
    raw_fields = (raw_schema or {}).get("fields", [])
    sensor_frame = TfGraph._norm((raw_schema or {}).get("frame_id", ""))
    base_frame = TfGraph._norm(meta_cfg.get("lidar_extrinsics_measured", {}).get("base_frame", "base_link"))
    slice_frame = TfGraph._norm(slice_frames[0].frame_id) if slice_frames else ""
    t_mid_bag = 0.5 * ((t_bag_min or 0.0) + (t_bag_max or 0.0))

    has_raw_time = any(k in raw_fields for k in ("time", "t", "timestamp"))
    has_raw_ring = "ring" in raw_fields
    has_raw_cloud = len(raw_frames) > 0
    has_slice = len(slice_frames) > 0
    has_tf = (len(tf_edges) + len(tf_static_edges)) > 0
    tf_sensor_to_base_ok = bool(sensor_frame and tf_graph.lookup(base_frame, sensor_frame, t_mid_bag) is not None)
    tf_slice_to_sensor_ok = bool(
        (not slice_frame) or (not sensor_frame) or (tf_graph.lookup(sensor_frame, slice_frame, t_mid_bag) is not None)
    )
    has_online_tracker = len(online_events) > 0

    def _clock_diag(lags: List[float], max_p95_lag_s: float = 0.250) -> Dict[str, Any]:
        """Diagnose BOTH coarse epoch alignment (<2s) AND sub-scan transport skew."""
        if not lags:
            return {
                "present": False,
                "median_lag_s": None,
                "p95_lag_s": None,
                "min_lag_s": None,
                "max_abs_lag_s": None,
                "epoch_aligned": False,
                "transport_skew_ok": False,
            }
        arr = np.asarray(lags, dtype=np.float64)
        med = float(np.median(arr))
        p95 = float(np.percentile(arr, 95))
        mn = float(np.min(arr))
        mx_abs = float(np.max(np.abs(arr)))
        epoch_ok = mx_abs < 2.0
        # Future header stamp > 20 ms ahead of bag time OR > max_p95_lag_s stale buffering fails fine timing
        skew_ok = epoch_ok and (mn >= -0.020) and (p95 <= max_p95_lag_s)
        return {
            "present": True,
            "median_lag_s": round(med, 5),
            "p95_lag_s": round(p95, 5),
            "min_lag_s": round(mn, 5),
            "max_abs_lag_s": round(mx_abs, 5),
            "epoch_aligned": epoch_ok,
            "transport_skew_ok": skew_ok,
        }

    clock_raw = _clock_diag(raw_transport_lags, max_p95_lag_s=0.250)
    # LaserScan header.stamp often marks first-beam sweep start (~180 ms before packet receipt),
    # so allow up to 0.300 s transport lag for slice while still flagging future stamps or multi-scan buffering.
    clock_slice = _clock_diag(slice_transport_lags, max_p95_lag_s=0.300)
    clock_tracker = _clock_diag(tracker_transport_lags, max_p95_lag_s=0.300)

    raw_pkt_hz = (len(raw_frames) - 1) / max(raw_frames[-1].header_t_s - raw_frames[0].header_t_s, 1e-6) if len(raw_frames) >= 2 else 0.0
    slice_pkt_hz = (len(slice_frames) - 1) / max(slice_frames[-1].header_t_s - slice_frames[0].header_t_s, 1e-6) if len(slice_frames) >= 2 else 0.0

    # --- 1b. Level-frame resolution for tilted LiDAR mounts (e.g. 10 deg nose-down L2) ---
    T_base_from_sensor = tf_graph.lookup(base_frame, sensor_frame, t_mid_bag) if (base_frame and sensor_frame) else None
    detected_pitch_deg = 0.0
    detected_roll_deg = 0.0
    if T_base_from_sensor is not None:
        R_bs = T_base_from_sensor[:3, :3]
        # R = Rz(yaw) @ Ry(pitch) @ Rx(roll) -> R[2,0] = -sin(pitch), R[2,1] = cos(pitch)*sin(roll), R[2,2] = cos(pitch)*cos(roll)
        detected_pitch_deg = float(math.degrees(math.asin(max(-1.0, min(1.0, -float(R_bs[2, 0]))))))
        detected_roll_deg = float(math.degrees(math.atan2(float(R_bs[2, 1]), float(R_bs[2, 2]))))

    eval_frame = sensor_frame
    T_eval_from_sensor = np.eye(4, dtype=np.float64)
    raw_leveled = False
    if slice_frame and sensor_frame and slice_frame != sensor_frame:
        T_sl_s = tf_graph.lookup(slice_frame, sensor_frame, t_mid_bag)
        if T_sl_s is not None and float(np.linalg.norm(T_sl_s[:3, 3])) < 0.05:
            eval_frame = slice_frame
            T_eval_from_sensor = T_sl_s
            raw_leveled = True
    if (not raw_leveled) and (T_base_from_sensor is not None) and (abs(detected_pitch_deg) > 0.5 or abs(detected_roll_deg) > 0.5):
        T_eval_from_sensor = np.eye(4, dtype=np.float64)
        T_eval_from_sensor[:3, :3] = T_base_from_sensor[:3, :3]
        raw_leveled = True

    if raw_leveled:
        from dataclasses import replace as _dc_replace
        R_es = T_eval_from_sensor[:3, :3]
        t_es = T_eval_from_sensor[:3, 3]
        raw_frames_eval: List[RawFrameSummary] = []
        for rf in raw_frames:
            pts_lvl = ((rf.points_xyz @ R_es.T) + t_es) if rf.points_xyz.shape[0] > 0 else rf.points_xyz
            raw_frames_eval.append(_dc_replace(rf, frame_id=eval_frame, points_xyz=pts_lvl))
    else:
        raw_frames_eval = raw_frames

    # --- 2. Measured per-azimuth revisit period from per-point timestamps ---
    revisit = measure_azimuth_revisit(raw_frames_eval, bin_deg=args.az_bin_deg)

    # --- 3. Reference-backed self-occlusion polar map ---
    ref_cfg = dict(meta_cfg.get("self_occlusion_reference", {}))
    if args.self_occ_ref_min is not None and args.self_occ_ref_max is not None:
        ref_cfg["enabled"] = True
        ref_cfg["ref_range_min_m"] = float(args.self_occ_ref_min)
        ref_cfg["ref_range_max_m"] = float(args.self_occ_ref_max)
        ref_cfg.setdefault("ref_azimuth_sectors_deg", [[-180.0, 180.0]])
    occlusion = evaluate_self_occlusion(raw_frames_eval, ref_cfg, z_min=slice_z_min, z_max=slice_z_max)

    # --- 4. Per-mark emergence chain & continuous vs farthest sightline ---
    marks: List[MarkSpec] = load_marks_csv(Path(args.marks_csv)) if args.marks_csv else []
    bag_t0_hdr = raw_frames[0].header_t_s if raw_frames else (t_bag_min or 0.0)
    bag_t1_hdr = raw_frames[-1].header_t_s if raw_frames else (t_bag_max or 0.0)

    # Merge in-bag mark timestamps if present
    for m in marks:
        if m.mark_id in inbag_mark_events:
            evs = sorted(inbag_mark_events[m.mark_id], key=lambda x: x[0])
            enters = [t for t, a in evs if a in ("enter", "start")]
            leaves = [t for t, a in evs if a in ("leave", "exit", "end")]
            if enters:
                m.t_start_s = enters[0]
                m.t_end_s = leaves[-1] if leaves and leaves[-1] > enters[0] else bag_t1_hdr
                m.time_source = "inbag_mark_event"
        if m.t_start_s <= 0.0 and m.t_end_s <= 0.0:
            m.t_start_s = bag_t0_hdr
            m.t_end_s = bag_t1_hdr
            m.time_source = "full_bag_window"
        elif m.t_start_s < 1e6 and m.t_end_s < 1e6 and bag_t0_hdr > 1e8:
            # Interpret small numbers as relative seconds from bag start!
            m.t_start_s = bag_t0_hdr + m.t_start_s
            m.t_end_s = bag_t0_hdr + m.t_end_s
            m.time_source = "csv_relative_s"

    # Pre-transform slice points into eval_frame (horizontal level frame at sensor origin)
    slice_frames_sensor: List[SliceFrameSummary] = []
    for sf in slice_frames:
        sf_frm = TfGraph._norm(sf.frame_id)
        if sf_frm and eval_frame and sf_frm != eval_frame and sf.points_xy.shape[0] > 0:
            T_e_sl = tf_graph.lookup(eval_frame, sf_frm, sf.header_t_s)
            if T_e_sl is not None:
                pts_h = np.column_stack((sf.points_xy, np.zeros(sf.points_xy.shape[0]), np.ones(sf.points_xy.shape[0])))
                pts_out = (T_e_sl @ pts_h.T).T[:, :2]
            else:
                pts_out = np.zeros((0, 2), dtype=np.float64)
            slice_frames_sensor.append(
                SliceFrameSummary(
                    msg_index=sf.msg_index,
                    bag_t_s=sf.bag_t_s,
                    header_t_s=sf.header_t_s,
                    available_t_s=sf.available_t_s,
                    scan_time_s=sf.scan_time_s,
                    frame_id=eval_frame,
                    msg_type=sf.msg_type,
                    points_xy=pts_out,
                )
            )
        else:
            slice_frames_sensor.append(sf)

    mark_results: List[Dict[str, Any]] = []
    for m in marks:
        rx, ry, rr = m.target_x_sensor_m, m.target_y_sensor_m, m.target_radius_m
        raw_per_frame_counts: List[int] = []
        raw_in_z_per_frame_counts: List[int] = []
        t_raw_first: Optional[float] = None
        first_pt_info: Optional[Dict[str, Any]] = None
        raw_first_frame_cnt = 0
        raw_first_frame_in_z_cnt = 0

        for rf in raw_frames_eval:
            if rf.header_t_s < m.t_start_s - 0.25 or rf.header_t_s > m.t_end_s + 0.25:
                continue
            if rf.points_xyz.shape[0] == 0:
                continue
            d2 = (rf.points_xyz[:, 0] - rx) ** 2 + (rf.points_xyz[:, 1] - ry) ** 2
            t_ok = (rf.point_t_abs >= m.t_start_s) & (rf.point_t_abs <= m.t_end_s)
            z_raw_ok = (rf.points_xyz[:, 2] >= -0.20) & (rf.points_xyz[:, 2] <= 2.50)
            hit_mask = (d2 <= rr ** 2) & t_ok & z_raw_ok
            cnt = int(np.sum(hit_mask))
            if cnt > 0:
                in_z_mask = hit_mask & (rf.points_xyz[:, 2] >= slice_z_min) & (rf.points_xyz[:, 2] <= slice_z_max)
                cnt_z = int(np.sum(in_z_mask))
                raw_per_frame_counts.append(cnt)
                raw_in_z_per_frame_counts.append(cnt_z)
                hit_indices = np.where(hit_mask)[0]
                best_i = int(hit_indices[np.argmin(rf.point_t_abs[hit_indices])])
                pt_t = float(rf.point_t_abs[best_i])
                if t_raw_first is None or pt_t < t_raw_first:
                    t_raw_first = pt_t
                    raw_first_frame_cnt = cnt
                    raw_first_frame_in_z_cnt = cnt_z
                    first_pt_info = {
                        "msg_index": rf.msg_index,
                        "t_abs_s": round(pt_t, 6),
                        "x": round(float(rf.points_xyz[best_i, 0]), 4),
                        "y": round(float(rf.points_xyz[best_i, 1]), 4),
                        "z": round(float(rf.points_xyz[best_i, 2]), 4),
                        "ring": int(rf.point_ring[best_i]) if rf.point_ring is not None else None,
                    }

        slice_per_frame_counts: List[int] = []
        t_slice_first_hdr: Optional[float] = None
        t_slice_first_avail: Optional[float] = None
        slice_first_frame_cnt = 0
        slice_first_msg_idx: Optional[int] = None
        for sf in slice_frames_sensor:
            # Use packet availability time for window & causal check so normal sweep-start header.stamp
            # (earlier than t_raw_first by up to 1 scan period) is NOT falsely discarded!
            if sf.available_t_s < m.t_start_s - 0.005 or sf.available_t_s > m.t_end_s + 0.25:
                continue
            if t_raw_first is not None and sf.available_t_s < t_raw_first - 0.005:
                continue
            if sf.points_xy.shape[0] == 0:
                continue
            d2 = (sf.points_xy[:, 0] - rx) ** 2 + (sf.points_xy[:, 1] - ry) ** 2
            cnt = int(np.sum(d2 <= rr ** 2))
            if cnt > 0:
                slice_per_frame_counts.append(cnt)
                if t_slice_first_avail is None:
                    t_slice_first_hdr = sf.header_t_s
                    t_slice_first_avail = sf.available_t_s
                    slice_first_frame_cnt = cnt
                    slice_first_msg_idx = sf.msg_index

        # Match online tracker confirmation events with STRICT causal order + TF frame & identity verification
        t_confirm_online: Optional[float] = None
        online_track_id: Optional[str] = None
        online_frame_id: Optional[str] = None
        online_xy_sensor: Optional[Tuple[float, float]] = None
        online_tf_transformed: bool = False
        online_slice_rx_t: Optional[float] = None
        online_slice_hdr_t: Optional[float] = None
        rejected_pre_emergence_confirms: List[Dict[str, Any]] = []
        rejected_unverified_identity_confirms: List[Dict[str, Any]] = []

        for ev in online_events:
            if not ev.confirmed:
                continue
            if ev.event_t_s < m.t_start_s - 0.005 or ev.event_t_s > m.t_end_s + 0.25:
                continue

            # Resolve coordinates into sensor_frame via TF if event carries a different frame_id
            if ev.x is None or ev.y is None:
                rejected_unverified_identity_confirms.append(
                    {"reason": "missing_xy", "track_id": ev.track_id, "t_s": round(ev.event_t_s, 6)}
                )
                continue
            if not ev.track_id:
                rejected_unverified_identity_confirms.append(
                    {"reason": "missing_track_id", "t_s": round(ev.event_t_s, 6)}
                )
                continue

            ev_frm = TfGraph._norm(ev.frame_id)
            tf_used = False
            if ev_frm and eval_frame and ev_frm != eval_frame:
                txy = tf_graph.transform_xy(eval_frame, ev_frm, ev.x, ev.y, ev.event_t_s)
                if txy is None:
                    rejected_unverified_identity_confirms.append(
                        {
                            "reason": f"tf_unreachable:{ev_frm}->{eval_frame}",
                            "track_id": ev.track_id,
                            "t_s": round(ev.event_t_s, 6),
                        }
                    )
                    continue
                sx, sy = txy
                tf_used = True
            else:
                sx, sy = ev.x, ev.y

            if math.hypot(sx - rx, sy - ry) > (rr + 0.35):
                continue

            # Causal order gate: reject stale pre-emergence confirmations that precede t_raw_first!
            if t_raw_first is not None and (ev.event_t_s < t_raw_first - 0.002 or ev.bag_t_s < t_raw_first - 0.005):
                rejected_pre_emergence_confirms.append(
                    {
                        "track_id": ev.track_id,
                        "t_confirm_s": round(ev.event_t_s, 6),
                        "dt_vs_raw_first_s": round(ev.event_t_s - t_raw_first, 5),
                    }
                )
                continue

            if t_confirm_online is None or ev.event_t_s < t_confirm_online:
                t_confirm_online = ev.event_t_s
                online_track_id = ev.track_id
                online_frame_id = ev_frm or sensor_frame
                online_xy_sensor = (round(sx, 4), round(sy, 4))
                online_tf_transformed = tf_used
                online_slice_rx_t = ev.slice_rx_stamp_s
                online_slice_hdr_t = ev.slice_header_stamp_s

        # Auxiliary offline replay confirmation (strictly labeled as offline replay!)
        replay_start = max(m.t_start_s, t_raw_first) if t_raw_first is not None else m.t_start_s
        offline_ev = run_offline_replay_tracker(slice_frames_sensor, rx, ry, rr, replay_start, m.t_end_s)
        t_confirm_offline = offline_ev.event_t_s if offline_ev is not None else None

        raw_hit = t_raw_first is not None
        slice_retained = t_slice_first_avail is not None
        online_confirmed = t_confirm_online is not None
        offline_confirmed = t_confirm_offline is not None

        # Determine provenance of slice arrival timestamp for causal order verification:
        #   1. Direct tracker callback receive timestamp (`tracker_rx_callback`) when logged by tracker;
        #   2. Otherwise rosbag receipt time of the slice (`bag_rx_proxy`), NEVER inferred from scan_time!
        slice_linked_by_header_stamp = False
        if online_slice_hdr_t is not None:
            for sf in slice_frames_sensor:
                if abs(sf.header_t_s - online_slice_hdr_t) <= 0.002:
                    slice_linked_by_header_stamp = True
                    break

        if online_slice_rx_t is not None:
            t_slice_order_ref = online_slice_rx_t
            slice_avail_source = "tracker_rx_callback"
        elif t_slice_first_avail is not None:
            t_slice_order_ref = t_slice_first_avail
            slice_avail_source = "bag_rx_proxy"
        else:
            t_slice_order_ref = None
            slice_avail_source = "none"

        # Primary confirmation flag uses online confirmation when online topic exists,
        # otherwise offline replay ONLY if --allow-offline-replay is explicitly requested.
        if has_online_tracker:
            confirmed_primary = online_confirmed
            t_confirm_primary = t_confirm_online
            confirm_source = "online_topic" if online_confirmed else "none"
        elif args.allow_offline_replay:
            confirmed_primary = offline_confirmed
            t_confirm_primary = t_confirm_offline
            confirm_source = "offline_replay_only" if offline_confirmed else "none"
        else:
            confirmed_primary = False
            t_confirm_primary = None
            confirm_source = "online_topic_missing"

        # Explicit causal order verification for this mark's emergence chain
        causal_order_ok = bool(
            raw_hit
            and slice_retained
            and confirmed_primary
            and (t_slice_order_ref is not None)
            and (t_slice_order_ref >= t_raw_first - 0.005)
            and (t_confirm_primary >= t_raw_first - 0.002)
            and (t_confirm_primary >= t_slice_order_ref - 0.005)
        )

        if not raw_hit:
            status = "OCCLUDED_NO_RAW_HIT"
        elif not slice_retained:
            status = "RAW_VISIBLE_SLICE_DROPPED"
        elif not confirmed_primary:
            status = "SLICE_VISIBLE_NEVER_CONFIRMED"
        else:
            status = "CONFIRMED_ONLINE" if confirm_source == "online_topic" else "CONFIRMED_OFFLINE_REPLAY"

        dt_raw_to_slice_avail = (t_slice_order_ref - t_raw_first) if (t_raw_first is not None and t_slice_order_ref is not None) else None
        dt_raw_to_slice_hdr = (t_slice_first_hdr - t_raw_first) if (t_raw_first is not None and t_slice_first_hdr is not None) else None
        dt_raw_to_conf_online = (t_confirm_online - t_raw_first) if (t_raw_first is not None and t_confirm_online is not None) else None
        dt_raw_to_conf_offline = (t_confirm_offline - t_raw_first) if (t_raw_first is not None and t_confirm_offline is not None) else None
        dt_raw_to_conf_primary = (t_confirm_primary - t_raw_first) if (t_raw_first is not None and t_confirm_primary is not None) else None

        mark_results.append(
            {
                "stance_id": m.stance_id,
                "trial_id": m.trial_id,
                "mark_id": m.mark_id,
                "s_cross_lane_m": m.s_cross_lane_m,
                "motion_mode": m.motion_mode,
                "time_source": m.time_source,
                "status": status,
                "causal_order_ok": causal_order_ok,
                "raw_hit": raw_hit,
                "t_raw_first_s": round(t_raw_first, 6) if t_raw_first is not None else None,
                "raw_first_pt": first_pt_info,
                "raw_pts_first_frame": raw_first_frame_cnt,
                "raw_pts_in_slice_z_first_frame": raw_first_frame_in_z_cnt,
                "raw_pts_median_per_frame": round(float(np.median(raw_per_frame_counts)), 2) if raw_per_frame_counts else 0.0,
                "raw_pts_max_per_frame": int(max(raw_per_frame_counts)) if raw_per_frame_counts else 0,
                "slice_retained": slice_retained,
                "slice_first_msg_index": slice_first_msg_idx,
                "t_slice_first_header_s": round(t_slice_first_hdr, 6) if t_slice_first_hdr is not None else None,
                "t_slice_first_bag_rx_s": round(t_slice_first_avail, 6) if t_slice_first_avail is not None else None,
                "t_slice_tracker_rx_s": round(online_slice_rx_t, 6) if online_slice_rx_t is not None else None,
                "t_slice_first_available_s": round(t_slice_order_ref, 6) if t_slice_order_ref is not None else None,
                "slice_avail_source": slice_avail_source,
                "slice_linked_by_header_stamp": slice_linked_by_header_stamp,
                "slice_pts_first_frame": slice_first_frame_cnt,
                "slice_pts_median_per_frame": round(float(np.median(slice_per_frame_counts)), 2) if slice_per_frame_counts else 0.0,
                "dt_raw_to_slice_header_s": round(dt_raw_to_slice_hdr, 5) if dt_raw_to_slice_hdr is not None else None,
                "dt_raw_to_slice_available_s": round(dt_raw_to_slice_avail, 5) if dt_raw_to_slice_avail is not None else None,
                "online_confirmed": online_confirmed,
                "online_track_id": online_track_id,
                "online_frame_id": online_frame_id,
                "online_xy_sensor_m": list(online_xy_sensor) if online_xy_sensor is not None else None,
                "online_tf_transformed": online_tf_transformed,
                "t_confirm_online_s": round(t_confirm_online, 6) if t_confirm_online is not None else None,
                "dt_raw_to_confirm_online_s": round(dt_raw_to_conf_online, 5) if dt_raw_to_conf_online is not None else None,
                "rejected_pre_emergence_confirms": rejected_pre_emergence_confirms,
                "rejected_unverified_identity_confirms": rejected_unverified_identity_confirms,
                "offline_replay_confirmed": offline_confirmed,
                "t_confirm_offline_replay_s": round(t_confirm_offline, 6) if t_confirm_offline is not None else None,
                "dt_raw_to_confirm_offline_s": round(dt_raw_to_conf_offline, 5) if dt_raw_to_conf_offline is not None else None,
                "confirmed_primary": confirmed_primary,
                "confirm_source": confirm_source,
                "dt_raw_to_confirm_primary_s": round(dt_raw_to_conf_primary, 5) if dt_raw_to_conf_primary is not None else None,
                "notes": m.notes,
            }
        )

    # Compute continuous s_clear vs farthest detected on static step marks (or all marks if no static_step)
    static_marks = [r for r in mark_results if r["motion_mode"] == "static_step"] or mark_results
    sightline_summary = {
        "raw": compute_continuous_vs_farthest(static_marks, "raw_hit"),
        "slice": compute_continuous_vs_farthest(static_marks, "slice_retained"),
        "confirmed": compute_continuous_vs_farthest(static_marks, "confirmed_primary"),
        "n_marks_evaluated": len(static_marks),
    }

    # --- 5. Short-bag acceptance gate ---
    gate_checks = {
        "raw_cloud_present": has_raw_cloud,
        "raw_has_per_point_time_and_ring": bool(has_raw_time and has_raw_ring),
        "slice_topic_present": has_slice,
        "tf_sensor_and_slice_connected": bool(has_tf and tf_sensor_to_base_ok and tf_slice_to_sensor_ok),
        "online_tracker_event_present": has_online_tracker,
        "clocks_epoch_and_skew_ok": bool(
            clock_raw["transport_skew_ok"]
            and clock_slice["transport_skew_ok"]
            and (clock_tracker["transport_skew_ok"] if has_online_tracker else True)
        ),
        "revisit_period_measured": revisit["median_s"] is not None,
        "traceable_causal_emergence_chain": any(r["causal_order_ok"] for r in mark_results) if mark_results else False,
    }
    if not marks:
        # If running schema-only smoke check without marks CSV, report clearly
        gate_checks["marks_csv_provided"] = False
    passed_strict = all(gate_checks.values())
    passed_with_offline_replay = (
        gate_checks["raw_cloud_present"]
        and gate_checks["raw_has_per_point_time_and_ring"]
        and gate_checks["slice_topic_present"]
        and gate_checks["tf_sensor_and_slice_connected"]
        and gate_checks["clocks_epoch_and_skew_ok"]
        and gate_checks["revisit_period_measured"]
        and (gate_checks["traceable_causal_emergence_chain"] if marks else True)
    )

    report = {
        "bag_path": str(bag_path),
        "storage_id": storage_id,
        "bag_duration_s": round(bag_dur_s, 3),
        "topics": {k: {"type": topic_types[k], "count": topic_counts.get(k, 0)} for k in sorted(topic_types)},
        "selected_topics": {
            "raw_cloud": raw_topic,
            "slice": slice_topic,
            "tracker_events": tracker_topic,
            "mark_events": mark_topic,
        },
        "raw_cloud_schema": raw_schema,
        "frames": {
            "base_frame": base_frame,
            "sensor_frame": sensor_frame,
            "slice_frame": slice_frame,
            "eval_frame": eval_frame,
            "raw_leveled_for_eval": raw_leveled,
            "detected_tilt_pitch_deg": round(detected_pitch_deg, 2),
            "detected_tilt_roll_deg": round(detected_roll_deg, 2),
            "tf_sensor_to_base_ok": tf_sensor_to_base_ok,
            "tf_slice_to_sensor_ok": tf_slice_to_sensor_ok,
        },
        "rates_hz": {
            "raw_packet_hz": round(raw_pkt_hz, 3),
            "slice_packet_hz": round(slice_pkt_hz, 3),
            "measured_azimuth_revisit_hz": round(revisit["effective_hz_median"], 3) if revisit["effective_hz_median"] else None,
        },
        "clock_alignment": {
            "raw_cloud": clock_raw,
            "slice": clock_slice,
            "online_tracker": clock_tracker,
        },
        "tf_edges": {"dynamic": tf_edges, "static": tf_static_edges},
        "revisit_period": {k: v for k, v in revisit.items() if k not in ("az_centers_deg", "per_bin_median_s", "per_bin_p95_s")},
        "self_occlusion": {k: v for k, v in occlusion.items() if k not in ("az_centers_deg", "labels", "ref_hits", "near_hits", "any_hits")},
        "sightline_continuous_vs_farthest": sightline_summary,
        "preserved_failure_diagnostics": {
            "raw_visible_slice_dropped_marks": [r["mark_id"] for r in mark_results if r["status"] == "RAW_VISIBLE_SLICE_DROPPED"],
            "slice_visible_never_confirmed_marks": [r["mark_id"] for r in mark_results if r["status"] == "SLICE_VISIBLE_NEVER_CONFIRMED"],
            "occluded_no_raw_hit_marks": [r["mark_id"] for r in mark_results if r["status"] == "OCCLUDED_NO_RAW_HIT"],
        },
        "short_bag_gate": {
            "PASS_STRICT_ONLINE": passed_strict,
            "PASS_ALLOWING_OFFLINE_REPLAY": passed_with_offline_replay,
            "checks": gate_checks,
        },
        "mark_results": mark_results,
    }

    report_path = out_dir / "stage0_bag_report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    # Save per-mark CSV
    csv_path = out_dir / "stage0_per_mark_summary.csv"
    if mark_results:
        flat_fields = [
            "stance_id", "trial_id", "mark_id", "s_cross_lane_m", "motion_mode", "time_source", "status",
            "causal_order_ok", "raw_hit", "t_raw_first_s", "raw_pts_first_frame", "raw_pts_in_slice_z_first_frame",
            "raw_pts_median_per_frame", "raw_pts_max_per_frame",
            "slice_retained", "t_slice_first_header_s", "t_slice_first_bag_rx_s", "t_slice_tracker_rx_s",
            "t_slice_first_available_s", "slice_avail_source", "slice_linked_by_header_stamp",
            "slice_pts_first_frame", "slice_pts_median_per_frame", "dt_raw_to_slice_header_s", "dt_raw_to_slice_available_s",
            "online_confirmed", "online_track_id", "online_frame_id", "online_tf_transformed",
            "t_confirm_online_s", "dt_raw_to_confirm_online_s",
            "offline_replay_confirmed", "t_confirm_offline_replay_s", "dt_raw_to_confirm_offline_s",
            "confirm_source", "notes",
        ]
        with csv_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=flat_fields, extrasaction="ignore")
            writer.writeheader()
            for r in mark_results:
                writer.writerow(r)

    # Generate diagnostic plots
    confirm_label = "Online" if has_online_tracker else ("Offline Replay" if args.allow_offline_replay else "Missing Topic")
    make_mark_matrix_plot(mark_results, sightline_summary, out_dir / "stage0_mark_matrix.png", confirm_label)
    make_revisit_and_occlusion_plot(revisit, occlusion, out_dir / "stage0_revisit_and_occlusion.png")

    # --- Console Summary ---
    print("=" * 72)
    print(f"STAGE 0 SHORT-BAG CHECK: {bag_path.name} ({storage_id}, {bag_dur_s:.2f} s)")
    print("=" * 72)
    print(f"  Raw Cloud ({raw_topic}): {len(raw_frames)} msgs ({raw_pkt_hz:.2f} Hz pkt), fields={raw_fields}")
    print(
        f"    -> per-point time={has_raw_time} ({(raw_schema or {}).get('time_mode')}), ring={has_raw_ring}, "
        f"lag_med={clock_raw['median_lag_s']*1000 if clock_raw['median_lag_s'] is not None else float('nan'):.1f}ms "
        f"(p95={clock_raw['p95_lag_s']*1000 if clock_raw['p95_lag_s'] is not None else float('nan'):.1f}ms, skew_ok={clock_raw['transport_skew_ok']})"
    )
    if revisit["median_s"] is not None:
        print(f"    -> MEASURED azimuth revisit T_revisit: median={revisit['median_s']*1000:.1f} ms "
              f"(p05={revisit['p05_s']*1000:.1f}, p95={revisit['p95_s']*1000:.1f} ms -> {revisit['effective_hz_median']:.2f} Hz)")
    print(
        f"  Slice Input ({slice_topic}): {len(slice_frames)} msgs ({slice_pkt_hz:.2f} Hz), "
        f"lag_med={clock_slice['median_lag_s']*1000 if clock_slice['median_lag_s'] is not None else float('nan'):.1f}ms "
        f"(skew_ok={clock_slice['transport_skew_ok']})"
    )
    print(
        f"  Online Tracker ({tracker_topic}): {len(online_events)} events, "
        f"skew_ok={clock_tracker['transport_skew_ok']}"
    )
    if not has_online_tracker:
        print("  [!] WARNING: Online tracker confirmation topic is MISSING or EMPTY!")
        print("      Offline script can only compute OFFLINE_REPLAY_ONLY confirmation (pass --allow-offline-replay to inspect).")
    print(
        f"  TF connectivity: static={len(tf_static_edges)}, dynamic={len(tf_edges)}, "
        f"sensor->base({sensor_frame}->{base_frame})={tf_sensor_to_base_ok}, slice->sensor={tf_slice_to_sensor_ok}"
    )
    print(f"  Self-occlusion reference: enabled={occlusion['reference_enabled']}, occluded_sectors_deg={occlusion['occluded_sectors_deg']}")

    if mark_results:
        print("-" * 72)
        print("  PER-MARK CHAIN (Raw 3D -> Slice Avail -> Causal Confirmation):")
        for r in sorted(mark_results, key=lambda x: (x["motion_mode"], x["s_cross_lane_m"])):
            dts = f"{r['dt_raw_to_slice_available_s']*1000:+.0f}ms" if r["dt_raw_to_slice_available_s"] is not None else "N/A"
            dtc = f"{r['dt_raw_to_confirm_primary_s']*1000:+.0f}ms" if r["dt_raw_to_confirm_primary_s"] is not None else "N/A"
            tid = r["online_track_id"] or "-"
            tf_tag = "(TF)" if r["online_tf_transformed"] else ""
            src_tag = f"[{r['slice_avail_source']}]" if r["slice_avail_source"] != "none" else ""
            print(
                f"    {r['mark_id']:10s} s={r['s_cross_lane_m']:4.2f}m [{r['status']:28s}] "
                f"raw={r['raw_pts_first_frame']:2d}p(inZ={r['raw_pts_in_slice_z_first_frame']:2d}) "
                f"slice={r['slice_pts_first_frame']:2d}p dt_slc={dts:>7s}{src_tag} dt_cnf={dtc:>7s} tid={tid}{tf_tag}"
            )
        print("-" * 72)
        for stage in ("raw", "slice", "confirmed"):
            ss = sightline_summary[stage]
            gap_note = f"  [GAP at {ss['first_occluded_gap_mark']} s={ss['first_occluded_gap_s_m']}m!]" if ss["has_near_occlusion_gap"] else ""
            print(
                f"  Sightline [{stage:9s}]: continuous s_clear = {ss['s_clear_continuous_m']:.2f} m "
                f"({ss['continuous_last_mark']})  vs  farthest detected = {ss['s_farthest_detected_m']:.2f} m "
                f"({ss['farthest_detected_mark']}){gap_note}"
            )

    print("=" * 72)
    if passed_strict:
        print("  GATE RESULT: PASS (strict online chain verified)")
    elif args.allow_offline_replay and passed_with_offline_replay:
        print("  GATE RESULT: PARTIAL PASS (offline replay only; online tracker topic missing)")
    else:
        failed = [k for k, v in gate_checks.items() if not v]
        print(f"  GATE RESULT: FAIL -> failed checks: {failed}")
    print(f"  Outputs saved to: {out_dir}")
    print("=" * 72)
    return 0 if (passed_strict or (args.allow_offline_replay and passed_with_offline_replay)) else 1


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Stage 0 Center-L2 Short-Bag Inspector & Bench Analyzer")
    p.add_argument("--bag", required=True, help="Path to rosbag2 directory")
    p.add_argument("--marks-csv", default=None, help="CSV of numbered target marks and ROI coordinates")
    p.add_argument("--meta-yaml", default=None, help="YAML of stance metadata, extrinsics, slicer & ref occlusion")
    p.add_argument("--out-dir", required=True, help="Output directory for JSON, CSV, and PNG plots")
    p.add_argument("--storage-id", default=None, help="Override rosbag2 storage id (sqlite3 / mcap)")
    p.add_argument("--raw-topic", default=None, help="Raw 3D PointCloud2 topic (default: /unilidar/cloud)")
    p.add_argument("--slice-topic", default=None, help="Sliced LaserScan or PointCloud2 topic (default: /scan)")
    p.add_argument("--tracker-topic", default=None, help="Online tracker confirmation topic (default: /tracker/confirm_events)")
    p.add_argument("--mark-topic", default=None, help="In-bag target mark event topic (default: /stage0/mark_event)")
    p.add_argument("--slice-z-min", type=float, default=None, help="Slicer z_min [m] for diagnosing raw-vs-slice drops")
    p.add_argument("--slice-z-max", type=float, default=None, help="Slicer z_max [m] for diagnosing raw-vs-slice drops")
    p.add_argument("--az-bin-deg", type=float, default=5.0, help="Azimuth bin width [deg] for revisit measurement")
    p.add_argument("--self-occ-ref-min", type=float, default=None, help="Enable ref-backed self-occlusion with min range [m]")
    p.add_argument("--self-occ-ref-max", type=float, default=None, help="Enable ref-backed self-occlusion with max range [m]")
    p.add_argument("--allow-offline-replay", action="store_true", help="Allow explicitly labeled OFFLINE_REPLAY_ONLY confirmation if online topic missing")
    return p


if __name__ == "__main__":
    sys.exit(inspect_stage0_bag(build_arg_parser().parse_args()))
