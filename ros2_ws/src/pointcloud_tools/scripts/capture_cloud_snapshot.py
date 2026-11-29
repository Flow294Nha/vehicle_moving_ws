#!/usr/bin/env python3
"""Capture a rolling window of PointCloud2 messages and save them as one PCD file."""

import argparse
import pathlib
import threading
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def write_ascii_pcd(path, points):
    points = np.asarray(points, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 4:
        raise ValueError("PCD writer expects an Nx4 array of x, y, z, intensity")

    header = [
        "# .PCD v0.7 - Point Cloud Data file format",
        "VERSION 0.7",
        "FIELDS x y z intensity",
        "SIZE 4 4 4 4",
        "TYPE F F F F",
        "COUNT 1 1 1 1",
        f"WIDTH {len(points)}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {len(points)}",
        "DATA ascii",
    ]

    path = pathlib.Path(path)
    with path.open("w", encoding="utf-8") as stream:
        stream.write("\n".join(header) + "\n")
        for point in points:
            stream.write(f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} {point[3]:.6f}\n")


def cloud_to_points(cloud):
    cloud_points = np.array(
        list(read_points(cloud, field_names=("x", "y", "z", "intensity"))))
    points = np.zeros((len(cloud_points), 4), dtype=np.float32)
    points[:, 0] = cloud_points["x"]
    points[:, 1] = cloud_points["y"]
    points[:, 2] = cloud_points["z"]
    if "intensity" in cloud_points.dtype.names:
        points[:, 3] = cloud_points["intensity"]
    return points


class SnapshotNode(Node):
    def __init__(self, args):
        super().__init__("cloud_snapshot_node")
        self.args = args
        self.buffer = deque(maxlen=args.frames)
        self.stop_event = threading.Event()

        self.subscription = self.create_subscription(
            PointCloud2, args.topic, self.callback, 10)

    def callback(self, cloud):
        self.buffer.append(cloud_to_points(cloud))

    def spin_until_stopped(self):
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(self)
        while rclpy.ok() and not self.stop_event.is_set():
            executor.spin_once(timeout_sec=0.2)

    def save(self):
        if not self.buffer:
            raise RuntimeError("No point cloud frames were received")

        merged = np.vstack(list(self.buffer))
        write_ascii_pcd(self.args.output, merged)
        print(
            f"Saved {len(self.buffer)} frames, {len(merged)} points to {self.args.output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("-o", "--output", required=True, help="Output PCD file path")
    parser.add_argument(
        "-t", "--topic", default="/unilidar/cloud",
        help="PointCloud2 topic to subscribe to")
    parser.add_argument(
        "-f", "--frames", type=int, default=18,
        help="Number of recent frames to accumulate before saving")
    parser.add_argument(
        "--auto", action="store_true",
        help="Save automatically after receiving the requested number of frames")
    args = parser.parse_args()

    rclpy.init()
    node = SnapshotNode(args)

    spin_thread = threading.Thread(target=node.spin_until_stopped, daemon=True)
    spin_thread.start()

    if args.auto:
        while rclpy.ok() and len(node.buffer) < args.frames:
            threading.Event().wait(0.2)
        node.stop_event.set()
        node.save()
    else:
        print(
            f"Buffering the latest {args.frames} frames from {args.topic}. "
            "Press Enter to save, then Ctrl+C to exit.")
        input()
        node.save()
        node.stop_event.set()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
