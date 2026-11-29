#!/usr/bin/env python3
"""Extract one PointCloud2 frame from a rosbag and save it as an ASCII PCD file."""

import argparse
import pathlib

import numpy as np

from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rclpy.serialization import deserialize_message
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_path")
    parser.add_argument("-o", "--output", required=True, help="Output PCD file path")
    parser.add_argument(
        "-t", "--topic", default="/unilidar/cloud",
        help="PointCloud2 topic to read from the bag")
    parser.add_argument(
        "-n", "--frame", type=int, default=0,
        help="Zero-based frame index to extract")
    parser.add_argument(
        "--last", action="store_true",
        help="Extract the last frame instead of the first frame")
    args = parser.parse_args()

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=args.bag_path, storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr"))
    reader.set_filter(StorageFilter(topics=[args.topic]))

    if not reader.has_next():
        raise RuntimeError(f"Topic {args.topic} not found in {args.bag_path}")

    selected = None
    last_points = None
    frame_count = 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        cloud = deserialize_message(data, PointCloud2)
        cloud_points = np.array(
            list(read_points(cloud, field_names=("x", "y", "z", "intensity"))))
        points = np.zeros((len(cloud_points), 4), dtype=np.float32)
        points[:, 0] = cloud_points["x"]
        points[:, 1] = cloud_points["y"]
        points[:, 2] = cloud_points["z"]
        if "intensity" in cloud_points.dtype.names:
            points[:, 3] = cloud_points["intensity"]
        if points.size == 0:
            continue

        if args.last:
            last_points = points
        elif frame_count == args.frame:
            selected = points
            break
        frame_count += 1

    if args.last:
        selected = last_points
    if selected is None:
        raise RuntimeError(f"Requested frame is out of range for {args.topic}")

    write_ascii_pcd(args.output, selected)
    print(
        f"Wrote {len(selected)} points from frame "
        f"{'last' if args.last else args.frame} to {args.output}")


if __name__ == "__main__":
    main()
