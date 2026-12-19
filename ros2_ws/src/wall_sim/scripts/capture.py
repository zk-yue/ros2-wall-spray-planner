#!/usr/bin/env python3
"""Accumulate stationary PointCloud2 frames into a binary XYZ PCD, in metres."""

import argparse
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy


def save_pcd(path, points, ascii_format):
    header = f"""# .PCD v0.7
VERSION 0.7
FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
WIDTH {len(points)}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {len(points)}
DATA {"ascii" if ascii_format else "binary"}
"""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(header.encode("ascii"))
        if ascii_format:
            np.savetxt(stream, points, fmt="%.9g")
            return
        points.astype("<f4", copy=False).tofile(stream)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/scan/livox")
    parser.add_argument("--ascii", action="store_true", help="Write plain-text XYZ data")
    parser.add_argument("--frames", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=90)
    parser.add_argument("--output", type=Path, default=Path("outputs/ros2/room.pcd"))
    args = parser.parse_args(remove_ros_args()[1:])
    if args.frames < 1 or not 0 < args.timeout < float("inf"):
        parser.error("frames and timeout must be positive")
    if args.output.exists():
        parser.error(f"{args.output} already exists, specify another --output")
    rclpy.init()
    node = rclpy.create_node("wall_capture")
    frames = []
    stamps = []
    frame_ids = set()

    def receive(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        xyz = read_points_numpy(msg, field_names=["x", "y", "z"])
        xyz = xyz[np.isfinite(xyz).all(axis=1) & (xyz != 0).any(axis=1)]
        if len(xyz):
            frame_ids.add(msg.header.frame_id)
            stamps.append(stamp)
            frames.append(xyz)

    try:
        node.create_subscription(PointCloud2, args.topic, receive, qos_profile_sensor_data)
        deadline = monotonic() + args.timeout
        while rclpy.ok() and len(frames) < args.frames and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
        if len(frames) != args.frames:
            parser.error(f"received {len(frames)}/{args.frames} nonempty frames on {args.topic}")
        if len(frame_ids) != 1 or np.any(np.diff(stamps) <= 0):
            parser.error("frame changed or timestamps did not advance during capture")
        points = np.concatenate(frames)
        save_pcd(args.output, points, args.ascii)
        print(
            f"{len(frames)} frames ({stamps[0]:.3f} to {stamps[-1]:.3f} s) in {frame_ids.pop()}: "
            f"{len(points)} points saved to {args.output}"
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
