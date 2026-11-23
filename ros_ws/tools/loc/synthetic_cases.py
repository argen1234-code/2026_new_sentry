#!/usr/bin/env python3
"""Generate two stationary registration fixtures with a known map pose."""

import argparse
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


def write_pcd(path, points):
    with path.open("w") as stream:
        stream.write("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n")
        stream.write(f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n")
        np.savetxt(stream, points, fmt="%.6f")


def room_points():
    theta, z = np.meshgrid(np.linspace(0, 2 * np.pi, 180, endpoint=False),
                           np.linspace(-0.4, 0.9, 24))
    radius = 0.9 + 0.15 * np.cos(3 * theta) + 0.08 * np.sin(2 * theta + 0.6)
    walls = np.column_stack(((radius * np.cos(theta)).ravel(), (radius * np.sin(theta)).ravel(),
                             z.ravel()))
    x, y = np.meshgrid(np.linspace(-0.55, 0.55, 26), np.linspace(-0.55, 0.55, 26))
    floor = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.4)))
    return np.vstack((walls, floor)).astype(np.float32)


def transform(parent, child, stamp):
    frame = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
    frame.transform.rotation.w = 1.0
    return frame


def make_bag(path, points):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    for name, type_name in (("/tf", "tf2_msgs/msg/TFMessage"),
                            ("/tf_static", "tf2_msgs/msg/TFMessage"),
                            ("/registered_scan", "sensor_msgs/msg/PointCloud2")):
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=name, type=type_name, serialization_format="cdr"))
    start = 1_700_000_000 * 10**9
    static_frames = TFMessage(transforms=[
        transform("base_footprint", "front_mid360", Time()),
        transform("base_footprint", "gimbal_yaw", Time()),
    ])
    writer.write("/tf_static", serialize_message(static_frames), start)
    for tick in range(120):
        stamp_ns = start + tick * 100_000_000
        seconds, nanoseconds = divmod(stamp_ns, 10**9)
        stamp = Time(sec=seconds, nanosec=nanoseconds)
        frames = TFMessage(transforms=[transform("odom", "base_footprint", stamp),
                                       transform("map", "odom", stamp)])
        writer.write("/tf", serialize_message(frames), stamp_ns)
        scan = create_cloud_xyz32(Header(stamp=stamp, frame_id="odom"), points)
        writer.write("/registered_scan", serialize_message(scan), stamp_ns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    output = parser.parse_args().output.resolve()
    output.mkdir(parents=True)
    points = room_points()
    make_bag(output / "bag", points)
    write_pcd(output / "scan.pcd", points)
    write_pcd(output / "unique.pcd", points)
    write_pcd(output / "repeated.pcd", np.vstack((points, points + [3.0, 0.0, 0.0])))
    np.savetxt(output / "viewpoints.csv", [[0, 0, 0], [3, 0, 0]], delimiter=",")
    cases = {
        name: {"bag": str(output / "bag"), "pcd": str(output / f"{pcd}.pcd"),
               "init_pose": [offset, 0, 0, 0, 0, 0], "reference": "synthetic_known_pose"}
        for name, pcd, offset in (("S1-synthetic", "repeated", 3.0),
                                  ("S4-synthetic", "unique", 0.5))
    }
    (output / "scenarios.json").write_text(json.dumps(cases, indent=2) + "\n")


if __name__ == "__main__":
    main()
