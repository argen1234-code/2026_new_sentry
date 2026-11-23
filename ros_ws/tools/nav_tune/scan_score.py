#!/usr/bin/env python3
"""独立于 GICP 的"扫描对地图"打分：给出若干候选 map->base_footprint 位姿，
输出墙点（0.15–2.0 m 高）到最近占用格的平均距离；越小越吻合。

    python3 tools/nav_tune/scan_score.py X Y YAW [X Y YAW ...]

用于验证起跑位姿：不采信定位的自述，直接用 /registered_scan 判车到底在哪。
"""
import math
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros

MAP = ("/home/gzu-prink/2026_new_sentry/ros_ws/src/sentry_navigation/"
       "pb2025_nav_bringup/map/reality/lab_1124.pgm")
RES, OX, OY = 0.05, -8.8, -15.6


def load_map():
    with open(MAP, "rb") as f:
        assert f.readline().strip() == b"P5"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = [int(v) for v in line.split()]
        f.readline()
        img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    occ = img < (1.0 - 0.65) * 255
    ys, xs = np.nonzero(occ)
    return np.column_stack([xs * RES + OX + RES / 2, (h - 1 - ys) * RES + OY + RES / 2])


def grab_cloud(timeout=10.0):
    rclpy.init()
    n = Node("scan_score")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    box = {}
    n.create_subscription(PointCloud2, "/registered_scan", lambda m: box.setdefault("m", m), 1)
    t0 = time.time()
    while time.time() - t0 < timeout and "m" not in box:
        rclpy.spin_once(n, timeout_sec=0.1)
    if "m" not in box:
        print("NO CLOUD"); sys.exit(1)
    m = box["m"]
    pts = np.asarray(point_cloud2.read_points_numpy(m, field_names=("x", "y", "z")),
                     dtype=np.float64).reshape(-1, 3)
    t = None
    t0 = time.time()
    while time.time() - t0 < 3 and t is None:
        rclpy.spin_once(n, timeout_sec=0.1)
        try:
            t = buf.lookup_transform("base_footprint", m.header.frame_id, rclpy.time.Time())
        except Exception:
            pass
    n.destroy_node(); rclpy.shutdown()
    if t is None:
        print("NO TF"); sys.exit(1)
    tr, q = t.transform.translation, t.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    pb = np.empty_like(pts)
    pb[:, 0] = c * pts[:, 0] - s * pts[:, 1] + tr.x
    pb[:, 1] = s * pts[:, 0] + c * pts[:, 1] + tr.y
    pb[:, 2] = pts[:, 2] + tr.z
    return pb, m.header.frame_id


def score(tree, pts_base, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    mx = c * pts_base[:, 0] - s * pts_base[:, 1] + x
    my = s * pts_base[:, 0] + c * pts_base[:, 1] + y
    d, _ = tree.query(np.column_stack([mx, my]), workers=-1)
    return float(np.mean(d)), float(np.percentile(d, 90)), float(np.mean(d < 0.10))


def main():
    tree = cKDTree(load_map())
    pts, frame = grab_cloud()
    wall = pts[(pts[:, 2] > 0.15) & (pts[:, 2] < 2.0)]
    print(f"cloud frame={frame} total={len(pts)} wall={len(wall)}")
    cands = [tuple(map(float, sys.argv[i:i + 3])) for i in range(1, len(sys.argv) - 2, 3)]
    for x, y, yaw in cands:
        m, p90, good = score(tree, wall, x, y, yaw)
        print(f"x={x:6.2f} y={y:6.2f} yaw={yaw:6.3f}  mean={m:.3f} p90={p90:.3f} frac<0.10={good:.2f}")


if __name__ == "__main__":
    main()
