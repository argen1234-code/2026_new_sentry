#!/usr/bin/env python3
"""One-shot TF check: map->base_footprint pose (+dev vs a reference) and the
/odometry-vs-TF difference, all in a single process.

    python3 tools/nav_tune/tf_check.py --ref -0.05 -0.05
    ->  "pose -0.03 0.01 0.02 dev 0.07 odom_diff 0.04 ok 1"

Replaces the per-check `ros2 run tf2_ros tf2_echo` spawns in nav_round.sh /
run_baseline_2trips.sh (each spawn costs 1.5-3 s).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", nargs=2, type=float, default=[-0.05, -0.05])
    # 阶段65：锚点朝向判据（位置过、朝向错曾导致带 28° 误差上路撞车）
    ap.add_argument("--ref-yaw", type=float, default=None)
    ap.add_argument("--yaw-tol", type=float, default=0.20)
    ap.add_argument("--timeout", type=float, default=6.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("tf_check")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    odom = {}
    node.create_subscription(Odometry, "/odometry", lambda m: odom.update(
        x=m.pose.pose.position.x, y=m.pose.pose.position.y), 10)

    deadline = time.time() + args.timeout
    pose = None
    odom_base = None
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tr = buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            t, q = tr.transform.translation, tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pose = (t.x, t.y, yaw)
            tr2 = buf.lookup_transform("odom", "base_footprint", rclpy.time.Time())
            odom_base = (tr2.transform.translation.x, tr2.transform.translation.y)
            if odom:
                break
        except Exception:
            pass

    if pose is None:
        print("pose none dev 9.99 odom_diff 9.99 ok 0")
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)

    dev = math.hypot(pose[0] - args.ref[0], pose[1] - args.ref[1])
    # /odometry 与 TF odom->base 的位置差（同一 odom 系，不能拿 map 位姿去比）
    odiff = (math.hypot(odom["x"] - odom_base[0], odom["y"] - odom_base[1])
             if (odom and odom_base) else 9.99)
    yaw_dev = (abs(math.atan2(math.sin(pose[2] - args.ref_yaw),
                              math.cos(pose[2] - args.ref_yaw)))
               if args.ref_yaw is not None else 0.0)
    ok = 1 if (dev <= 0.20 and odiff <= 0.30 and yaw_dev <= args.yaw_tol) else 0
    print(f"pose {pose[0]:.3f} {pose[1]:.3f} {pose[2]:.3f} dev {dev:.2f} "
          f"yaw_dev {yaw_dev:.2f} odom_diff {odiff:.2f} ok {ok}")
    node.destroy_node(); rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
