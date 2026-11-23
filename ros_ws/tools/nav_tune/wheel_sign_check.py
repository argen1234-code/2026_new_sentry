#!/usr/bin/env python3
"""Check whether published wheel-joint signs match the physical rolling direction.

    python3 tools/nav_tune/wheel_sign_check.py ~/bags/wheelsign_xxx

Robot velocity comes from TF odom->base_footprint (the chassis frame; /odometry
is the spinning gimbal frame). For each wheel the rolling direction t_i is
computed from the URDF: u = R(base_footprint->wheel_link) * joint axis, then
t = u x z_hat. A correctly signed joint satisfies sign(velocity) = sign(v . t).

Output: per-wheel agreement fraction; if one relation dominates for all wheels,
the verdict says whether to flip the published signs.
"""

import argparse
import bisect
import math
import xml.etree.ElementTree as ET

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

WHEELS = ["wheel_front_right_joint", "wheel_back_right_joint",
          "wheel_back_left_joint", "wheel_front_left_joint"]


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_axes(path):
    root = ET.parse(path).getroot()
    joints = {}
    for j in root.iter("joint"):
        child = j.find("child").get("link")
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else "0 0 0".split())]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else "0 0 0".split())]
        ax = j.find("axis")
        axis = [float(v) for v in (ax.get("xyz").split() if ax is not None else "0 0 1".split())]
        joints[child] = (j.find("parent").get("link"), np.array(xyz), np.array(rpy),
                         np.array(axis))
    axes = {}
    for name, link in ((n, n.replace("_joint", "")) for n in WHEELS):
        R = np.eye(3)
        cur = link
        while cur in joints:
            parent, xyz, rpy, axis = joints[cur]
            R = rpy_matrix(rpy) @ R
            cur = parent
        # The joint frame is the child link frame, so the axis in that chain.
        u = R @ joints[link][3]
        u = u / (np.linalg.norm(u) or 1.0)
        t = np.cross(u, np.array([0.0, 0.0, 1.0]))[:2]
        n = np.linalg.norm(t) or 1.0
        axes[name] = t / n
    return axes


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/tf", "/joint_states"]))
    base, js = [], []
    while r.has_next():
        topic, data, ts = r.read_next()
        if topic == "/tf":
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    p = tr.transform.translation
                    q = tr.transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
                    base.append((ts * 1e-9, p.x, p.y, yaw))
        else:
            m = deserialize_message(data, JointState)
            js.append((ts * 1e-9, dict(zip(m.name, m.velocity))))
    base.sort(key=lambda x: x[0])
    js.sort(key=lambda x: x[0])
    return base, js


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--urdf", default="/home/gzu-prink/2026_new_sentry/ros_ws/src/"
                                     "sentry_description/urdf/sentry_2026_full.urdf")
    args = ap.parse_args()
    axes = urdf_axes(args.urdf)
    base, js = load(args.bag)
    if len(base) < 20 or len(js) < 20:
        raise SystemExit("not enough TF/joint samples")
    ts = [b[0] for b in base]
    agree = {w: 0 for w in WHEELS}
    total = {w: 0 for w in WHEELS}
    for t, jv in js:
        i = bisect.bisect_left(ts, t)
        k = bisect.bisect_left(ts, t - 0.3)
        if i <= k or i >= len(base):
            continue
        dt = base[i][0] - base[k][0]
        v_od = np.array([(base[i][1] - base[k][1]) / dt,
                         (base[i][2] - base[k][2]) / dt])
        yaw = base[i][3]
        c, s = math.cos(-yaw), math.sin(-yaw)
        v = np.array([c * v_od[0] - s * v_od[1], s * v_od[0] + c * v_od[1]])
        if np.linalg.norm(v) < 0.2:
            continue
        for w in WHEELS:
            if w not in jv or abs(jv[w]) < 0.02:
                continue
            exp = np.dot(v, axes[w]) > 0
            total[w] += 1
            agree[w] += (exp == (jv[w] > 0))
    print(f"{'wheel':24s} {'n':>5s} {'agree':>7s}  rolling dir (x,y)   verdict")
    flip = []
    for w in WHEELS:
        n = total[w]
        a = agree[w] / n if n else 0.0
        verdict = ("published = +physical" if a >= 0.9 else
                   "published = -physical (FLIP)" if a <= 0.1 else
                   "mixed / inconclusive")
        flip.append(verdict)
        print(f"{w:24s} {n:5d} {a:7.2f}  ({axes[w][0]:+.2f},{axes[w][1]:+.2f})  {verdict}")
    if all("+physical" in v for v in flip):
        print("verdict: signs correct, do not flip")
    elif all("-physical" in v for v in flip):
        print("verdict: all four flipped, flip WHEEL_JOINT_SIGNS")
    else:
        print("verdict: mixed, do NOT flip; check wheel assembly / firmware directions")


if __name__ == "__main__":
    main()
