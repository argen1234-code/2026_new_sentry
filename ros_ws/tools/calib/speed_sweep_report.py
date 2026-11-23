#!/usr/bin/env python3
"""Summarize a chassis speed sweep recording (read-only).

    python3 tools/calib/speed_sweep_report.py ~/bags/chassis_speed47_xxxx

Segments consecutive non-zero /unified_cmd.vx periods (each +x / -x leg of
chassis_motion_probe --run2m) and reports per leg: command level, steady body
speed (TF odom->base_footprint; /odometry's child frame is the spinning gimbal
frame), gain, four wheel speeds, wheel torque p50/p95, max motor temp, world
direction error and stopping distance. Cross-checks body speed against
wheel_mean * sqrt(2) (omni 45 deg).
"""

import argparse
import math
import statistics

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sentry_interfaces.msg import ChassisState, UnifiedCmd
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(
        topics=["/unified_cmd", "/tf", "/chassis/state", "/odometry"]))
    cmds, odom, base, ch = [], [], [], []
    while r.has_next():
        topic, data, ts = r.read_next()
        t = ts * 1e-9
        if topic == "/unified_cmd":
            m = deserialize_message(data, UnifiedCmd)
            cmds.append((t, m.vx_mm_s / 1000.0))
        elif topic == "/odometry":
            m = deserialize_message(data, Odometry)
            p = m.pose.pose.position
            odom.append((t, p.x, p.y, 0.0))
        elif topic == "/tf":
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    p = tr.transform.translation
                    base.append((t, p.x, p.y, yaw_of(tr.transform.rotation)))
        else:
            m = deserialize_message(data, ChassisState)
            cur = list(m.current_a) if hasattr(m, "current_a") else [0.0] * 4
            ch.append((t, list(m.speed_mps), [abs(v) for v in cur],
                       list(m.temp_motor_c)))
    for L in (cmds, odom, base, ch):
        L.sort(key=lambda x: x[0])
    return cmds, odom, base, ch


def at(rows, t):
    lo, hi = 0, len(rows) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if rows[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return rows[lo]


def segments(cmds):
    out = []
    cur = []
    last_t = None
    for t, vx in cmds:
        if abs(vx) >= 0.05:
            if cur and last_t is not None and t - last_t > 0.5:
                out.append(cur)
                cur = []
            if cur and (vx > 0) != (cur[-1][1] > 0):
                out.append(cur)
                cur = []
            cur.append((t, vx))
            last_t = t
        elif cur:
            out.append(cur)
            cur = []
            last_t = None
    if cur:
        out.append(cur)
    return [s for s in out if s[-1][0] - s[0][0] >= 0.6]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    args = ap.parse_args()
    cmds, odom, base, ch = load(args.bag)
    segs = segments(cmds)
    print(f"bag {args.bag}  legs {len(segs)}")
    print("cmd   dur  body_v gain  dir_err  stop_d | wheels(|v|)            "
          "wheel_mean*1.41  current p50/p95/max A  temp_max")
    for s in segs:
        t0, t1 = s[0][0], s[-1][0]
        cmd = statistics.median(abs(v) for _, v in s)
        mid0 = t0 + 0.25 * (t1 - t0)
        mid1 = t0 + 0.75 * (t1 - t0)
        # /odometry's position is the chassis (its yaw is the spinning gimbal
        # frame); use TF odom->base only for the heading reference.
        bm = [r for r in odom if mid0 <= r[0] <= mid1]
        if len(bm) < 3:
            continue
        dt = bm[-1][0] - bm[0][0]
        dist = math.hypot(bm[-1][1] - bm[0][1], bm[-1][2] - bm[0][2])
        v = dist / dt if dt > 0 else 0.0
        yaw0 = at(base, t0)[3] if base else 0.0
        wx, wy = bm[-1][1] - bm[0][1], bm[-1][2] - bm[0][2]
        interp = (math.degrees(math.atan2(wy, wx) - yaw0) + 180.0) % 360.0 - 180.0
        cm = [r for r in ch if mid0 <= r[0] <= mid1]
        wheels = ([statistics.median(abs(r[1][i]) for r in cm) for i in range(4)]
                  if cm else [0, 0, 0, 0])
        wmean = statistics.mean(wheels) if wheels else 0.0
        cur = ([x for r in cm for x in r[2]] if cm else [0.0])
        c50, c95 = np.percentile(cur, 50), np.percentile(cur, 95)
        cmax = max(cur) if cur else 0.0
        tmax = max((max(r[3]) for r in cm), default=0)
        # stopping distance after the leg (odometry position, chassis)
        p_end = at(odom, t1)
        stop_d = float("nan")
        after = [r for r in odom if t1 <= r[0] <= t1 + 2.0]
        if after:
            stop_d = math.hypot(after[-1][1] - p_end[1], after[-1][2] - p_end[2])
        print(f"{cmd:5.2f} {t1-t0:5.2f}s {v:5.2f} {v/cmd:5.2f} {interp:+6.1f}  "
              f"{stop_d*100:5.1f}cm | "
              + " ".join(f"{w:5.2f}" for w in wheels)
              + f"  {wmean*1.414:6.2f}  {c50:5.2f}/{c95:5.2f}/{cmax:5.2f}  {tmax:3d}C")


if __name__ == "__main__":
    main()
