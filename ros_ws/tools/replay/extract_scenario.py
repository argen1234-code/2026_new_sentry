#!/usr/bin/env python3
"""Extract a replay scenario from a real-robot recording.

    python3 extract_scenario.py ~/bags/lab1121_nav_1542 \
        --map <lab_1121.yaml> --out scenario_1121.json

What it measures (all read-only):
  map_odom  median of TF map->odom (x, y, z, yaw) + the z range
  init      first TF odom->base_footprint pose (the chassis, NOT /odometry:
            /odometry's child frame is the gimbal frame and its yaw spins)
  goals     /goal_pose entries with t relative to the bag start, cross-checked
            against the /plan endpoint switches

The output matches the keys run_variant.py / sweep.py expect.
"""

import argparse
import json
import math
import statistics

import rosbag2_py
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

TOPICS = ["/tf", "/goal_pose", "/plan"]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def bag_start(path):
    meta = yaml.safe_load(open(path + "/metadata.yaml"))["rosbag2_bagfile_information"]
    start = meta["starting_time"]
    key = "nanoseconds_since_epoch" if "nanoseconds_since_epoch" in start else "nanoseconds"
    return int(start[key]) * 1e-9, meta["duration"]["nanoseconds"] * 1e-9


def load(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    mo, base, goals, plan_ends = [], [], [], []
    while r.has_next():
        topic, data, stamp = r.read_next()
        t = stamp * 1e-9
        if topic == "/tf":
            for tr in deserialize_message(data, TFMessage).transforms:
                p = tr.transform.translation
                if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                    mo.append((t, p.x, p.y, p.z, yaw_of(tr.transform.rotation)))
                elif tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    base.append((t, p.x, p.y, yaw_of(tr.transform.rotation)))
        elif topic == "/goal_pose":
            m = deserialize_message(data, PoseStamped)
            goals.append((t, m.header.frame_id, m.pose.position.x, m.pose.position.y,
                          yaw_of(m.pose.orientation)))
        elif topic == "/plan":
            m = deserialize_message(data, Path)
            if m.poses:
                p = m.poses[-1].pose.position
                plan_ends.append((t, p.x, p.y, yaw_of(m.poses[-1].pose.orientation)))
    return mo, base, goals, plan_ends


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    t_start, dur = bag_start(args.bag)
    mo, base, goals, plan_ends = load(args.bag)
    if not mo:
        raise SystemExit("no map->odom in /tf")
    if not base:
        raise SystemExit("no odom->base_footprint in /tf; cannot locate the chassis")

    mx = statistics.median(x[1] for x in mo)
    my = statistics.median(x[2] for x in mo)
    mz = statistics.median(x[3] for x in mo)
    myaw = statistics.median(wrap(x[4]) for x in mo)
    z_lo = min(x[3] for x in mo)
    z_hi = max(x[3] for x in mo)

    bx, by, byaw = base[0][1], base[0][2], base[0][3]

    goals_rel = [{"t": round(t - t_start, 2), "x": round(x, 3), "y": round(y, 3),
                  "yaw": round(yaw, 3), "frame": f}
                 for t, f, x, y, yaw in goals]
    goals_rel = [g for g in goals_rel if 0.0 <= g["t"] <= dur]

    # Cross-check with the /plan endpoint switches (>1 m jump). When goals were
    # sent as an action (no /goal_pose), the plan endpoints are the only record.
    switches = []
    last = None
    for t, x, y, yaw in plan_ends:
        if last is None or math.hypot(x - last[0], y - last[1]) > 1.0:
            switches.append((round(t - t_start, 2), round(x, 3), round(y, 3),
                             round(yaw, 3)))
            last = (x, y)
    if not goals_rel and switches:
        goals_rel = [{"t": s[0], "x": s[1], "y": s[2], "yaw": s[3], "frame": "map"}
                     for s in switches]

    scenario = {
        "_comment": f"Extracted from {args.bag} ({dur:.1f} s); goals from /goal_pose, "
                    "cross-checked against /plan endpoint switches.",
        "bag": args.bag,
        "map": args.map,
        "map_odom": {"x": round(mx, 4), "y": round(my, 4), "z": round(mz, 4),
                     "yaw": round(myaw, 4)},
        "map_odom_z_range": [round(z_lo, 4), round(z_hi, 4)],
        "init": {"x": round(bx, 4), "y": round(by, 4), "yaw": round(byaw, 4)},
        "goals": [{k: g[k] for k in ("t", "x", "y", "yaw")} for g in goals_rel],
        "plan_switches": switches,
        "duration_s": round(dur, 2),
    }
    with open(args.out, "w") as f:
        json.dump(scenario, f, indent=2, ensure_ascii=False)

    print(json.dumps({k: scenario[k] for k in
                      ("map_odom", "map_odom_z_range", "init", "goals",
                       "plan_switches", "duration_s")}, indent=2, ensure_ascii=False))
    same = len(goals_rel) == len(switches) and all(
        math.hypot(g["x"] - s[1], g["y"] - s[2]) < 0.5
        for g, s in zip(goals_rel, switches))
    print(f"goal/plan cross-check: {'OK' if same else 'MISMATCH'}")


if __name__ == "__main__":
    main()
