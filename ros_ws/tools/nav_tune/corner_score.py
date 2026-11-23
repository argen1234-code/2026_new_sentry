#!/usr/bin/env python3
"""Corner-specific score for a recording (read-only).

    python3 tools/nav_tune/corner_score.py ~/bags/lab1121_xxx

For every /plan point with curvature > 0.5 /m, mark the corner segment and
measure, for the chassis pose (odometry position mapped to map via the median
map->odom), the cross-track distance to the nearest plan point, the speed and
the distance to the nearest lethal cell of the global costmap.

Cross-track convention (2026-11-13 tuning): compute in the map frame, after
applying map->odom; do not subtract yaw again (base = chassis).
"""

import argparse
import bisect
import math

import numpy as np
import rosbag2_py
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from tf2_msgs.msg import TFMessage

CURV_THRESH = 0.5      # 1/m
SPEED_WIN = 0.3        # s


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(
        topics=["/plan", "/odometry", "/tf", "/tf_static",
                "/global_costmap/costmap"]))
    plans, odom, mo, costs = [], [], [], []
    while r.has_next():
        topic, data, ts = r.read_next()
        t = ts * 1e-9
        if topic == "/plan":
            m = deserialize_message(data, Path)
            if len(m.poses) >= 3:
                plans.append((t, np.array([(p.pose.position.x, p.pose.position.y)
                                           for p in m.poses])))
        elif topic == "/odometry":
            m = deserialize_message(data, Odometry)
            p = m.pose.pose.position
            odom.append((t, p.x, p.y))
        elif topic in ("/tf", "/tf_static"):
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                    t_ = tr.transform
                    mo.append((t_.translation.x, t_.translation.y,
                               yaw_of(t_.rotation)))
        else:
            costs.append((t, deserialize_message(data, OccupancyGrid)))
    for L in (plans, odom, mo, costs):
        L.sort(key=lambda x: x[0])
    return plans, odom, mo, costs


def corner_mask(pts):
    d = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    d = np.maximum(d, 1e-6)
    h = np.arctan2(np.diff(pts[:, 1]), np.diff(pts[:, 0]))
    dh = np.abs((np.diff(h) + math.pi) % (2 * math.pi) - math.pi)
    k = dh / (0.5 * (d[:-1] + d[1:]))
    k = np.concatenate([[0.0], k, [0.0]])
    k = np.convolve(k, np.ones(3) / 3.0, mode="same")
    return k > CURV_THRESH


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    args = ap.parse_args()
    plans, odom, mo, costs = load(args.bag)
    if not plans or not odom:
        raise SystemExit("missing /plan or /odometry")
    mx, my, myaw = (float(np.median([x[0] for x in mo])),
                    float(np.median([x[1] for x in mo])),
                    float(np.median([x[2] for x in mo]))) if mo else (0, 0, 0)
    c, s = math.cos(myaw), math.sin(myaw)
    trees = []
    for t, pts in plans:
        trees.append((t, pts, corner_mask(pts), cKDTree(pts)))
    pt = [p[0] for p in plans]
    lethal = []
    for t, m in costs:
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        idx = np.argwhere(g >= 99)
        if idx.size:
            lethal.append((t, np.column_stack([
                m.info.origin.position.x + (idx[:, 1] + 0.5) * m.info.resolution,
                m.info.origin.position.y + (idx[:, 0] + 0.5) * m.info.resolution])))
    ltree = [(t, cKDTree(p)) for t, p in lethal]
    lt = [x[0] for x in ltree]
    ts = [o[0] for o in odom]
    cross, speeds, clears = [], [], []
    for t, x, y in odom:
        i = bisect.bisect_right(pt, t) - 1
        if i < 0:
            continue
        _, pts, mask, tree = trees[i]
        xm, ym = mx + c * x - s * y, my + s * x + c * y
        dist, j = tree.query([xm, ym])
        if not mask[j]:
            continue
        k = bisect.bisect_left(ts, t - SPEED_WIN)
        j2 = bisect.bisect_right(ts, t) - 1
        if k < j2:
            dt = odom[j2][0] - odom[k][0]
            speeds.append(math.hypot(odom[j2][1] - odom[k][1],
                                     odom[j2][2] - odom[k][2]) / dt if dt else 0.0)
        cross.append(dist)
        if ltree:
            li = bisect.bisect_right(lt, t) - 1
            if li >= 0:
                clears.append(float(ltree[li][1].query([xm, ym])[0]))
    if not cross:
        print("no corner samples (plan curvature > %.1f /m never reached)"
              % CURV_THRESH)
        return
    cross = np.array(cross)
    print(f"bag {args.bag}")
    print(f"corner samples {len(cross)}  cross-track p50 {np.percentile(cross,50)*100:.1f} cm  "
          f"p90 {np.percentile(cross,90)*100:.1f} cm  max {cross.max()*100:.1f} cm")
    if speeds:
        print(f"corner speed p50 {np.median(speeds):.2f} m/s  p90 {np.percentile(speeds,90):.2f}")
    if clears:
        print(f"corner clearance min {min(clears):.2f} m  p10 {np.percentile(clears,10):.2f}")


if __name__ == "__main__":
    main()
