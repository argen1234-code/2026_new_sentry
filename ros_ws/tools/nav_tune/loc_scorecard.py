#!/usr/bin/env python3
"""Localization quality scorecard in the TDT z-localization style.

    python3 tools/nav_tune/loc_scorecard.py ~/bags/lab1121_nav_1542 [--json out.json]

Reads /diagnostics (localization/gicp) and TF map->odom from one recording:
inlier ratio, sector coverage, source points, correction magnitude/yaw,
state fractions, reject runs, and map->odom jump counts.

Thresholds: ours from config/reality/nav2_params.yaml; TDT reference values
from reference/z-localization/config/backend.yaml (registration gates and
correction caps) — printed next to ours so the comparison is explicit.
"""

import argparse
import json
import math
import statistics

import numpy as np
import rosbag2_py
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

# Ours (nav2_params.yaml small_gicp acceptance gate) and TDT's backend gates.
GATES = {
    "inlier_ratio": (0.60, "TDT correspondence ratio 0.5"),
    "sector_coverage": (0.60, "TDT min_coverage_sectors 6/36 = 0.17"),
    "source_points": (300, "TDT min_correspondences 80"),
    "correction_m": (0.30, "TDT per-accept cap 1.5 m"),
    "correction_yaw_rad": (0.20, "TDT per-accept cap 15 deg = 0.26 rad"),
}
STATES = ("NORMAL", "OBS_WEAK", "DEGRADED")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(vals, p):
    return float(np.percentile(vals, p)) if vals else None


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/diagnostics", "/tf"]))
    diag, mo = [], []
    while r.has_next():
        topic, data, ts = r.read_next()
        if topic == "/diagnostics":
            for s in deserialize_message(data, DiagnosticArray).status:
                if s.name.startswith("localization"):
                    diag.append((s.message.strip(), {k.key: k.value for k in s.values}))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                    t = tr.transform
                    mo.append((ts * 1e-9, t.translation.x, t.translation.y,
                               t.translation.z,
                               math.atan2(2 * (t.rotation.w * t.rotation.z +
                                               t.rotation.x * t.rotation.y),
                                          1 - 2 * (t.rotation.y ** 2 + t.rotation.z ** 2))))
    mo.sort(key=lambda x: x[0])
    return diag, mo


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--json", default="")
    args = ap.parse_args()
    diag, mo = load(args.bag)
    if not diag:
        raise SystemExit("no localization diagnostics in bag")
    vals = {k: [] for k in GATES}
    states = {}
    rej_max = 0.0
    for st, kv in diag:
        states[st] = states.get(st, 0) + 1
        for k in ("inlier_ratio", "sector_coverage", "source_points",
                  "correction_m", "correction_yaw_rad"):
            if k in kv:
                try:
                    vals[k].append(float(kv[k]))
                except ValueError:
                    pass
        try:
            rej_max = max(rej_max, float(kv.get("consecutive_rejects", 0)))
        except ValueError:
            pass
    n = len(diag)
    out = {"bag": args.bag, "n_diag": n, "states": states,
           "consecutive_rejects_max": rej_max, "checks": [], "map_odom": {}}
    print(f"bag {args.bag}  diagnostics {n}  states {states}  "
          f"max consec rejects {rej_max:.0f}")
    print(f"{'metric':22s} {'p10':>8s} {'p50':>8s} {'p90':>8s}  {'gate':>7s}  TDT")
    overall = "PASS"
    for k, (lim, tdt) in GATES.items():
        v = vals[k]
        if not v:
            continue
        lo, mid, hi = pct(v, 10), pct(v, 50), pct(v, 90)
        # inlier/sector/source: lower p10 is bad; correction: higher p90 is bad
        if k in ("inlier_ratio", "sector_coverage", "source_points"):
            ok = lo >= lim
        else:
            ok = hi <= lim
        verdict = "PASS" if ok else "WARN"
        if not ok:
            overall = "WARN"
        out["checks"].append({"metric": k, "p10": lo, "p50": mid, "p90": hi,
                              "gate": lim, "ok": ok})
        print(f"{k:22s} {lo:8.3f} {mid:8.3f} {hi:8.3f}  {lim:7.2f}  {tdt}  {verdict}")
    if "DEGRADED" in states:
        overall = "FAIL"
        print("DEGRADED frames present -> localization not adequate")
    # map->odom jumps and drift
    if mo:
        dx = [b[1] - a[1] for a, b in zip(mo, mo[1:])]
        dy = [b[2] - a[2] for a, b in zip(mo, mo[1:])]
        dyaw = [wrap(b[4] - a[4]) for a, b in zip(mo, mo[1:])]
        jumps_xy = sum(1 for a, b in zip(dx, dy) if math.hypot(a, b) > 0.05)
        jumps_yaw = sum(1 for d in dyaw if abs(d) > 0.02)
        out["map_odom"] = {
            "x_range": [min(m[1] for m in mo), max(m[1] for m in mo)],
            "y_range": [min(m[2] for m in mo), max(m[2] for m in mo)],
            "z_range": [min(m[3] for m in mo), max(m[3] for m in mo)],
            "yaw_range_deg": [math.degrees(min(m[4] for m in mo)),
                              math.degrees(max(m[4] for m in mo))],
            "jumps_xy_gt_5cm": jumps_xy, "jumps_yaw_gt_0.02rad": jumps_yaw}
        print(f"map->odom x {out['map_odom']['x_range']} y {out['map_odom']['y_range']} "
              f"z {out['map_odom']['z_range']} yaw {out['map_odom']['yaw_range_deg']} deg; "
              f"jumps xy {jumps_xy}, yaw {jumps_yaw} (TDT alignment RMSE <= 0.25 m)")
    out["verdict"] = overall
    print("verdict:", overall,
          "(localization adequate for nav ranking)" if overall != "FAIL" else "")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(out, f, indent=2)


if __name__ == "__main__":
    main()
