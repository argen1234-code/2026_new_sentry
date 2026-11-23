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

import numpy as np
import rosbag2_py
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

# Ours (nav2_params.yaml small_gicp acceptance gate) and TDT's backend gates.
GATES = {
    "inlier_ratio": (0.60, "TDT correspondence ratio 0.5"),
    "sector_coverage": (0.60, "TDT min_coverage_sectors 6/36 = 0.17"),
    "source_points": (300, "TDT min_correspondences 80"),
    "correction_m": (0.30, "TDT per-accept cap 1.5 m"),
    "correction_yaw_rad": (0.20, "TDT per-accept cap 15 deg = 0.26 rad"),
}
UNTRUSTED = {"DEGRADED", "OBS_DEGRADED", "SUSPECT", "LOST", "RESETTING"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(vals, p):
    return float(np.percentile(vals, p)) if vals else None


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/diagnostics", "/tf", "/clock"]))
    diag, mo, base = [], [], []
    replay_start = None
    while r.has_next():
        topic, data, ts = r.read_next()
        if topic == "/clock":
            if replay_start is None:
                clock = deserialize_message(data, Clock).clock
                replay_start = clock.sec + clock.nanosec * 1e-9
        elif topic == "/diagnostics":
            message = deserialize_message(data, DiagnosticArray)
            stamp = message.header.stamp
            at = stamp.sec + stamp.nanosec * 1e-9 if stamp.sec or stamp.nanosec else ts * 1e-9
            for status in message.status:
                if status.name == "localization/gicp":
                    values = {item.key: item.value for item in status.values}
                    state = values.get("state", status.message.split(" (", 1)[0]).strip()
                    diag.append((at, state, values))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                pair = tr.header.frame_id, tr.child_frame_id
                if pair not in (("map", "odom"), ("odom", "base_footprint")):
                    continue
                stamp = tr.header.stamp
                t = tr.transform
                xyzw = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
                row = (ts * 1e-9, t.translation.x, t.translation.y, t.translation.z,
                       math.atan2(2 * (xyzw[3] * xyzw[2] + xyzw[0] * xyzw[1]),
                                  1 - 2 * (xyzw[1] ** 2 + xyzw[2] ** 2)),
                       stamp.sec + stamp.nanosec * 1e-9, *xyzw)
                (mo if pair[0] == "map" else base).append(row)
    mo.sort(key=lambda x: x[0])
    diag.sort(key=lambda x: x[0])
    return diag, mo, base, replay_start


def map_base_samples(map_odom, odom_base):
    if not map_odom or not odom_base:
        return np.empty((0, 4))
    # Hold only recent transforms and compare runs by original sensor timestamp.
    transforms = {row[5]: row for row in map_odom if row[5] > 0}
    if not transforms:
        return np.empty((0, 4))
    transforms = np.array([transforms[stamp] for stamp in sorted(transforms)])
    base = np.array(sorted(odom_base, key=lambda row: row[5]))
    indices = np.searchsorted(transforms[:, 5], base[:, 5], side="right") - 1
    nearest = transforms[np.maximum(indices, 0)]
    valid = (indices >= 0) & (base[:, 5] - nearest[:, 5] <= 0.25)
    base, nearest = base[valid], nearest[valid]
    if not len(base):
        return np.empty((0, 4))
    xy = (Rotation.from_quat(nearest[:, 6:10]).apply(base[:, 1:4]) +
          nearest[:, 1:4])[:, :2]
    yaw = wrap(base[:, 4] + nearest[:, 4])
    return np.column_stack((base[:, 5], xy, yaw))


def reference_error(samples, reference, first_accept_stamp):
    if len(samples) == 0 or len(reference) < 2 or first_accept_stamp is None:
        return None
    samples = samples[samples[:, 0] >= first_accept_stamp]
    t = reference[:, 0]
    right = np.clip(np.searchsorted(t, samples[:, 0], side="right"), 1, len(t) - 1)
    valid = ((samples[:, 0] >= t[0]) & (samples[:, 0] <= t[-1]) &
             (t[right] - t[right - 1] <= 0.25))
    samples = samples[valid]
    if not len(samples):
        return None
    xy = np.column_stack([np.interp(samples[:, 0], t, reference[:, i]) for i in (1, 2)])
    errors = np.linalg.norm(samples[:, 1:3] - xy, axis=1)
    return {
        "source": "recorded_tf",
        "samples_after_accept": len(errors),
        "first_sample_error_m": float(errors[0]),
        "xy_p90_m": float(np.percentile(errors, 90)),
        "xy_max_m": float(errors.max()),
    }


def acceptance_timing(diag, replay_start):
    first_accept = first_normal = None
    count = 0
    untrusted_since = None
    recovery_times = []
    for at, state, values in diag:
        try:
            # Legacy small_gicp emits an age of zero when this update commits.
            accepted = (int(values["consecutive_rejects"]) == 0 and
                        0 <= float(values["last_accept_age_s"]) <= 0.01)
        except (KeyError, ValueError):
            continue
        if accepted:
            count += 1
            if first_accept is None:
                first_accept = at
        if first_accept is not None and first_normal is None and state == "NORMAL":
            first_normal = at
        if state in UNTRUSTED and untrusted_since is None:
            untrusted_since = at
        elif state == "NORMAL" and accepted and untrusted_since is not None:
            recovery_times.append(at - untrusted_since)
            untrusted_since = None
    return {
        "accepted_diagnostic_samples": count,
        "first_accept_s": first_accept - replay_start
        if replay_start is not None and first_accept is not None else None,
        "time_to_normal_s": first_normal - replay_start
        if replay_start is not None and first_normal is not None else None,
        "max_diagnostic_gap_s": max((b[0] - a[0] for a, b in zip(diag, diag[1:])),
                                    default=None),
        "recovery_times_s": recovery_times,
        "unrecovered_at_end": untrusted_since is not None,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--json", default="")
    ap.add_argument("--reference-bag", help="Compare map pose against an earlier recording")
    ap.add_argument("--input-bag", help="Use the replay input bag start for timing")
    args = ap.parse_args()
    diag, mo, base, replay_start = load(args.bag)
    if args.input_bag:
        metadata = rosbag2_py.Info().read_metadata(args.input_bag, "sqlite3")
        replay_start = metadata.starting_time.nanoseconds * 1e-9
    if not diag:
        raise SystemExit("no localization diagnostics in bag")
    vals = {k: [] for k in GATES}
    states = {}
    rej_max = 0.0
    for _, st, kv in diag:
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
    out["timing"] = acceptance_timing(diag, replay_start)
    for key in ("shadow_numeric_rank", "shadow_effective_rank_1e2", "shadow_min_eigen_ratio"):
        samples = [float(values[key]) for _, _, values in diag if key in values]
        if samples:
            out.setdefault("observability_shadow", {})[key] = {
                "samples": len(samples), "min": min(samples), "p50": pct(samples, 50),
                "p90": pct(samples, 90),
            }
    if args.reference_bag:
        _, reference_mo, reference_base, _ = load(args.reference_bag)
        first_accept = out["timing"]["first_accept_s"]
        out["recorded_tf_reference"] = reference_error(
            map_base_samples(mo, base), map_base_samples(reference_mo, reference_base),
            replay_start + first_accept if first_accept is not None else None)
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
    if set(states) & UNTRUSTED:
        overall = "FAIL"
        print("Untrusted localization states present")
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
