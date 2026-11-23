#!/usr/bin/env python3
"""Chassis execution scorecard for a real recording (read-only).

    python3 tools/nav_tune/chassis_exec_score.py ~/bags/lab1121_base_1827 \
        [--event 7.6]

Three independent layers, so a missed target can be attributed to the MCU
(execution) or the host (strategy/parameters):

  1. wheel level  : /unified_cmd -> firmware omni IK -> expected wheel speeds,
                    compared with /chassis/state.speed_mps (motor feedback).
                    Independent of localization; catches per-wheel defects.
  2. body level   : /unified_cmd -> TF odom->base_footprint speed (0.25 s
                    windows). This is the truth the planner actually lives in.
  3. braking      : deceleration events, max decel, stop lag, stopping
                    distance, and the current actually used vs the firmware's
                    dynamic limit (4.5 A/motor + 8 A shared pool -> 6.5 A with
                    four equal demands, cap 9 A; robot_param.h:302-308).

The IK mirrors chassis_calculate.c:79-96 (chas_inv_cal); ChassisState order is
[BR, FR, FL, BL] which maps to [REAR, RIGHT, FRONT, LEFT].

Time base is bag-relative (first message of the bag = 0); use --event for a
goal-relative instant only if the bag starts at the goal (otherwise pass the
bag-relative time you care about).
"""

import argparse
import math
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

from geometry_msgs.msg import PoseStamped
from sentry_interfaces.msg import ChassisState, UnifiedCmd

TOPICS = ["/unified_cmd", "/chassis/state", "/tf", "/goal_pose"]
FIELDS = ["x", "y"]
WHEEL_NAMES = ["BR", "FR", "FL", "BL"]
CURRENT_LIMIT_EQUAL_A = 6.5   # 4.5 base + 8 pool / 4 motors


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    cmd, wheel_speed, wheel_cur, pose, goals = [], [], [], [], []
    skipped = [0]
    t0 = None
    while r.has_next():
        topic, data, stamp = r.read_next()
        t = stamp * 1e-9
        if t0 is None:
            t0 = t
        tt = t - t0
        if topic == "/unified_cmd":
            m = deserialize_message(data, UnifiedCmd)
            cmd.append((tt, m.vx_mm_s * 1e-3, m.vy_mm_s * 1e-3, m.chassis_mode))
        elif topic == "/goal_pose":
            goals.append(tt)
        elif topic == "/chassis/state":
            try:
                m = deserialize_message(data, ChassisState)
            except Exception:
                # bags recorded before the current_a field existed
                skipped[0] += 1
                continue
            wheel_speed.append((tt, list(m.speed_mps)))
            wheel_cur.append((tt, list(m.current_a)))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ("odom", "base_footprint"):
                    p = tr.transform.translation
                    pose.append((tt, p.x, p.y))
    for lst in (cmd, wheel_speed, wheel_cur, pose):
        lst.sort(key=lambda x: x[0])
    if skipped[0]:
        print(f"[note] {skipped[0]} /chassis/state messages could not be decoded "
              "(older ChassisState without current_a) - wheel level unavailable")
    return cmd, wheel_speed, wheel_cur, pose, sorted(goals)


def omni_ik(vx, vy):
    """Firmware inverse kinematics, wz=0 (YAW_HOLD leaves wz to the gimbal)."""
    cx, cy = -vy, vx
    dx = (cx - cy) * 0.70710678
    dy = (cx + cy) * 0.70710678
    return np.array([dy, -dx, -dy, dx])  # REAR, RIGHT, FRONT, LEFT


def common_grid(series_list, dt=0.05):
    ends = [x[-1][0] for x in series_list if x]
    if not ends:
        return np.array([])
    t_end = min(ends)
    return np.arange(0.0, max(t_end, 0.0), dt)


def interp_series(series, grid, get):
    if not series:
        return np.full(len(grid), np.nan)
    ts = [x[0] for x in series]
    vs = [get(x) for x in series]
    return np.interp(grid, ts, vs)


def best_lag(grid, expected, actual, max_lag=1.0, step=0.02, min_abs=0.2):
    """Lag (s) where expected(t-lag) best correlates with actual(t)."""
    best = (0.0, -2.0)
    for lag in np.arange(0.0, max_lag + 1e-9, step):
        shifted = np.interp(grid - lag, grid, expected)
        m = np.isfinite(shifted) & np.isfinite(actual) & (np.abs(shifted) > min_abs)
        if m.sum() < 20 or np.std(shifted[m]) < 1e-3:
            continue
        cc = float(np.corrcoef(shifted[m], actual[m])[0, 1])
        if cc > best[1]:
            best = (float(lag), cc)
    return best


def steady_ratio(grid, expected, actual, min_abs=0.25, tol=0.12, half=0.3):
    ratios = []
    n = len(grid)
    for k in range(n):
        if not (np.isfinite(expected[k]) and np.isfinite(actual[k])):
            continue
        if abs(expected[k]) < min_abs:
            continue
        lo = int(np.searchsorted(grid, grid[k] - half))
        hi = int(np.searchsorted(grid, grid[k] + half))
        seg = expected[max(0, lo):min(n, hi)]
        if len(seg) < 3 or (seg.max() - seg.min()) > tol:
            continue
        ratios.append(actual[k] / expected[k])
    return float(np.median(ratios)) if len(ratios) >= 5 else None, len(ratios)


def ratio_median(grid, expected, actual, min_abs=0.25):
    m = np.isfinite(expected) & np.isfinite(actual) & (np.abs(expected) > min_abs)
    if m.sum() < 15:
        return None, int(m.sum())
    return float(np.median(actual[m] / expected[m])), int(m.sum())


def find_events(grid, mag, drop_ratio=0.55, min_drop=0.45, pre=0.5):
    """Command-magnitude drops (a deceleration demand) from a sustained level."""
    events = []
    n = len(grid)
    i = 0
    while i < n - 1:
        pre_lo = int(np.searchsorted(grid, grid[i] - pre))
        v_pre = float(np.nanmax(mag[pre_lo:i + 1])) if i > pre_lo else 0.0
        if v_pre >= min_drop and mag[i] < drop_ratio * v_pre and mag[min(i + 3, n - 1)] <= mag[i] + 0.05:
            if not events or grid[i] - events[-1] > 2.0:
                events.append(float(grid[i]))
            i += 20
        else:
            i += 1
    return events


def braking_metrics(grid, speed, wheel_mag, event, horizon=2.0):
    """v0 from the pre-event window; stop detected on the *wheel* feedback (the
    LIO speed has a ~0.15 m/s standstill floor and never reads zero)."""
    i0 = int(np.searchsorted(grid, event))
    i1 = int(np.searchsorted(grid, event + horizon))
    if i1 - i0 < 4:
        return None
    pre_lo = int(np.searchsorted(grid, event - 0.4))
    if i0 + 1 <= pre_lo or not np.isfinite(speed[pre_lo:i0 + 1]).any():
        return None
    v0 = float(np.nanmax(speed[pre_lo:i0 + 1]))
    if not np.isfinite(v0):
        return None
    seg_v = speed[i0:i1]
    seg_t = grid[i0:i1]
    sw = np.convolve(np.nan_to_num(seg_v, nan=0.0), np.ones(3) / 3.0, mode="same")
    slopes = []
    for j in range(len(sw) - 5):
        tt = seg_t[j:j + 5]
        if tt[-1] - tt[0] < 1e-3:
            continue
        slopes.append(np.polyfit(tt, sw[j:j + 5], 1)[0])
    if not slopes:
        return None
    decel = float(-min(slopes))
    below = np.where(np.nan_to_num(wheel_mag[i0:i1], nan=0.0) < 0.05)[0]
    stop_lag = float(seg_t[below[0]] - event) if len(below) else float("nan")
    end = below[0] if len(below) else len(seg_t) - 1
    dist = float(np.trapz(np.nan_to_num(seg_v[:end + 1]), seg_t[:end + 1])) if end > 1 else float("nan")
    return {"v0": v0, "decel": max(decel, 0.0), "stop_lag": stop_lag, "distance": dist}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--event", type=float, default=None,
                    help="bag-relative time of the slow-down trigger to budget")
    args = ap.parse_args()

    cmd, wheel_speed, wheel_cur, pose, goals = load(args.bag)
    if not cmd:
        raise SystemExit("no /unified_cmd (is this a host-driven recording?)")
    grid = common_grid([cmd, wheel_speed, pose])
    vx = interp_series(cmd, grid, lambda c: c[1])
    vy = interp_series(cmd, grid, lambda c: c[2])
    mode = interp_series(cmd, grid, lambda c: c[3])
    active = mode > 3.5

    exp = np.array([omni_ik(vx[k], vy[k]) for k in range(len(grid))]).T  # (4, N)
    ws = np.array([interp_series(wheel_speed, grid, (lambda k: (lambda w: w[1][k]))(i)) for i in range(4)])
    cur = np.array([interp_series(wheel_cur, grid, (lambda k: (lambda w: w[1][k]))(i)) for i in range(4)])

    t_goal = goals[0] if goals else None
    print(f"bag {args.bag}")
    print(f"samples {len(grid)}  mode4 {int(active.sum())}  duration {grid[-1]:.1f} s"
          "  (t=0 is the first tracked message, not necessarily the bag start)")
    if t_goal is not None:
        print(f"goal_pose at t={t_goal:.2f} s (bag-relative)")

    # ---- 1. wheel level -------------------------------------------------
    print("\n[wheel level]  /unified_cmd -> firmware IK -> /chassis/state.speed_mps")
    ratios = []
    for i in range(4):
        lag, cc = best_lag(grid, exp[i], ws[i])
        shifted = np.interp(grid - lag, grid, exp[i])
        ratio, nsamples = ratio_median(grid, shifted, ws[i])
        if ratio is not None:
            ratios.append(ratio)
        resid = ws[i][active] - shifted[active]
        print(f"  {WHEEL_NAMES[i]}: gain {ratio if ratio is None else round(ratio, 2)}"
              f"  lag {lag:.2f} s  corr {cc:.2f}  resid std {np.nanstd(resid):.3f} m/s"
              f"  (n={nsamples})")
    if ratios:
        print(f"  pair spread: {max(ratios) - min(ratios):.2f} (0.00 = all four identical)")

    # ---- 2. body level --------------------------------------------------
    body = []
    if len(pose) >= 20:
        ts = np.array([p[0] for p in pose])
        xy = np.array([[p[1], p[2]] for p in pose])
        for t in grid:
            i0 = np.searchsorted(ts, t - 0.25)
            i1 = np.searchsorted(ts, t + 0.25)
            if i1 - i0 >= 2 and ts[i1 - 1] > ts[i0]:
                body.append(np.linalg.norm(xy[i1 - 1] - xy[i0]) / (ts[i1 - 1] - ts[i0]))
            else:
                body.append(np.nan)
        body = np.array(body)
        mag = np.hypot(vx, vy)
        lag, cc = best_lag(grid, mag, body, min_abs=0.35)
        shifted = np.interp(grid - lag, grid, mag)
        ratio, nsteady = steady_ratio(grid, shifted, body, min_abs=0.35, tol=0.15)
        print("\n[body level]   /unified_cmd -> TF odom->base_footprint (0.25 s windows)")
        print(f"  gain {ratio if ratio is None else round(ratio, 2)}  lag {lag:.2f} s"
              f"  corr {cc:.2f}  (steady n={nsteady})")
        still = body[(mag < 0.05) & np.isfinite(body)]
        if len(still):
            print(f"  standstill speed floor (LIO noise): {np.median(still):.2f} m/s")
    else:
        mag = np.hypot(vx, vy)
        body = np.full(len(grid), np.nan)

    # ---- 3. braking -----------------------------------------------------
    print("\n[braking]  command drops -> decel, stop lag, distance, current used")
    events = find_events(grid, mag)
    if not events:
        print("  no command drops found")
    wheel_mag = np.nanmax(np.abs(ws), axis=0)
    speed_for_brake = body if np.isfinite(body).any() else np.hypot(vx, vy)
    for ev in events:
        m = braking_metrics(grid, speed_for_brake, wheel_mag, ev)
        if m is None:
            continue
        i0 = int(np.searchsorted(grid, ev))
        i1 = int(np.searchsorted(grid, ev + 1.6))
        peak_i = float(np.nanmax(np.abs(cur[:, i0:i1]))) if i1 > i0 else float("nan")
        model = m["v0"] ** 2 / (2 * 2.5)
        rel = "" if t_goal is None else f" (goal{ev - t_goal:+6.1f})"
        print(f"  t={ev:5.1f}{rel}  v0 {m['v0']:.2f} m/s  decel {m['decel']:.2f} m/s^2  "
              f"stop {m['stop_lag']:.2f} s  dist {m['distance']:.2f} m  "
              f"peak|I| {peak_i:.1f} A (limit {CURRENT_LIMIT_EQUAL_A:.1f})  "
              f"[host model @2.5: {model:.2f} m]")

    if args.event is not None:
        m = braking_metrics(grid, speed_for_brake, wheel_mag, args.event)
        if m is None:
            print(f"\n[budget @ t={args.event}] no braking data at that time")
        if m:
            lag = best_lag(grid, np.hypot(vx, vy), body, min_abs=0.35)[0]
            needed = m["v0"] * lag + m["v0"] ** 2 / (2 * max(m["decel"], 1e-3))
            model = m["v0"] ** 2 / (2 * 2.5)
            print(f"\n[budget @ t={args.event}] v0 {m['v0']:.2f} m/s  lag {lag:.2f} s  "
                  f"decel {m['decel']:.2f}  needed {needed:.2f} m  host-model {model:.2f} m")
            print(f"  shortfall vs host model: {needed - model:.2f} m "
                  f"(= lag term {m['v0'] * lag:.2f} + decel term {m['v0'] ** 2 / (2 * max(m['decel'], 1e-3)) - model:.2f})")


if __name__ == "__main__":
    main()
