#!/usr/bin/env python3
"""Fit kinematic_sim's plant model from a recording.

    python3 fit_plant.py ~/bags/lab1121_nav_1542 --out plant_measured_1121.json

The replay bench integrates /cmd_vel (fake-frame output) into odom->base.
In sim time that net-rotates back to the controller's intended world velocity,
so the plant is fitted against /cmd_vel_nav2_result (the command before the
fake-frame rotation) and the chassis trajectory from TF odom->base_footprint
(/odometry's child is the gimbal frame and its yaw spins at 3.14 rad/s).

Search: deadband 0 (host path), frame_yaw kept for the model's rotation
semantics, grid over v_gain / wz_gain / lag_tau / latency.
"""

import argparse
import json
import math

import rosbag2_py
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

DT = 0.01
CMD_TIMEOUT = 0.5


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/tf", "/cmd_vel_nav2_result"]))
    cmds, base = [], []
    while r.has_next():
        topic, data, stamp = r.read_next()
        t = stamp * 1e-9
        if topic == "/cmd_vel_nav2_result":
            m = deserialize_message(data, Twist)
            cmds.append((t, m.linear.x, m.linear.y, m.angular.z))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == "odom" and tr.child_frame_id == "base_footprint":
                    p = tr.transform.translation
                    base.append((t, p.x, p.y, yaw_of(tr.transform.rotation)))
    cmds.sort(key=lambda x: x[0])
    base.sort(key=lambda x: x[0])
    return cmds, base


def pick(cmds, t, latency):
    lo, hi = 0, len(cmds) - 1
    cutoff = t - latency
    if not cmds or cutoff < cmds[0][0]:
        return (0.0, 0.0, 0.0), False
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if cmds[mid][0] <= cutoff:
            lo = mid
        else:
            hi = mid - 1
    if cutoff - cmds[lo][0] > CMD_TIMEOUT:
        return (0.0, 0.0, 0.0), False
    return cmds[lo][1:], True


def simulate(cmds, base, p):
    """World-frame integration of /cmd_vel_nav2_result.

    In the replay, fake_vel_transform rotates the command by the sim's own
    odometry yaw and kinematic_sim rotates it back, so the net world velocity
    is the nav2 command itself (times the plant gain). The real chassis is an
    omni with YAW_HOLD, so its yaw does not follow the commanded wz; score
    position only.
    """
    t0 = base[0][0]
    t_end = base[-1][0]
    x, y, yaw = base[0][1], base[0][2], base[0][3]
    vx = vy = wz = 0.0
    alpha = 1.0 if p["lag_tau"] <= 0 else min(1.0, DT / p["lag_tau"])
    out = {}
    n = int((t_end - t0) / DT) + 1
    j = 0
    for i in range(n):
        t = t0 + i * DT
        c, _ = pick(cmds, t, p["latency"])
        # 主机侧 speed_scale + 桥钳位（与 cmd_vel_to_unified 同顺序）
        cs = float(p.get("cmd_scale", 1.0))
        cm = float(p.get("cmd_max", 0.0))
        cvx, cvy = c[0] * cs, c[1] * cs
        if cm > 0.0:
            cvx = max(-cm, min(cm, cvx))
            cvy = max(-cm, min(cm, cvy))
        tvx = cvx * p["v_gain"]
        tvy = cvy * p["v_gain"]
        twz = 0.0 if abs(c[2]) < p["deadband_w"] else c[2] * p["wz_gain"]
        vx += (tvx - vx) * alpha
        vy += (tvy - vy) * alpha
        wz += (twz - wz) * alpha
        x += vx * DT
        y += vy * DT
        yaw += wz * DT
        # record a pose at the nearest base sample time
        while j + 1 < len(base) and base[j + 1][0] <= t:
            j += 1
        out[round(base[j][0], 4)] = (x, y, yaw)
    return out


def score(cmds, base, p):
    sim = simulate(cmds, base, p)
    exy, eyaw = [], []
    for t, bx, by, byaw in base:
        s = sim.get(round(t, 4))
        if s is None:
            continue
        exy.append(math.hypot(s[0] - bx, s[1] - by))
        eyaw.append(wrap(s[2] - byaw))
    if not exy:
        return float("inf"), 0.0, 0.0
    rmse = math.sqrt(sum(e * e for e in exy) / len(exy))
    yaw_rms = math.sqrt(sum(e * e for e in eyaw) / len(eyaw))
    last = sim.get(round(base[-1][0], 4))
    if last is None:
        last = next(reversed(sim.values()))
    end = math.hypot(last[0] - base[-1][1], last[1] - base[-1][2])
    return rmse, math.degrees(yaw_rms), end


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--out", default="plant_measured_1121.json")
    ap.add_argument("--cmd-scale", type=float, default=1.0,
                    help="主机 speed_scale（0=旧链路，无缩放）")
    ap.add_argument("--cmd-max", type=float, default=0.0,
                    help="桥 per-axis 钳位（0=关闭）")
    args = ap.parse_args()
    cmds, base = load(args.bag)
    print(f"cmds {len(cmds)}  base {len(base)}  span {base[-1][0]-base[0][0]:.1f} s")
    best = None
    for vg in (0.55, 0.60, 0.65, 0.70, 0.75, 0.85, 1.0):
        for wg in (0.6, 0.8, 1.0):
            for tau in (0.0, 0.15, 0.30, 0.45):
                for lat in (0.0, 0.05):
                    p = {"v_gain": vg, "wz_gain": wg, "lag_tau": tau,
                         "latency": lat, "deadband_v": 0.0, "deadband_w": 0.0,
                         "frame_yaw_deg": -135.0,
                         "cmd_scale": args.cmd_scale, "cmd_max": args.cmd_max}
                    r = score(cmds, base, p)
                    if best is None or r[0] < best[0][0]:
                        best = (r, p)
    (rmse, yaw_rms, end), p = best
    print(f"best: v_gain {p['v_gain']:.2f} wz_gain {p['wz_gain']:.2f} "
          f"lag_tau {p['lag_tau']:.2f} latency {p['latency']:.2f} -> "
          f"XY RMSE {rmse:.3f} m, yaw RMSE {yaw_rms:.1f} deg, endpoint {end:.3f} m")
    p["_comment"] = (f"Fitted {args.bag}: v_gain {p['v_gain']:.2f}, wz_gain "
                     f"{p['wz_gain']:.2f}, lag_tau {p['lag_tau']:.2f}, latency "
                     f"{p['latency']:.2f}; XY RMSE {rmse:.3f} m, yaw RMSE "
                     f"{yaw_rms:.1f} deg, endpoint {end:.3f} m. Deadbands 0 (host path).")
    with open(args.out, "w") as f:
        json.dump(p, f, indent=2)
    ok = rmse <= 0.35 and end <= 0.10
    print(f"note: yaw RMSE {yaw_rms:.1f} deg is not part of the gate (omni chassis "
          "YAW_HOLD does not follow the commanded wz)")
    print("gate:", "PASS" if ok else "FAIL")


if __name__ == "__main__":
    main()
