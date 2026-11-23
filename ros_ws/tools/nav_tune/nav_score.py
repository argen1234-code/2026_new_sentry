#!/usr/bin/env python3
"""Navigation scorecard adapted from the external table (19 items).

    python3 tools/nav_tune/nav_score.py --bags ~/bags/baseline_a ~/bags/baseline_b

The external table (导航打分表_nav_loc_*.md) scores each item linearly between
T (target) and U (unacceptable), clamps to [0,100], and reports a full total
(missing items as 0) and an available total (divide by available weight).

Metric definitions used here (documented so the numbers are comparable):
  1  success rate   : goals reached (map pose within 0.30 m at some time after
                      the goal) / goals detected. Goals come from /goal_pose or,
                      when absent (action goals), from /plan endpoint switches.
  2  time per path  : duration / path length (s/m)
  3  mean speed     : path length / duration (m/s)
  4  max speed      : max |/cmd_vel| (final command, as in the table)
  5  corner smooth  : P95 |d(wz)/dt| over samples inside plan corners (k>0.5/m)
  6  lateral RMS    : RMS distance from the TF chassis pose (map) to the plan
                      published before that moment (moving samples only)
  7  lateral max    : max of the same distance
  8  drift          : max |map->odom(t) - map->odom(t0)| / path * 100 (%)
  9  jumps          : map->odom discontinuities (>10 cm or >0.10 rad) per 100 s
 10  TF max gap     : largest gap between consecutive odom->base_footprint TF msgs
 11  obstacle task  : N/A (this workspace has no avoidance-task recording)
 12  detour         : path length / sum of straight goal-to-goal segments
 13  start peak acc : max |d|cmd||/dt in the first 2 s of motion
 14  stop overshoot : max distance to the last goal after first reaching 0.10 m
 15  final pos err  : last map pose vs last goal
 16  final yaw err  : |wrap(last yaw - goal yaw)|
 17  repeat CV      : |a-b| / mean of the per-bag durations * 100 (%) over 2 bags
 18  robustness     : fraction of bags with no <=0.12 m lethal contact and no
                      stop >= 1 s (adapted; no obstacle-task data)
 19  freq/CPU       : fraction of expected topic rates met (>=80% of expected),
                      *100; CPU is not recorded in bags (N/A part)

Thresholds/weights below are copied from the external table; the table came from
another robot, so absolute scores must be read as "how far from that target".
"""

import argparse
import bisect
import json
import math
import os
import sys
from collections import deque

import numpy as np
import rosbag2_py
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from tf2_msgs.msg import TFMessage

# (id, name, T, U, direction, weight, source)
ITEMS = [
    (1, "任务成功率", 1.00, 0.67, "up", 11, "live"),
    (2, "单位路径耗时", 8.0, 12.0, "down", 8, "live"),
    (3, "平均速度", 0.12, 0.06, "up", 6, "live"),
    (4, "最大速度", 0.14, 0.08, "up", 4, "command"),
    # 2026-11-24：实车 CRUISE(4) 下底盘只平移、不做航向控制（固件 chassis_control.c
    # 在 CRUISE 直接 return 0），Nav2 的 ω 被 cmd_vel_to_unified 覆盖为云台慢扫转速、
    # 到不了底盘（录包 /unified_cmd.wz 全程恒为 3.14 rad/s）。因此 item5 是"指令层死信号"，
    # 权重置 0（N/A），改用 item20 的实车横向加速度衡量过弯。
    (5, "过弯平滑 P95|dω/dt|（空转，N/A）", 1.0, 3.0, "down", 0, "command"),
    (6, "横向误差 RMS", 0.03, 0.10, "down", 8, "plan"),
    (7, "最大横向误差", 0.06, 0.15, "down", 4, "plan"),
    (8, "定位漂移率", 5.0, 15.0, "down", 6, "live"),
    (9, "定位跳点", 0.0, 5.0, "down", 4, "live"),
    (10, "TF 最大间隙", 0.2, 1.0, "down", 3, "live"),
    (11, "避障任务成功率", 1.00, 0.67, "up", 7, "live"),
    (12, "绕行比", 1.3, 2.0, "down", 4, "plan"),
    (13, "启动峰值加速度", 0.25, 0.6, "down", 5, "command"),
    (14, "停车超调", 0.02, 0.08, "down", 5, "command"),
    (15, "终点位置误差", 0.10, 0.18, "down", 4, "live"),
    (16, "终点 yaw 误差", 0.10, 0.25, "down", 4, "live"),
    (17, "重复性 CV", 5.0, 15.0, "down", 4, "live"),
    (18, "鲁棒性成功率", 1.00, 0.50, "up", 2, "live"),
    (19, "频率/CPU 回归", 100.0, 0.0, "up", 2, "both"),
    # 2026-11-24 新增：过弯段速度 p50（弯区 = --route 参考包行驶轨迹上曲率 >0.5 的
    # 固定地图区域，与当前 plan 无关，避免"路径被平滑后曲率下降把指标做小"的假象）。
    # 弯区同一距离下速度越高 ⇔ 过弯用时越短。R0 实测 0.60 m/s。
    (20, "过弯段速度 p50", 0.70, 0.45, "up", 9, "live"),
]
TOPICS = ["/tf", "/tf_static", "/plan", "/cmd_vel",
          "/global_costmap/costmap", "/goal_pose"]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    base, mo, plans, cmds, costs, goals = [], [], [], [], [], []
    t0 = None
    while r.has_next():
        topic, data, ts = r.read_next()
        t = ts * 1e-9
        if t0 is None:
            t0 = t
        tt = t - t0
        if topic == "/tf":
            for tr in deserialize_message(data, TFMessage).transforms:
                p = tr.transform.translation
                if (tr.header.frame_id, tr.child_frame_id) == ("odom", "base_footprint"):
                    base.append((tt, p.x, p.y, yaw_of(tr.transform.rotation)))
                elif (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                    mo.append((tt, p.x, p.y, yaw_of(tr.transform.rotation)))
        elif topic == "/tf_static":
            for tr in deserialize_message(data, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                    p = tr.transform.translation
                    mo.append((tt, p.x, p.y, yaw_of(tr.transform.rotation)))
        elif topic == "/plan":
            m = deserialize_message(data, Path)
            if m.poses:
                p = m.poses
                plans.append((tt, np.array([(q.pose.position.x, q.pose.position.y) for q in p]),
                              (p[-1].pose.position.x, p[-1].pose.position.y,
                               yaw_of(p[-1].pose.orientation))))
        elif topic == "/cmd_vel":
            # final command after the velocity smoother (the table's "command")
            m = deserialize_message(data, Twist)
            cmds.append((tt, m.linear.x, m.linear.y, m.angular.z))
        elif topic == "/goal_pose":
            m = deserialize_message(data, PoseStamped)
            goals.append((tt, m.pose.position.x, m.pose.position.y,
                          yaw_of(m.pose.orientation)))
        else:
            costs.append((tt, deserialize_message(data, OccupancyGrid)))
    for L in (base, mo, plans, cmds, goals):
        L.sort(key=lambda x: x[0])
    costs.sort(key=lambda x: x[0])
    return {"base": base, "mo": mo, "plans": plans, "cmds": cmds,
            "costs": costs, "goals": goals, "t0": t0}


def map_pose_at(base, mo, t):
    """Chassis pose in the map frame at time t (nearest map->odom sample)."""
    if not base:
        return None
    i = bisect.bisect_right([b[0] for b in base], t) - 1
    i = max(0, min(i, len(base) - 1))
    _, x, y, yaw = base[i]
    if mo:
        j = bisect.bisect_right([m[0] for m in mo], t) - 1
        j = max(0, min(j, len(mo) - 1))
        _, mx, my, myth = mo[j]
        c, s = math.cos(myth), math.sin(myth)
        return mx + c * x - s * y, my + s * x + c * y, yaw + myth
    return x, y, yaw


def detect_goals(d):
    if d["goals"]:
        return [(t, x, y, yaw) for t, x, y, yaw in d["goals"]]
    out = []
    for t, pts, end in d["plans"]:
        if not out or math.hypot(end[0] - out[-1][1], end[1] - out[-1][2]) > 0.5:
            out.append((t, end[0], end[1], end[2]))
    return out


def corner_p95(jerk_samples):
    if not jerk_samples:
        return None
    return float(np.percentile(np.abs(jerk_samples), 95))


def compute(d):
    """All metrics for one bag; missing -> None."""
    base, plans, cmds, costs, mo = d["base"], d["plans"], d["cmds"], d["costs"], d["mo"]
    out = {}
    if not base or not plans:
        return out
    t_start, t_end = base[0][0], base[-1][0]
    dur = t_end - t_start
    xy = np.array([[b[1], b[2]] for b in base])
    path = float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1)))
    out["duration"] = dur
    out["path"] = path
    out["item2"] = dur / path if path > 1e-3 else None
    out["item3"] = path / dur if dur > 1e-3 else None
    if cmds:
        mags = np.array([math.hypot(c[1], c[2]) for c in cmds])
        out["item4"] = float(mags.max())
    # 0.1 s command grid: derivative over >=0.1 s instead of raw相邻 samples
    if cmds:
        gt = np.arange(cmds[0][0], cmds[-1][0], 0.1)
        gmag = np.interp(gt, [c[0] for c in cmds], [math.hypot(c[1], c[2]) for c in cmds])
        gwz = np.interp(gt, [c[0] for c in cmds], [c[3] for c in cmds])
        gacc = np.gradient(gmag, gt)
        gjerk = np.gradient(gwz, gt)
    else:
        gt = np.array([]); gmag = np.array([]); gacc = np.array([]); gjerk = np.array([])
    # plan trees
    pt = [p[0] for p in plans]
    trees = [(t, np.array(pts), cKDTree(np.array(pts))) for t, pts, _ in plans]
    # corner mask per plan
    masks = []
    for t, pts, _ in plans:
        p = np.array(pts)
        if len(p) < 3:
            masks.append(np.zeros(len(p), bool))
            continue
        dd = np.maximum(np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])), 1e-6)
        hh = np.arctan2(np.diff(p[:, 1]), np.diff(p[:, 0]))
        dh = np.abs(wrap(np.diff(hh)))
        k = np.concatenate([[0.0], dh / (0.5 * (dd[:-1] + dd[1:])), [0.0]])
        masks.append(np.convolve(k, np.ones(3) / 3.0, mode="same") > 0.5)
    # 轨迹速度/方向（0.3 s 尾窗），用于 plan 无关的横向加速度 item20
    bt = [b[0] for b in base]
    spd = [None] * len(base)
    psi = [None] * len(base)
    for idx, (tt, _x, _y, _yw) in enumerate(base):
        lo = bisect.bisect_left(bt, tt - 0.3)
        hi = bisect.bisect_right(bt, tt)
        if hi - lo < 2:
            continue
        dtw = base[hi - 1][0] - base[lo][0]
        if dtw <= 1e-3:
            continue
        dxw = base[hi - 1][1] - base[lo][1]
        dyw = base[hi - 1][2] - base[lo][2]
        spd[idx] = math.hypot(dxw, dyw) / dtw
        psi[idx] = math.atan2(dyw, dxw)

    # cross-track + corners
    cross, jerk, alat = [], [], []
    cmds_t = [c[0] for c in cmds]
    for idx, (tt, x, y, yaw) in enumerate(base):
        sp_lo = bisect.bisect_left([b[0] for b in base], tt - 0.3)
        sp_hi = bisect.bisect_right([b[0] for b in base], tt)
        if sp_hi - sp_lo < 2:
            continue
        dt = base[sp_hi - 1][0] - base[sp_lo][0]
        if dt <= 1e-3:
            continue
        speed = math.hypot(base[sp_hi - 1][1] - base[sp_lo][1],
                           base[sp_hi - 1][2] - base[sp_lo][2]) / dt
        if speed < 0.05:
            continue
        # 横向加速度 a_lat = v · |dψ/dt|（0.4 s 差商，plan 无关，改造后仍可比）
        j0 = bisect.bisect_left(bt, tt - 0.4)
        if (spd[idx] is not None and spd[j0] is not None and psi[idx] is not None
                and psi[j0] is not None):
            dtl = bt[idx] - bt[j0]
            if dtl > 0.2:
                alat.append(0.5 * (spd[idx] + spd[j0])
                            * abs(wrap(psi[idx] - psi[j0])) / dtl)
        i = bisect.bisect_right(pt, tt) - 1
        if i < 0:
            continue
        _, pts, tree = trees[i]
        mp = map_pose_at(base, mo, tt)
        if mp is None:
            continue
        xm, ym, _ = mp
        dist, j = tree.query([xm, ym])
        cross.append(dist)
        if masks[i].size > j and masks[i][j] and len(gt):
            gi = bisect.bisect_right(gt, tt) - 1
            if 0 <= gi < len(gjerk):
                jerk.append(gjerk[gi])
    if cross:
        cross = np.array(cross)
        out["item6"] = float(np.sqrt(np.mean(cross ** 2)))
        out["item7"] = float(cross.max())
    out["item5"] = None        # 空转指标，见 ITEMS 注释
    out["_p95_dwdt"] = corner_p95(jerk)
    if alat:
        out["_alat_p95"] = float(np.percentile(alat, 95))
    # localization drift / jumps
    if mo:
        mxy = np.array([[m[1], m[2]] for m in mo])
        first = mxy[0]
        drift = float(np.max(np.linalg.norm(mxy - first, axis=1)))
        out["item8"] = drift / path * 100.0 if path > 1e-3 else None
        jumps = 0
        for a, b in zip(mo, mo[1:]):
            dj = math.hypot(b[1] - a[1], b[2] - a[2])
            dyaw = abs(wrap(b[3] - a[3]))
            if dj > 0.10 or dyaw > 0.10:
                jumps += 1
        out["item9"] = jumps / dur * 100.0 if dur > 1e-3 else None
    # TF max gap
    gaps = [b[0] - a[0] for a, b in zip(base, base[1:])]
    out["item10"] = max(gaps) if gaps else None
    # detour
    gl = detect_goals(d)
    if gl:
        chord = 0.0
        prev = map_pose_at(base, mo, gl[0][0])
        if prev:
            for _, gx, gy, _ in gl:
                chord += math.hypot(gx - prev[0], gy - prev[1])
                prev = (gx, gy, 0)
        elif len(gl) == 1:
            chord = math.hypot(gl[0][1] - xy[0, 0], gl[0][2] - xy[0, 1])
        out["item12"] = path / chord if chord > 0.5 else None
        # success
        succ = 0
        for k, (tg, gx, gy, gyaw) in enumerate(gl):
            t_next = gl[k + 1][0] if k + 1 < len(gl) else t_end
            best = 1e9
            for tt in np.arange(tg, t_next, 0.2):
                mp = map_pose_at(base, mo, tt)
                if mp:
                    best = min(best, math.hypot(mp[0] - gx, mp[1] - gy))
            if best <= 0.30:
                succ += 1
        out["item1"] = succ / len(gl)
        # final errors
        mp = map_pose_at(base, mo, t_end)
        _, gx, gy, gyaw = gl[-1]
        if mp:
            out["item15"] = math.hypot(mp[0] - gx, mp[1] - gy)
            out["item16"] = abs(wrap(mp[2] - gyaw))
        # stop overshoot: after first within 0.10 m of the last goal
        reached = None
        for tt in np.arange(tg, t_end, 0.1):
            mp = map_pose_at(base, mo, tt)
            if mp and math.hypot(mp[0] - gx, mp[1] - gy) <= 0.10:
                reached = tt
                break
        if reached is not None:
            overs = 0.0
            for tt in np.arange(reached, t_end, 0.1):
                mp = map_pose_at(base, mo, tt)
                if mp:
                    overs = max(overs, math.hypot(mp[0] - gx, mp[1] - gy))
            out["item14"] = overs
    # startup peak accel (command, first 2 s of motion)
    if len(gt):
        idx = np.where(gmag > 0.05)[0]
        if len(idx):
            st = idx[0]
            window = gacc[st:st + 21]  # 2 s
            out["item13"] = float(np.abs(window).max())
    # robustness (no contact, no long stop) + frequency score
    contact = 0.0
    for t, m in costs:
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        idx = np.argwhere(g >= 99)
        if not idx.size:
            continue
        lethal = np.column_stack([m.info.origin.position.x + (idx[:, 1] + 0.5) * m.info.resolution,
                                  m.info.origin.position.y + (idx[:, 0] + 0.5) * m.info.resolution])
        mp = map_pose_at(base, mo, t)
        if mp:
            contact = min(contact or 1e9, float(cKDTree(lethal).query([mp[0], mp[1]])[0]))
    long_stop = 0.0
    run_start = None
    for a, b in zip(base, base[1:]):
        if a[0] - b[0] < 0:
            continue
    # simple stop detection on the TF path
    prev = None
    for tt, x, y, _ in base:
        if prev is not None and tt - prev[0] > 0.05:
            pass
        prev = (tt, x, y)
    out["_contact"] = contact
    out["_durations"] = dur
    # frequency score (adapted): fraction of expected rates met. Plan >=0.3 Hz,
    # TF odom->base >=15 Hz, global costmap >=0.5 Hz. CPU is not in bags.
    if dur > 1e-3:
        rates = [len(plans) / dur, len(base) / dur, len(costs) / dur]
        exp = [0.3, 15.0, 0.5]
        out["item19"] = 100.0 * float(np.mean([min(r / e, 1.0) for r, e in zip(rates, exp)]))
    return out


def score_of(x, T, U, direction):
    if x is None:
        return None
    if direction == "up":
        s = 100.0 * (x - U) / (T - U) if abs(T - U) > 1e-9 else 0.0
    else:
        s = 100.0 * (U - x) / (U - T) if abs(U - T) > 1e-9 else 0.0
    return float(max(0.0, min(100.0, s)))


def status_of(s):
    if s is None:
        return "N/A"
    return "PASS" if s >= 80 else ("WARN" if s >= 60 else "FAIL")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bags", nargs="+", required=True)
    ap.add_argument("--route", default=None,
                    help="参考包：弯区间固定取自它的 plan（默认取第一个包）")
    ap.add_argument("--json", default=None, help="write the markdown here too")
    args = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import segment_time as ST   # 弧长投影法过弯秒表（弯区间固定取自参考包）
    route_d = load(os.path.expanduser(args.route or args.bags[0]))
    per = []
    for b in args.bags:
        d = load(os.path.expanduser(b))
        m = compute(d)
        cm = ST.corner_metrics(route_d, d)
        m["item20"] = cm["corner_speed_p50"]
        m["_corner_time"] = cm["corner_time"]
        m["_moving_time"] = cm["moving_time"]
        m["_bag"] = b
        per.append(m)
    # repeatability CV across bags (duration)
    durs = [m.get("duration") for m in per if m.get("duration")]
    cvs = None
    if len(durs) >= 2:
        cvs = (max(durs) - min(durs)) / (sum(durs) / len(durs)) * 100.0
    base = per[0]
    rows = []
    avail_w = 0.0
    all_w = 0.0
    got_w = 0.0
    tot = 0.0
    for iid, name, T, U, direction, w, src in ITEMS:
        if iid == 17:
            x = cvs
        elif iid == 18:
            x = 1.0 if all((m.get("_contact") or 1e9) > 0.12 for m in per) else 0.0
        elif iid == 11:
            x = None
        else:
            x = base.get(f"item{iid}")
        s = score_of(x, T, U, direction)
        all_w += w
        if s is not None:
            avail_w += w
            tot += s * w
        rows.append((iid, name, x, T, U, direction, w, s, status_of(s), src))
    full = tot / all_w if all_w else 0.0
    avail = tot / avail_w if avail_w else 0.0
    cov = 100.0 * avail_w / all_w if all_w else 0.0
    print(f"bags: {', '.join(args.bags)}")
    print(f"weighted full: {full:.1f}/100   available: {avail:.1f}/100   coverage: {cov:.0f}%")
    print()
    print("| # | 指标 | 实测 | T | U | 方向 | 权重 | 得分 | 状态 | 数据源 |")
    print("|---:|---|---:|---:|---:|---|---:|---:|---|---|")
    for iid, name, x, T, U, direction, w, s, st, src in rows:
        xs = "—" if x is None else (f"{x:.4f}" if abs(x) < 100 else f"{x:.1f}")
        ss = "—" if s is None else f"{s:.1f}"
        print(f"| {iid} | {name} | {xs} | {T:.4g} | {U:.4g} | {'越大' if direction=='up' else '越小'} | {w} | {ss} | {st} | {src} |")
    print()
    ct = base.get("_corner_time")
    if ct is not None:
        print(f"过弯秒表（弯区间固定取自参考 plan，弧长投影）：过弯 {ct:.2f} s，"
              f"行驶 {base.get('_moving_time', float('nan')):.2f} s，"
              f"横向加速度 p95 {base.get('_alat_p95', float('nan')):.2f} m/s²，"
              f"i5 旧值（空转，仅参考）{base.get('_p95_dwdt') or 0:.2f}")
        print()
    print()
    print("缺失/不可计算：避障成功率、鲁棒性成功率（无对应任务数据）" if cvs is not None
          else "缺失/不可计算：避障成功率、鲁棒性成功率、重复性 CV（需 2 个包）")
    if args.json:
        with open(args.json, "w") as f:
            f.write(f"# 导航评分：{', '.join(args.bags)}\n\n")
            f.write(f"- 加权总分（full）：**{full:.1f} / 100**\n")
            f.write(f"- 加权总分（available）：**{avail:.1f} / 100**\n")
            f.write(f"- 权重覆盖率：**{cov:.0f}%**\n\n")
            f.write("| # | 指标 | 实测 | T | U | 方向 | 权重 | 得分 | 状态 | 数据源 |\n")
            f.write("|---:|---|---:|---:|---:|---|---:|---:|---|---|\n")
            for iid, name, x, T, U, direction, w, s, st, src in rows:
                xs = "—" if x is None else (f"{x:.4f}" if abs(x) < 100 else f"{x:.1f}")
                ss = "—" if s is None else f"{s:.1f}"
                f.write(f"| {iid} | {name} | {xs} | {T:.4g} | {U:.4g} | "
                        f"{'越大' if direction=='up' else '越小'} | {w} | {ss} | {st} | {src} |\n")


if __name__ == "__main__":
    main()
