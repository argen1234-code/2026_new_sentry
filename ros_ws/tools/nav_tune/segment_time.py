#!/usr/bin/env python3
"""过弯段秒表：把目标包的行驶轨迹投影到参考包（R0）各腿的 plan 弧长上，
在"参考几何里曲率 >0.5 /m 的弧长区间"内累计用时与速度。

为什么不用"当前 plan 曲率掩码"：路径被 SmoothPath 改动后曲率下降，会把过弯用时
凭空做小（指标假象）。这里弯区间固定取自 R0，四轮可比。

为什么不用"弯区地图点 + 半径"：走廊净宽只有 0.62 m，0.25 m 半径会把整条走廊盖住；
半径缩小又会被横向偏移（平滑前后行驶线差 0.1 m 量级）污染。投影法不受横向偏移影响。

用法：
    python3 tools/nav_tune/segment_time.py --route ~/bags/r63_base1124_i16fix_2trip \
        --bags ~/bags/r64_c1_smooth_a ...
"""
import argparse
import bisect
import math
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import nav_score as N  # noqa: E402

CURV_THRESH = 0.5     # /m
WIN = 0.40            # m，曲率窗半宽（与控制器 0.7/0.3 m 同量级）
DENSE = 0.05          # m，参考几何重采样步长


def leg_windows(d):
    gl = N.detect_goals(d)
    t_end = d["base"][-1][0]
    return [(gl[k][0], gl[k + 1][0] if k + 1 < len(gl) else t_end) for k in range(len(gl))]


def build_leg_ref(route_d, t0, t1):
    """参考腿几何：取该腿内点数最多的 plan，重采样为 0.05 m，算弧长与曲率。"""
    pl = [p for p in route_d["plans"] if t0 - 0.5 <= p[0] <= t1]
    if not pl:
        return None
    P = np.array(max(pl, key=lambda p: len(p[1]))[1], dtype=float)
    if len(P) < 5:
        return None
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    # 重采样
    sd = np.arange(0.0, s[-1], DENSE)
    X = np.interp(sd, s, P[:, 0])
    Y = np.interp(sd, s, P[:, 1])
    tree = cKDTree(np.column_stack([X, Y]))
    # 弧长窗曲率
    kappa = np.zeros(len(sd))
    for j in range(len(sd)):
        lo = max(0, bisect.bisect_left(sd, sd[j] - WIN))
        hi = min(len(sd) - 1, bisect.bisect_right(sd, sd[j] + WIN))
        if hi - lo < 2 or sd[hi] - sd[lo] < 2 * WIN - 1e-6:
            continue
        a, b, c = np.array([X[lo], Y[lo]]), np.array([X[j], Y[j]]), np.array([X[hi], Y[hi]])
        ab = np.linalg.norm(b - a); bc = np.linalg.norm(c - b); ca = np.linalg.norm(a - c)
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if ab * bc * ca < 1e-9 or area2 < 1e-9:
            continue
        kappa[j] = 2.0 * area2 / (ab * bc * ca)
    return {"tree": tree, "sd": sd, "kappa": kappa, "s_max": float(sd[-1])}


def corner_metrics(route_d, target_d):
    rlegs = [build_leg_ref(route_d, a, b) for a, b in leg_windows(route_d)]
    tw = leg_windows(target_d)
    base, mo = target_d["base"], target_d["mo"]
    t = np.array([b[0] for b in base])
    # 0.3 s 窗速度
    spd = np.zeros(len(base))
    for i in range(len(base)):
        lo = bisect.bisect_left(t, t[i] - 0.3)
        hi = bisect.bisect_right(t, t[i])
        if hi - lo < 2:
            continue
        dt = t[hi - 1] - t[lo]
        if dt > 1e-3:
            spd[i] = math.hypot(base[hi - 1][1] - base[lo][1],
                                base[hi - 1][2] - base[lo][2]) / dt
    ctime = 0.0
    cspd = []
    mtime = 0.0
    per_leg = []
    for k, (a, b) in enumerate(tw):
        if k >= len(rlegs) or rlegs[k] is None:
            per_leg.append(None)
            continue
        ref = rlegs[k]
        ck, mt = 0.0, 0.0
        for i in range(len(base)):
            tt = t[i]
            if not (a <= tt < b):
                continue
            dt = (t[i + 1] - tt) if i + 1 < len(base) else 0.0
            mp = N.map_pose_at(base, mo, tt)
            if mp is None or spd[i] < 0.05:
                continue
            d_, j = ref["tree"].query([mp[0], mp[1]])
            if d_ > 0.35:      # 偏离参考几何太远（切角/绕行）不计入
                continue
            mt += dt
            if ref["kappa"][j] > CURV_THRESH:
                ck += dt
                cspd.append(spd[i])
        ctime += ck
        mtime += mt
        per_leg.append({"corner": ck, "moving": mt})
    return {"corner_time": ctime, "moving_time": mtime,
            "corner_speed_p50": float(np.median(cspd)) if cspd else None,
            "n": len(cspd), "per_leg": per_leg}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", required=True)
    ap.add_argument("--bags", nargs="+", required=True)
    args = ap.parse_args()
    rd = N.load(os.path.expanduser(args.route))
    print(f"route {args.route}: {len(leg_windows(rd))} legs")
    for b in args.bags:
        d = N.load(os.path.expanduser(b))
        m = corner_metrics(rd, d)
        legs = "  ".join(
            f"L{k}:{v['corner']:.1f}/{v['moving']:.1f}s" if v else f"L{k}:—"
            for k, v in enumerate(m["per_leg"]))
        print(f"{os.path.basename(b):28s} 过弯 {m['corner_time']:5.2f} s  "
              f"行驶 {m['moving_time']:5.2f} s  弯速 p50 "
              f"{m['corner_speed_p50'] if m['corner_speed_p50'] else float('nan'):.2f}  [{legs}]")


if __name__ == "__main__":
    main()
