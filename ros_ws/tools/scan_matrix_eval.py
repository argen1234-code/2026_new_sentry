#!/usr/bin/env python3
"""评估「转速 × 点云处理」矩阵录包，输出量化指标与加权评分。

用法：
  python3 tools/scan_matrix_eval.py --bags ~/bags/scan_P0_s0.375 ~/bags/scan_P0_s0.5 ...
  python3 tools/scan_matrix_eval.py --glob 'scan_*'          # 默认 ~/bags/scan_*

每个包应包含（缺失的话题跳过并标注 N/A）：
  /map /tf /tf_static /odometry /joint_states /registered_scan
  /registered_scan_filtered /terrain_map_ext /global_costmap/costmap
  /local_costmap/costmap /unified_cmd

指标（越小越好，除注明外）：
  1. 点云不畸变   scan 墙点到先验图占用格距离 中位/p90
  2. 障碍物位置   terrain_map_ext 近墙点偏差 + 远离墙的点比例
  3. 致命代价稳定 costmap 致命格翻转率（次/格/秒）+ 致命格数波动
  4. 噪点滤除     孤立点比例（NN>0.15m）+ 车体 footprint 内残留点数
  5. 转速         由 /unified_cmd 的 wz 中位给出（仅展示，不参与评分）
"""
import argparse
import glob
import math
import os
from collections import defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2
from scipy.spatial import cKDTree

FOOTPRINT = 0.273  # base_footprint 半边长（与 nav2 参数一致）


def quat_yaw(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class BagData:
    def __init__(self, path):
        self.path = path
        self.map_msg = None
        self.tf = defaultdict(list)      # (parent, child) -> [(t, x, y, yaw)]
        self.odom = []
        self.scan_raw = []
        self.scan_filt = []
        self.terrain = []
        self.costmap_global = []
        self.costmap_local = []
        self.wz = []
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
        self.topics = set(types)
        while reader.has_next():
            topic, ser, stamp = reader.read_next()
            ts = stamp / 1e9
            if topic == '/map':
                self.map_msg = deserialize_message(ser, types[topic])
            elif topic == '/tf':
                m = deserialize_message(ser, types[topic])
                for tr in m.transforms:
                    k = (tr.header.frame_id, tr.child_frame_id)
                    self.tf[k].append((ts, tr.transform.translation.x,
                                       tr.transform.translation.y, quat_yaw(tr.transform.rotation)))
            elif topic == '/odometry':
                m = deserialize_message(ser, types[topic])
                self.odom.append((ts, m.pose.pose.position.x, m.pose.pose.position.y,
                                  quat_yaw(m.pose.pose.orientation)))
            elif topic in ('/registered_scan', '/registered_scan_filtered'):
                m = deserialize_message(ser, types[topic])
                p = point_cloud2.read_points_numpy(m, field_names=('x', 'y', 'z'), skip_nans=True)
                p = p[np.hypot(p[:, 0], p[:, 1]) < 12.0][:, :2]
                (self.scan_raw if topic == '/registered_scan' else self.scan_filt).append(
                    (ts, m.header.frame_id, p))
            elif topic == '/terrain_map_ext':
                m = deserialize_message(ser, types[topic])
                p = point_cloud2.read_points_numpy(
                    m, field_names=('x', 'y', 'z'), skip_nans=True)
                self.terrain.append((ts, m.header.frame_id, p))
            elif topic in ('/global_costmap/costmap', '/local_costmap/costmap'):
                m = deserialize_message(ser, types[topic])
                (self.costmap_global if 'global' in topic else self.costmap_local).append(
                    (ts, m))
            elif topic == '/unified_cmd':
                m = deserialize_message(ser, types[topic])
                self.wz.append(m.wz_mdeg_s)
        for v in self.tf.values():
            v.sort()

    def at(self, seq, tq):
        return min(seq, key=lambda x: abs(x[0] - tq))

    def map_to_odom(self, tq):
        if ('map', 'odom') not in self.tf:
            return (0.0, 0.0, 0.0)
        v = self.at(self.tf[('map', 'odom')], tq)
        return (v[1], v[2], v[3])

    def odom_to_base(self, tq):
        if ('odom', 'base_footprint') not in self.tf:
            return (0.0, 0.0, 0.0)
        v = self.at(self.tf[('odom', 'base_footprint')], tq)
        return (v[1], v[2], v[3])

    def to_map(self, pts, frame, tq):
        """把点从 odom/base_footprint 变到 map 系。"""
        if frame == 'map':
            return pts
        if frame == 'odom':
            bx, by, byaw = 0.0, 0.0, 0.0
        elif frame == 'base_footprint':
            bx, by, byaw = self.odom_to_base(tq)
        else:
            return None
        mx, my, myaw = self.map_to_odom(tq)
        c1, s1 = math.cos(myaw), math.sin(myaw)
        c2, s2 = math.cos(byaw), math.sin(byaw)
        ox = c1 * bx - s1 * by + mx
        oy = s1 * bx + c1 * by + my
        yaw = myaw + byaw
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([c * pts[:, 0] - s * pts[:, 1] + ox,
                                s * pts[:, 0] + c * pts[:, 1] + oy])


def eval_bag(path):
    d = BagData(path)
    res = {'bag': os.path.basename(path.rstrip('/'))}
    if not d.wz:
        res['spin'] = None
    else:
        res['spin'] = float(np.median(d.wz)) / 1000.0 * math.pi / 180.0
    if d.map_msg is None:
        res['error'] = 'no /map'
        return res
    info = d.map_msg.info
    occ = np.array(d.map_msg.data, dtype=np.int16).reshape(info.height, info.width)
    ys, xs = np.nonzero(occ < 60)
    ox, oy, reso = info.origin.position.x, info.origin.position.y, info.resolution
    walls = np.column_stack([ox + (xs + 0.5) * reso, oy + (ys + 0.5) * reso])
    wtree = cKDTree(walls)

    # 1) 点云畸变：扫描墙点到地图墙
    dmed, dp90 = [], []
    if d.scan_filt:
        t0 = d.scan_filt[0][0]
        t1 = d.scan_filt[-1][0]
        for frac in np.linspace(0.1, 0.9, 5):
            ts, frame, pts = d.at(d.scan_filt, t0 + (t1 - t0) * frac)
            if len(pts) < 50:
                continue
            pm = d.to_map(pts, frame, ts)
            if pm is None:
                continue
            dist, _ = wtree.query(pm, k=1)
            sel = dist < 1.5
            if sel.sum() > 20:
                dmed.append(np.median(dist[sel]))
                dp90.append(np.percentile(dist[sel], 90))
    res['dist_med_cm'] = float(np.median(dmed) * 100) if dmed else None
    res['dist_p90_cm'] = float(np.median(dp90) * 100) if dp90 else None

    # 2) 障碍物位置：terrain_map_ext 近墙点偏差 + 远离墙比例
    tmed, tfar = [], []
    if d.terrain:
        t0 = d.terrain[0][0]
        t1 = d.terrain[-1][0]
        for frac in np.linspace(0.2, 0.8, 3):
            ts, frame, pts = d.at(d.terrain, t0 + (t1 - t0) * frac)
            if len(pts) < 50:
                continue
            pm = d.to_map(pts[:, :2], frame, ts)
            if pm is None:
                continue
            dist, _ = wtree.query(pm, k=1)
            near = dist < 0.5
            if near.sum() > 20:
                tmed.append(np.median(dist[near]))
            tfar.append(float((dist > 1.0).mean()))
    res['terrain_med_cm'] = float(np.median(tmed) * 100) if tmed else None
    res['terrain_far_ratio'] = float(np.mean(tfar)) if tfar else None

    # 3) costmap 致命代价稳定性
    for key, seq in (('g', d.costmap_global), ('l', d.costmap_local)):
        if not seq:
            res[f'cm{key}_flip'] = None
            res[f'cm{key}_std'] = None
            continue
        masks = []
        for ts, m in seq[::max(1, len(seq) // 40)]:
            a = np.array(m.data, dtype=np.int16)
            if a.size == 0:
                continue
            masks.append(a >= 99)
        if len(masks) < 3:
            res[f'cm{key}_flip'] = None
            res[f'cm{key}_std'] = None
            continue
        # 代价地图尺寸可能变化：按最常见的 shape 对齐（1-D OccupancyGrid）
        from collections import Counter as _C
        common = _C(m.shape for m in masks).most_common(1)[0][0]
        masks = [m for m in masks if m.shape == common]
        if len(masks) < 3:
            res[f'cm{key}_flip'] = None
            res[f'cm{key}_std'] = None
            continue
        M = np.array(masks)
        flips = (M[1:] != M[:-1])
        denom = max(1, int(np.prod(M.shape[1:])))
        # 每格每秒翻转次数（采样间隔近似）
        dts = [seq[i + 1][0] - seq[i][0] for i in range(len(seq) - 1)]
        dt = float(np.median(dts)) if dts else 1.0
        res[f'cm{key}_flip'] = float(flips.sum() / denom / max(dt, 1e-3))
        res[f'cm{key}_std'] = float(M.reshape(M.shape[0], -1).sum(axis=1).std())
    # 4) 噪点：孤立点比例 + 车体 footprint 内残留
    iso = []
    body = []
    if d.scan_filt:
        t0 = d.scan_filt[0][0]
        t1 = d.scan_filt[-1][0]
        for frac in np.linspace(0.1, 0.9, 5):
            ts, frame, pts = d.at(d.scan_filt, t0 + (t1 - t0) * frac)
            if len(pts) < 50:
                continue
            tree = cKDTree(pts)
            nn, _ = tree.query(pts, k=2)
            iso.append(float((nn[:, 1] > 0.15).mean()))
            if frame == 'odom':
                bx, by, byaw = d.odom_to_base(ts)
                c, sn = math.cos(byaw), math.sin(byaw)
                pb = np.column_stack([c * (pts[:, 0] - bx) + sn * (pts[:, 1] - by),
                                      -sn * (pts[:, 0] - bx) + c * (pts[:, 1] - by)])
            elif frame == 'base_footprint':
                pb = pts
            else:
                pb = None
            if pb is not None:
                inside = ((np.abs(pb[:, 0]) < FOOTPRINT + 0.05) &
                          (np.abs(pb[:, 1]) < FOOTPRINT + 0.05))
                body.append(int(inside.sum()))
    res['iso_ratio'] = float(np.mean(iso)) if iso else None
    res['body_pts'] = int(np.mean(body)) if body else None
    return res


def fmt(v, nd=1):
    if v is None:
        return '   N/A'
    if isinstance(v, float):
        return f'{v:>{nd + 5}.{nd}f}'
    return f'{v:>6}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bags', nargs='*', default=[])
    ap.add_argument('--glob', default='scan_*')
    args = ap.parse_args()
    paths = args.bags or sorted(glob.glob(os.path.expanduser(f'~/bags/{args.glob}')))
    if not paths:
        print('没有找到录包')
        return 1
    rows = [eval_bag(p) for p in paths]

    keys = [('dist_med_cm', 'dist_med_cm'), ('dist_p90_cm', 'dist_p90_cm'),
            ('terrain_med_cm', 'terrain_med_cm'), ('terrain_far_ratio', 'terrain_far_ratio'),
            ('cmg_flip', 'cmg_flip'), ('cmg_std', 'cmg_std'),
            ('cml_flip', 'cml_flip'), ('cml_std', 'cml_std'),
            ('iso_ratio', 'iso_ratio'), ('body_pts', 'body_pts')]
    print(f"{'bag':<18} {'spin':>6} " + ' '.join(f'{k[:10]:>10}' for k, _ in keys))
    for r in rows:
        print(f"{r['bag']:<18} {fmt(r.get('spin'), 3)} "
              + ' '.join(fmt(r.get(k)) for k, _ in keys))

    # 评分：越小越好；min-max 归一化（缺失项不参与，权重按实际项重分配）
    metrics = [('dist_med_cm', 0.30), ('terrain_far_ratio', 0.10),
               ('terrain_med_cm', 0.15), ('cmg_flip', 0.15), ('cmg_std', 0.10),
               ('iso_ratio', 0.12), ('body_pts', 0.08)]
    valid = [r for r in rows if r.get('dist_med_cm') is not None]
    invalid = [r for r in rows if r.get('dist_med_cm') is None]
    scores = {r['bag']: 0.0 for r in valid}
    total_w = {r['bag']: 0.0 for r in valid}
    for key, w in metrics:
        vals = [(r['bag'], r.get(key)) for r in valid if r.get(key) is not None]
        if len(vals) < 2:
            continue
        lo = min(v for _, v in vals)
        hi = max(v for _, v in vals)
        for bag, v in vals:
            norm = 0.5 if hi - lo < 1e-9 else (hi - v) / (hi - lo)
            scores[bag] += w * norm
            total_w[bag] += w
    print('\n加权评分（0–100，越高越好）：')
    ranked = sorted(valid, key=lambda r: -scores[r['bag']] / max(total_w[r['bag']], 1e-9))
    for r in ranked:
        b = r['bag']
        sc = 100 * scores[b] / max(total_w[b], 1e-9)
        print(f"  {b:<18} {sc:5.1f}  (spin {fmt(r.get('spin'), 3)})")
    for r in invalid:
        print(f"  {r['bag']:<18} INVALID (缺 /odometry、扫描或地形，LIO 停发)")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
