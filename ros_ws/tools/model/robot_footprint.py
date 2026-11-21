#!/usr/bin/env python3
"""从正式模型计算车体在 base_footprint 下的水平多边形（导航 footprint）。

做法：解析 URDF（给定关节角，默认导航姿态：roll 直起、pitch 水平、大 yaw 0），
把每个 visual 的网格包围盒 8 个角点变换到 base_footprint，投影到 XY，
求凸包、外扩 margin，并用 RDP 简化到 ≤ max_points 个顶点。

用法:
    python3 robot_footprint.py [urdf_path] [--margin 0.02] [--points 12] [--roll auto|down|up]
输出:
    footprint: "[[x,y], ...]"    （可直接贴进 nav2_params.yaml）
"""
import argparse
import math
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation as R

PKG_PREFIX = 'package://sentry_description/'


def mesh_bbox_corners(path, scale):
    with open(path, 'rb') as f:
        head = f.read(84)
        n = struct.unpack('<I', head[80:84])[0]
        raw = f.read(n * 50)
    lo = np.array([1e18] * 3)
    hi = np.array([-1e18] * 3)
    for i in range(n):
        v = np.frombuffer(raw[i * 50 + 12:i * 50 + 48], dtype='<f4').reshape(3, 3)
        lo = np.minimum(lo, v.min(0))
        hi = np.maximum(hi, v.max(0))
    lo = lo * scale
    hi = hi * scale
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def rdp(points, eps):
    pts = np.asarray(points, dtype=float)
    if len(pts) < 3:
        return pts
    keep = np.zeros(len(pts), dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pts[i], pts[j]
        ab = b - a
        norm = np.linalg.norm(ab)
        if norm < 1e-9:
            d = np.linalg.norm(pts[i + 1:j] - a, axis=1)
        else:
            d = np.abs(np.cross(ab, pts[i + 1:j] - a)) / norm
        k = int(np.argmax(d))
        if d[k] > eps:
            m = i + 1 + k
            keep[m] = True
            stack.append((i, m))
            stack.append((m, j))
    return pts[keep]


def offset_polygon(hull, margin):
    """凸多边形外法向外扩 margin（顶点沿角平分线移动）。"""
    out = []
    n = len(hull)
    for i in range(n):
        p_prev, p, p_next = hull[i - 1], hull[i], hull[(i + 1) % n]
        e1 = p - p_prev
        e2 = p_next - p
        e1 /= np.linalg.norm(e1)
        e2 /= np.linalg.norm(e2)
        # 外法向：对逆时针凸包，逆时针旋转 90° 得外法向
        n1 = np.array([-e1[1], e1[0]])
        n2 = np.array([-e2[1], e2[0]])
        bis = n1 + n2
        norm = np.linalg.norm(bis)
        if norm < 1e-9:
            bis = n1
        else:
            bis /= norm
        cos_half = max(0.2, float(np.dot(bis, n1)))
        out.append(p + bis * (margin / cos_half))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('urdf', nargs='?', default='ros_ws/src/sentry_description/urdf/sentry_2026_full.urdf')
    ap.add_argument('--margin', type=float, default=0.02)
    ap.add_argument('--points', type=int, default=12)
    ap.add_argument('--roll', choices=['auto', 'down', 'up'], default='up')
    args = ap.parse_args()

    urdf = ET.parse(args.urdf).getroot()
    root_dir = args.urdf.rsplit('/urdf/', 1)[0]

    roll = 1.39614 if args.roll == 'up' else 0.0
    angles = {
        'gimbal_big_yaw_joint': 0.0,
        'link_roll_joint': roll,
        'link_small_yaw_joint': 0.0,
        'link_pitch_joint': 0.1746 if roll > 0 else 0.0,
    }

    def origin_tf(el):
        o = el.find('origin') if el is not None else None
        xyz = [float(v) for v in (o.get('xyz', '0 0 0').split())] if o is not None else [0, 0, 0]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0').split())] if o is not None else [0, 0, 0]
        M = np.eye(4)
        M[:3, :3] = R.from_euler('xyz', rpy).as_matrix()
        M[:3, 3] = xyz
        return M

    parent = {}
    for j in urdf.findall('joint'):
        child = j.find('child').get('link')
        T = origin_tf(j)
        ax_el = j.find('axis')
        if ax_el is not None and j.get('type') != 'fixed':
            axis = np.array([float(v) for v in ax_el.get('xyz').split()])
            ang = angles.get(j.get('name'), 0.0)
            Rj = np.eye(4)
            Rj[:3, :3] = R.from_rotvec(axis * ang).as_matrix()
            T = T @ Rj
        parent[child] = (j.find('parent').get('link'), T)

    cache = {}

    def world(link):
        chain = []
        cur = link
        while cur in parent:
            p, T = parent[cur]
            chain.append(T)
            cur = p
        M = np.eye(4)
        for T in reversed(chain):
            M = M @ T
        return M

    pts = []
    for link in urdf.findall('link'):
        name = link.get('name')
        if name in ('base_footprint', 'gimbal_yaw', 'imu_link', 'front_mid360'):
            continue
        M = world(name)
        for vis in link.findall('visual'):
            mesh_el = vis.find('geometry/mesh')
            if mesh_el is None:
                continue
            fn = mesh_el.get('filename')
            if fn.startswith(PKG_PREFIX):
                rel = fn[len(PKG_PREFIX):]
            elif fn.startswith('package://'):
                rel = fn.split('/', 3)[-1]
            else:
                continue
            path = f'{root_dir}/{rel}'
            scale = [float(v) for v in mesh_el.get('scale', '1 1 1').split()]
            key = (path, tuple(scale))
            if key not in cache:
                try:
                    cache[key] = mesh_bbox_corners(path, scale)
                except OSError:
                    cache[key] = None
            corners = cache[key]
            if corners is None:
                continue
            Mv = M @ origin_tf(vis)
            world_pts = (Mv @ np.hstack([corners, np.ones((8, 1))]).T).T[:, :3]
            pts.append(world_pts[:, :2])

    pts = np.vstack(pts)
    hull = pts[ConvexHull(pts).vertices]
    hull = offset_polygon(hull, args.margin)
    # 简化：RDP 闭合曲线（首尾各取一次）
    closed = np.vstack([hull, hull[:1]])
    simplified = rdp(closed, 0.02)
    if len(simplified) - 1 > args.points:
        step = max(1, (len(simplified) - 1) // args.points)
        simplified = simplified[::step]
        if not np.allclose(simplified[-1], simplified[0]):
            simplified = np.vstack([simplified, simplified[:1]])
    poly = simplified[:-1]
    xs, ys = poly[:, 0], poly[:, 1]
    print('bounds: x [%.3f, %.3f] y [%.3f, %.3f]  (%.3f x %.3f m)' %
          (xs.min(), xs.max(), ys.min(), ys.max(), xs.max() - xs.min(), ys.max() - ys.min()))
    print('circumradius: %.3f m' % max(np.hypot(xs, ys)))
    body = ', '.join('[%.3f, %.3f]' % (x, y) for x, y in poly)
    print('footprint: "[%s]"' % body)


if __name__ == '__main__':
    main()
