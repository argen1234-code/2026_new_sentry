#!/usr/bin/env python3
"""实测雷达自回波剖面与可视范围（车体静止）。

用法:
    python3 echo_profile.py <pose_tag> [seconds]
        pose_tag: down / up（写入 JSON 文件名）

输出:
    - 360 个方位上的“近场自回波最小半径”与“最远有效回波”
    - 近场点的半径/高度分位
    - JSON: ~/calib_echo_<pose>.json

判读:
    near_min 的最大值 = 车体自回波的最外沿 → 导航 mask 的半径余量
    far_max 有效方位占比 = 实际可视范围
"""
import json
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from scipy.spatial.transform import Rotation as R

NEAR = 1.2      # 近场阈值（m）
MAXR = 12.0


class EchoProfile(Node):
    def __init__(self):
        super().__init__('echo_profile')
        self.clouds = []
        self.create_subscription(PointCloud2, '/livox/lidar/pointcloud',
                                 lambda m: self.clouds.append(m), qos_profile_sensor_data)


def main():
    pose = sys.argv[1] if len(sys.argv) > 1 else 'pose'
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
    rclpy.init()
    node = EchoProfile()
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    end = node.get_clock().now().nanoseconds / 1e9 + secs
    while node.get_clock().now().nanoseconds / 1e9 < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.clouds:
        print('没有点云'); rclpy.shutdown(); return

    pts_all = []
    for m in node.clouds[-30:]:
        p = np.array([[q[0], q[1], q[2]] for q in point_cloud2.read_points(
            m, field_names=('x', 'y', 'z'), skip_nans=True)], dtype=float)
        if len(p):
            pts_all.append(p)
    pts = np.vstack(pts_all)
    in_base = False
    try:
        tr = tf_buffer.lookup_transform('base_footprint', 'front_mid360', Time())
        q = tr.transform.rotation
        t = tr.transform.translation
        Rm = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        pts = pts @ Rm.T + np.array([t.x, t.y, t.z])
        in_base = True
    except Exception as e:
        print('TF 查询失败，按雷达系统计:', e)
    r = np.hypot(pts[:, 0], pts[:, 1])
    az = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
    bins = np.clip(((az + 180.0) / 1.0).astype(int) % 360, 0, 359)

    near_min = np.full(360, np.nan)
    far_max = np.full(360, np.nan)
    band = ((pts[:, 2] > 0.10) & (pts[:, 2] < 0.60)) if in_base else np.ones(len(pts), bool)
    near = pts[band & (r < NEAR)]
    nr = np.hypot(near[:, 0], near[:, 1])
    naz = np.clip(((np.degrees(np.arctan2(near[:, 1], near[:, 0])) + 180.0) / 1.0)
                  .astype(int) % 360, 0, 359)
    for b in range(360):
        sel = nr[naz == b]
        if len(sel):
            near_min[b] = sel.min()
    good = (r > 0.05) & (r < MAXR)
    for b in range(360):
        sel = r[good & (bins == b)]
        if len(sel):
            far_max[b] = sel.max()

    valid = ~np.isnan(near_min)
    print('pose=%s  帧=%d  点=%d  坐标系=%s' % (pose, len(node.clouds), len(pts),
                                               'base_footprint' if in_base else 'front_mid360'))
    if np.any(valid):
        v = near_min[valid]
        print('近场自回波最小半径: 覆盖 %d/360 方位  p50=%.3f  p95=%.3f  max=%.3f m'
              % (valid.sum(), np.median(v), np.percentile(v, 95), v.max()))
        print('近场点高度: p5=%.3f p50=%.3f p95=%.3f m'
              % tuple(np.percentile(near[:, 2], [5, 50, 95])))
    fv = ~np.isnan(far_max)
    if np.any(fv):
        print('最远回波: 有效方位 %d/360  p50=%.2f m  max=%.2f m'
              % (fv.sum(), np.median(far_max[fv]), far_max[fv].max()))

    out = os.path.expanduser('~/calib_echo_%s.json' % pose)
    json.dump({'pose': pose,
               'near_min': [None if math.isnan(x) else round(float(x), 4) for x in near_min],
               'far_max': [None if math.isnan(x) else round(float(x), 3) for x in far_max]},
              open(out, 'w'))
    print('已保存:', out)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
