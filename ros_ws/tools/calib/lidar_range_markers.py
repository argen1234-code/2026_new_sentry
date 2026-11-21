#!/usr/bin/env python3
"""RViz 标定标记（实测 + 高度死区，简洁版）。

显示内容：
  1. 车体 footprint 多边形（白色粗线，base_footprint）；
  2. 高度死区扇区（红色半透明，雷达系 60°–120°，半径 4 m）——
     该扇区 0.1–0.5 m 高度带不可见（雷达 23.46° 侧倾所致）；
  3. 自回波边界（橙色细线，roll 直起实测）；
  4. 实测可视边界（绿色细线，裁剪 6 m）；
  5. 导航正向箭头（红色，base +x）与雷达 0°（蓝色，扫描中点）。

数据：~/calib_echo_down.json / ~/calib_echo_up.json（echo_profile.py 生成）
"""
import json
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as R
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

DEFAULT_FOOTPRINT = [[-0.273, -0.273], [0.273, -0.273], [0.273, 0.273], [-0.273, 0.273]]


class LidarRangeMarkers(Node):
    def __init__(self):
        super().__init__('lidar_range_markers')
        self.base_frame = str(self.declare_parameter('base_frame', 'base_footprint').value)
        self.lidar_frame = str(self.declare_parameter('lidar_frame', 'front_mid360').value)
        flat = [float(v) for v in self.declare_parameter(
            'footprint', [v for p in DEFAULT_FOOTPRINT for v in p]).value]
        self.footprint = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.view_max = float(self.declare_parameter('view_range_max', 6.0).value)
        self.dead_lo = float(self.declare_parameter('dead_zone_lo_deg', 60.0).value)
        self.dead_hi = float(self.declare_parameter('dead_zone_hi_deg', 120.0).value)
        self.dead_r = float(self.declare_parameter('dead_zone_radius', 4.0).value)
        self.sensor_z = float(self.declare_parameter('sensor_z', 0.204).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.profiles = {}
        for pose in ('down', 'up'):
            path = os.path.expanduser(f'~/calib_echo_{pose}.json')
            if os.path.exists(path):
                self.profiles[pose] = json.load(open(path))
        self.pub = self.create_publisher(MarkerArray, '/lidar_calib_markers', 1)
        self.create_timer(1.0, self.publish)
        self.get_logger().info(
            f'标定标记: footprint {len(self.footprint)} 点, 死区 {self.dead_lo:.0f}–'
            f'{self.dead_hi:.0f}°, 剖面 {list(self.profiles.keys())}')

    def _pt(self, x, y, z=0.0):
        p = Point()
        p.x, p.y, p.z = float(x), float(y), float(z)
        return p

    def _mk(self, mid, mtype, frame, color, alpha=1.0, width=0.01, z=0.0):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'calib'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.pose.position.z = z
        m.scale.x = width
        m.color.r, m.color.g, m.color.b = color
        m.color.a = alpha
        return m

    def publish(self):
        arr = MarkerArray()

        # 1) footprint（白）
        m = self._mk(1, Marker.LINE_STRIP, self.base_frame, (1.0, 1.0, 1.0), 1.0, 0.02, 0.01)
        for x, y in self.footprint + self.footprint[:1]:
            m.points.append(self._pt(x, y, 0.01))
        arr.markers.append(m)

        # 2) 高度死区扇区（雷达系，红半透明 + 边界）
        lo, hi = math.radians(self.dead_lo), math.radians(self.dead_hi)
        wedge = self._mk(2, Marker.TRIANGLE_LIST, self.lidar_frame, (0.95, 0.1, 0.1), 0.18,
                         z=self.sensor_z)
        steps = 30
        for i in range(steps):
            a0 = lo + (hi - lo) * i / steps
            a1 = lo + (hi - lo) * (i + 1) / steps
            wedge.points.extend([
                self._pt(0, 0, self.sensor_z),
                self._pt(self.dead_r * math.cos(a0), self.dead_r * math.sin(a0), self.sensor_z),
                self._pt(self.dead_r * math.cos(a1), self.dead_r * math.sin(a1), self.sensor_z),
            ])
        arr.markers.append(wedge)

        edge = self._mk(3, Marker.LINE_LIST, self.lidar_frame, (0.95, 0.1, 0.1), 0.9, 0.02,
                        self.sensor_z)
        for a in (lo, hi):
            edge.points.append(self._pt(0, 0, self.sensor_z))
            edge.points.append(self._pt(self.dead_r * math.cos(a), self.dead_r * math.sin(a),
                                        self.sensor_z))
        arr.markers.append(edge)

        # 3) 自回波边界（直起，橙）
        prof = self.profiles.get('up')
        if prof:
            pts = []
            for b, r in enumerate(prof['near_min']):
                if r is None:
                    pts.append(None)
                    continue
                a = math.radians(b - 180.0)
                pts.append((r * math.cos(a), r * math.sin(a)))
            m = self._mk(4, Marker.LINE_LIST, self.base_frame, (1.0, 0.55, 0.1), 0.9, 0.01,
                         self.sensor_z)
            n = len(pts)
            for i in range(n):
                p, q = pts[i], pts[(i + 1) % n]
                if p is None or q is None:
                    continue
                m.points.extend([self._pt(*p, self.sensor_z), self._pt(*q, self.sensor_z)])
            arr.markers.append(m)

        # 4) 实测可视边界（绿，裁剪 6 m）
        prof = self.profiles.get('down')
        if prof:
            m = self._mk(5, Marker.LINE_LIST, self.base_frame, (0.2, 0.9, 0.3), 0.5, 0.008, 0.01)
            pts = []
            for b, r in enumerate(prof['far_max']):
                if r is None:
                    pts.append(None)
                    continue
                rr = min(r, self.view_max)
                a = math.radians(b - 180.0)
                pts.append((rr * math.cos(a), rr * math.sin(a)))
            n = len(pts)
            for i in range(n):
                p, q = pts[i], pts[(i + 1) % n]
                if p is None or q is None:
                    continue
                m.points.extend([self._pt(*p, 0.01), self._pt(*q, 0.01)])
            arr.markers.append(m)

        # 5) 导航正向（红，base +x）与雷达 0°（蓝，扫描中点）
        fwd = self._mk(6, Marker.ARROW, self.base_frame, (1.0, 0.1, 0.1), 1.0, 0.02, 0.30)
        fwd.points = [self._pt(0, 0, 0.30), self._pt(0.7, 0, 0.30)]
        fwd.scale.y = 0.05
        fwd.scale.z = 0.05
        arr.markers.append(fwd)

        try:
            tr = self.tf_buffer.lookup_transform(self.base_frame, self.lidar_frame, Time())
            q = tr.transform.rotation
            Rm = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            f = Rm @ np.array([1.0, 0.0, 0.0])
            lid = self._mk(7, Marker.ARROW, self.base_frame, (0.2, 0.4, 1.0), 1.0, 0.015, 0.28)
            lid.points = [self._pt(0.06, -0.11, 0.28),
                          self._pt(0.06 + f[0] * 0.6, -0.11 + f[1] * 0.6, 0.28)]
            lid.scale.y = 0.04
            lid.scale.z = 0.04
            arr.markers.append(lid)
        except Exception:
            pass

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = LidarRangeMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
