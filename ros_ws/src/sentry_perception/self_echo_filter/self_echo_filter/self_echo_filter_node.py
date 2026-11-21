#!/usr/bin/env python3
"""剔除车体自回波：只作用于导航扫描链（registered_scan → terrain/obstacle_scan）。

实测（2026-11-20，两姿态）：
  - roll 睡下：自回波半径 p50 0.085 / p95 0.211 / max 0.226 m
  - roll 直起：自回波半径 p50 0.059 / p95 0.163 / max 0.207 m
  都在车体 footprint（±0.273 方块）之内，因此用“footprint 多边形 + margin”剔除即可。

输入：/registered_scan（odom 系 PointCloud2）
输出：/registered_scan_filtered（同坐标系，去掉 base_footprint 下落在多边形内的点）
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

DEFAULT_POLYGON = [[-0.273, -0.273], [0.273, -0.273], [0.273, 0.273], [-0.273, 0.273]]


def points_in_polygon(xy, poly):
    """凸多边形内点判定（半平面法，向量化）。

    注意不能用“奇偶异或”（XOR）：四边形内点在四条边上都同号，
    XOR 会得到 False，判成“在外部”（2026-11-20 实测：(0.10,0) 被保留、(1.00,0) 被剔除）。
    这里按有向面积自动定绕向，再要求对所有边同侧。
    """
    n = len(poly)
    area = 0.0
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    sign = 1.0 if area > 0.0 else -1.0
    inside = np.ones(len(xy), dtype=bool)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cross = (x2 - x1) * (xy[:, 1] - y1) - (y2 - y1) * (xy[:, 0] - x1)
        inside &= (sign * cross > 0.0)
    return inside


class SelfEchoFilter(Node):
    def __init__(self):
        super().__init__('self_echo_filter')
        self.declare_parameter('input_topic', '/registered_scan')
        self.declare_parameter('output_topic', '/registered_scan_filtered')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('margin', 0.05)
        self.declare_parameter('polygon', [v for p in DEFAULT_POLYGON for v in p])

        flat = [float(v) for v in self.get_parameter('polygon').value]
        poly = np.array(flat, dtype=float).reshape(-1, 2)
        m = float(self.get_parameter('margin').value)
        if m > 0.0:
            c = poly.mean(axis=0)
            d = poly - c
            norm = np.linalg.norm(d, axis=1, keepdims=True)
            poly = c + d * (1.0 + m / np.maximum(norm, 1e-6))
        self.polygon = poly
        self.base_frame = str(self.get_parameter('base_frame').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            PointCloud2, str(self.get_parameter('output_topic').value), 10)
        self.create_subscription(
            PointCloud2, str(self.get_parameter('input_topic').value),
            self.on_cloud, 10)
        self.dropped = 0
        self.total = 0
        self.get_logger().info(
            f'self_echo_filter: polygon={np.round(poly,3).tolist()} margin={m:.2f}')

    def on_cloud(self, msg):
        try:
            self._filter_and_publish(msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'自回波过滤异常，原样透传: {exc}',
                                   throttle_duration_sec=2.0)
            self.pub.publish(msg)

    def _filter_and_publish(self, msg):
        try:
            tr = self.tf_buffer.lookup_transform(
                self.base_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp))
        except Exception:
            try:
                tr = self.tf_buffer.lookup_transform(
                    self.base_frame, msg.header.frame_id, Time())
            except Exception:
                # TF 不可用：原样透传，保证 terrain 链不断
                self.pub.publish(msg)
                return
        q = tr.transform.rotation
        t = tr.transform.translation
        # 四元数 -> 旋转矩阵（numpy）
        xx, yy, zz, ww = q.x, q.y, q.z, q.w
        R = np.array([
            [1 - 2 * (yy * yy + zz * zz), 2 * (xx * yy - zz * ww), 2 * (xx * zz + yy * ww)],
            [2 * (xx * yy + zz * ww), 1 - 2 * (xx * xx + zz * zz), 2 * (yy * zz - xx * ww)],
            [2 * (xx * zz - yy * ww), 2 * (yy * zz + xx * ww), 1 - 2 * (xx * xx + yy * yy)],
        ])

        # 只保留 x/y/z（+intensity 若存在）——terrain_analysis 只吃 PointXYZI，
        # 原始 registered_scan 的法线/曲率字段在下游会被 fromROSMsg 丢掉。
        cloud_fields = [f.name for f in msg.fields]
        names = [n for n in ('x', 'y', 'z', 'intensity') if n in cloud_fields]
        if len(names) < 3:
            return
        # read_points_numpy 一次读完（要求各字段同 dtype，registered_scan 全是 float32）
        arr = np.asarray(point_cloud2.read_points_numpy(
            msg, field_names=tuple(names), skip_nans=True), dtype=float)
        if arr.size == 0:
            self.pub.publish(msg)
            return
        arr = arr.reshape(-1, len(names))
        base = arr[:, :3] @ R.T + np.array([t.x, t.y, t.z])
        drop = points_in_polygon(base[:, :2], self.polygon)
        keep = arr[~drop].astype(np.float32)
        self.dropped += int(drop.sum())
        self.total += len(arr)

        # create_cloud 的 fields 必须是 PointField 对象（传 (name, dtype) 元组会抛
        # 'tuple' object has no attribute 'datatype'，本节点因此一直原样透传）
        out_fields = [PointField(name=n, offset=4 * i,
                                 datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(names)]
        out = point_cloud2.create_cloud(msg.header, out_fields, keep)
        self.pub.publish(out)

        if self.total and (self.dropped % 20000 < len(arr)):
            self.get_logger().info(
                f'已剔除自回波点 {self.dropped}/{self.total} '
                f'({100.0 * self.dropped / self.total:.2f}%)')


def main(args=None):
    rclpy.init(args=args)
    node = SelfEchoFilter()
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
