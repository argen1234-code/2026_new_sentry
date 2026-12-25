#!/usr/bin/env python3
"""导航穿洞辅助：进入标记的洞口触发区时自动切 TUNNEL_ALIGN(6)、收 roll、对准洞轴，
对准后释放 /tunnel_cmd_vel 让 Nav2 继续穿洞；停稳后通过 TUNNEL_EXIT(7) 锁航向抬 roll 再回 CRUISE(4)。
支持同一地图多个隧道触发区（align_areas.<map>.zones）。
"""

import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sentry_interfaces.msg import GimbalState, UnifiedCmd
from std_msgs.msg import Empty, Int32
from tf2_ros import Buffer, TransformListener


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class TunnelAutoAlign(Node):
    def __init__(self):
        super().__init__('tunnel_auto_align')
        self.declare_parameter('enabled', True)
        self.declare_parameter('map_name', 'lab_new_1224')
        self.declare_parameter('config_file', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('rate_hz', 20.0)
        self.enabled = bool(self.get_parameter('enabled').value)
        self.map_name = str(self.get_parameter('map_name').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        cfg = str(self.get_parameter('config_file').value).strip()
        if not cfg:
            cfg = os.path.join(get_package_share_directory('sentry_bringup'),
                               'config', 'tunnel_points.yaml')
        self.config_file = cfg
        try:
            self.zones = self._load_zones(cfg, self.map_name)
            if not self.zones:
                raise RuntimeError(f'align_areas.{self.map_name} 没有 zones')
        except Exception as exc:
            self.enabled = False
            self.get_logger().warn(
                f'tunnel_auto_align: {exc}；当前地图未标定触发区，自动对准暂不启用')
            return

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, '/tunnel_cmd_vel', 10)
        self.mode_pub = self.create_publisher(Int32, '/host_mode', 10)
        self.roll_pub = self.create_publisher(Empty, '/gimbal/roll_toggle', 10)
        self.create_subscription(UnifiedCmd, '/unified_cmd', self.on_unified, 10)
        self.create_subscription(GimbalState, '/gimbal/state', self.on_gimbal, 10)
        self.create_subscription(Odometry, '/wheel_odom', self.on_wheel, 10)

        self.chassis_mode = None
        self.lifted = None
        self.state = 'idle'
        self.zone = None
        self.latched = set()
        self.aligned_since = None
        self.state_t0 = 0.0
        self.wheel_speed = None
        self.wheel_time = 0.0
        self.stop_since = None
        self.roll_toggle_sent = False
        self.target_yaw = 0.0
        self.origin_mode = 4
        self.last_log_t = 0.0
        self.last_mode_pub = 0.0
        self.timer = self.create_timer(
            1.0 / max(1.0, float(self.get_parameter('rate_hz').value)), self.tick)
        desc = ', '.join(
            f"{z['id']}: center=({z['center'][0]:.2f},{z['center'][1]:.2f}) "
            f"axis={math.degrees(z['axis_yaw']):+.1f}deg" for z in self.zones)
        self.get_logger().info(f'tunnel_auto_align: map={self.map_name} zones=[{desc}]')

    def _load_zones(self, path, map_name):
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        area = (data.get('align_areas') or {}).get(map_name)
        if not isinstance(area, dict):
            raise RuntimeError(f'{path} 缺少 align_areas.{map_name}')
        if isinstance(area.get('zones'), list):
            raw_zones = area['zones']
        elif 'polygon' in area:
            raw_zones = [area]
        else:
            raw_zones = []
        zones = []
        for idx, item in enumerate(raw_zones):
            if not isinstance(item, dict):
                continue
            poly = [(float(p[0]), float(p[1])) for p in item['polygon']]
            if len(poly) < 3:
                raise RuntimeError(f'align_areas.{map_name} zone {idx} polygon 点数不足')
            cx = sum(p[0] for p in poly) / len(poly)
            cy = sum(p[1] for p in poly) / len(poly)
            axis = item.get('axis_yaw')
            if axis is None:
                edges = []
                for i in range(len(poly)):
                    a = poly[i]
                    b = poly[(i + 1) % len(poly)]
                    dx, dy = b[0] - a[0], b[1] - a[1]
                    edges.append((math.hypot(dx, dy), dx, dy))
                edges.sort(reverse=True)
                best = []
                for length, dx, dy in edges:
                    if not best or length >= best[0][0] * 0.8:
                        if dy < 0:
                            dx, dy = -dx, -dy
                        best.append((length, dx / length, dy / length))
                ux = sum(e[1] for e in best)
                uy = sum(e[2] for e in best)
                axis = math.atan2(uy, ux)
            trigger_r = float(item.get('trigger_radius', area.get('trigger_radius', 1.35)))
            etd = item.get('entry_trigger_dist', area.get('entry_trigger_dist'))
            zones.append({
                'id': str(item.get('id', f'zone{idx + 1}')),
                'polygon': poly,
                'entry_trigger_dist': None if etd is None else float(etd),
                'center': (cx, cy),
                'axis_yaw': float(axis),
                'trigger_radius': trigger_r,
                'exit_radius': float(item.get('exit_radius', area.get('exit_radius', trigger_r + 0.3))),
                'pass_end_s': float(item.get('pass_end_s', area.get('pass_end_s', 1.10))),
                'exit_lateral_tol': float(item.get('exit_lateral_tol', area.get('exit_lateral_tol', 0.80))),
                'leave_margin': float(item.get('leave_margin', area.get('leave_margin', 0.40))),
                'yaw_tol': float(item.get('yaw_tol', area.get('yaw_tol', 0.12))),
                'yaw_kp': float(item.get('yaw_kp', area.get('yaw_kp', 1.4))),
                'min_wz': float(item.get('min_wz', area.get('min_wz', 0.08))),
                'max_wz': float(item.get('max_wz', area.get('max_wz', 0.80))),
                'angular_sign': float(item.get('angular_sign', area.get('angular_sign', 1.0))),
            })
        return zones

    def on_unified(self, msg):
        self.chassis_mode = int(msg.chassis_mode)

    def on_gimbal(self, msg):
        self.lifted = bool(msg.lifted)

    def on_wheel(self, msg):
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.wheel_speed = math.hypot(vx, vy)
        self.wheel_time = time.monotonic()

    def _pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return t.x, t.y, yaw
        except Exception:
            return None

    def _publish_twist(self, wz):
        msg = Twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.angular.z = float(wz)
        self.cmd_pub.publish(msg)

    def _publish_mode(self, mode):
        msg = Int32()
        msg.data = int(mode)
        self.mode_pub.publish(msg)

    def _publish_roll_toggle(self):
        self.roll_pub.publish(Empty())

    def _log(self, text):
        now = time.monotonic()
        if now - self.last_log_t >= 0.8:
            self.last_log_t = now
            self.get_logger().info(text)

    def _poly_info(self, z, x, y):
        verts = z['polygon']
        n = len(verts)
        inside = False
        best = 1e9
        j = n - 1
        for i in range(n):
            xi, yi = verts[i]
            xj, yj = verts[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
                inside = not inside
            ax, ay = xj, yj
            bx, by = xi, yi
            abx, aby = bx - ax, by - ay
            denom = abx * abx + aby * aby
            t = 0.0 if denom <= 1e-12 else max(0.0, min(1.0, ((x - ax) * abx + (y - ay) * aby) / denom))
            px, py = ax + t * abx, ay + t * aby
            best = min(best, math.hypot(x - px, y - py))
            j = i
        return inside, (0.0 if inside else best)

    def _entry_touched(self, z, x, y):
        if z['entry_trigger_dist'] is None:
            d = math.hypot(x - z['center'][0], y - z['center'][1])
            return d <= z['trigger_radius'], d
        inside, dist = self._poly_info(z, x, y)
        return (inside or dist <= z['entry_trigger_dist']), dist

    def _left_zone(self, z, x, y):
        inside, dist = self._poly_info(z, x, y)
        return (not inside) and dist > z['leave_margin']

    def _select_zone(self, pose, now):
        mode = self.chassis_mode
        if mode not in (3, 4, 6):
            return
        for z in self.zones:
            # 锁存解除条件与“完全离开触发区”一致：车体完全离开多边形
            # (边界外 leave_margin, 默认 0.40m)后才允许同一洞再次触发。
            if self._left_zone(z, pose[0], pose[1]):
                self.latched.discard(z['id'])
            if z['id'] in self.latched:
                continue
            touched, edge_dist = self._entry_touched(z, pose[0], pose[1])
            if not touched:
                continue
            self.zone = z
            self.latched.add(z['id'])
            self.origin_mode = mode
            self.state_t0 = now
            self.aligned_since = None
            dx = z['center'][0] - pose[0]
            dy = z['center'][1] - pose[1]
            ax = math.cos(z['axis_yaw'])
            ay = math.sin(z['axis_yaw'])
            self.target_yaw = z['axis_yaw'] if (dx * ax + dy * ay) >= 0.0 else wrap(z['axis_yaw'] + math.pi)
            if mode in (3, 4):
                self.get_logger().info(
                    f"[{z['id']}] 进入触发区 edge_dist={edge_dist:.2f}m，模式 {mode} -> TUNNEL_ALIGN(6) "
                    f"target_yaw={math.degrees(self.target_yaw):+.1f}deg")
                self._publish_mode(6)
                self.last_mode_pub = now
                self.state = 'enter_mode6'
            else:
                self.get_logger().info(
                    f"[{z['id']}] 进入触发区 edge_dist={edge_dist:.2f}m，已在 TUNNEL_ALIGN(6) 开始对准")
                self.state = 'aligning'
            return

    def tick(self):
        if not self.enabled:
            return
        pose = self._pose()
        if pose is None:
            return
        now = time.monotonic()
        mode = self.chassis_mode

        if self.state == 'idle':
            self._select_zone(pose, now)
            return

        z = self.zone
        if z is None:
            self.state = 'idle'
            return
        d = math.hypot(pose[0] - z['center'][0], pose[1] - z['center'][1])

        if self.state == 'enter_mode6':
            if mode != 6:
                if now - self.last_mode_pub > 0.2:
                    self._publish_mode(6)
                    self.last_mode_pub = now
                if now - self.state_t0 > 5.0:
                    self.get_logger().error(f"[{z['id']}] 切换 TUNNEL_ALIGN(6) 超时，放弃对准")
                    self.state = 'idle'; self.zone = None
                return
            if self.lifted is not False:
                self._publish_twist(0.0)
                if now - self.state_t0 > 20.0:
                    self.get_logger().error(f"[{z['id']}] 等待 roll 下放超时，恢复 CRUISE(4)")
                    self._publish_mode(self.origin_mode if self.origin_mode in (3, 4) else 4)
                    self._publish_roll_toggle()
                    self.state = 'idle'; self.zone = None
                return
            self.state = 'aligning'
            self.aligned_since = None
            self.get_logger().info(f"[{z['id']}] roll 已下放，开始自动对准洞轴")
            return

        if self.state == 'aligning':
            if mode != 6:
                self.get_logger().warn(f"[{z['id']}] 对准中途离开 TUNNEL_ALIGN(6)，释放")
                self.state = 'idle'; self.zone = None
                return
            if self.lifted is not False:
                self._publish_twist(0.0)
                return
            yaw = pose[2]
            err = wrap(self.target_yaw - yaw)
            if abs(err) <= z['yaw_tol']:
                if self.aligned_since is None:
                    self.aligned_since = now
                if now - self.aligned_since >= 0.3:
                    self._publish_twist(0.0)
                    self.get_logger().info(
                        f"[{z['id']}] 底盘正向已与洞轴平行: yaw={math.degrees(yaw):+.1f}deg "
                        f"err={math.degrees(err):+.2f}deg，释放 /tunnel_cmd_vel 让 Nav2 继续穿洞")
                    self.state = 'released'
                    self.state_t0 = now
                return
            self.aligned_since = None
            wz = z['yaw_kp'] * err
            wz = max(-z['max_wz'], min(z['max_wz'], wz))
            if abs(wz) < z['min_wz']:
                wz = math.copysign(z['min_wz'], wz)
            wz *= z['angular_sign']
            self._publish_twist(wz)
            self._log(
                f"[{z['id']}] 对准中: yaw={math.degrees(yaw):+.1f}deg err={math.degrees(err):+.1f}deg "
                f"wz={wz:+.2f}rad/s d={d:.2f}m")
            return

        if self.state == 'released':
            if mode != 6:
                self.state = 'idle'; self.zone = None
                return
            ax = math.cos(z['axis_yaw'])
            ay = math.sin(z['axis_yaw'])
            dx = pose[0] - z['center'][0]
            dy = pose[1] - z['center'][1]
            s = dx * ax + dy * ay
            lat = -dx * ay + dy * ax
            if self._left_zone(z, pose[0], pose[1]):
                if self.origin_mode in (3, 4):
                    self.get_logger().info(
                        f"[{z['id']}] 已离开模式6触发区域 s={s:.2f}m lat={lat:+.2f}m，"
                        f'保持 TUNNEL_ALIGN(6) 锁航向，停稳后恢复 CRUISE(4) 并抬 roll')
                    self.state = 'exit_wait_stop'
                    self.state_t0 = now
                    self.stop_since = None
                else:
                    self.get_logger().info(
                        f"[{z['id']}] 已离开模式6触发区域 s={s:.2f}m lat={lat:+.2f}m，"
                        f'保持原模式 {self.origin_mode}')
                    self.state = 'idle'
                    self.zone = None
            return

        if self.state == 'exit_wait_stop':
            if mode != 6:
                self.state = 'idle'; self.zone = None
                return
            self._publish_twist(0.0)
            speed_ok = (self.wheel_speed is not None and (now - self.wheel_time) <= 0.5)
            stopped = speed_ok and self.wheel_speed <= 0.05
            if stopped:
                if self.stop_since is None:
                    self.stop_since = now
            else:
                self.stop_since = None
            timeout = now - self.state_t0 >= 8.0
            if (self.stop_since is not None and now - self.stop_since >= 0.5) or timeout:
                why = '停稳' if self.stop_since is not None else '等待停车超时'
                restore_mode = self.origin_mode if self.origin_mode in (3, 4) else 4
                self.get_logger().info(
                    f"[{z['id']}] {why}，TUNNEL_ALIGN(6) -> TUNNEL_EXIT(7) 主动锁 yaw 并抬 roll")
                self._publish_mode(7); self._publish_twist(0.0)
                self.state = 'exit_roll'; self.state_t0 = now
                self.roll_toggle_sent = False
            return

        if self.state == 'exit_roll':
            self._publish_twist(0.0)
            if mode != 7 and (now - self.state_t0) > 0.1 and (now - self.last_mode_pub) > 0.2:
                self._publish_mode(7); self.last_mode_pub = now
            if not self.roll_toggle_sent and now - self.state_t0 >= 0.15:
                self._publish_roll_toggle(); self.roll_toggle_sent = True
            restore_mode = self.origin_mode if self.origin_mode in (3, 4) else 4
            if self.lifted is True:
                self.get_logger().info(
                    f"[{z['id']}] roll 已抬起，TUNNEL_EXIT(7) -> 模式 {restore_mode}")
                self._publish_mode(restore_mode)
                self.state = 'exiting'; self.state_t0 = now
            elif now - self.state_t0 > 20.0:
                self.get_logger().warn(
                    f"[{z['id']}] TUNNEL_EXIT 等待 roll 抬起超时，切回模式 {restore_mode}")
                self._publish_mode(restore_mode)
                self.state = 'exiting'; self.state_t0 = now
            return

        if self.state == 'exiting':
            if self.lifted is True:
                self.get_logger().info(
                    f"[{z['id']}] roll 已抬起，已恢复原导航模式 {self.origin_mode} 完成")
                self.state = 'idle'; self.zone = None
                return
            if now - self.state_t0 > 20.0:
                self.get_logger().warn(f"[{z['id']}] 等待 roll 抬起超时，复位状态")
                self.state = 'idle'; self.zone = None
            return


def main(args=None):
    rclpy.init(args=args)
    node = TunnelAutoAlign()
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
