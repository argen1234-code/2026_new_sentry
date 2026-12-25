#!/usr/bin/env python3
"""过洞模式模拟：导航到入口并停止 -> TUNNEL(5) 轮式里程计惯性直行 -> CRUISE(4) 抬 roll -> 导航到终点。

入口只允许在满足位置和方向阈值时进入过洞模式；过洞方向取进入前 Nav2 plan 的局部切线，
过洞过程中用 /wheel_odom 的位移幅值和航向变化闭环，不依赖 LIO/地图定位。

示例：
  python3 tools/nav_tune/tunnel_cycle_test.py \
    --distance 5.0 --enter-distance 1.5 --tunnel-distance 2.0
"""
import argparse
import math
import os
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty, Int32
from tf2_ros import Buffer, TransformListener

from sentry_interfaces.msg import GimbalState


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TunnelCycleTest(Node):
    def __init__(self, args):
        super().__init__('tunnel_cycle_test')
        self.args = args
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.host_mode_pub = self.create_publisher(Int32, '/host_mode', 10)
        self.roll_toggle_pub = self.create_publisher(Empty, '/gimbal/roll_toggle', 10)
        self.tunnel_cmd_pub = self.create_publisher(Twist, '/tunnel_cmd_vel', 10)
        self.gimbal_sub = self.create_subscription(
            GimbalState, '/gimbal/state', self.on_gimbal, 10)
        self.wheel_sub = self.create_subscription(
            Odometry, '/wheel_odom', self.on_wheel_odom, 10)
        self.plan_sub = self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.diag_sub = self.create_subscription(
            DiagnosticArray, '/diagnostics', self.on_diag, 10)
        self.initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.lifted = None
        self.gicp_state = None
        self.gicp_inlier = 0.0
        self.gicp_accept_age = None
        self.gicp_diag_seq = 0
        self.wheel_pose = None
        self.wheel_speed = 0.0
        self.wheel_time = 0.0
        self.plan_pts = None
        self.plan_time = 0.0
        self.last_gimbal_log = 0.0

    def on_gimbal(self, msg):
        self.lifted = bool(msg.lifted)
        now = time.monotonic()
        if now - self.last_gimbal_log > 2.0:
            self.last_gimbal_log = now
            self.get_logger().info(
                f'gimbal lifted={self.lifted} mode=0x{int(msg.mode):02x} flags=0x{int(msg.flags):02x}')

    def on_wheel_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.wheel_pose = (p.x, p.y, yaw)
        self.wheel_speed = math.hypot(msg.twist.twist.linear.x,
                                      msg.twist.twist.linear.y)
        self.wheel_time = time.monotonic()

    def on_plan(self, msg):
        if not msg.poses:
            return
        self.plan_pts = np.array([[p.pose.position.x, p.pose.position.y]
                                  for p in msg.poses], dtype=float)
        self.plan_time = time.monotonic()

    def on_diag(self, msg):
        for st in msg.status:
            if st.name != 'localization/gicp':
                continue
            vals = {kv.key: kv.value for kv in st.values}
            self.gicp_state = vals.get('state', st.message)
            try:
                self.gicp_inlier = float(vals.get('inlier_ratio', '0'))
            except ValueError:
                self.gicp_inlier = 0.0
            try:
                self.gicp_accept_age = float(vals.get('last_accept_age_s', '999'))
            except ValueError:
                self.gicp_accept_age = 999.0
            self.gicp_diag_seq += 1

    def publish_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.01
        msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.02
        for _ in range(3):
            self.initialpose_pub.publish(msg)
            self.spin(0.05)

    def gicp_recover(self, exit_pose, min_inlier, timeout=10.0, retries=2):
        ex, ey, eyaw = exit_pose
        for attempt in range(max(1, retries + 1)):
            self.publish_initial_pose(ex, ey, eyaw)
            # 先让 small_gicp 处理 pending initialpose 并完成一次配准
            self.spin(0.4)
            seq_before = self.gicp_diag_seq
            deadline = time.monotonic() + timeout
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                if (self.gicp_diag_seq > seq_before and
                        self.gicp_state in ('NORMAL', 'OBS_WEAK') and
                        self.gicp_inlier >= min_inlier and
                        (self.gicp_accept_age is None or self.gicp_accept_age <= 1.0)):
                    self.get_logger().info(
                        f'出口 GICP 重定位成功：inlier={self.gicp_inlier:.2f} '
                        f'state={self.gicp_state} last_accept_age={self.gicp_accept_age}')
                    self.spin(0.3)
                    mp = self.look_at_base()
                    if mp is not None:
                        pe = math.hypot(mp[0] - ex, mp[1] - ey)
                        ye = abs(wrap(mp[2] - eyaw))
                        self.get_logger().info(
                            f'出口定位验收：pos_err={pe:.3f}m yaw_err={math.degrees(ye):+.1f}deg '
                            f'pose=({mp[0]:.2f},{mp[1]:.2f},{math.degrees(mp[2]):+.1f}deg)')
                    return True
            self.get_logger().warn(
                f'出口 GICP 第 {attempt + 1} 次未通过：state={self.gicp_state} '
                f'inlier={self.gicp_inlier:.2f} (要求 {min_inlier:.2f})')
            self.spin(0.5)
        return False

    def spin(self, duration):
        end = time.monotonic() + max(0.0, duration)
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def look_at_base(self):
        try:
            tr = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
            t = tr.transform.translation
            return t.x, t.y, yaw_from_quat(tr.transform.rotation)
        except Exception:
            return None

    def wait_pose(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.look_at_base()
            if p is not None:
                return p
        return None

    def wait_wheel_odom(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.wheel_pose is not None:
                return True
        return False

    def wait_lifted(self, want_lifted, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.lifted is not None and self.lifted == want_lifted:
                return True
        return False

    def wait_stopped(self, timeout, speed_eps=0.06, hold_s=0.5):
        deadline = time.monotonic() + timeout
        quiet_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()
            if self.wheel_time > 0.0 and now - self.wheel_time <= 0.3 and self.wheel_speed <= speed_eps:
                if quiet_since is None:
                    quiet_since = now
                elif now - quiet_since >= hold_s:
                    return True
            else:
                quiet_since = None
        return False

    def parallel_yaw_err(self, yaw, direction):
        e1 = wrap(direction - yaw)
        e2 = wrap(direction + math.pi - yaw)
        return e1 if abs(e1) <= abs(e2) else e2

    def wait_aligned(self, direction, tol, timeout):
        deadline = time.monotonic() + timeout
        stable_since = None
        last = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            p = self.look_at_base()
            if p is None:
                continue
            err = self.parallel_yaw_err(p[2], direction)
            last = (p, err)
            if abs(err) <= tol:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif time.monotonic() - stable_since >= 0.5:
                    self.get_logger().info(
                        f'洞口对准完成：yaw={math.degrees(p[2]):+.1f}deg '
                        f'parallel_err={math.degrees(err):+.2f}deg')
                    return True
            else:
                stable_since = None
        if last is not None:
            p, err = last
            self.get_logger().error(
                f'洞口对准超时：yaw={math.degrees(p[2]):+.1f}deg '
                f'parallel_err={math.degrees(err):+.2f}deg')
        return False

    def publish_host_mode(self, mode):
        msg = Int32()
        msg.data = int(mode)
        for _ in range(3):
            self.host_mode_pub.publish(msg)
            self.spin(0.05)

    def publish_roll_toggle(self):
        for _ in range(2):
            self.roll_toggle_pub.publish(Empty())
            self.spin(0.05)

    def publish_tunnel_velocity(self, vx_body, vy_body):
        msg = Twist()
        msg.linear.x = float(vx_body)
        msg.linear.y = float(vy_body)
        self.tunnel_cmd_pub.publish(msg)

    def send_goal_and_wait(self, x, y, yaw, timeout, label):
        self.goal_client.wait_for_server(timeout_sec=10.0)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        send_future = self.goal_client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        handle = send_future.result() if send_future.done() else None
        if handle is None or not handle.accepted:
            self.get_logger().error(f'{label}: 导航目标被拒绝或未响应')
            return False
        self.get_logger().info(f'{label}: goal accepted ({x:.3f},{y:.3f},{yaw:+.3f})')
        result_future = handle.get_result_async()
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.monotonic() > deadline:
                self.get_logger().error(f'{label}: 等待导航结果超时')
                return False
        if not result_future.done():
            self.get_logger().error(f'{label}: 导航结果未返回')
            return False
        status = result_future.result().status
        self.get_logger().info(f'{label}: result status={status}')
        if status != 4:
            self.get_logger().error(f'{label}: 导航失败 status={status}')
            return False
        return True

    def plan_gate(self, px, py, yaw):
        """返回 (ok, tangent_angle, cross_track, yaw_err)；plan 过旧或缺失则失败。"""
        if self.plan_pts is None or len(self.plan_pts) < 2:
            return False, None, 99.0, 99.0
        if time.monotonic() - self.plan_time > 10.0:
            return False, None, 99.0, 99.0
        pts = self.plan_pts
        best_d2 = 1e18
        best_idx = 0
        best_proj = None
        for i in range(len(pts) - 1):
            a = pts[i]
            b = pts[i + 1]
            ab = b - a
            denom = float(ab[0] * ab[0] + ab[1] * ab[1])
            if denom < 1e-9:
                continue
            u = max(0.0, min(1.0, float((np.array([px, py]) - a) @ ab) / denom))
            q = a + u * ab
            d2 = float((q[0] - px) ** 2 + (q[1] - py) ** 2)
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
                best_proj = (q, ab, u)
        if best_proj is None:
            return False, None, 99.0, 99.0
        q, ab, u = best_proj
        # 用最近点附近的路径段估计切线（避免单段抖动），方向沿路径前进方向
        i = best_idx
        i0 = max(0, i - 1)
        i1 = min(len(pts) - 1, i + 2)
        tangent_vec = pts[i1] - pts[i0]
        n = np.linalg.norm(tangent_vec)
        if n < 1e-6:
            tangent_vec = ab
            n = np.linalg.norm(tangent_vec)
        tangent = math.atan2(float(tangent_vec[1]), float(tangent_vec[0]))
        cross = math.sqrt(best_d2)
        yaw_err = abs(wrap(yaw - tangent))
        return True, tangent, cross, yaw_err

    def run_inertial_tunnel(self, w0, beta, tunnel_distance, speed, args):
        """在入口机体系下沿固定方向 beta 用 /wheel_odom 闭环前进。"""
        ex, ey, eyaw = w0
        ux, uy = math.cos(beta), math.sin(beta)
        t0 = time.monotonic()
        ramp_s = 0.5
        log_t = 0.0
        last_dist = 0.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            now = time.monotonic()
            if self.wheel_pose is None or now - self.wheel_time > 0.5:
                self.get_logger().error('轮式里程计超时（过洞中）')
                return False, last_dist
            wx, wy, wyaw = self.wheel_pose
            dx = wx - ex
            dy = wy - ey
            dist = math.hypot(dx, dy)
            last_dist = dist
            remaining = tunnel_distance - dist
            if remaining <= 0.0:
                self.get_logger().info(
                    f'轮式里程计到达过洞距离 dist={dist:.2f}m wyaw={math.degrees(wyaw):+.1f}deg')
                return True, dist
            delta_yaw = wrap(wyaw - eyaw)
            elapsed = now - t0
            v_ramp = speed * min(1.0, max(0.0, elapsed) / ramp_s)
            v_end = speed * min(1.0, max(0.15, remaining / 0.4))
            v_fwd = min(v_ramp, v_end)
            # 期望方向在入口机体系为 beta；机器人航向变化 delta_yaw 后转到当前机体系
            # v_body = R(-delta_yaw) * [v_fwd*cos(beta), v_fwd*sin(beta)]
            vx_e = v_fwd * ux
            vy_e = v_fwd * uy
            cd, sd = math.cos(delta_yaw), math.sin(delta_yaw)
            vx_b = cd * vx_e + sd * vy_e
            vy_b = -sd * vx_e + cd * vy_e
            self.publish_tunnel_velocity(vx_b, vy_b)
            if now - log_t >= 0.5:
                log_t = now
                mp = self.look_at_base()
                mstr = f'({mp[0]:.2f},{mp[1]:.2f})' if mp else '(--)'
                self.get_logger().info(
                    f'tunnel wheel_dist={dist:.2f}/{tunnel_distance:.2f}m '
                    f'dyaw={math.degrees(delta_yaw):+.1f}deg '
                    f'v_body=({vx_b:+.2f},{vy_b:+.2f}) map={mstr}')
            if elapsed > 30.0:
                self.get_logger().error('轮式惯性过洞超时')
                return False, dist

    def load_tunnel_action(self):
        cfg = self.args.config.strip()
        if not cfg:
            cfg = os.path.join(get_package_share_directory('sentry_bringup'),
                               'config', 'tunnel_points.yaml')
        with open(cfg, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        actions = ((data.get('maps') or {}).get(self.args.map) or {}).get('actions') or []
        ids = [str(a.get('id')) for a in actions if isinstance(a, dict)]
        for a in actions:
            if isinstance(a, dict) and str(a.get('id')) == self.args.action:
                out = dict(a)
                out.setdefault('entry_pos_tol', 0.25)
                out.setdefault('entry_yaw_tol', 0.20)
                out.setdefault('exit_pos_tol', 0.25)
                out.setdefault('exit_yaw_tol', 0.20)
                out.setdefault('gicp_min_inlier', 0.85)
                out.setdefault('tunnel_speed', 0.6)
                return out
        raise RuntimeError(f'地图 {self.args.map} 未找到过洞动作 {self.args.action}；可用: {ids}')

    def run(self):
        a = self.args
        try:
            act = self.load_tunnel_action()
        except Exception as exc:
            self.get_logger().error(str(exc))
            return 1
        entry = act['entry']
        exitp = act['exit']
        ex, ey, eyaw = float(entry['x']), float(entry['y']), float(entry['yaw'])
        ox, oy, oyaw = float(exitp['x']), float(exitp['y']), float(exitp['yaw'])
        direction = float(act.get('direction', eyaw))
        tunnel_distance = float(act.get('distance', 2.0))
        tunnel_speed = float(act.get('tunnel_speed', 0.6))
        entry_pos_tol = float(act.get('entry_pos_tol', 0.25))
        entry_yaw_tol = float(act.get('entry_yaw_tol', 0.20))
        exit_pos_tol = float(act.get('exit_pos_tol', 0.25))
        exit_yaw_tol = float(act.get('exit_yaw_tol', 0.20))
        align_tol = float(act.get('align_tol', 0.08))
        gicp_min_inlier = float(act.get('gicp_min_inlier', 0.85))

        pose = self.wait_pose(20.0)
        if pose is None:
            self.get_logger().error('20 s 内未获得 map->base_footprint TF')
            return 1
        sx, sy, syaw = pose
        finalp = act.get('final')
        if isinstance(finalp, dict):
            gx = float(finalp['x'])
            gy = float(finalp['y'])
            gyaw = float(finalp.get('yaw', syaw))
        else:
            gx = sx + a.distance * math.cos(syaw)
            gy = sy + a.distance * math.sin(syaw)
            gyaw = syaw
        self.get_logger().info(
            f'action={act.get("id")} start=({sx:.3f},{sy:.3f},{syaw:+.3f}) '
            f'entry=({ex:.3f},{ey:.3f},{eyaw:+.3f}) exit=({ox:.3f},{oy:.3f},{oyaw:+.3f}) '
            f'direction={math.degrees(direction):+.1f}deg tunnel_dist={tunnel_distance:.2f}m '
            f'final_goal=({gx:.3f},{gy:.3f},{math.degrees(gyaw):+.1f}deg)')
        if not self.wait_wheel_odom(10.0):
            self.get_logger().error('未收到 /wheel_odom，无法进行轮式惯性过洞')
            return 1
        if self.lifted is None:
            self.wait_lifted(True, 5.0)

        # 1) Nav2 只负责导航到固定入洞点并停稳
        if not self.send_goal_and_wait(ex, ey, eyaw, a.timeout, 'entry'):
            return 1
        if not self.wait_stopped(8.0):
            self.get_logger().error('到达入洞点后 8 s 内未停车，禁止进入 TUNNEL')
            return 1
        self.spin(0.3)
        mp = self.look_at_base()
        if mp is None:
            self.get_logger().error('入洞点处无 TF')
            return 1
        mx, my, myaw = mp
        pos_err = math.hypot(mx - ex, my - ey)
        yaw_err = abs(wrap(myaw - eyaw))
        self.get_logger().info(
            f'ENTRY GATE: pos_err={pos_err:.3f}m (tol={entry_pos_tol:.2f}) '
            f'yaw_err={math.degrees(yaw_err):+.1f}deg '
            f'actual=({mx:.3f},{my:.3f},{math.degrees(myaw):+.1f}deg)')
        if pos_err > entry_pos_tol:
            self.get_logger().error('入洞点位置阈值不满足，拒绝进入 TUNNEL')
            return 1

        # 2) 进入 TUNNEL_ALIGN(6)，roll 下放，自动把底盘正向对准洞轴，再切 TUNNEL(5)
        self.get_logger().info('入口位置通过，切换 TUNNEL_ALIGN(6) 自动对准洞口')
        self.publish_host_mode(6)
        if not self.wait_lifted(False, 20.0):
            self.get_logger().error('切换 TUNNEL_ALIGN 后 roll 未下放')
            self.publish_host_mode(4)
            self.publish_roll_toggle()
            return 1
        if not self.wait_aligned(direction, align_tol, 18.0):
            self.get_logger().error('洞口自动对准失败，恢复 CRUISE 并抬 roll')
            self.publish_host_mode(4)
            self.publish_roll_toggle()
            return 1
        self.spin(0.2)
        mp = self.look_at_base()
        if mp is None:
            self.get_logger().error('对准后无 TF')
            self.publish_host_mode(4)
            self.publish_roll_toggle()
            return 1
        mx, my, myaw = mp
        beta = wrap(direction - myaw)
        self.get_logger().info(
            f'洞口对准通过，进入 TUNNEL：beta={math.degrees(beta):+.1f}deg '
            f'yaw={math.degrees(myaw):+.1f}deg')
        self.publish_host_mode(5)
        self.spin(0.2)
        self.spin(0.2)
        w0 = self.wheel_pose
        self.get_logger().info(
            f'roll 已下放，开始轮式惯性过洞：wheel0=({w0[0]:.3f},{w0[1]:.3f},{math.degrees(w0[2]):+.1f}deg)')

        ok_tunnel, dist = self.run_inertial_tunnel(w0, beta, tunnel_distance, tunnel_speed, a)
        self.publish_tunnel_velocity(0.0, 0.0)
        if not ok_tunnel:
            self.get_logger().error('轮式惯性过洞失败')
            self.publish_host_mode(4)
            self.publish_roll_toggle()
            return 1
        if not self.wait_stopped(5.0):
            self.get_logger().warn('过洞结束停车等待超时')
        self.get_logger().info(f'轮式惯性过洞完成 dist={dist:.2f}m -> 恢复 CRUISE 并抬 roll')
        self.publish_host_mode(4)
        self.publish_roll_toggle()
        if not self.wait_lifted(True, 20.0):
            self.get_logger().error('退出过洞后 roll 未恢复抬起')
            return 1
        self.spin(0.8)
        self.get_logger().info('roll 已恢复抬起，在固定出洞点执行 GICP 重定位')
        if not self.gicp_recover((ox, oy, oyaw), gicp_min_inlier,
                                 timeout=10.0, retries=a.gicp_retries):
            self.get_logger().error('出洞点 GICP 重定位失败，禁止恢复导航')
            return 1
        mp = self.look_at_base()
        if mp is not None:
            pe = math.hypot(mp[0] - ox, mp[1] - oy)
            ye = abs(wrap(mp[2] - oyaw))
            if pe > exit_pos_tol or ye > exit_yaw_tol:
                self.get_logger().error(
                    f'GICP 后出洞点位姿误差过大 pos_err={pe:.3f} yaw_err={math.degrees(ye):.1f}deg')
                return 1
        self.get_logger().info('出口定位已恢复，Nav2 重新接管前往最终目标')
        if not self.send_goal_and_wait(gx, gy, gyaw, a.timeout, 'final'):
            return 1
        return 0

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='',
                    help='过洞固定点配置；空=使用 sentry_bringup/share/config/tunnel_points.yaml')
    ap.add_argument('--map', default='lab_new_1224')
    ap.add_argument('--action', default='sim_forward')
    ap.add_argument('--distance', type=float, default=5.0,
                    help='最终目标：起点沿起点朝向前进距离（m）')
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--gicp-retries', type=int, default=2)
    args = ap.parse_args()
    rclpy.init()
    node = TunnelCycleTest(args)
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == '__main__':
    main()
