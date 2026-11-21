#!/usr/bin/env python3
"""模式 4（底盘只平移 + 大 yaw 固定 +90°）平移方向 / 速度增益探针。

用途（2026-11-20 阶段 23）：
  1. 方向标定：给车体系 +x/+y/−x/−y 指令，用 /odometry 位移算实际运动方向与车体
     朝向的偏差 δ，输出「建议 frame_yaw = 当前 frame_yaw − δ」。
  2. 速度增益：±x 交替 0.10 / 0.20 / 0.30 m/s，算「实测速度 / 指令速度」。

发布点选 /cmd_vel_controller（速度平滑器的输入 = controller_server 的输出）：
  /cmd_vel 由 fake_vel_transform 以 100 Hz 重发缓存、/cmd_vel_nav2_result 由平滑器
  空闲时也以 ~20 Hz 发零帧，注入都会被零帧切碎；controller_server 空闲时不发，
  该话题此时独占。

安全：
  - 开门条件不满足（无链路 / 有遥控位 / roll 未抬起 / 模式不是 0x12 / 大 yaw 不在 90°±10°）
    绝不发运动指令；
  - 运行中任何门条件失效、或距起点 > 0.7 m、或 Ctrl-C → 立即发零速退出；
  - 本脚本不修改任何参数，只打印建议值。

用法：
    python3 translation_probe.py --frame-yaw -2.356194
    python3 translation_probe.py --frame-yaw -2.356194 --short    # 只复核 +x/+y
"""
import argparse
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from sentry_interfaces.msg import UsbBridgeState

PUB_HZ = 25.0
YAW_TARGET = math.pi / 2.0          # 导航姿态：大 yaw +90°
YAW_TOL = math.radians(10.0)
FUSE_DIST = 0.7                     # 距起点位移熔断（场地 1 m 净空）
SETTLE = 0.5                        # 每段前 0.5 s 不计入测量（平滑器斜坡 2.5 m/s²）

RC_BITS = 0x04 | 0x20               # RC_PRESENT | RC_OVERRIDE
STOWED_BIT = 0x40
MODE_NAV_TRANSLATE = 0x12           # 云台 FOLLOW(1) + 底盘 YAW_HOLD(2)


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def deg(a):
    return math.degrees(a)


class TranslationProbe(Node):
    def __init__(self):
        super().__init__('translation_probe')
        self.pub = self.create_publisher(Twist, '/cmd_vel_controller', 10)
        self.create_subscription(Odometry, '/odometry', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 10)
        self.create_subscription(UsbBridgeState, '/usb_bridge/state', self.on_bridge, 10)
        self.odom = None            # (x, y, yaw)
        self.yaw_joint = None
        self.bridge = None          # (mode, status, link_online)
        self.start_xy = None

    # ---------------- 回调 ----------------
    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_joint(self, msg):
        if 'gimbal_big_yaw_joint' in msg.name:
            self.yaw_joint = msg.position[msg.name.index('gimbal_big_yaw_joint')]

    def on_bridge(self, msg):
        self.bridge = (int(msg.mode), int(msg.status), bool(msg.link_online))

    # ---------------- 工具 ----------------
    def pump(self, vx, vy, dur, collect=False):
        """按 PUB_HZ 发指令并 spin，返回 [(t, x, y, yaw)] 采样。"""
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        t0 = time.monotonic()
        samples = []
        while time.monotonic() - t0 < dur:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=1.0 / PUB_HZ)
            if collect and self.odom is not None:
                samples.append((time.monotonic(),) + self.odom)
        return samples

    def gate(self):
        """返回 None 表示放行，否则返回原因字符串。"""
        if self.bridge is None:
            return '未收到 /usb_bridge/state'
        mode, status, online = self.bridge
        if not online:
            return '上位机链路不在线'
        if status & RC_BITS:
            return f'遥控在场（status=0x{status:02x}）'
        if status & STOWED_BIT:
            return 'roll 未抬起（STOWED）'
        if mode != MODE_NAV_TRANSLATE:
            return f'固件模式 0x{mode:02x}，期望 0x12（模式 4 未生效）'
        if self.odom is None:
            return '未收到 /odometry'
        if self.yaw_joint is None:
            return '未收到 /joint_states'
        if abs(wrap(self.yaw_joint - YAW_TARGET)) > YAW_TOL:
            return f'大 yaw={deg(self.yaw_joint):.1f}°，不在 90°±10°'
        return None

    def check_fuse(self):
        if self.start_xy is None or self.odom is None:
            return None
        d = math.hypot(self.odom[0] - self.start_xy[0], self.odom[1] - self.start_xy[1])
        if d > FUSE_DIST:
            return f'距起点 {d:.2f} m 超过熔断值 {FUSE_DIST:.1f} m'
        return None

    def measure(self, samples, vx_cmd, vy_cmd):
        if len(samples) < 3:
            return None
        (t0, x0, y0, yaw0) = samples[0]
        (t1, x1, y1, _) = samples[-1]
        dt = t1 - t0
        if dt < 0.5:
            return None
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return None
        cmd_ang = math.atan2(vy_cmd, vx_cmd)
        meas_body = wrap(math.atan2(dy, dx) - yaw0)
        delta = wrap(meas_body - cmd_ang)
        speed = dist / dt
        cmd_speed = math.hypot(vx_cmd, vy_cmd)
        return {'delta': delta, 'speed': speed, 'cmd_speed': cmd_speed,
                'gain': speed / cmd_speed if cmd_speed > 0 else float('nan'),
                'dist': dist, 'dt': dt}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--frame-yaw', type=float, default=-2.356194490192345,
                    help='当前 cmd_vel_to_unified 的 frame_yaw（用于给建议值）')
    ap.add_argument('--short', action='store_true', help='只跑 +x/+y 复核')
    args = ap.parse_args()

    rclpy.init()
    node = TranslationProbe()
    log = node.get_logger()

    try:
        # ---- 等话题 + 门条件（起栈自动就绪要摆 yaw，最多等 20 s）----
        log.info('等待链路与自动就绪（最多 20 s）…')
        deadline = time.monotonic() + 20.0
        reason = '超时'
        last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            reason = node.gate()
            if reason is None:
                break
            if reason != last:
                log.info(f'等待中：{reason}')
                last = reason
        if reason:
            log.error(f'开门条件不满足，未发任何运动指令：{reason}')
            return
        node.start_xy = (node.odom[0], node.odom[1])
        log.info(f'门条件通过：mode=0x{node.bridge[0]:02x} status=0x{node.bridge[1]:02x} '
                 f'yaw={deg(node.yaw_joint):.1f}° 起点=({node.odom[0]:.2f},{node.odom[1]:.2f})')

        segments = [('+x 0.18', 0.18, 0.0, True), ('+y 0.18', 0.0, 0.18, True)]
        if not args.short:
            segments += [('-x 0.18', -0.18, 0.0, True), ('-y 0.18', 0.0, -0.18, True)]
        for v in (0.10, 0.20, 0.30):
            if args.short:
                break
            segments += [(f'+x {v:.2f}', v, 0.0, True), (f'-x {v:.2f}', -v, 0.0, True)]

        results = []
        log.info('S0 基线：静止 3 s')
        node.pump(0.0, 0.0, 3.0)
        for label, vx, vy, meas in segments:
            reason = node.gate() or node.check_fuse()
            if reason:
                log.error(f'中止（{label} 前）：{reason}')
                break
            log.info(f'段 {label}：指令车体系 ({vx:.2f},{vy:.2f}) m/s，2 s')
            samples = node.pump(vx, vy, SETTLE, collect=False)
            samples = node.pump(vx, vy, 2.0, collect=True)
            node.pump(0.0, 0.0, 1.2)
            r = node.measure(samples, vx, vy)
            if r is None:
                log.warn(f'段 {label}：里程计位移不足，无法判读')
                continue
            results.append((label, r))
            log.info(f'段 {label} 结果：位移 {r["dist"]*100:.1f} cm / {r["dt"]:.2f} s，'
                     f'实测体坐标系方向偏差 δ={deg(r["delta"]):+.1f}°，'
                     f'实测 {r["speed"]:.3f} m/s（指令 {r["cmd_speed"]:.3f}，'
                     f'增益 {r["gain"]:.2f}）')
        node.pump(0.0, 0.0, 0.5)

        # ---- 汇总 ----
        if not results:
            log.error('没有有效段，未给出建议')
            return
        deltas = [r['delta'] for _, r in results]
        med_delta = statistics.median(deltas)
        spread = max(deltas) - min(deltas)
        new_fy = wrap(args.frame_yaw - med_delta)
        log.info('=' * 64)
        log.info(f'方向：δ 中位数 {deg(med_delta):+.1f}°，离散度 {deg(spread):.1f}°')
        log.info(f'建议 frame_yaw = {new_fy:.6f}（当前 {args.frame_yaw:.6f}）')
        log.info('应用： ros2 param set /cmd_vel_to_unified frame_yaw '
                 f'{new_fy:.6f}')
        log.info('-' * 64)
        by_speed = {}
        for label, r in results:
            by_speed.setdefault(round(r['cmd_speed'], 2), []).append(r['gain'])
        for cs in sorted(by_speed):
            g = statistics.median(by_speed[cs])
            log.info(f'增益：指令 {cs:.2f} m/s → 实测/指令 = {g:.2f}')
        all_gain = statistics.median(r['gain'] for _, r in results)
        if all_gain > 0.05:
            log.info(f'整体增益 {all_gain:.2f} → 建议 speed_scale ≈ {1.0/all_gain:.2f}')
            log.info('应用： ros2 param set /cmd_vel_to_unified speed_scale '
                     f'{1.0/all_gain:.2f}')
        log.info('=' * 64)
        log.info(f'终点距起点 {math.hypot(node.odom[0]-node.start_xy[0], node.odom[1]-node.start_xy[1]):.2f} m')
    except KeyboardInterrupt:
        node.get_logger().warn('Ctrl-C：发零速退出')
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
