#!/usr/bin/env python3
"""底盘速度梯度探针。

两种注入方式：
  默认（经导航链）：发 Twist 到 /cmd_vel_controller。
     注意：controller_server 空闲时仍以 ~30 Hz 往该话题发零帧，会把指令切碎
     （2026-11-22 实测 /unified_cmd 只剩 ~16%）；临时停用又会被 lifecycle manager
     2 s 后自动恢复。因此**建议用 --direct**。
  --direct：直接发 UnifiedCmd 到 /unified_cmd（底盘系速度，模式 4，status=0x07），
     绕过 fake/smoother/controller。运行前必须先停掉 cmd_vel_to_unified，
     否则它 50 Hz 的 /unified_cmd 会覆盖本探针。

梯度：±x 0.2/0.4/0.6/0.8/1.0、±y 0.2/0.4；每档 0.35 s 斜坡 + 0.8 s 测量 +
1.0 s 停车；距起点 0.7 m 熔断。记录 /chassis/state 四轮速与 /odometry。
"""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from sentry_interfaces.msg import ChassisState, UnifiedCmd, UsbBridgeState

PUB_HZ = 25.0
FUSE_DIST = 0.7
SETTLE = 0.35
MEASURE = 0.8
STOP = 1.0
RC_BITS = 0x04 | 0x20
STOWED_BIT = 0x40
UC_MODE = 4
UC_STATUS = 0x0007          # VALID | MOTION_ENABLE | HOST_ONLY


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Probe(Node):
    def __init__(self):
        super().__init__('chassis_motion_probe')
        self.direct = False
        self.pub_twist = self.create_publisher(Twist, '/cmd_vel_controller', 10)
        self.pub_uc = self.create_publisher(UnifiedCmd, '/unified_cmd', 10)
        self.odom = None
        self.joint = None
        self.bridge = None
        self.unified = None
        self.unified_time = 0.0
        self.chassis = None
        self.start_xy = None
        self.injected = False
        self.fuse_dist = FUSE_DIST
        self.create_subscription(Odometry, '/odometry', self.on_odom, 20)
        self.create_subscription(JointState, '/joint_states', self.on_joint, 20)
        self.create_subscription(UsbBridgeState, '/usb_bridge/state', self.on_bridge, 20)
        self.create_subscription(UnifiedCmd, '/unified_cmd', self.on_unified, 20)
        self.create_subscription(ChassisState, '/chassis/state', self.on_chassis, 20)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def on_joint(self, m):
        if 'gimbal_big_yaw_joint' in m.name:
            self.joint = m.position[m.name.index('gimbal_big_yaw_joint')]

    def on_bridge(self, m):
        self.bridge = (int(m.mode), int(m.status), bool(m.link_online))

    def on_unified(self, m):
        self.unified = m
        self.unified_time = time.monotonic()

    def on_chassis(self, m):
        self.chassis = m

    def gate(self):
        if self.bridge is None:
            return '未收到 /usb_bridge/state'
        mode, status, online = self.bridge
        if not online:
            return '上位机链路不在线'
        if status & RC_BITS:
            return f'遥控在场（status=0x{status:02x}）'
        if status & STOWED_BIT:
            return 'roll 未抬起（STOWED）'
        if self.odom is None:
            return '未收到 /odometry'
        if self.direct:
            if (not self.injected) and (time.monotonic() - self.unified_time) < 0.5:
                return '另一个 /unified_cmd 发布者仍在线（先停 cmd_vel_to_unified）'
            return None
        if self.unified is None or int(self.unified.chassis_mode) != UC_MODE:
            return '主机模式不是 4（CRUISE）'
        return None

    def fuse(self):
        if self.start_xy is None or self.odom is None:
            return None
        d = math.hypot(self.odom[0] - self.start_xy[0], self.odom[1] - self.start_xy[1])
        if d > self.fuse_dist:
            return f'距起点 {d:.2f} m 超过熔断 {self.fuse_dist:.1f} m'
        return None

    def emit(self, vx, vy):
        if self.direct:
            m = UnifiedCmd()
            m.chassis_mode = UC_MODE
            m.chassis_status = UC_STATUS
            m.vx_mm_s = int(round(vx * 1000.0))
            m.vy_mm_s = int(round(vy * 1000.0))
            m.wz_mdeg_s = 0
            self.pub_uc.publish(m)
            self.injected = True
            return (m.vx_mm_s, m.vy_mm_s)
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        self.pub_twist.publish(tw)
        if self.unified is not None:
            return (self.unified.vx_mm_s, self.unified.vy_mm_s)
        return (0, 0)

    def pump(self, vx, vy, dur, collect=False):
        # 发布限到 PUB_HZ；但每个周期内必须把回调队列清空：
        # 单次 spin_once 每次只处理一个回调，而订阅总速率约 120 Hz，
        # 只 spin 25 次/s 会让 /odometry 落后约 1 s（2026-11-22 实测，
        # 探针判停/停止距离被推迟 0.5 m）。所以周期内循环 spin 到截止。
        period = 1.0 / PUB_HZ
        t0 = time.monotonic()
        samples = []
        while time.monotonic() - t0 < dur:
            u = self.emit(vx, vy)
            deadline = time.monotonic() + period
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.005)
            if collect and self.odom is not None:
                wheels = list(self.chassis.speed_mps) if self.chassis is not None else []
                samples.append((time.monotonic(),) + self.odom + (wheels, u))
        return samples

    @staticmethod
    def measure(samples, vx_cmd, vy_cmd):
        if len(samples) < 3:
            return None
        t0, x0, y0, yaw0 = samples[0][:4]
        t1, x1, y1 = samples[-1][:3]
        dt = t1 - t0
        if dt < 0.4:
            return None
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        cmd_speed = math.hypot(vx_cmd, vy_cmd)
        if dist < 5e-3 or cmd_speed < 1e-3:
            return None
        meas_body = wrap(math.atan2(dy, dx) - yaw0)
        cmd_ang = math.atan2(vy_cmd, vx_cmd)
        delta = wrap(meas_body - cmd_ang)
        speed = dist / dt
        wheels = [w for s in samples for w in s[4]] if samples[0][4] else []
        vx_u = [s[5][0] for s in samples if s[5]]
        vy_u = [s[5][1] for s in samples if s[5]]
        return {
            'delta': delta, 'speed': speed, 'cmd_speed': cmd_speed,
            'gain': speed / cmd_speed, 'dist': dist, 'dt': dt,
            'wheel_mean': statistics.median(wheels) if wheels else float('nan'),
            'unified_vx': statistics.median(vx_u) / 1000.0 if vx_u else float('nan'),
            'unified_vy': statistics.median(vy_u) / 1000.0 if vy_u else float('nan'),
        }


def run_2m(n, log, with06, vx_level=None, fuse=2.4):
    """前后各 2 m 长行程：+1.0 前进 2 m → −1.0 退回起点（可选 ±0.6 再来一轮）。"""
    n.fuse_dist = fuse
    ref = (n.odom[0], n.odom[1])
    if vx_level is not None:
        runs = [(f'F +{vx_level:.1f} 前进2m', vx_level, 'fwd'),
                (f'B -{vx_level:.1f} 退回起点', -vx_level, 'back')]
    else:
        runs = [('F1 +1.0 前进2m', 1.0, 'fwd'), ('B1 -1.0 退回起点', -1.0, 'back')]
        if with06:
            runs += [('F2 +0.6 前进2m', 0.6, 'fwd'), ('B2 -0.6 退回起点', -0.6, 'back')]
    for label, vx, kind in runs:
        samples = []
        period = 1.0 / PUB_HZ
        t0 = time.monotonic()
        reason = None
        axis = None          # 回程沿「起点→回程起点」方向的投影判停，避免横偏卡死
        while time.monotonic() - t0 < 12.0:
            u = n.emit(vx, 0.0)
            deadline = time.monotonic() + period
            while time.monotonic() < deadline:
                rclpy.spin_once(n, timeout_sec=0.005)
            if n.odom is None:
                continue
            dx, dy = n.odom[0] - ref[0], n.odom[1] - ref[1]
            d = math.hypot(dx, dy)
            if kind == 'back' and axis is None and d > 0.3:
                axis = (dx / d, dy / d)
            wheels = list(n.chassis.speed_mps) if n.chassis is not None else []
            samples.append((time.monotonic(),) + n.odom + (wheels, u))
            reason = n.gate() or n.fuse()
            if reason:
                break
            if kind == 'fwd' and d >= 2.0:
                break
            if kind == 'back' and axis is not None and (dx * axis[0] + dy * axis[1]) <= 0.05:
                break
        before = (n.odom[0], n.odom[1]) if n.odom is not None else None
        n.pump(0.0, 0.0, 1.5)
        after = (n.odom[0], n.odom[1]) if n.odom is not None else None
        if reason:
            log.error(f'中止（{label}）：{reason}')
            break
        if len(samples) < 10:
            log.warn(f'{label}: 样本不足')
            continue
        dur = samples[-1][0] - samples[0][0]
        x0, y0, yaw0 = samples[0][1:4]
        x1, y1 = samples[-1][1:3]
        dx, dy = x1 - x0, y1 - y0
        total = math.hypot(dx, dy)
        i0, i1 = len(samples) // 4, len(samples) * 3 // 4
        sm = samples[i0:i1 + 1]
        dss = math.hypot(sm[-1][1] - sm[0][1], sm[-1][2] - sm[0][2])
        tss = sm[-1][0] - sm[0][0]
        vss = dss / tss if tss > 0 else 0.0
        wdir = math.degrees(math.atan2(dy, dx))
        delta = (wdir - math.degrees(yaw0) + 180.0) % 360.0 - 180.0
        dev = 0.0
        if total > 1e-3:
            for s in samples:
                dev = max(dev, abs((y1 - y0) * (s[1] - x0) - (x1 - x0) * (s[2] - y0)) / total)
        wmid = [s[4] for s in samples[len(samples) // 2:] if s[4]]
        wm = [sum(abs(w[i]) for w in wmid) / len(wmid) for i in range(4)] if wmid else []
        stop_d = math.hypot(after[0] - before[0], after[1] - before[1]) if (before and after) else float('nan')
        log.info(f'{label}: {total:.2f} m / {dur:.2f} s，平均 {total/dur:.2f} m/s，'
                 f'稳态 {vss:.2f} m/s（增益 {vss/abs(vx):.2f}），方向δ={delta:+.1f}°，'
                 f'最大横偏 {dev*100:.1f} cm，停止距离 {stop_d*100:.1f} cm，'
                 f'四轮|v|={[round(x, 3) for x in wm]}')


def run_forward(n, log, dist, vx):
    """单向直行到 dist 米后自动停车（轮子符号验证用，默认 1.0 m @ 0.3 m/s）。"""
    n.fuse_dist = dist + 0.6
    ref = (n.odom[0], n.odom[1])
    samples = []
    period = 1.0 / PUB_HZ
    t0 = time.monotonic()
    reason = None
    while time.monotonic() - t0 < 12.0:
        u = n.emit(vx, 0.0)
        deadline = time.monotonic() + period
        while time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=0.005)
        if n.odom is None:
            continue
        d = math.hypot(n.odom[0] - ref[0], n.odom[1] - ref[1])
        wheels = list(n.chassis.speed_mps) if n.chassis is not None else []
        samples.append((time.monotonic(),) + n.odom + (wheels, u))
        reason = n.gate() or n.fuse()
        if reason:
            break
        if d >= dist:
            break
    before = (n.odom[0], n.odom[1]) if n.odom is not None else None
    n.pump(0.0, 0.0, 1.5)
    after = (n.odom[0], n.odom[1]) if n.odom is not None else None
    if reason:
        log.error(f'中止（F {dist:.1f} m）：{reason}')
        return
    if len(samples) < 10:
        log.warn('前进样本不足')
        return
    dur = samples[-1][0] - samples[0][0]
    x0, y0, yaw0 = samples[0][1:4]
    x1, y1 = samples[-1][1:3]
    dx, dy = x1 - x0, y1 - y0
    total = math.hypot(dx, dy)
    i0, i1 = len(samples) // 4, len(samples) * 3 // 4
    sm = samples[i0:i1 + 1]
    dss = math.hypot(sm[-1][1] - sm[0][1], sm[-1][2] - sm[0][2])
    tss = sm[-1][0] - sm[0][0]
    vss = dss / tss if tss > 0 else 0.0
    wdir = math.degrees(math.atan2(dy, dx))
    delta = (wdir - math.degrees(yaw0) + 180.0) % 360.0 - 180.0
    dev = 0.0
    if total > 1e-3:
        for s in samples:
            dev = max(dev, abs((y1 - y0) * (s[1] - x0) - (x1 - x0) * (s[2] - y0)) / total)
    wmid = [s[4] for s in samples[len(samples) // 2:] if s[4]]
    wm = [sum(abs(w[i]) for w in wmid) / len(wmid) for i in range(4)] if wmid else []
    stop_d = math.hypot(after[0] - before[0], after[1] - before[1]) if (before and after) else float('nan')
    log.info(f'F {dist:.1f} m @ {vx:.2f}: {total:.2f} m / {dur:.2f} s，平均 {total/dur:.2f} m/s，'
             f'稳态 {vss:.2f} m/s（增益 {vss/vx:.2f}），方向δ={delta:+.1f}°，'
             f'最大横偏 {dev*100:.1f} cm，停止距离 {stop_d*100:.1f} cm，'
             f'四轮|v|={[round(x, 3) for x in wm]}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--direct', action='store_true',
                    help='直接发 UnifiedCmd 到 /unified_cmd（需先停 cmd_vel_to_unified）')
    ap.add_argument('--low', action='store_true', help='只跑 0.2/0.4/0.6')
    ap.add_argument('--run2m', action='store_true', help='前后各 2 m 长行程')
    ap.add_argument('--with06', action='store_true', help='长行程追加 ±0.6 两段')
    ap.add_argument('--vx', type=float, default=None, help='只跑该档位的 ±x 长行程')
    ap.add_argument('--forward', type=float, default=None,
                    help='单向前进指定米数后停车（轮子符号验证，默认配合 --vx 0.3）')
    ap.add_argument('--fuse', type=float, default=2.4,
                    help='距起点熔断（m）；高速 ±2 m 用 3.2 防止回程起点超熔断')
    args = ap.parse_args()
    rclpy.init()
    n = Probe()
    n.direct = args.direct
    log = n.get_logger()

    try:
        deadline = time.monotonic() + 30.0
        reason = '超时'
        last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=0.1)
            reason = n.gate()
            if reason is None:
                break
            if reason != last:
                log.info(f'等待中：{reason}')
                last = reason
        if reason:
            log.error(f'门条件不满足，未发运动：{reason}')
            return
        n.start_xy = (n.odom[0], n.odom[1])
        log.info(f'门条件通过（{"direct" if n.direct else "chain"}）：'
                 f'bridge=0x{n.bridge[0]:02x}/0x{n.bridge[1]:02x} '
                 f'起点=({n.odom[0]:.2f},{n.odom[1]:.2f})')

        if args.forward is not None:
            run_forward(n, log, args.forward if args.forward > 0 else 1.0,
                        args.vx if args.vx is not None else 0.3)
            return

        if args.run2m:
            run_2m(n, log, args.with06, args.vx, args.fuse)
            return

        xs = (0.2, 0.4, 0.6) if args.low else (0.2, 0.4, 0.6, 0.8, 1.0)
        segments = []
        for v in xs:
            segments += [(f'+x {v:.1f}', v, 0.0), (f'-x {v:.1f}', -v, 0.0)]
        for v in (0.2, 0.4):
            segments += [(f'+y {v:.1f}', 0.0, v), (f'-y {v:.1f}', 0.0, -v)]

        results = []
        log.info('基线静止 2 s')
        n.pump(0.0, 0.0, 2.0)
        for label, vx, vy in segments:
            reason = n.gate() or n.fuse()
            if reason:
                log.error(f'中止（{label} 前）：{reason}')
                break
            n.pump(vx, vy, SETTLE, collect=False)
            samples = n.pump(vx, vy, MEASURE, collect=True)
            n.pump(0.0, 0.0, STOP)
            r = Probe.measure(samples, vx, vy)
            if r is None:
                log.warn(f'{label}: 位移不足，跳过')
                continue
            results.append((label, r))
            log.info(
                f'{label:8s} 实测 {r["speed"]:.3f} m/s (指令 {r["cmd_speed"]:.2f}, '
                f'增益 {r["gain"]:.2f}) 方向δ={math.degrees(r["delta"]):+.1f}° '
                f'unified=({r["unified_vx"]:+.2f},{r["unified_vy"]:+.2f}) '
                f'轮均速={r["wheel_mean"]:.2f}')
        n.pump(0.0, 0.0, 0.5)

        log.info('=' * 70)
        if not results:
            log.error('无有效段')
            return
        deltas = [r['delta'] for _, r in results]
        log.info(f'方向：δ 中位 {math.degrees(statistics.median(deltas)):+.1f}°，'
                 f'离散 {math.degrees(max(deltas) - min(deltas)):.1f}°')
        by = {}
        for label, r in results:
            by.setdefault(round(r['cmd_speed'], 2), []).append(r['gain'])
        for cs in sorted(by):
            g = statistics.median(by[cs])
            log.info(f'增益：指令 {cs:.2f} m/s → 实测/指令 = {g:.2f}')
        allg = statistics.median(r['gain'] for _, r in results)
        if allg > 0.05:
            log.info(f'整体增益 {allg:.2f} → speed_scale 建议 ≈ {1.0 / allg:.2f}')
        wheels = [r['wheel_mean'] for _, r in results if math.isfinite(r['wheel_mean'])]
        if wheels:
            log.info(f'四轮均速（各段中位的中位）= {statistics.median(wheels):.2f} m/s')
        log.info(f'终点距起点 {math.hypot(n.odom[0]-n.start_xy[0], n.odom[1]-n.start_xy[1]):.2f} m')
        log.info('=' * 70)
    finally:
        for _ in range(5):
            n.emit(0.0, 0.0)
            rclpy.spin_once(n, timeout_sec=0.02)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
