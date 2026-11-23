#!/usr/bin/env python3
"""离线回放 nav_fix2_1730，检查 /unified_cmd 是否会让底盘朝控制器意图方向走。

原理：
  1) 从原始包拟合底盘对 /unified_cmd 的实测响应 M_i = R(mu_i)*k_i
     （mu_i = 实测世界速度方向 - 当时底盘指令方向；k_i = 速度比）。
  2) 回放同一段输入，跑真实的 fake_vel_transform + cmd_vel_to_unified，
     收集新 /unified_cmd；用 M_i 预测世界速度，与控制器意图（fake 帧中的 v_F，
     再用 fake 帧世界 yaw 转到世界）比较方向误差。
  3) 方向误差应与关节角无关；中位 <10°、p90 <20° 视为“下位机指令正确”。

用法：
  python3 nav_replay_check.py [--offset 30.0] [--dur 4.5]
"""
import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation as Rot
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from sentry_interfaces.msg import GimbalState, UnifiedCmd, UsbBridgeState

BAG = os.path.expanduser('~/bags/nav_fix2_1730')
WS = os.path.expanduser('~/2026_new_sentry/ros_ws')


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def load_reference(bag):
    """返回参考数组：时间、旧底盘指令、世界速度、v_F、ψ_F、关节角。"""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    tf = {}
    stat = {}
    old_cmd = []
    vF = []
    joint = []
    while reader.has_next():
        topic, ser, stamp = reader.read_next()
        ts = stamp / 1e9
        if topic == '/tf':
            m = deserialize_message(ser, types[topic])
            for tr in m.transforms:
                q = tr.transform.rotation
                tf.setdefault((tr.header.frame_id, tr.child_frame_id), []).append(
                    (ts, Rot.from_quat([q.x, q.y, q.z, q.w]),
                     (tr.transform.translation.x, tr.transform.translation.y,
                      tr.transform.translation.z)))
        elif topic == '/tf_static':
            m = deserialize_message(ser, types[topic])
            for tr in m.transforms:
                q = tr.transform.rotation
                stat[(tr.header.frame_id, tr.child_frame_id)] = Rot.from_quat(
                    [q.x, q.y, q.z, q.w])
        elif topic == '/unified_cmd':
            m = deserialize_message(ser, types[topic])
            old_cmd.append((ts, m.vx_mm_s / 1000.0, m.vy_mm_s / 1000.0, m.chassis_mode))
        elif topic == '/cmd_vel_nav2_result':
            m = deserialize_message(ser, types[topic])
            vF.append((ts, m.linear.x, m.linear.y))
        elif topic == '/joint_states':
            m = deserialize_message(ser, types[topic])
            if 'gimbal_big_yaw_joint' in m.name:
                joint.append((ts, m.position[m.name.index('gimbal_big_yaw_joint')]))

    core = [('odom', 'base_footprint'), ('base_footprint', 'base_link'),
            ('base_link', 'gimbal_big_yaw'), ('gimbal_big_yaw', 'gimbal_yaw'),
            ('gimbal_yaw', 'gimbal_yaw_fake')]

    def at(seq, tq):
        return min(seq, key=lambda x: abs(x[0] - tq))

    def frame_yaw(tq):
        R = Rot.identity()
        for k in core:
            if k in stat:
                rr = stat[k]
            else:
                rr = at(tf[k], tq)[1]
            R = R * rr
        q = R.as_quat()
        return math.degrees(math.atan2(2 * (q[3] * q[2] + q[0] * q[1]),
                                       1 - 2 * (q[1] ** 2 + q[2] ** 2)))

    bf = []
    for ts, R, t in sorted(tf[('odom', 'base_footprint')]):
        q = R.as_quat()
        yaw = math.degrees(math.atan2(2 * (q[3] * q[2] + q[0] * q[1]),
                                      1 - 2 * (q[1] ** 2 + q[2] ** 2)))
        bf.append((ts, t[0], t[1], yaw))
    return bf, old_cmd, vF, joint, frame_yaw


class Collector(Node):
    def __init__(self):
        super().__init__('nav_replay_collector')
        self.latest_vF = None
        self.joint = 0.0
        self.samples = []
        self.wz = []
        # 用 /odometry 的 header 时间戳作为“原始包内时间”（Twist 无 header）
        self.bag_time = 0.0
        self.latest_vG = (0.0, 0.0)
        self.create_subscription(Odometry, '/odometry', self.on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel_nav2_result', self.on_vf, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_vg, 20)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(UnifiedCmd, '/unified_cmd', self.on_uc, 20)

    def on_odom(self, msg):
        self.bag_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_vf(self, msg):
        self.latest_vF = (self.bag_time, msg.linear.x, msg.linear.y)

    def on_vg(self, msg):
        self.latest_vG = (msg.linear.x, msg.linear.y)

    def on_js(self, msg):
        if 'gimbal_big_yaw_joint' in msg.name:
            self.joint = msg.position[msg.name.index('gimbal_big_yaw_joint')]

    def on_uc(self, msg):
        if self.latest_vF is None or msg.chassis_mode != 4:
            return
        vx = msg.vx_mm_s / 1000.0
        vy = msg.vy_mm_s / 1000.0
        self.wz.append(msg.wz_mdeg_s)
        if math.hypot(vx, vy) < 0.05:
            return
        self.samples.append((self.latest_vF[0], self.latest_vF[1], self.latest_vF[2],
                             self.latest_vG[0], self.latest_vG[1], vx, vy, self.joint))


def run_nodes(spin):
    # 直接起安装目录里的可执行文件：`ros2 run` 的 wrapper 被杀后子进程会残留，
    # 上一轮旧代码的节点会和新节点同时发 /unified_cmd（曾导致新旧样本混杂）。
    subprocess.run(['pkill', '-9', '-f', '[f]ake_vel_transform_node'])
    subprocess.run(['pkill', '-9', '-f', '[u]sb_bridge/cmd_vel_to_unified'])
    time.sleep(0.4)
    env = dict(os.environ)
    fake = os.path.join(WS, 'install/fake_vel_transform/lib/fake_vel_transform/'
                            'fake_vel_transform_node')
    cmd = os.path.join(WS, 'install/usb_bridge/lib/usb_bridge/cmd_vel_to_unified')
    procs = [
        subprocess.Popen(
            [fake, '--ros-args', '-p', 'odom_topic:=odometry',
             '-p', 'robot_base_frame:=gimbal_yaw',
             '-p', 'fake_robot_base_frame:=gimbal_yaw_fake',
             '-p', 'input_cmd_vel_topic:=cmd_vel_nav2_result',
             '-p', 'output_cmd_vel_topic:=cmd_vel', '-p', 'use_gimbal:=true'],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
        subprocess.Popen(
            [cmd, '--ros-args', '-p', 'host_mode:=4', '-p', 'enable_motion:=true',
             '-p', f'gimbal_spin_rate:={spin}', '-p', 'auto_nav_ready:=false',
             '-p', 'auto_lift_roll:=false'],
            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
    ]
    return procs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', default=BAG)
    ap.add_argument('--offset', type=float, default=30.0)
    ap.add_argument('--dur', type=float, default=4.5)
    ap.add_argument('--spin', type=float, default=0.375, help='慢扫角速度 rad/s')
    args = ap.parse_args()

    print('加载原始包参考数据…')
    bf, old_cmd, vF_ref, joint_ref, frame_yaw = load_reference(args.bag)
    bf_t = np.array([x[0] for x in bf])

    def at(seq, tq):
        return min(seq, key=lambda x: abs(x[0] - tq))

    # 原始包中每一帧的实测底盘响应
    def mcu_map(tq):
        a = at(bf, tq - 0.12)
        c = at(bf, tq + 0.12)
        dt = c[0] - a[0]
        if dt <= 0:
            return None
        w = ((c[1] - a[1]) / dt, (c[2] - a[2]) / dt)
        u = at(old_cmd, tq)
        if abs(u[3] - 4) > 0.5 or math.hypot(u[1], u[2]) < 0.3 or math.hypot(*w) < 0.15:
            return None
        mu = angdiff(math.degrees(math.atan2(w[1], w[0])),
                     math.degrees(math.atan2(u[2], u[1])))
        k = math.hypot(*w) / math.hypot(u[1], u[2])
        return mu, k, w

    procs = run_nodes(args.spin)
    rclpy.init()
    node = Collector()
    try:
        time.sleep(2.0)
        print(f'回放 {args.bag} 从 {args.offset:.1f}s 起 {args.dur:.1f}s…')
        play = subprocess.Popen(
            ['ros2', 'bag', 'play', args.bag, '--start-offset', str(args.offset),
             '--topics', '/cmd_vel_nav2_result', '/odometry', '/joint_states',
             '/usb_bridge/state', '/gimbal/state', '-r', '1.0'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        t_end = time.time() + args.dur
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
        play.terminate()
        time.sleep(0.3)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for p in procs:
            p.terminate()
        time.sleep(0.3)
        for p in procs:
            p.kill()

    samples = node.samples
    print(f'回放收集到 {len(samples)} 帧 /unified_cmd')
    if not samples:
        print('没有样本：检查回放时段内是否有 /cmd_vel_nav2_result')
        return 1

    refs = []
    for stamp, vfx, vfy, vgx, vgy, ux, uy, joint in samples:
        mm = mcu_map(stamp)
        if mm is None:
            continue
        mu, k, _ = mm
        psi_f = frame_yaw(stamp)
        refs.append((stamp, vfx, vfy, vgx, vgy, ux, uy, joint, mu, k, psi_f))
    if not refs:
        print('没有可评估样本（原始包对应时刻没有有效底盘响应）')
        return 1

    def _err(vfx, vfy, cx, cy, mu, k, psi_f):
        a = math.radians(mu)
        px = (cx * math.cos(a) - cy * math.sin(a)) * k
        py = (cx * math.sin(a) + cy * math.cos(a)) * k
        b = math.radians(psi_f)
        ix = vfx * math.cos(b) - vfy * math.sin(b)
        iy = vfx * math.sin(b) + vfy * math.cos(b)
        return angdiff(math.degrees(math.atan2(py, px)),
                       math.degrees(math.atan2(iy, ix)))

    def eval_params(sign, frame_deg):
        es = []
        for _st, vfx, vfy, vgx, vgy, _ux, _uy, joint, mu, k, psi_f in refs:
            yaw = math.radians(frame_deg) + sign * joint
            cx = vgx * math.cos(yaw) - vgy * math.sin(yaw)
            cy = vgx * math.sin(yaw) + vgy * math.cos(yaw)
            es.append(_err(vfx, vfy, cx, cy, mu, k, psi_f))
        return np.array(es)

    def eval_actual():
        es = []
        for _st, vfx, vfy, _vgx, _vgy, ux, uy, _j, mu, k, psi_f in refs:
            es.append(_err(vfx, vfy, ux, uy, mu, k, psi_f))
        return np.array(es)

    act = eval_actual()
    if node.wz:
        print(f'回放样本 n={len(refs)}  wz 指令中位 {int(np.median(node.wz))} mdeg/s  '
              f'唯一值 {sorted(set(node.wz))[:3]}')
    else:
        print(f'\n回放样本 n={len(refs)}')
    print(f'节点实际输出(/unified_cmd): 中位|e|={np.median(np.abs(act)):.1f}° '
          f'p90={np.percentile(np.abs(act),90):.1f}°')

    best = None
    for sign in (1, -1):
        sbest = None
        for fd in np.arange(-180.0, 180.0, 1.0):
            e = eval_params(sign, fd)
            m = float(np.median(np.abs(e)))
            if sbest is None or m < sbest[0]:
                sbest = (m, float(fd), float(np.percentile(np.abs(e), 90)))
        print(f'  sign={sign:+d}: 最优 frame_yaw={sbest[1]:+.0f}° '
              f'中位|e|={sbest[0]:.1f}° p90={sbest[2]:.1f}°')
        if best is None or sbest[0] < best[0]:
            best = (sbest[0], sign, sbest[1], sbest[2])
    m, sign, fd, p90 = best
    print(f'扫描最优: sign={sign:+d} frame_yaw={fd:+.0f}°  中位|e|={m:.1f}°  p90={p90:.1f}°')
    j = np.array([r[7] * 180.0 / math.pi for r in refs])
    if j.std() > 1.0:
        print(f'  实际输出误差-关节角斜率 = '
              f'{np.polyfit(j, act, 1)[0]:+.2f} °/°（应接近 0）')
    med_act = float(np.median(np.abs(act)))
    p90_act = float(np.percentile(np.abs(act), 90))
    ok = (med_act < 10.0 and p90_act < 20.0)
    print('判据（节点实际输出：中位<10° 且 p90<20°）:', 'PASS' if ok else 'FAIL')
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
