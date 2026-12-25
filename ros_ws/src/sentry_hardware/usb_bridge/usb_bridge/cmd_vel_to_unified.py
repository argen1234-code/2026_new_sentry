#!/usr/bin/env python3
"""Convert /cmd_vel (Twist) into the STM32 UnifiedCmd message.

Motion is disabled by default. When enabled, the message carries
CMD_VALID | CMD_MOTION_ENABLE so the MCU will accept chassis velocities.
"""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Empty, Float64MultiArray, Int32
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.time import Time
from sentry_interfaces.msg import GimbalState, UnifiedCmd, UsbBridgeState
from tf2_ros import Buffer, TransformListener

from .protocol import (
    CMD_GIMBAL_ROLL_TOGGLE,
    CMD_HOST_ONLY,
    CMD_MOTION_ENABLE,
    CMD_VALID,
    HOST_MODE_HOLD,
    HOST_MODE_FOLLOW,
    HOST_MODE_SPIN,
    HOST_MODE_STOP,
    HOST_MODE_CRUISE,
    HOST_MODE_TUNNEL,
    HOST_MODE_TUNNEL_ALIGN,
    HOST_MODE_TUNNEL_EXIT,
    STATE_RC_OVERRIDE,
    STATE_RC_PRESENT,
    STATE_TAKEOVER_PENDING,
)

# 兼容旧参数名的默认值（新固件使用 HOST_MODE_*）。
CHASSIS_MODE_NO_FOLLOW = 2
CHASSIS_MODE_STOP = 0


class CmdVelToUnified(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_unified')

        self.declare_parameter('enable_motion', False)
        self.declare_parameter('host_mode', HOST_MODE_FOLLOW)
        self.declare_parameter('auto_lift_roll', False)
        # 起栈自动就绪：等链路 → 抬 roll → 2 s 安全缓冲 → 切模式 4（慢扫）
        self.declare_parameter('auto_nav_ready', False)
        # auto_nav_ready 就绪后要进入的主机模式：3=HOLD（驻守/小陀螺+扫描），4=CRUISE（只平移）。
        # 默认 4，行为与旧版完全一致；哨兵模式用 nav_mode:=3 启动。
        self.declare_parameter('nav_mode', HOST_MODE_CRUISE)
        # 抬起后保持 FOLLOW 的缓冲时间：让 roll 位置机构停稳、固件退出
        # roll_motion_active，之后 CRUISE 的 YAW_HOLD 覆盖才会生效。
        self.declare_parameter('ready_buffer_s', 1.0)
        # 起栈后大 yaw 从 0 线性加到 gimbal_spin_rate 的时间（默认 1 s）
        self.declare_parameter('spin_ramp_s', 1.0)
        # 大 yaw 指令方向：2026-11-21 桥的 gimbal_yaw_sign 改为 -1（关节角=物理角，
        # 逆时针为正）之后，**+wz 使关节角增大**（cruise_dry_1519 实测：wz=-0.8 时
        # 关节角从 -6.3° → -86.6°），所以这里必须取 +1。
        self.declare_parameter('nav_yaw_sign', 1.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('max_vx', 0.45)
        self.declare_parameter('max_vy', 0.30)
        self.declare_parameter('max_wz', 1.0)
        self.declare_parameter('chassis_mode', CHASSIS_MODE_NO_FOLLOW)
        # Republish at a steady rate: /cmd_vel from fake_vel_transform can be
        # bursty under CPU load (observed 11 Hz with 300 ms gaps).  Without a
        # timer the bridge sees stale commands and zeroes the chassis, which
        # shows up as wheels stuttering.
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('command_timeout', 0.5)
        # The chassis frame is not the ROS base_link frame: the wheels sit on
        # axes that are 45 deg away from the frame the LIO publishes as
        # base_footprint.  Translate the command with a rotation in the xy
        # plane, v_fw = R(frame_yaw) v_ros.
        # 2026-10-23 实车标定（-45 deg）：直接下发 /cmd_vel 时，LIO 测得的实际
        # 位移方向恒定比命令多 +45 度（-x 命令 -> 226 度，+y 命令 -> 134 度，
        # 两次独立测量），即底盘轮系坐标系相对 base_footprint 转过 45 度。
        # 固件侧只做了自转方向（wz 取负）的修正，平移的 45 度在这里补偿。
        # 该参数每 tick 重读，`ros2 param set` 即时生效，无需重启。
        self.declare_parameter('frame_yaw', -2.356194490192345)
        # CRUISE(模式 4) 专用：fake_vel_transform 已按 gimbal 世界 yaw 转过一次，
        # 这里只需再补一个固定安装角（公式见下方 tick）。2026-11-21 用
        # nav_fix2_1730 回放 + 实测底盘响应离线扫描得到 +90°（≈ URDF
        # base_footprint->base_link 静态 yaw），方向误差中位 2.7°；
        # HOLD(模式 3) 仍用 frame_yaw，避免改到未验证的驻守行为。
        self.declare_parameter('cruise_frame_yaw', 1.5707963267948966)
        # wz keeps its own sign (rotation axis is not affected by frame_yaw).
        self.declare_parameter('sign_wz', 1.0)
        # 2026-11-12 实测：重标定后的固件把自转类指令放大 1.6-2.2 倍（wz 0.3 -> 0.65 rad/s，
        # 1.2 -> 1.88 rad/s，雷达 yaw 与里程计陀螺互相印证）。这里按实测增益压回去，
        # 不烧固件。1/1.70 = 0.59；每 tick 重读，可 `ros2 param set` 现场改。
        self.declare_parameter('wz_gain', 1.0)
        # 模式6：对准靠 /tunnel_cmd_vel 完成；对准释放后 Nav2 /cmd_vel 是否锁 yaw。
        # 默认 False：进洞后不再强制锁定洞轴方向，允许 Nav2 角速度控制底盘转向。
        self.declare_parameter('tunnel_align_lock_yaw', False)
        # 导航基准 = body（雷达/IMU 系）。底盘系与 body 之间差一个云台 yaw：
        #   v_chassis = R(frame_yaw) * R(-gimbal_yaw) * v_body
        # gimbal_yaw = enc_yaw * gimbal_yaw_sign + gimbal_yaw_offset（实车标定项）。
        self.declare_parameter('gimbal_yaw_sign', 1.0)
        self.declare_parameter('gimbal_yaw_offset', 0.0)
        # wz 只在云台展开（roll 已抬）时下发给大 yaw；收起态固件会锁 yaw，发了也无效。
        self.declare_parameter('allow_gimbal_yaw', True)
        # 模式 4 下的大 yaw 跟踪：让雷达"最大可见方位"朝向目标点。
        # 方位取自标定：高度死区在雷达 60°–120°，可见覆盖 120°→360°→60°，
        # 中心 270° 对准目标时死区正好背向目标。
        # 母工程做法：导航时大 yaw 以恒定角速度绕**世界 yaw** 持续旋转（雷达持续扫描），
        # 平移方向由 gimbal_yaw_fake 虚拟帧决定、与头部朝向无关。
        # 单位 rad/s，正值 = 逆时针（物理）。0 = 不转，退回"对准目标点"逻辑。
        self.declare_parameter('gimbal_spin_rate', 0.0)
        self.declare_parameter('yaw_track_enable', True)
        self.declare_parameter('yaw_track_azimuth_deg', 270.0)
        self.declare_parameter('yaw_track_kp', 1.2)
        self.declare_parameter('yaw_track_rate', 0.8)
        self.declare_parameter('yaw_track_deadband_deg', 2.0)
        self.declare_parameter('yaw_track_min_dist', 0.3)
        # 速度环前馈补偿：底盘实际速度远低于指令（2026-11-20 初测 ~26%，含污染）。
        # 乘在 frame_yaw/云台 yaw 旋转之后、钳位之前，钳位 max_vx/max_vy 仍兜底。
        # 每 tick 重读，`ros2 param set` 即时生效；默认 1.0 = 不补偿。
        self.declare_parameter('speed_scale', 1.0)

        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_wz = float(self.get_parameter('max_wz').value)
        self.chassis_mode = int(self.get_parameter('chassis_mode').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        self.tunnel_cmd_timeout = 0.25
        rate = float(self.get_parameter('publish_rate').value)

        topic = str(self.get_parameter('cmd_vel_topic').value)
        self.pub = self.create_publisher(UnifiedCmd, '/unified_cmd', 10)
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        # 过洞模式：外部轮式惯性导航节点直接给 base_footprint 系速度
        self.last_tunnel_twist = None
        self.last_tunnel_twist_time = 0.0
        self.create_subscription(Twist, '/tunnel_cmd_vel', self.on_tunnel_cmd_vel, 10)
        self.create_subscription(GimbalState, '/gimbal/state', self.on_gimbal_state, 10)
        # 主机触发 roll 抬起/收起：与遥控 s1 上->中 等价
        self.roll_toggle_frames = 0
        self.create_subscription(Empty, '/gimbal/roll_toggle', self.on_roll_toggle, 10)
        self.create_subscription(Int32, '/host_mode', self.on_host_mode, 10)
        self.create_subscription(UsbBridgeState, '/usb_bridge/state', self.on_bridge_state, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        # 大 yaw 跟踪用的目标点（RViz 2D Goal Pose）
        self._goal = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)

        self.gimbal_yaw_rad = 0.0
        self.gimbal_lifted = False
        self.applied_gimbal_mode = None
        self.bridge_status = 0
        self._mode_mismatch_since = None
        self._last_mode_warn = 0.0
        self._auto_lift_done = False
        # 抬起请求是固件的"上升沿 + 健康条件"触发，只发一次很容易被吞掉
        # （probe_1352：发了一次，roll 状态机全程没动）。这里按 2 s 重试。
        self._lift_t0 = 0.0
        self._lift_count = 0
        self._lift_interval = 2.0
        self._lift_max = 5
        self._roll_flags = None
        self.create_subscription(Float64MultiArray, '/gimbal/roll_debug',
                                 self.on_roll_debug, 10)
        self._bridge_link_online = False
        self._ready_state = 0          # 0 等链路, 1 等抬起, 2 安全缓冲, 3 完成
        self._spin_t0 = None           # 进入模式 3/4 的时刻；用于慢扫斜坡
        self._yaw_joint = None
        self._ready_t0 = 0.0
        # 防御性解缠：桥已发连续角时这里永不触发；万一拿到的是 ±π 折叠值也能自保
        self._yaw_last_read = None
        self._yaw_correction = 0.0
        self._rc_active = False
        self.last_twist = None
        self.last_twist_time = 0.0
        self.timer = self.create_timer(1.0 / max(1.0, rate), self.tick)

        self.get_logger().info(
            f'cmd_vel_to_unified: enable_motion={self.enable_motion} '
            f'topic={topic} limits=({self.max_vx},{self.max_vy},{self.max_wz}) '
            f'frame_yaw={self.get_parameter("frame_yaw").value:.4f} '
            f'speed_scale={self.get_parameter("speed_scale").value} '
            f'sign_wz={self.get_parameter("sign_wz").value} '
            f'wz_gain={self.get_parameter("wz_gain").value} '
            f'yaw_track={self.get_parameter("yaw_track_azimuth_deg").value:.0f}° '
            f'kp={self.get_parameter("yaw_track_kp").value} '
            f'rate={rate:.0f}Hz timeout={self.command_timeout:.2f}s')

    def _host_mode(self):
        mode = int(self.get_parameter('host_mode').value)
        if mode not in (HOST_MODE_STOP, HOST_MODE_FOLLOW, HOST_MODE_SPIN, HOST_MODE_HOLD,
                        HOST_MODE_CRUISE, HOST_MODE_TUNNEL, HOST_MODE_TUNNEL_ALIGN,
                        HOST_MODE_TUNNEL_EXIT):
            mode = HOST_MODE_STOP
        return mode

    def _motion_enabled(self):
        # Re-read every tick so `ros2 param set /cmd_vel_to_unified
        # enable_motion true|false` works without restarting the node.
        return bool(self.get_parameter('enable_motion').value)

    @staticmethod
    def _clamp(value, limit):
        if not math.isfinite(value):
            return 0.0
        return max(-limit, min(limit, value))

    def on_cmd_vel(self, msg):
        self.last_twist = msg
        self.last_twist_time = time.monotonic()

    def on_tunnel_cmd_vel(self, msg):
        self.last_tunnel_twist = msg
        self.last_tunnel_twist_time = time.monotonic()

    def on_roll_toggle(self, _msg):
        self.roll_toggle_frames = 5

    def on_host_mode(self, msg):
        mode = int(msg.data)
        if mode in (HOST_MODE_STOP, HOST_MODE_FOLLOW, HOST_MODE_SPIN, HOST_MODE_HOLD,
                    HOST_MODE_CRUISE, HOST_MODE_TUNNEL, HOST_MODE_TUNNEL_ALIGN,
                    HOST_MODE_TUNNEL_EXIT):
            self.set_parameters([rclpy.parameter.Parameter(
                'host_mode', rclpy.Parameter.Type.INTEGER, mode)])
        else:
            self.get_logger().warn(f'非法 host_mode={mode}，保持原值')

    def on_bridge_state(self, msg):
        # mode 高 4 位 = 固件实际生效的总模式
        self.applied_gimbal_mode = (int(msg.mode) >> 4) & 0x0F
        self.bridge_status = int(msg.status)
        self._bridge_link_online = bool(getattr(msg, 'link_online', True))
        # 遥控接管 = 安全接管：导航栈会被 rc_takeover_guard 停掉，不自动恢复
        self._rc_active = bool(int(msg.status) & (STATE_RC_PRESENT | STATE_RC_OVERRIDE))

    def _check_mode_ack(self, mode):
        # 只在没有遥控接管时评估"模式是否到位"
        if mode not in (HOST_MODE_FOLLOW, HOST_MODE_SPIN, HOST_MODE_HOLD):
            self._mode_mismatch_since = None
            return
        if (self.applied_gimbal_mode is None or
                (self.bridge_status & (STATE_RC_OVERRIDE | STATE_RC_PRESENT |
                                       STATE_TAKEOVER_PENDING))):
            self._mode_mismatch_since = None
            return
        now = time.monotonic()
        if self.applied_gimbal_mode != mode:
            if self._mode_mismatch_since is None:
                self._mode_mismatch_since = now
            elif now - self._mode_mismatch_since > 1.5 and now - self._last_mode_warn > 5.0:
                self.get_logger().warn(
                    f'主机模式 {mode} 未到位（实际 {self.applied_gimbal_mode}）；'
                    f'检查 roll 是否已抬起 / 遥控是否在位')
                self._last_mode_warn = now
        else:
            self._mode_mismatch_since = None

    def _gimbal_physical_yaw(self):
        """云台相对底盘的**物理**转角（rad）。

        2026-11-21 起 usb_bridge 的标定改为 `gimbal_yaw_sign=-1`（实车顺时针 =
        编码器增大），所以 /joint_states 的大 yaw 本身就是物理角（逆时针为正），
        直接用它即可；车体→底盘的换算必须用它，否则 frame_yaw 会随云台角漂移。
        """
        if self._yaw_joint is not None:
            return self._yaw_joint
        return self.gimbal_yaw_rad

    def on_joint_states(self, msg):
        if 'gimbal_big_yaw_joint' not in msg.name:
            return
        raw = msg.position[msg.name.index('gimbal_big_yaw_joint')]
        # 防御性解缠：相邻帧跳 >π 视为跨过 ±π 分支割点，补 ±2π
        if self._yaw_last_read is not None:
            delta = raw - self._yaw_last_read
            if delta > math.pi:
                self._yaw_correction -= 2.0 * math.pi
            elif delta < -math.pi:
                self._yaw_correction += 2.0 * math.pi
        self._yaw_last_read = raw
        self._yaw_joint = raw + self._yaw_correction

    def _effective_spin(self):
        """慢扫角速度：进入模式 3/4 后 spin_ramp_s 内从 0 线性加到 gimbal_spin_rate。"""
        spin = float(self.get_parameter('gimbal_spin_rate').value)
        ramp = max(0.0, float(self.get_parameter('spin_ramp_s').value))
        if ramp <= 0.0 or self._spin_t0 is None:
            return spin
        k = min(1.0, (time.monotonic() - self._spin_t0) / ramp)
        return spin * k

    def _nav_ready_step(self, cmd):
        """起栈自动就绪：返回 True 表示本帧由该状态机接管（已发布 cmd）。

        流程：等链路 → 抬 roll（2 s 重试 ×5）→ 2 s 安全缓冲 → 模式 4（慢扫）。
        抬起后不再摆大 yaw：母工程（北极熊驻守/出行）都是大 yaw 持续慢扫，
        起栈瞬间先转到某个固定角既无必要，也让云台多走一段。
        """
        if not bool(self.get_parameter('auto_nav_ready').value):
            return False
        now = time.monotonic()
        buffer_s = max(0.0, float(self.get_parameter('ready_buffer_s').value))
        if self._ready_state == 0:
            if not self._bridge_link_online:
                return False
            self._ready_state = 1
            self.get_logger().info('auto_nav_ready: 链路就绪，开始抬 roll')
        if self._ready_state == 1:
            if self.gimbal_lifted:
                self._ready_state = 2
                self._ready_t0 = now
                self.set_parameters([rclpy.parameter.Parameter(
                    'host_mode', rclpy.Parameter.Type.INTEGER, HOST_MODE_FOLLOW)])
                self.get_logger().info(
                    f'auto_nav_ready: roll 已抬起，{buffer_s:.1f} s 安全缓冲后开始慢扫')
                return False
            if now - self._lift_t0 >= self._lift_interval:
                # 每次都是一次新的上升沿；固件只要那一刻健康条件没满足就会吞掉，
                # 所以必须重发（probe_1352：只发一次 → 34 s 没抬起来）。
                self._auto_lift_done = True
                self._lift_t0 = now
                self._lift_count += 1
                self.roll_toggle_frames = 5
                cmd.gimbal_status = CMD_GIMBAL_ROLL_TOGGLE
                self.pub.publish(cmd)
                self.get_logger().info(
                    f'auto_nav_ready: 已发送 roll 抬起请求（toggle）第 {self._lift_count} 次；'
                    f'{self._roll_flags_text()}')
                if self._lift_count >= self._lift_max:
                    self._ready_state = 4
                    self.set_parameters([rclpy.parameter.Parameter(
                        'host_mode', rclpy.Parameter.Type.INTEGER, HOST_MODE_STOP)])
                    self.get_logger().error(
                        f'auto_nav_ready: roll 抬起失败（已重试 {self._lift_count} 次，'
                        f'{self._roll_flags_text()}）；请用遥控器把 roll 抬起，'
                        f'或检查固件 roll 状态机')
            return False
        if self._ready_state == 2:
            if not self.gimbal_lifted:
                # 缓冲期间 roll 又掉了：回到抬起流程，不带着未抬起的 roll 进模式 4
                self.get_logger().warn('auto_nav_ready: 缓冲期间 roll 未保持抬起，重新尝试')
                self._ready_state = 1
                self._lift_t0 = now
                return False
            if now - self._ready_t0 < buffer_s:
                return False
            self._ready_state = 3
            nav_mode = int(self.get_parameter('nav_mode').value)
            if nav_mode not in (HOST_MODE_HOLD, HOST_MODE_CRUISE):
                self.get_logger().warn(f'nav_mode={nav_mode} 非法，按 CRUISE(4) 处理')
                nav_mode = HOST_MODE_CRUISE
            self.set_parameters([rclpy.parameter.Parameter(
                'host_mode', rclpy.Parameter.Type.INTEGER, nav_mode)])
            mode_name = 'HOLD(3，小陀螺+扫描)' if nav_mode == HOST_MODE_HOLD else 'CRUISE(4，只平移)'
            self.get_logger().info(
                f'auto_nav_ready: 安全缓冲结束，切模式 {mode_name}（慢扫 '
                f'{float(self.get_parameter("gimbal_spin_rate").value):+.2f} rad/s，'
                f'{max(0.0, float(self.get_parameter("spin_ramp_s").value)):.1f} s 内线性加到）')
            return False
        if self._ready_state == 4:
            # 就绪失败：保持停止，不带着未抬起的 roll 进模式 4
            cmd.chassis_mode = HOST_MODE_STOP
            cmd.chassis_status = 0
            self.pub.publish(cmd)
            return True
        return False

    def on_goal_pose(self, msg):
        self._goal = msg
        self.get_logger().info(
            f'收到目标点 ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) '
            f'frame={msg.header.frame_id}：大 yaw 开始对准')

    def _yaw_track_wz(self):
        """模式 4：让雷达 yaw_track_azimuth_deg 方位朝向目标点，返回 wz（rad/s）。

        物理约定：大 yaw 逆时针为正，且 +wz 让关节角（=物理角）增大（nav_yaw_sign=+1）。
        err = wrap(目标方位 − 对准方位) 是"还需要逆时针转多少"，故 wz = sign·kp·err。
        """
        if not bool(self.get_parameter('yaw_track_enable').value) or self._goal is None:
            return 0.0
        try:
            tr = self.tf_buffer.lookup_transform(
                'base_footprint', self._goal.header.frame_id, Time())
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'目标点 TF 不可用，暂不跟踪：{exc}',
                                   throttle_duration_sec=2.0)
            return 0.0

        p = self._goal.pose.position
        t = tr.transform.translation
        q = tr.transform.rotation
        xx, yy, zz, ww = q.x, q.y, q.z, q.w
        R = (
            (1 - 2 * (yy * yy + zz * zz), 2 * (xx * yy - zz * ww), 2 * (xx * zz + yy * ww)),
            (2 * (xx * yy + zz * ww), 1 - 2 * (xx * xx + zz * zz), 2 * (yy * zz - xx * ww)),
            (2 * (xx * zz - yy * ww), 2 * (yy * zz + xx * ww), 1 - 2 * (xx * xx + yy * yy)),
        )
        gx = R[0][0] * p.x + R[0][1] * p.y + R[0][2] * p.z + t.x
        gy = R[1][0] * p.x + R[1][1] * p.y + R[1][2] * p.z + t.y
        dist = math.hypot(gx, gy)
        if dist < float(self.get_parameter('yaw_track_min_dist').value):
            return 0.0

        theta_g = math.atan2(gy, gx)
        phi = math.radians(float(self.get_parameter('yaw_track_azimuth_deg').value))
        err = math.atan2(math.sin(theta_g - phi), math.cos(theta_g - phi))
        if abs(err) < math.radians(float(self.get_parameter('yaw_track_deadband_deg').value)):
            return 0.0

        rate = float(self.get_parameter('yaw_track_rate').value)
        kp = float(self.get_parameter('yaw_track_kp').value)
        wz = float(self.get_parameter('nav_yaw_sign').value) * max(-rate, min(rate, kp * err))
        self.get_logger().debug(
            f'大 yaw 跟踪：目标体方位 {math.degrees(theta_g):.1f}°，'
            f'对准方位 {math.degrees(phi):.1f}°，误差 {math.degrees(err):+.1f}°，wz={wz:+.2f}')
        return wz

    def on_roll_debug(self, msg):
        """记录固件 0x87 的 roll 状态机 flags，供抬起失败时定位是哪一条没满足。"""
        if len(msg.data) > 6:
            self._roll_flags = int(msg.data[6])

    def _roll_flags_text(self):
        f = self._roll_flags
        if f is None:
            return 'roll_debug 未收到'

        def bit(n):
            return int((f >> n) & 1)

        return (f'flags=0x{f:03x} [target={bit(0)} motion={bit(1)} ctrl_ok={bit(2)} '
                f'fb_ok={bit(3)} lifted={bit(4)} host={bit(5)} rc={bit(6)}]')

    def on_gimbal_state(self, msg):
        # 起栈自动抬起 roll：只在“链路在线 + 未抬起 + 还没触发过”时发一次，
        # 避免盲发 toggle 把已抬起的 roll 收下去。
        if (not self._auto_lift_done
                and bool(self.get_parameter('auto_lift_roll').value)
                # auto_nav_ready 打开时由状态机统一管（带重试），这里不再抢着发
                and not bool(self.get_parameter('auto_nav_ready').value)
                and self._bridge_link_online):
            if bool(msg.lifted):
                self._auto_lift_done = True
            else:
                self._auto_lift_done = True
                self.roll_toggle_frames = 5
                cmd = UnifiedCmd()
                cmd.gimbal_status = CMD_GIMBAL_ROLL_TOGGLE
                self.pub.publish(cmd)
                self.get_logger().info('auto_lift_roll: roll 未抬起，已发送一次抬起请求')
        # 编码器微度 -> rad；符号/零位为实车标定项
        raw = msg.enc_yaw_udeg / 1e6 * math.pi / 180.0
        self.gimbal_yaw_rad = (
            raw * float(self.get_parameter('gimbal_yaw_sign').value)
            + float(self.get_parameter('gimbal_yaw_offset').value))
        self.gimbal_lifted = bool(msg.lifted)

    def tick(self):
        cmd = UnifiedCmd()
        if self.roll_toggle_frames > 0:
            cmd.gimbal_status = CMD_GIMBAL_ROLL_TOGGLE
            self.roll_toggle_frames -= 1

        mode = self._host_mode()
        if mode in (HOST_MODE_CRUISE, HOST_MODE_HOLD):
            if self._spin_t0 is None:
                self._spin_t0 = time.monotonic()
        else:
            self._spin_t0 = None
        self._check_mode_ack(mode)

        if self._nav_ready_step(cmd):
            return

        if not self._motion_enabled():
            cmd.chassis_mode = HOST_MODE_STOP
            cmd.chassis_status = 0
            self.pub.publish(cmd)
            return

        if mode == HOST_MODE_TUNNEL:
            # 过洞模式：不使用 Nav2 /cmd_vel，改用轮式惯性导航节点的 /tunnel_cmd_vel
            # （速度已在 base_footprint 系下）。固件 TUNNEL 不做云台角旋转，
            # 这里只补 base_footprint -> 底盘轮系的固定安装角。
            vx_body = 0.0
            vy_body = 0.0
            if (self.last_tunnel_twist is not None and
                    (time.monotonic() - self.last_tunnel_twist_time) <= self.tunnel_cmd_timeout):
                vx_body = float(self.last_tunnel_twist.linear.x)
                vy_body = float(self.last_tunnel_twist.linear.y)
            yaw = float(self.get_parameter('cruise_frame_yaw').value)
            c, s = math.cos(yaw), math.sin(yaw)
            scale = float(self.get_parameter('speed_scale').value)
            vx = self._clamp(scale * (c * vx_body - s * vy_body), self.max_vx)
            vy = self._clamp(scale * (s * vx_body + c * vy_body), self.max_vy)
            cmd.vx_mm_s = int(round(vx * 1000.0))
            cmd.vy_mm_s = int(round(vy * 1000.0))
            cmd.wz_mdeg_s = 0
            cmd.chassis_mode = HOST_MODE_TUNNEL
            cmd.chassis_status = CMD_VALID | CMD_MOTION_ENABLE | CMD_HOST_ONLY
            self.pub.publish(cmd)
            return

        if mode in (HOST_MODE_TUNNEL_ALIGN, HOST_MODE_TUNNEL_EXIT):
            # 洞对准：roll 下放保持；和遥控收 roll 后一样，支持平移 + 旋转控制。
            # 优先使用 /tunnel_cmd_vel（base_footprint 系，带 angular.z）；
            # 没有新鲜 /tunnel_cmd_vel 时退回 /cmd_vel（与 CRUISE 同一 body→底盘变换）。
            now = time.monotonic()
            vx_body = 0.0
            vy_body = 0.0
            wz_body = 0.0
            if (self.last_tunnel_twist is not None and
                    (now - self.last_tunnel_twist_time) <= self.tunnel_cmd_timeout):
                vx_body = float(self.last_tunnel_twist.linear.x)
                vy_body = float(self.last_tunnel_twist.linear.y)
                wz_body = float(self.last_tunnel_twist.angular.z)
                yaw = float(self.get_parameter('cruise_frame_yaw').value)
            elif (self.last_twist is not None and
                  (now - self.last_twist_time) <= self.command_timeout):
                vx_body = float(self.last_twist.linear.x)
                vy_body = float(self.last_twist.linear.y)
                if bool(self.get_parameter('tunnel_align_lock_yaw').value):
                    # 模式6 下 Nav2 /cmd_vel 只取平移，角速度清零，由固件主动锁住
                    # 已对准的底盘航向；需要主动旋转时走 /tunnel_cmd_vel。
                    wz_body = 0.0
                else:
                    wz_body = float(self.last_twist.angular.z)
                yaw = (float(self.get_parameter('cruise_frame_yaw').value)
                       + self._gimbal_physical_yaw())
            else:
                yaw = float(self.get_parameter('cruise_frame_yaw').value)
            c, s = math.cos(yaw), math.sin(yaw)
            scale = float(self.get_parameter('speed_scale').value)
            vx = self._clamp(scale * (c * vx_body - s * vy_body), self.max_vx)
            vy = self._clamp(scale * (s * vx_body + c * vy_body), self.max_vy)
            wz = self._clamp(
                float(self.get_parameter('sign_wz').value)
                * float(self.get_parameter('wz_gain').value)
                * wz_body,
                self.max_wz)
            cmd.vx_mm_s = int(round(vx * 1000.0))
            cmd.vy_mm_s = int(round(vy * 1000.0))
            cmd.wz_mdeg_s = int(round(wz * 180000.0 / math.pi))
            cmd.chassis_mode = mode
            cmd.chassis_status = CMD_VALID | CMD_MOTION_ENABLE | CMD_HOST_ONLY
            self.pub.publish(cmd)
            return

        # 抬起才准导航：翻译模式在 roll 未抬起时一律发 STOP（固件也有闸门，双保险）
        if mode == HOST_MODE_CRUISE and not self.gimbal_lifted:
            cmd.chassis_mode = HOST_MODE_STOP
            cmd.chassis_status = 0
            self.pub.publish(cmd)
            return

        stale = self.last_twist is None or (
            time.monotonic() - self.last_twist_time) > self.command_timeout
        if stale:
            # 无新 /cmd_vel：保持所选模式，平移清零。
            # CRUISE/HOLD 且设了云端转速时，这里也要把慢扫发出去——
            # 否则"设目标点之前大 yaw 不转"（固件的云端注入要求 MOTION_ENABLE）。
            cmd.chassis_mode = mode
            if mode in (HOST_MODE_CRUISE, HOST_MODE_HOLD):
                spin_cfg = float(self.get_parameter('gimbal_spin_rate').value)
                if abs(spin_cfg) > 1e-3:
                    wz = (float(self.get_parameter('nav_yaw_sign').value)
                          * self._effective_spin())
                    cmd.wz_mdeg_s = int(round(wz * 180000.0 / math.pi))
                    cmd.chassis_status = CMD_VALID | CMD_MOTION_ENABLE | CMD_HOST_ONLY
                    self.pub.publish(cmd)
                    return
            cmd.chassis_status = CMD_VALID | CMD_HOST_ONLY
            self.pub.publish(cmd)
            return

        # 导航基准是 body（雷达/IMU，随云台转）；底盘只平移。
        # 先把 body 速度旋到“去掉云台 yaw”的方向，再按轮系安装偏角旋到底盘内部系：
        #   v_chassis = R(frame_yaw) * R(-gimbal_yaw) * v_body
        # 车体→底盘换算：
        #   模式 4（只平移）：固件不做旋转，这里连云台物理角一起补；
        #   模式 3（驻守/小陀螺）：固件 CHASSIS_VECTOR_SPIN 分支会按大 yaw 相对角
        #   把速度旋到轮系（Omni_chassis.c），这里只补轮系安装角，
        #   否则云台角会被扣两次。
        if mode == HOST_MODE_HOLD:
            # 阶段67 修正（2026-11-24，实车撞墙后推导）：HOLD 下固件 CHASSIS_VECTOR_SPIN
            # 已按大 yaw 相对角（= +joint，见 Omni_chassis.c:74/286-305）把速度旋到轮系，
            # 桥侧只该补**轮系安装角**；CRUISE 已跑通的等价常量是 cruise_frame_yaw(+90°)。
            # 旧值 frame_yaw(−135°) 是 11-12 标定，11-21 改 gimbal_yaw_sign=-1 后未同步，
            # 与 CRUISE 相差 225°，表现为边转边走时方向错、撞墙。
            yaw = float(self.get_parameter('cruise_frame_yaw').value)
        else:
            # 2026-11-21：bridge 的 gimbal_yaw_sign 改为 -1 后 /joint_states 的关节角
            # = 物理逆时针角（以前是负值）。fake_vel_transform 已经按 gimbal 世界 yaw
            # 把速度转过一次，这里必须用 +关节角，否则云台角被算两次（回放实测：
            # 旧 `-` 时方向误差中位 148°、随关节角漂移；改 + 后误差回到判据内）。
            yaw = (float(self.get_parameter('cruise_frame_yaw').value)
                   + self._gimbal_physical_yaw())
        c, s = math.cos(yaw), math.sin(yaw)
        vx_body = self.last_twist.linear.x
        vy_body = self.last_twist.linear.y
        # 速度环增益补偿（逐 tick 重读，现场可调）
        scale = float(self.get_parameter('speed_scale').value)
        vx = self._clamp(scale * (c * vx_body - s * vy_body), self.max_vx)
        vy = self._clamp(scale * (s * vx_body + c * vy_body), self.max_vy)

        # wz -> 大 yaw 角速度；收起态固件锁 yaw，这里直接不发
        if bool(self.get_parameter('allow_gimbal_yaw').value) and self.gimbal_lifted:
            wz = self._clamp(
                float(self.get_parameter('sign_wz').value)
                * float(self.get_parameter('wz_gain').value)
                * self.last_twist.angular.z,
                self.max_wz)
        else:
            wz = 0.0

        # 两种主机模式的大 yaw 都绕世界 yaw 恒速慢扫（对齐北极熊）：
        #   CRUISE(4)：底盘只平移；HOLD(3)：底盘小陀螺 + 小 yaw 扫描。
        # 路径自己的 wz 不下发；转速为 0 时才退回"对准目标点"。
        if mode in (HOST_MODE_CRUISE, HOST_MODE_HOLD):
            spin_cfg = float(self.get_parameter('gimbal_spin_rate').value)
            if abs(spin_cfg) > 1e-3:
                wz = (float(self.get_parameter('nav_yaw_sign').value)
                      * self._effective_spin())
            else:
                wz = self._yaw_track_wz()
        elif mode == HOST_MODE_TUNNEL:
            # 过洞：大 yaw 由固件锁在安全角，不下发角速度。
            wz = 0.0

        cmd.vx_mm_s = int(round(vx * 1000.0))
        cmd.vy_mm_s = int(round(vy * 1000.0))
        cmd.wz_mdeg_s = int(round(wz * 180000.0 / math.pi))
        cmd.chassis_mode = mode
        cmd.chassis_status = CMD_VALID | CMD_MOTION_ENABLE | CMD_HOST_ONLY
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToUnified()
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
