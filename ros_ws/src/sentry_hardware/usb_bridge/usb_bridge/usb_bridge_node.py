#!/usr/bin/env python3
"""Jetson <-> STM32 USB CDC bridge node.

TX: HOST_HEARTBEAT at 10 Hz and UNIFIED_CMD at 50 Hz (zero-safe when stale).
RX: MCU_STATE at 50 Hz -> /usb_bridge/state, MCU_HEARTBEAT for link detection.

The STM32 enumerates as USB CDC with VID:PID 0483:5740. The node auto-detects
that port so it never opens the DAPLink or the LiDAR serial port by mistake.
"""

import copy
import time

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from sentry_interfaces.msg import ChassisState, GimbalState, UnifiedCmd, UsbBridgeState
from tf2_ros import TransformBroadcaster

import serial
from serial.tools import list_ports

from .protocol import (
    FrameParser,
    ID_GIMBAL_STATE,
    ID_ROLL_DEBUG,
    ID_IMU_STATE,
    ID_MCU_HEARTBEAT,
    ID_MCU_STATE,
    ID_ODOM_STATE,
    ID_WHEEL_STATE,
    STATE_HOST_ONLINE,
    STATE_RC_ONLINE,
    STATE_RC_OVERRIDE,
    STATE_STOWED,
    ZeroUnifiedCmd,
    decode_gimbal_state,
    decode_roll_debug,
    decode_imu_state,
    decode_mcu_state,
    decode_odom_state,
    decode_wheel_state,
    encode_host_hello,
    encode_host_heartbeat,
    encode_unified_cmd,
)

STM32_VID = 0x0483
STM32_PID = 0x5740

# MCU 0x83 array order, verified 2026-11-22 against lab1121_nav_1542
# (TF odom->base_footprint velocity vs URDF wheel rolling directions):
#   idx0 -> back_right, idx1 -> front_right, idx2 -> front_left, idx3 -> back_left
# agreement 0.92-0.96 for all four with signs +1 (the old [BR,FL,BL,FR]/[-1,1,1,-1]
# put three wheels on the wrong names -> RViz wheels rolled backwards).
WHEEL_JOINTS = [
    'wheel_back_right_joint',
    'wheel_front_right_joint',
    'wheel_front_left_joint',
    'wheel_back_left_joint',
]
WHEEL_JOINT_SIGNS = [1.0, 1.0, 1.0, 1.0]

# 云台关节（与 URDF 同名）：实车角度来自 0x86/0x87，零位与符号可标定。
GIMBAL_JOINTS = [
    'gimbal_big_yaw_joint',
    'link_pitch_joint',
    'link_roll_joint',
    'link_small_yaw_joint',
]
WHEEL_RADIUS_M = 0.075          # must match firmware Wheel_Radius (formal chassis)
WHEEL_POSITION_WRAP_RAD = 25.0
# 0x83 的 position 是电机轴单圈角（0..2π/8192 旋变），不是轮子角度。
# M3508 减速比由固件 MPS_to_RPM=2445.72 反推：gear = 2445.72*2π*0.075/60 = 19.2032。
# 轮关节角 = 电机角 / gear；否则 RViz 里轮子会快 19.2 倍。
GEAR_RATIO = 19.2032


class UsbBridge(Node):
    def __init__(self):
        super().__init__('usb_bridge')

        self.declare_parameter('port', 'auto')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('enabled', True)
        self.declare_parameter('command_timeout', 0.4)
        self.declare_parameter('tx_period', 0.02)
        self.declare_parameter('poll_period', 0.005)
        self.declare_parameter('link_timeout', 1.0)
        self.declare_parameter('wheel_radius', WHEEL_RADIUS_M)
        self.declare_parameter('wheel_position_wrap_rad', WHEEL_POSITION_WRAP_RAD)
        self.declare_parameter('wheel_joint_signs', WHEEL_JOINT_SIGNS)
        self.declare_parameter('wheel_gear_ratio', GEAR_RATIO)
        # 外置里程计（0x85）：车体系相对 base_footprint 的航向，与
        # cmd_vel_to_unified.frame_yaw 同源；标定前先沿用该值。
        self.declare_parameter('wheel_odom_frame_yaw_deg', -135.0)
        self.declare_parameter('wheel_odom_scale', 1.0)
        self.declare_parameter('wheel_odom_yaw_scale', 1.0)
        self.declare_parameter('wheel_odom_publish_tf', False)
        self.declare_parameter('odom_wheel_frame', 'odom_wheel')
        self.declare_parameter('odom_base_frame', 'base_footprint')
        # 云台关节 TF 绑定
        self.declare_parameter('publish_gimbal_joints', True)
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('gimbal_yaw_sign', 1.0)
        self.declare_parameter('gimbal_yaw_offset', 0.0)
        self.declare_parameter('gimbal_pitch_sign', 1.0)
        self.declare_parameter('gimbal_pitch_offset', 0.0)
        self.declare_parameter('gimbal_roll_sign', 1.0)
        self.declare_parameter('gimbal_roll_offset', 0.0)
        # 干跑：只把底盘平移量清零（云台 wz、模式、状态照常下发）。
        # 用于"整车跑、云端转、底盘不动"的录包验证；/unified_cmd 里仍是完整指令。
        self.declare_parameter('dry_run', False)

        self.port_param = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.enabled = bool(self.get_parameter('enabled').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        self.tx_period = float(self.get_parameter('tx_period').value)
        self.poll_period = float(self.get_parameter('poll_period').value)
        self.link_timeout = float(self.get_parameter('link_timeout').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_position_wrap = float(
            self.get_parameter('wheel_position_wrap_rad').value)
        self.wheel_signs = [float(v) for v in
                            self.get_parameter('wheel_joint_signs').value]
        self.odom_frame_yaw = math.radians(
            float(self.get_parameter('wheel_odom_frame_yaw_deg').value))
        self.odom_scale = float(self.get_parameter('wheel_odom_scale').value)
        self.odom_yaw_scale = float(
            self.get_parameter('wheel_odom_yaw_scale').value)
        self.odom_publish_tf = bool(
            self.get_parameter('wheel_odom_publish_tf').value)
        self.odom_parent_frame = str(
            self.get_parameter('odom_wheel_frame').value)
        self.odom_child_frame = str(
            self.get_parameter('odom_base_frame').value)

        self.ser = None
        self.port_name = None
        self.parser = FrameParser()
        self.seq = 0
        self.last_open_attempt = 0.0
        self.last_heartbeat = 0.0
        self.last_hello = 0.0
        self.last_cmd = None
        self.last_cmd_time = 0.0
        self.last_rx_time = 0.0
        self.link_online = False
        self.rx_frames = 0
        self.unknown_frames = 0
        self.tx_frames = 0
        self.tx_errors = 0

        # Dynamic state and per-wheel position unwrapping.
        self.wheel_state = None
        self.imu_state = None
        self.odom_state = None
        self.last_wheel_seq = None
        self.last_imu_seq = None
        self.last_odom_seq = None
        self.wheel_seq_gaps = 0
        self.imu_seq_gaps = 0
        self.odom_seq_gaps = 0
        # 模块 yaw 是上电绝对角，软件侧取首帧偏移；XY 原点由固件负责。
        self.odom_yaw0 = None
        self.wheel_last_raw = [None] * 4
        self.wheel_unwrapped = [0.0] * 4

        self.state_pub = self.create_publisher(UsbBridgeState, '/usb_bridge/state', 10)
        self.chassis_pub = self.create_publisher(ChassisState, '/chassis/state', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.gimbal_pub = self.create_publisher(GimbalState, '/gimbal/state', 10)
        self.roll_debug_pub = self.create_publisher(Float64MultiArray, '/gimbal/roll_debug', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.odom_publish_tf else None
        self.joint_pub = self.create_publisher(
            JointState, str(self.get_parameter('joint_states_topic').value), 10)
        self.create_timer(0.02, self._publish_joint_states)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        # 最近一帧 0x81 的链路/接管/收起位，供诊断与 /gimbal/state 合并使用
        self.last_mcu_status = 0
        self.gimbal_state = None
        self.gimbal_yaw_joint_raw = None
        # 大 yaw 编码器是单圈 ±π，工作零位离分支割点只有 ~9°：不解缠的话
        # /joint_states 会在 -0.08 ↔ 6.21 rad 之间整跳 2π（probe_2251 实测抖动根因）。
        self.gimbal_yaw_last_raw = None
        self.gimbal_yaw_unwrapped = 0.0
        self.gimbal_pitch_joint_raw = None
        self.gimbal_roll_joint_raw = None
        self.last_wheel_state = None
        self.create_subscription(UnifiedCmd, '/unified_cmd', self.on_unified_cmd, 10)

        self.create_timer(self.poll_period, self.poll_rx)
        self.create_timer(self.tx_period, self.tick_tx)
        self.create_timer(1.0, self.report)

        if not self.enabled:
            self.get_logger().warn('USB bridge disabled (enabled:=false), monitor only')

    # ------------------------------------------------------------------
    # Port handling
    # ------------------------------------------------------------------
    def _detect_port(self):
        if self.port_param and self.port_param.lower() != 'auto':
            return self.port_param

        fallback = None
        for candidate in list_ports.comports():
            if candidate.vid == STM32_VID and candidate.pid == STM32_PID:
                return candidate.device
            if candidate.description and 'Printk DM 02' in candidate.description:
                fallback = candidate.device
        return fallback

    def _open(self):
        if not self.enabled:
            return False

        now = time.monotonic()
        if now - self.last_open_attempt < 1.0:
            return False
        self.last_open_attempt = now

        device = self._detect_port()
        if not device:
            self.get_logger().warn(
                'STM32 USB CDC not found (VID:PID 0483:5740); retrying',
                throttle_duration_sec=5.0)
            return False

        try:
            self.ser = serial.Serial(
                device,
                self.baud,
                timeout=0,
                write_timeout=0.05,
                exclusive=False,
            )
            self.ser.dtr = True
            self.ser.reset_input_buffer()
            self.port_name = device
            self.last_rx_time = 0.0
            self.link_online = False
            self.get_logger().info(f'STM32 USB CDC connected: {device}')
            return True
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Cannot open STM32 USB CDC {device}: {exc}',
                                    throttle_duration_sec=5.0)
            self.ser = None
            return False

    def _close(self, reason=''):
        if self.ser is not None:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None
        self.port_name = None
        self.link_online = False
        if reason:
            self.get_logger().warn(f'USB bridge disconnected: {reason}')

    def _write(self, frame):
        if self.ser is None:
            return False
        try:
            self.ser.write(frame)
            self.tx_frames += 1
            return True
        except (serial.SerialException, OSError) as exc:
            self.tx_errors += 1
            self._close(f'write failed: {exc}')
            return False

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------
    def on_unified_cmd(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = time.monotonic()

    # ------------------------------------------------------------------
    # RX / TX timers
    # ------------------------------------------------------------------
    def poll_rx(self):
        if self.ser is None:
            self._open()
            return

        try:
            waiting = self.ser.in_waiting
            data = self.ser.read(waiting) if waiting else b''
        except (serial.SerialException, OSError) as exc:
            self._close(f'read failed: {exc}')
            return

        if not data:
            return

        now = time.monotonic()
        self.last_rx_time = now
        self.link_online = True

        for frame in self.parser.feed(data):
            if frame.msg_id == ID_MCU_STATE:
                self.rx_frames += 1
                try:
                    state = decode_mcu_state(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad MCU state frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self.publish_state(state)
            elif frame.msg_id == ID_WHEEL_STATE:
                self.rx_frames += 1
                try:
                    state = decode_wheel_state(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad wheel state frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self._track_seq(frame.seq, 'last_wheel_seq', 'wheel_seq_gaps')
                self.wheel_state = state
                self.publish_wheel_state(frame.seq, state)
            elif frame.msg_id == ID_IMU_STATE:
                self.rx_frames += 1
                try:
                    state = decode_imu_state(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad IMU state frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self._track_seq(frame.seq, 'last_imu_seq', 'imu_seq_gaps')
                self.imu_state = state
                self.publish_imu_state(state)
            elif frame.msg_id == ID_ODOM_STATE:
                self.rx_frames += 1
                try:
                    state = decode_odom_state(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad odom state frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self._track_seq(frame.seq, 'last_odom_seq', 'odom_seq_gaps')
                self.odom_state = state
                self.publish_odom_state(state)
            elif frame.msg_id == ID_GIMBAL_STATE:
                self.rx_frames += 1
                try:
                    state = decode_gimbal_state(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad gimbal state frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self.gimbal_state = state
                self.gimbal_yaw_joint_raw = math.radians(
                    float(state['enc_yaw_udeg']) / 1e6)
                self.gimbal_pitch_joint_raw = math.radians(
                    float(state['pitch_udeg']) / 1e6)
                self.publish_gimbal_state(state)
            elif frame.msg_id == ID_ROLL_DEBUG:
                self.rx_frames += 1
                try:
                    state = decode_roll_debug(frame.payload)
                except ValueError as exc:
                    self.get_logger().warn(f'Bad roll debug frame: {exc}',
                                           throttle_duration_sec=2.0)
                    continue
                self.gimbal_roll_joint_raw = math.radians(
                    float(state['roll_pos_udeg']) / 1e6)
                msg = Float64MultiArray()
                msg.data = [
                    float(state['mcu_ts_ms']),
                    float(state['roll_pos_udeg']),
                    float(state['roll_set_udeg']),
                    float(state['roll_vel_mdeg_s']),
                    float(state['roll_tor_mnm']),
                    float(state['yaw_pos_udeg']),
                    float(state['flags']),
                    float(state['motor_state']),
                    float(state['motor_mode']),
                ]
                self.roll_debug_pub.publish(msg)
            elif frame.msg_id == ID_MCU_HEARTBEAT:
                self.rx_frames += 1
            else:
                self.unknown_frames += 1

    def _track_seq(self, seq, last_attr, gap_attr):
        last = getattr(self, last_attr)
        if last is not None:
            delta = (seq - last) & 0xFF
            if delta != 1:
                setattr(self, gap_attr, getattr(self, gap_attr) + 1)
        setattr(self, last_attr, seq)

    def tick_tx(self):
        if not self.enabled:
            return
        if self.ser is None:
            return

        now = time.monotonic()

        # 版本握手：固件收到 HostHello 后才允许 MOTION_ENABLE（版本不符则拒绝运动）
        if now - self.last_hello >= 1.0:
            self.last_hello = now
            self._write(encode_host_hello(self._next_seq()))

        if now - self.last_heartbeat >= 0.1:
            self.last_heartbeat = now
            self._write(encode_host_heartbeat(self._next_seq(), mode=3, flags=0))

        if self.last_cmd is not None and (now - self.last_cmd_time) <= self.command_timeout:
            command = self.last_cmd
        else:
            command = ZeroUnifiedCmd()

        if bool(self.get_parameter('dry_run').value):
            # 干跑：底盘平移清零，云台 wz / 模式 / 状态位保持原样。
            # /unified_cmd 话题（录包看到的）仍是完整指令，只有发往 MCU 的这份被清。
            command = copy.copy(command)
            command.vx_mm_s = 0
            command.vy_mm_s = 0

        frame = encode_unified_cmd(
            self._next_seq(), command,
            host_ts_ns=self.get_clock().now().nanoseconds)
        self._write(frame)

    def _next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    # ------------------------------------------------------------------
    # State publishing / diagnostics
    # ------------------------------------------------------------------
    def publish_gimbal_state(self, state):
        msg = GimbalState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gimbal_big_yaw'
        msg.mcu_ts_ms = state['mcu_ts_ms']
        msg.enc_yaw_udeg = state['enc_yaw_udeg']
        msg.yaw_rate_mdeg_s = state['yaw_rate_mdeg_s']
        msg.pitch_udeg = state['pitch_udeg']
        msg.mode = state['mode']
        msg.flags = state['flags']
        msg.lifted = state['lifted']
        msg.host_active = state['host_active']
        self.gimbal_pub.publish(msg)

    def publish_state(self, state):
        self.last_mcu_status = int(state.get('status', 0))
        msg = UsbBridgeState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'stm32'
        msg.mcu_ts_ms = state['mcu_ts_ms']
        msg.imu_roll = state['imu_roll']
        msg.imu_pitch = state['imu_pitch']
        msg.imu_yaw = state['imu_yaw']
        msg.gimbal_yaw = state['gimbal_yaw']
        msg.gimbal_pitch = state['gimbal_pitch']
        msg.vx = state['vx']
        msg.vy = state['vy']
        msg.wz = state['wz']
        msg.mode = state['mode']
        msg.status = state['status']
        msg.error_flags = state['error_flags']
        msg.link_online = self.link_online
        msg.rx_frames = self.rx_frames
        msg.crc_errors = self.parser.errors
        self.state_pub.publish(msg)

    def _unwrap_wheel(self, index, raw):
        last = self.wheel_last_raw[index]
        if last is None or self.wheel_position_wrap <= 0.0:
            self.wheel_last_raw[index] = raw
            self.wheel_unwrapped[index] = raw
            return raw

        delta = raw - last
        half = self.wheel_position_wrap * 0.5
        if delta > half:
            delta -= self.wheel_position_wrap
        elif delta < -half:
            delta += self.wheel_position_wrap

        self.wheel_unwrapped[index] += delta
        self.wheel_last_raw[index] = raw
        return self.wheel_unwrapped[index]

    def _unwrap_gimbal_yaw(self, raw):
        """大 yaw 按增量解缠（wrap=2π），发布连续角。

        编码器单圈 ±π，工作零位 raw≈-3.065 离 -π 只有 0.08 rad，任何小抖动都会让
        `raw + offset` 在 -0.077 与 6.206 之间跳 2π；下游（自动摆 yaw）会把这当成
        一次 360° 旋转，目标误差每 tick 翻符号 → 原地抖。解缠后 /joint_states 连续，
        URDF 该关节是 continuous，不受影响。
        """
        last = self.gimbal_yaw_last_raw
        if last is None:
            self.gimbal_yaw_last_raw = raw
            self.gimbal_yaw_unwrapped = raw
            return raw

        delta = raw - last
        if delta > math.pi:
            delta -= 2.0 * math.pi
        elif delta < -math.pi:
            delta += 2.0 * math.pi

        self.gimbal_yaw_unwrapped += delta
        self.gimbal_yaw_last_raw = raw
        return self.gimbal_yaw_unwrapped

    def publish_wheel_state(self, seq, state):
        now = self.get_clock().now().to_msg()

        msg = ChassisState()
        msg.header.stamp = now
        msg.header.frame_id = 'base_link'
        msg.seq = seq
        msg.mcu_ts_ms = state['mcu_ts_ms']
        msg.online_mask = state['online_mask']
        msg.mode = state['mode']
        msg.chassis_status = state['chassis_status']
        msg.fault_flags = state['fault_flags']
        msg.speed_mps = state['speed_mps']
        msg.position_rad = state['position_rad']
        # 0x83 的原力矩字段现回传电机电流（mA）；torque_nm 保留但不再由固件填。
        msg.torque_nm = [0.0, 0.0, 0.0, 0.0]
        msg.current_a = [float(v) / 1000.0 for v in state['current_ma']]
        msg.temp_mos_c = state['temp_mos_c']
        msg.temp_motor_c = state['temp_motor_c']
        self.chassis_pub.publish(msg)

        self.last_wheel_state = state

    def _publish_joint_states(self):
        """50 Hz：轮速（若有 0x83）+ 云台实车角度（0x86/0x87）。"""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = []
        js.position = []
        js.velocity = []

        # 四个轮关节必须每帧都发：没有 0x83 轮速时发 0，否则 robot_state_publisher
        # 不会发布这些坐标帧，RViz 会把轮子都画在原点（看起来像叠在一起）。
        st = self.last_wheel_state
        gear = float(self.get_parameter('wheel_gear_ratio').value) or 1.0
        for i, sign in enumerate(self.wheel_signs):
            if st is not None:
                unwrapped = self._unwrap_wheel(i, st['position_rad'][i])
                js.name.append(WHEEL_JOINTS[i])
                js.position.append(sign * unwrapped / gear)
                js.velocity.append(sign * st['speed_mps'][i] / self.wheel_radius)
            else:
                js.name.append(WHEEL_JOINTS[i])
                js.position.append(0.0)
                js.velocity.append(0.0)

        if bool(self.get_parameter('publish_gimbal_joints').value):
            # 大 yaw 必须是解缠后的连续角，否则跨 ±π 时整跳 2π
            yaw_raw = (None if self.gimbal_yaw_joint_raw is None
                       else self._unwrap_gimbal_yaw(self.gimbal_yaw_joint_raw))
            gimbal = (
                ('gimbal_big_yaw_joint', yaw_raw,
                 float(self.get_parameter('gimbal_yaw_sign').value),
                 float(self.get_parameter('gimbal_yaw_offset').value)),
                ('link_pitch_joint', self.gimbal_pitch_joint_raw,
                 float(self.get_parameter('gimbal_pitch_sign').value),
                 float(self.get_parameter('gimbal_pitch_offset').value)),
                ('link_roll_joint', self.gimbal_roll_joint_raw,
                 float(self.get_parameter('gimbal_roll_sign').value),
                 float(self.get_parameter('gimbal_roll_offset').value)),
                ('link_small_yaw_joint', 0.0, 1.0, 0.0),
            )
            for name, raw, sign, offset in gimbal:
                js.name.append(name)
                js.position.append(0.0 if raw is None else sign * raw + offset)
                js.velocity.append(0.0)

        if js.name:
            self.joint_pub.publish(js)

    def publish_imu_state(self, state):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        if state['valid_mask'] & 0x02:
            q = state['quat_wxyz']
            msg.orientation.w = q[0]
            msg.orientation.x = q[1]
            msg.orientation.y = q[2]
            msg.orientation.z = q[3]
        else:
            msg.orientation.w = 1.0
            msg.orientation_covariance[0] = -1.0

        if state['valid_mask'] & 0x01:
            msg.angular_velocity.x = state['gyro'][0]
            msg.angular_velocity.y = state['gyro'][1]
            msg.angular_velocity.z = state['gyro'][2]
            msg.linear_acceleration.x = state['accel'][0]
            msg.linear_acceleration.y = state['accel'][1]
            msg.linear_acceleration.z = state['accel'][2]
        else:
            msg.angular_velocity_covariance[0] = -1.0
            msg.linear_acceleration_covariance[0] = -1.0

        self.imu_pub.publish(msg)

    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def publish_odom_state(self, state):
        if not state['valid']:
            # 模块断线：不发布陈旧位姿，避免污染 TF / Nav2。
            return

        # 模块 yaw 是上电绝对角，取首帧偏移；XY 原点由固件清零 + 首帧负责。
        if self.odom_yaw0 is None:
            self.odom_yaw0 = state['yaw_rad']

        # 车体系 -> base_footprint：v_base = R(-theta) * v_chassis，
        # theta = wheel_odom_frame_yaw_deg（与 cmd_vel_to_unified.frame_yaw 同源）。
        theta = self.odom_frame_yaw
        c = math.cos(-theta)
        s = math.sin(-theta)
        x = (c * state['x_m'] - s * state['y_m']) * self.odom_scale
        y = (s * state['x_m'] + c * state['y_m']) * self.odom_scale
        # 航向偏移在两端同时出现，锚定到 t0 后自然抵消，不再减 theta。
        yaw = self._wrap_angle(
            (state['yaw_rad'] - self.odom_yaw0) * self.odom_yaw_scale)
        vx = c * state['vx_mps'] - s * state['vy_mps']
        vy = s * state['vx_mps'] + c * state['vy_mps']

        stamp = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_parent_frame
        msg.child_frame_id = self.odom_child_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(0.5 * yaw)
        msg.pose.pose.orientation.w = math.cos(0.5 * yaw)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = self.odom_yaw_scale * state['gyro_rad_s']
        # 占位协方差，尚未标定。
        msg.pose.covariance[0] = 1e-2
        msg.pose.covariance[7] = 1e-2
        msg.pose.covariance[35] = 1e-2
        msg.twist.covariance[0] = 1e-2
        msg.twist.covariance[7] = 1e-2
        msg.twist.covariance[35] = 1e-2
        self.odom_pub.publish(msg)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_parent_frame
            tf.child_frame_id = self.odom_child_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation.z = msg.pose.pose.orientation.z
            tf.transform.rotation.w = msg.pose.pose.orientation.w
            self.tf_broadcaster.sendTransform(tf)

    def publish_diagnostics(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.name = 'usb_bridge: STM32 link'
        status.hardware_id = 'stm32'
        if self.ser is None:
            status.level = DiagnosticStatus.ERROR
            status.message = 'serial port not open'
        elif not self.link_online:
            status.level = DiagnosticStatus.WARN
            status.message = 'link timeout'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'ok'

        values = {
            'port': self.port_name or '',
            'link_online': str(self.link_online),
            'rx_frames': str(self.rx_frames),
            'tx_frames': str(self.tx_frames),
            'tx_errors': str(self.tx_errors),
            'parser_errors': str(self.parser.errors),
            'unknown_frames': str(self.unknown_frames),
            'wheel_seq_gaps': str(self.wheel_seq_gaps),
            'imu_seq_gaps': str(self.imu_seq_gaps),
            'odom_seq_gaps': str(self.odom_seq_gaps),
        }
        if self.odom_state is not None:
            values['odom_valid'] = str(self.odom_state['valid'])
            values['odom_age_ms'] = str(self.odom_state['age_ms'])
        if self.wheel_state is not None:
            values['online_mask'] = str(self.wheel_state['online_mask'])
            values['fault_flags'] = str(self.wheel_state['fault_flags'])
        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]
        arr.status.append(status)
        self.diag_pub.publish(arr)

    def publish_offline_state(self):
        msg = UsbBridgeState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'stm32'
        msg.link_online = False
        msg.rx_frames = self.rx_frames
        msg.crc_errors = self.parser.errors
        self.state_pub.publish(msg)

    def report(self):
        now = time.monotonic()
        if self.link_online and (now - self.last_rx_time) > self.link_timeout:
            self.link_online = False
            self.get_logger().warn('STM32 USB link timeout')
            self.publish_offline_state()

        if self.ser is None:
            self.publish_offline_state()
            self.publish_diagnostics()
            return

        self.publish_diagnostics()
        self.get_logger().info(
            f'port={self.port_name} link={self.link_online} '
            f'rx={self.rx_frames} tx={self.tx_frames} '
            f'parser_errors={self.parser.errors} tx_errors={self.tx_errors}')

    def shutdown(self):
        if self.ser is not None and self.enabled:
            for _ in range(3):
                self._write(encode_unified_cmd(
                    self._next_seq(), ZeroUnifiedCmd(),
                    host_ts_ns=self.get_clock().now().nanoseconds))
                time.sleep(0.02)
        self._close()


def main(args=None):
    rclpy.init(args=args)
    node = UsbBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
