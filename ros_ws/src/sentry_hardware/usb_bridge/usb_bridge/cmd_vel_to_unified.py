#!/usr/bin/env python3
"""Convert /cmd_vel (Twist) into the STM32 UnifiedCmd message.

Motion is disabled by default. When enabled, the message carries
CMD_VALID | CMD_MOTION_ENABLE so the MCU will accept chassis velocities.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sentry_interfaces.msg import GimbalState, UnifiedCmd

from .protocol import (
    CMD_HOST_ONLY,
    CMD_MOTION_ENABLE,
    CMD_VALID,
    HOST_MODE_STOP,
    HOST_MODE_TRANSLATE,
)

# 兼容旧参数名的默认值（新固件使用 HOST_MODE_*）。
CHASSIS_MODE_NO_FOLLOW = 2
CHASSIS_MODE_STOP = 0


class CmdVelToUnified(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_unified')

        self.declare_parameter('enable_motion', False)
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
        # wz keeps its own sign (rotation axis is not affected by frame_yaw).
        self.declare_parameter('sign_wz', 1.0)
        # 2026-11-12 实测：重标定后的固件把自转类指令放大 1.6-2.2 倍（wz 0.3 -> 0.65 rad/s，
        # 1.2 -> 1.88 rad/s，雷达 yaw 与里程计陀螺互相印证）。这里按实测增益压回去，
        # 不烧固件。1/1.70 = 0.59；每 tick 重读，可 `ros2 param set` 现场改。
        self.declare_parameter('wz_gain', 1.0)
        # 导航基准 = body（雷达/IMU 系）。底盘系与 body 之间差一个云台 yaw：
        #   v_chassis = R(frame_yaw) * R(-gimbal_yaw) * v_body
        # gimbal_yaw = enc_yaw * gimbal_yaw_sign + gimbal_yaw_offset（实车标定项）。
        self.declare_parameter('gimbal_yaw_sign', 1.0)
        self.declare_parameter('gimbal_yaw_offset', 0.0)
        # wz 只在云台展开（roll 已抬）时下发给大 yaw；收起态固件会锁 yaw，发了也无效。
        self.declare_parameter('allow_gimbal_yaw', True)

        self.enable_motion = bool(self.get_parameter('enable_motion').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_wz = float(self.get_parameter('max_wz').value)
        self.chassis_mode = int(self.get_parameter('chassis_mode').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        rate = float(self.get_parameter('publish_rate').value)

        topic = str(self.get_parameter('cmd_vel_topic').value)
        self.pub = self.create_publisher(UnifiedCmd, '/unified_cmd', 10)
        self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        self.create_subscription(GimbalState, '/gimbal/state', self.on_gimbal_state, 10)

        self.gimbal_yaw_rad = 0.0
        self.gimbal_lifted = False
        self.last_twist = None
        self.last_twist_time = 0.0
        self.timer = self.create_timer(1.0 / max(1.0, rate), self.tick)

        self.get_logger().info(
            f'cmd_vel_to_unified: enable_motion={self.enable_motion} '
            f'topic={topic} limits=({self.max_vx},{self.max_vy},{self.max_wz}) '
            f'frame_yaw={self.get_parameter("frame_yaw").value:.4f} '
            f'sign_wz={self.get_parameter("sign_wz").value} '
            f'wz_gain={self.get_parameter("wz_gain").value} '
            f'rate={rate:.0f}Hz timeout={self.command_timeout:.2f}s')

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

    def on_gimbal_state(self, msg):
        # 编码器微度 -> rad；符号/零位为实车标定项
        raw = msg.enc_yaw_udeg / 1e6 * math.pi / 180.0
        self.gimbal_yaw_rad = (
            raw * float(self.get_parameter('gimbal_yaw_sign').value)
            + float(self.get_parameter('gimbal_yaw_offset').value))
        self.gimbal_lifted = bool(msg.lifted)

    def tick(self):
        cmd = UnifiedCmd()

        if not self._motion_enabled():
            cmd.chassis_mode = HOST_MODE_STOP
            cmd.chassis_status = 0
            self.pub.publish(cmd)
            return

        stale = self.last_twist is None or (
            time.monotonic() - self.last_twist_time) > self.command_timeout
        if stale:
            # No fresh /cmd_vel: stop, but keep publishing so the MCU does not
            # latch a timeout fault.
            cmd.chassis_mode = HOST_MODE_STOP
            cmd.chassis_status = 0
            self.pub.publish(cmd)
            return

        # 导航基准是 body（雷达/IMU，随云台转）；底盘只平移。
        # 先把 body 速度旋到“去掉云台 yaw”的方向，再按轮系安装偏角旋到底盘内部系：
        #   v_chassis = R(frame_yaw) * R(-gimbal_yaw) * v_body
        yaw = float(self.get_parameter('frame_yaw').value) - self.gimbal_yaw_rad
        c, s = math.cos(yaw), math.sin(yaw)
        vx_body = self.last_twist.linear.x
        vy_body = self.last_twist.linear.y
        vx = self._clamp(c * vx_body - s * vy_body, self.max_vx)
        vy = self._clamp(s * vx_body + c * vy_body, self.max_vy)

        # wz -> 大 yaw 角速度；收起态固件锁 yaw，这里直接不发
        if bool(self.get_parameter('allow_gimbal_yaw').value) and self.gimbal_lifted:
            wz = self._clamp(
                float(self.get_parameter('sign_wz').value)
                * float(self.get_parameter('wz_gain').value)
                * self.last_twist.angular.z,
                self.max_wz)
        else:
            wz = 0.0

        cmd.vx_mm_s = int(round(vx * 1000.0))
        cmd.vy_mm_s = int(round(vy * 1000.0))
        cmd.wz_mdeg_s = int(round(wz * 180000.0 / math.pi))
        cmd.chassis_mode = HOST_MODE_TRANSLATE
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
