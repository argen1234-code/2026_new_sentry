#!/usr/bin/env python3
"""遥控器接管守卫：遥控上电即杀掉导航栈，之后不自动恢复（安全策略）。

- 监听 /usb_bridge/state 的 status：
    STATE_RC_PRESENT(0x04) 或 STATE_RC_OVERRIDE(0x20) 为真 → 遥控在场；
- 遥控在场（上升沿）：执行 stop_script（默认 tools/kill_nav_stack.sh）停掉整套导航栈；
- 遥控关闭后不恢复：需要人工重新起栈。

注意：杀栈后上位机链路断开；若此时遥控仍开着，固件由遥控接管；若之后遥控也关闭，
固件会进入零力，抬起的 roll 会失去保持——操作手需先收起 roll 或保持遥控在场。
"""
import subprocess

import rclpy
from rclpy.node import Node
from sentry_interfaces.msg import UsbBridgeState

RC_PRESENT = 0x0004
RC_OVERRIDE = 0x0020

DEFAULT_SCRIPT = '/home/gzu-printk/2026_new_sentry/ros_ws/tools/kill_nav_stack.sh'


class RcTakeoverGuard(Node):
    def __init__(self):
        super().__init__('rc_takeover_guard')
        self.stop_script = str(self.declare_parameter('stop_script', DEFAULT_SCRIPT).value)
        self.rc_active = False
        self.triggered = False
        self.create_subscription(UsbBridgeState, '/usb_bridge/state', self.on_bridge, 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'rc_takeover_guard: 遥控上线即停栈（脚本 {self.stop_script}）')

    def on_bridge(self, msg):
        status = int(msg.status)
        self.rc_active = bool(status & (RC_PRESENT | RC_OVERRIDE))

    def tick(self):
        if not self.rc_active or self.triggered:
            return
        self.triggered = True
        self.get_logger().error('检测到遥控接管：立即停止导航栈（不自动恢复）')
        try:
            subprocess.Popen(['bash', self.stop_script])
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'停栈脚本执行失败: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = RcTakeoverGuard()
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
