#!/usr/bin/env python3
"""定位安全监督：定位状态异常持续超过阈值时，取消导航目标让车停下。

对齐东北大学 TDT 的原则：定位失败要可检测、输出要有界。
- 订阅 /diagnostics 里 small_gicp 的 localization/gicp 状态；
- 状态为 OBS_WEAK（观测覆盖不足）或 DEGRADED（配准冻结）持续 > hold_s 秒，
  调用 navigate_to_pose 的 cancel_goal 服务取消所有目标；
- 恢复 NORMAL 后不自动重发目标，由操作手/上层决定。
"""
import rclpy
from action_msgs.srv import CancelGoal
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from unique_identifier_msgs.msg import UUID


class LocalizationSupervisor(Node):
    def __init__(self):
        super().__init__('localization_supervisor')
        self.hold_s = float(self.declare_parameter('hold_s', 2.0).value)
        self.watch_names = list(
            self.declare_parameter(
                'watch_names', ['localization/gicp', 'localization/fusion']).value)
        self.abnormal_states = list(self.declare_parameter(
            'abnormal_states', ['OBS_WEAK', 'DEGRADED', 'INITIALIZING', 'SUSPECT',
                                'LOST', 'RESETTING']).value)
        # 融合输入异常：短时 LIO/wheel gap 只是告警并保持，不立即取消导航；
        # 持续 LIO_STALE / WHEEL_LOST 才按 hold_s 取消目标。
        self.fusion_abnormal_states = list(self.declare_parameter(
            'fusion_abnormal_states', ['LIO_STALE', 'WHEEL_LOST']).value)
        self.cancel_service = str(
            self.declare_parameter(
                'cancel_service', '/navigate_to_pose/_action/cancel_goal').value)
        self.enabled = bool(self.declare_parameter('enabled', True).value)
        self.diagnostic_timeout_s = float(
            self.declare_parameter('diagnostic_timeout_s', 0.0).value)
        self.cancel_retry_s = float(self.declare_parameter('cancel_retry_s', 1.0).value)
        if self.diagnostic_timeout_s < 0 or self.cancel_retry_s <= 0:
            raise ValueError('diagnostic_timeout_s must be nonnegative and cancel_retry_s positive')

        self.state = 'NORMAL'
        self.component_states = {}
        self.last_warn_state = None
        self.last_diagnostic_at = self.get_clock().now().nanoseconds / 1e9
        self.abnormal_since = None
        self.cancelled = False
        self.cancel_sent_at = None
        self.cancel_future = None

        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10)
        self.cancel_cli = self.create_client(CancelGoal, self.cancel_service)
        self.create_timer(0.2, self.check)
        self.get_logger().info(
            f'localization_supervisor 启动：hold={self.hold_s:.1f}s, '
            f'abnormal={self.abnormal_states}')

    def on_diagnostics(self, msg: DiagnosticArray):
        for status in msg.status:
            if status.name in self.watch_names:
                kv = {item.key: item.value for item in status.values}
                st = kv.get('state', status.message.split(' (', 1)[0].strip())
                self.component_states[status.name] = st
                self.last_diagnostic_at = self.get_clock().now().nanoseconds / 1e9
                if status.name == 'localization/fusion' and st not in (
                        'NORMAL', 'LIO_STALE', 'WHEEL_LOST'):
                    if st != self.last_warn_state:
                        self.last_warn_state = st
                        self.get_logger().warn(
                            f'融合状态 {st}（保持相对运动，暂不取消导航）')

    def cancel_all_goals(self, now, state):
        self.cancel_sent_at = now
        if not self.cancel_cli.service_is_ready():
            self.get_logger().warn('cancel_goal 服务未就绪，将重试')
            return
        req = CancelGoal.Request()
        req.goal_info.goal_id = UUID(uuid=[0] * 16)
        req.goal_info.stamp.sec = 0
        req.goal_info.stamp.nanosec = 0
        future = self.cancel_cli.call_async(req)
        self.cancel_future = future
        future.add_done_callback(lambda result: self.on_cancel_result(result, state))

    def on_cancel_result(self, future, state):
        if future is not self.cancel_future:
            return
        self.cancel_future = None
        try:
            code = future.result().return_code
        except Exception as error:
            self.get_logger().warn(f'cancel_goal 调用失败，将重试：{error}')
            return
        self.cancelled = code == CancelGoal.Response.ERROR_NONE
        if self.cancelled:
            self.get_logger().error(f'定位状态 {state}，导航已确认取消请求')
        else:
            self.get_logger().warn(f'cancel_goal 返回 {code}，将重试')

    def discard_cancel_request(self):
        if self.cancel_future is not None:
            self.cancel_cli.remove_pending_request(self.cancel_future)
            self.cancel_future = None

    def check(self):
        if not self.enabled:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now < self.last_diagnostic_at:
            self.last_diagnostic_at = now
            self.abnormal_since = self.cancel_sent_at = None
            self.cancelled = False
            self.discard_cancel_request()
        stale = (self.diagnostic_timeout_s > 0 and
                 now - self.last_diagnostic_at >= self.diagnostic_timeout_s)
        gicp_state = self.component_states.get('localization/gicp', 'NORMAL')
        fusion_state = self.component_states.get('localization/fusion', 'NORMAL')
        if stale:
            state = 'DIAGNOSTICS_STALE'
        elif gicp_state in self.abnormal_states:
            state = gicp_state
        elif fusion_state in self.fusion_abnormal_states:
            state = fusion_state
        else:
            state = 'NORMAL'
        self.state = state
        abnormal = state != 'NORMAL'
        if abnormal:
            if self.abnormal_since is None:
                self.abnormal_since = now
                self.get_logger().warn(f'定位进入异常状态 {state}，开始计时')
            if (not self.cancelled and now - self.abnormal_since >= self.hold_s and
                    (self.cancel_sent_at is None or now - self.cancel_sent_at >= self.cancel_retry_s)):
                self.discard_cancel_request()
                self.cancel_all_goals(now, state)
        else:
            if self.abnormal_since is not None:
                self.get_logger().info('定位恢复 NORMAL')
            self.abnormal_since = self.cancel_sent_at = None
            self.cancelled = False
            self.discard_cancel_request()


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
