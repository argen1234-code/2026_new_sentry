#!/usr/bin/env python3
"""Send one NavigateToPose goal with resend protection.

    python3 tools/nav_tune/send_goal.py X Y [--timeout 120] [--retries 1] [--retry-abort 1]

为什么不用 `ros2 action send_goal | tail`：2026-11-23 实测 bt_navigator 会报
`Failed to send goal response (timeout)`，目标根本没进 BT，脚本却以为已经发出，
整轮数据作废（pitfalls #55）。这里用 rclpy 客户端自己等响应：
- goal 响应超时（服务端没接住）→ 记为"未送达"，可安全重发（服务端日志无
  "Received a goal"，不会产生重复目标）；
- goal 已被接受但结果超时 → **不重发**（避免重复执行），返回失败；
- 结果 ABORTED（6）→ **安全重试**（目标已结束，不产生重复；2026-11-23 的典型原因是
  车体位姿处的幽灵致命格让规划器拒绝，体素层一般数秒内衰退）。CANCELED(5) 不重试
  （可能是被别的目标抢占）。
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose

SEND_TIMEOUT = 3.0    # 等 goal 响应（正常 <1 s；丢了就立即重发，实测可省 ~8 s）
RETRY_WAIT = 3.0      # 未送达时，重发前等待
ABORT_WAIT = 6.0      # ABORTED 后，重试前等待（让幽灵格/规划状态恢复）


def status_name(code):
    return {
        -1: "UNKNOWN", 0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING",
        3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED",
    }.get(code, str(code))


def send_and_wait(node, client, goal, args):
    """One attempt. Returns (delivered, code) with code None while undelivered."""
    attempt = 0
    goal_handle = None
    while attempt <= args.retries and goal_handle is None:
        attempt += 1
        print(f"[send] attempt {attempt}: ({args.x:.3f}, {args.y:.3f})", flush=True)
        send_future = client.send_goal_async(
            goal, feedback_callback=lambda fb: print(
                f"  fb dist={fb.feedback.distance_remaining:.2f}", flush=True))
        deadline = time.time() + SEND_TIMEOUT
        while time.time() < deadline and not send_future.done():
            rclpy.spin_once(node, timeout_sec=0.1)
        if send_future.done() and send_future.result() is not None:
            gh = send_future.result()
            if gh.accepted:
                goal_handle = gh
                print("[send] goal accepted", flush=True)
                break
            print("[send] goal REJECTED by server", flush=True)
        else:
            print("[send] no goal response (server timeout) -> NOT delivered", flush=True)
        if attempt <= args.retries:
            time.sleep(RETRY_WAIT)

    if goal_handle is None:
        return False, None

    result_future = goal_handle.get_result_async()
    deadline = time.time() + args.timeout
    while time.time() < deadline and not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
    if not result_future.done():
        print("TIMEOUT waiting result (goal active, WILL NOT resend)", flush=True)
        return True, "active"
    return True, result_future.result().status


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("--frame", default="map")
    # 终点朝向（rad）。默认 0（兼容旧调用）。打分项 i16 以 /goal_pose 的朝向为准，
    # 若目标点落在走廊里而朝向给 0，i16 会把「走廊方向 vs 0」的差算成误差（2026-11-24）。
    ap.add_argument("--yaw", type=float, default=0.0, help="goal orientation yaw (rad)")
    ap.add_argument("--timeout", type=float, default=120.0, help="等结果超时")
    ap.add_argument("--retries", type=int, default=1, help="目标未送达时的重发次数")
    ap.add_argument("--retry-abort", type=int, default=1, help="ABORTED 后的重试次数")
    args = ap.parse_args()

    rclpy.init()
    node = Node("send_goal_tool")
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not client.wait_for_server(timeout_sec=15.0):
        print("NO ACTION SERVER /navigate_to_pose", flush=True)
        node.destroy_node(); rclpy.shutdown(); sys.exit(3)

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = args.frame
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)

    abort_left = args.retry_abort
    while True:
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        delivered, code = send_and_wait(node, client, goal, args)
        if not delivered:
            print("FAILED: goal never accepted", flush=True)
            node.destroy_node(); rclpy.shutdown(); sys.exit(3)
        if code == "active":
            node.destroy_node(); rclpy.shutdown(); sys.exit(4)
        print(f"Goal finished with status: {status_name(code)}", flush=True)
        if code == 6 and abort_left > 0:
            abort_left -= 1
            print(f"[send] ABORTED -> retry in {ABORT_WAIT:.0f}s ({abort_left} left)", flush=True)
            time.sleep(ABORT_WAIT)
            continue
        node.destroy_node(); rclpy.shutdown()
        sys.exit(0 if code == 4 else 2)


if __name__ == "__main__":
    main()
