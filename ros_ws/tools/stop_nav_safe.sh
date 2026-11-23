#!/bin/bash
# 停栈：直接退出，不做任何 roll 动作。
# 安全收 roll 由遥控器负责（推荐顺序见下）：
#   1) 打开遥控器 —— rc_takeover_guard 会立即停掉整套栈，遥控全权接管；
#   2) 用遥控器把 roll 收起（s1）；
#   3) 关闭遥控器（此时 roll 已收起，固件进入零力是安全的）。
# 本脚本仅用于"roll 已收起"或"遥控已在手"时的手动停栈。
#
# 2026-11-21 加固：按"本工作区安装路径"一网打尽，避免 terrain/static_tf/map_saver
# 等节点被留成孤儿（孤儿会让下一次起栈出现新旧两套 TF）。
set -u
WS="/home/gzu-prink/2026_new_sentry/ros_ws"

kill_nav() {
    local sig="$1"
    pkill "$sig" -f '[r]os2 launch'
    pkill "$sig" -f '[c]omponent_conta'
    pkill "$sig" -f "$WS/install/"
    pkill "$sig" -f '[r]obot_state_publisher'
    pkill "$sig" -f '[s]tatic_transform_publisher'
    pkill "$sig" -f '[m]ap_saver'
    pkill "$sig" -f '[m]ap_server'
    pkill "$sig" -f '[j]oy_node'
    pkill "$sig" -f '[r]viz2'
    # 系统安装的节点不在 $WS/install/ 下，必须按进程名补杀，否则残留的
    # slam_toolbox 会在下一轮起栈时和新实例同时往 /map 发两张图（建图"漂移"）。
    pkill "$sig" -f '[s]lam_toolbox'
    pkill "$sig" -f '[p]ointcloud_to_laserscan'
    pkill "$sig" -f '[l]ifecycle_manager'
}

kill_nav -TERM
sleep 0.8
kill_nav -KILL
sleep 0.5
echo "导航栈已退出（未对 roll 做任何动作）。"
left_pat="$WS/install/|[r]obot_state_publisher|[s]tatic_transform_publisher|[r]viz2|[s]lam_toolbox|[p]ointcloud_to_laserscan|[l]ifecycle_manager|[m]ap_server"
left=$(pgrep -af "$left_pat" | grep -v -E 'pgrep|grep' | wc -l)
if [ "$left" -gt 0 ]; then
    echo "警告：仍有 $left 个残留进程："
    pgrep -af "$left_pat" | grep -v -E 'pgrep|grep'
else
    echo "确认：无残留。"
fi
