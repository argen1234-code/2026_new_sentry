#!/bin/bash
# 遥控接管时由 rc_takeover_guard 调用：直接停掉导航栈（不下发任何运动指令）。
#
# 2026-11-21 加固：之前只按进程名逐条 pkill，会漏掉
#   terrain_analysis / terrain_analysis_ext / static_transform_publisher /
#   map_saver / joy_node 这些，被杀的 launch 会把它们留成孤儿，
#   下次起栈时新旧两套 TF/地形节点同时在线（曾导致 rsp 静态帧缺失、/odometry 全空）。
# 现在：先按“本工作区安装路径”一网打尽，再补 ROS 库节点，最后强杀兜底。
set -u
WS="$(cd "$(dirname "$0")/.." && pwd)"

kill_nav() {
    local sig="$1"
    pkill "$sig" -f '[r]os2 launch'
    pkill "$sig" -f '[r]os2 bag record'
    pkill "$sig" -f '[n]av_round\.sh'
    pkill "$sig" -f '[s]end_goal\.py'
    pkill "$sig" -f '[c]omponent_conta'
    pkill "$sig" -f "$WS/install/"            # 本工作区所有节点（桥、驱动、地形、自回波…）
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

kill_nav -INT
sleep 0.8
kill_nav -TERM
sleep 0.4
kill_nav -KILL
exit 0
