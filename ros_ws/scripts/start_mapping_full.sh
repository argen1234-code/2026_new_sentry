#!/usr/bin/env bash
# 完整建图流程：
#   复位 MCU -> 起动图栈 -> 自动录包 -> Ctrl-C -> 保存2D地图 -> 正常停栈 -> 导出/降采样 PCD
#
# 用法：
#   ./scripts/start_mapping_full.sh [run_name]
#
# 前提：
#   - roll 放下，遥控器可接管，车周围安全
#   - 当前终端已加载 ROS 2 Humble 和本工程环境
#
# 操作：看到 [mapping] 就绪后，用遥控器驾驶车辆建图；完成后按一次 Ctrl-C。

set -uo pipefail

RUN=${1:-map_$(date +%m%d_%H%M%S)}
WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="$HOME/2026_new_sentry/maps"
BAG_DIR="$HOME/bags"
# 避免复用同名目录导致 ros2 bag record 直接退出
if [ -e "$BAG_DIR/$RUN" ]; then
    RUN="${RUN}_$(date +%H%M%S)"
fi
LOG="/tmp/${RUN}_mapping.log"
BAG_LOG="/tmp/${RUN}_bag.log"

cd "$WS" || exit 1
mkdir -p "$MAP_DIR" "$BAG_DIR"

set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
# MVS 自带旧 libusb，避免 PCL/Point-LIO 加载到旧符号
export LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}

STACK_PID=""
BAG_PID=""
CLEANED=0

cleanup() {
    [ "$CLEANED" = "1" ] && return
    CLEANED=1
    trap - INT TERM
    set +e
    echo
    echo "[mapping] 收到停止信号，开始收尾..."

    # 1) 先保存 2D 地图（此时栈还活着）
    if [ -n "$STACK_PID" ] && kill -0 "$STACK_PID" 2>/dev/null; then
        echo "[mapping] 保存 2D 地图 -> $MAP_DIR/$RUN.{pgm,yaml}"
        timeout 20 ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/$RUN" \
            > "/tmp/${RUN}_map_saver.log" 2>&1
    fi

    # 2) Ctrl-C 停录包，不要 kill -9
    if [ -n "$BAG_PID" ] && kill -0 "$BAG_PID" 2>/dev/null; then
        echo "[mapping] 停止录包..."
        kill -INT -- "-$BAG_PID" 2>/dev/null || kill -INT "$BAG_PID" 2>/dev/null
        wait "$BAG_PID" 2>/dev/null
    fi

    # 3) Ctrl-C 停建图栈，让 Point-LIO 正常退出并写 scans.pcd
    if [ -n "$STACK_PID" ] && kill -0 "$STACK_PID" 2>/dev/null; then
        echo "[mapping] 停止建图栈（等待 Point-LIO 写盘）..."
        kill -INT -- "-$STACK_PID" 2>/dev/null || kill -INT "$STACK_PID" 2>/dev/null
        wait "$STACK_PID" 2>/dev/null
    fi

    # 4) 导出先验 PCD
    SRC_PCD="$WS/src/sentry_localization/point_lio/PCD/scans.pcd"
    if [ -f "$SRC_PCD" ]; then
        cp -f "$SRC_PCD" "$MAP_DIR/${RUN}.pcd"
        echo "[mapping] 原始先验 PCD: $MAP_DIR/${RUN}.pcd"
        if command -v pcl_voxel_grid >/dev/null 2>&1; then
            pcl_voxel_grid "$MAP_DIR/${RUN}.pcd" "$MAP_DIR/${RUN}_prior.pcd" \
                -leaf 0.1 0.1 0.1 > "/tmp/${RUN}_voxel.log" 2>&1 && \
                echo "[mapping] 0.1m 降采样先验 PCD: $MAP_DIR/${RUN}_prior.pcd"
        else
            echo "[mapping] 未安装 pcl_voxel_grid，未做降采样（可 apt install pcl-tools）"
        fi
    else
        echo "[mapping] 未找到 $SRC_PCD，可能建图时间太短或 Point-LIO 未正常退出"
    fi
    echo "[mapping] 收尾完成"
    exit 0
}
trap cleanup INT TERM

# 0) 复位 MCU（roll 必须在放下状态）
if lsusb 2>/dev/null | grep -qi 'cmsis-dap'; then
    echo "[mapping] 复位 MCU..."
    if openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
        -c "init" -c "reset run" -c "shutdown" > "/tmp/${RUN}_mcu_reset.log" 2>&1; then
        echo "[mapping] MCU 复位完成"
    else
        echo "[mapping] MCU 复位失败"; tail -5 "/tmp/${RUN}_mcu_reset.log"
        exit 1
    fi
    for _ in $(seq 1 20); do
        [ -e /dev/sentry_stm32 ] || [ -e /dev/ttyACM0 ] || [ -e /dev/ttyACM1 ] && break
        sleep 0.5
    done
    sleep 2
else
    echo "[mapping] 未发现 CMSIS-DAP，跳过 MCU 复位"
fi

# 1) 起动图栈（遥控器控制，enable_motion=false）
echo "[mapping] 启动建图栈，日志: $LOG"
setsid ros2 launch sentry_bringup sentry.launch.py \
    slam:=true chassis_transport:=usb enable_motion:=true \
    enable_referee:=false enable_decision:=false \
    auto_lift_roll:=true auto_nav_ready:=true nav_mode:=4 gimbal_spin_rate:=3.14 \
    speed_scale:=0.85 max_vx:=0.7 max_vy:=0.6 max_wz:=0.65 \
    visualization:=rviz \
    > "$LOG" 2>&1 &
STACK_PID=$!

# 等建图链路就绪
echo "[mapping] 等待 /map 与雷达话题..."
READY=0
for _ in $(seq 1 60); do
    if ! kill -0 "$STACK_PID" 2>/dev/null; then
        echo "[mapping] 建图栈提前退出"; tail -30 "$LOG"; exit 1
    fi
    if ros2 topic list 2>/dev/null | grep -qx '/map'; then
        READY=1; break
    fi
    sleep 1
done
if [ "$READY" != "1" ]; then
    echo "[mapping] 60s 内未看到 /map，日志: $LOG"; tail -30 "$LOG"; cleanup
fi
sleep 3
echo "[mapping] 建图栈就绪，开始录包"

# 2) 自动录包
setsid ros2 bag record -o "$BAG_DIR/$RUN" \
    /livox/lidar/pointcloud \
    /livox/imu \
    /imu/data \
    /cloud_registered \
    /aft_mapped_to_init \
    /registered_scan \
    /lidar_odometry \
    /odometry \
    /terrain_map \
    /terrain_map_ext \
    /obstacle_scan \
    /map \
    /tf \
    /tf_static \
    /joint_states \
    /usb_bridge/state \
    > "$BAG_LOG" 2>&1 &
BAG_PID=$!
sleep 2
if ! kill -0 "$BAG_PID" 2>/dev/null; then
    echo "[mapping] 录包启动失败:"
    cat "$BAG_LOG"
    cleanup
fi
echo "[mapping] 录包中: $BAG_DIR/$RUN"
echo "[mapping] 现在用遥控器驾驶车辆建图；完成后按 Ctrl-C 自动收尾"

# 等待主栈退出或用户 Ctrl-C
wait "$STACK_PID"
cleanup
