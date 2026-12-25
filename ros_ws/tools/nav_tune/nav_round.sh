#!/bin/bash
# 一轮实车 A/B：起栈 → 锚点门槛 → TF 预检 → 两遍「去→回」→ 录后 TF 频率门槛。
#
#   tools/nav_tune/nav_round.sh <bag_prefix> [goal_x goal_y] [back_x back_y]
#
# 2026-11-23 修正（pitfalls #52–#55）：
#   - 锚点参考点改为实测成功起点 (-0.05,-0.05)：旧参考 (0.03,-0.23) 离所有成功起点
#     0.19–0.24 m，会把正常摆放误判为超差而废轮；
#   - 目标改用 tools/nav_tune/send_goal.py（goal 响应超时自动重发，避免"目标没进 BT"）；
#   - 录后检查 TF base 频率/帧数（≥10 Hz 且 ≥200 帧），dump 过稀的包判为不可用。
#
# 前提：发射端断电、车摆在起点、周围无人。跑完栈保留（由操作手/遥控器收尾）。
set -o pipefail
cd "$(dirname "$0")/../.." || exit 1     # -> ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

RUN=${1:?bag_prefix}
# 2026-11-24（阶段63/64）：换到新图 lab_1124 与实测目标点；终点朝向沿走廊 −67°。
GX=${2:-2.575};  GY=${3:-4.375}
BX=${4:-0.075}; BY=${5:--0.075}
YAW_OUT=${YAW_OUT:-3.018}
YAW_BACK=${YAW_BACK:-0.193}
if [ -n "${YAW:-}" ]; then YAW_OUT=$YAW; YAW_BACK=$YAW; fi
REFX=${REFX:--0.0261}; REFY=${REFY:-0.0092}
REFYAW=${REFYAW:-0.201}   # lab_new_1224 起点朝向
NAV_MODE=${NAV_MODE:-4}   # 4=CRUISE（只平移）；3=HOLD（哨兵：小陀螺+扫描）
USE_WHEEL_FUSION=${USE_WHEEL_FUSION:-true}   # true: wheel_odom_fusion 接管 odom->base_footprint
AUTO_TUNNEL_ALIGN=${AUTO_TUNNEL_ALIGN:-true}
TUNNEL_ALIGN_MAP=${TUNNEL_ALIGN_MAP:-map_test_scene}
MAP_YAML=${MAP_YAML:-$PWD/src/sentry_navigation/pb2025_nav_bringup/map/reality/lab_new_1224.yaml}
PRIOR_PCD=${PRIOR_PCD:-$PWD/src/sentry_navigation/pb2025_nav_bringup/pcd/reality/lab_new_1224.pcd}
LOG=/tmp/${RUN}_real.log
export TOOLS=$PWD/tools/nav_tune
: > "$LOG"

# --- 0. 复位下位机 STM32（openocd reset run，不烧录）-------------------------
# 2026-11-23：每轮起栈前复位 MCU，清掉 RAM 运行态（yaw 累计量、达妙电机链路/锁存），
# 保证各轮固件初始状态一致。前提：**roll 必须已放下**（复位会让 MCU 失去保持力）。
# 复位会重枚举 USB CDC，随后等 /dev/ttyACM0 回来再起栈。DAP 不在时告警但不阻塞。
RESET_LOG=/tmp/${RUN}_mcu_reset.log
if lsusb 2>/dev/null | grep -qi 'cmsis-dap'; then
  if openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
       -c "init" -c "reset run" -c "shutdown" > "$RESET_LOG" 2>&1; then
    echo "mcu reset OK $(date +%T)"
  else
    echo "MCU RESET FAILED -> ABORT"; tail -5 "$RESET_LOG"; exit 1
  fi
  for i in $(seq 1 20); do [ -e /dev/ttyACM0 ] && break; sleep 0.5; done
  sleep 2
else
  echo "WARN: CMSIS-DAP 不在，跳过 MCU 复位"
fi

nohup ros2 launch sentry_bringup sentry.launch.py \
  slam:=false chassis_transport:=usb enable_motion:=true \
  enable_referee:=false enable_decision:=false \
  auto_lift_roll:=true auto_nav_ready:=true gimbal_spin_rate:=3.14 nav_mode:=4 \
  auto_tunnel_align:=$AUTO_TUNNEL_ALIGN tunnel_align_map:=$TUNNEL_ALIGN_MAP \
  speed_scale:=${SPEED_SCALE:-1.36} \
  max_vx:=${MAX_VX:-1.12} max_vy:=${MAX_VY:-0.96} max_wz:=${MAX_WZ:-1.04} \
  wz_gain:=${WZ_GAIN:-0.64} \
  use_wheel_fusion:=$USE_WHEEL_FUSION \
  visualization:=${VISUALIZATION:-headless} \
  map:=$MAP_YAML \
  prior_pcd_file:=$PRIOR_PCD \
  > "$LOG" 2>&1 &
STACK_PID=$!

MODE_PAT="切模式 CRUISE"   # 2026-11-24 起桥日志带模式名（"切模式 CRUISE(4，只平移)"）
for i in $(seq 1 90); do grep -q "$MODE_PAT" "$LOG" && break; sleep 1; done
grep -q "$MODE_PAT" "$LOG" || { echo "NO $MODE_PAT IN 90 s -> ABORT"; tail -20 "$LOG"; exit 1; }
echo "$MODE_PAT $(date +%T)"
sleep 3   # 2026-11-23：8→3 s，锚点/TF 门槛才是能否发目标的判据

if grep -q "定位状态 DEGRADED" "$LOG"; then
  for i in $(seq 1 70); do
    grep -qE "全局重定位成功|定位恢复 NORMAL" "$LOG" && { echo "anchored $(date +%T)"; break; }
    sleep 1
  done
fi

# 一键锚点/TF 检查（单进程，约 2 s）：dev ≤0.20 m 且 /odometry vs TF(odom) ≤0.30 m
tfchk(){ python3 "$TOOLS/tf_check.py" --ref $REFX $REFY --ref-yaw $REFYAW; }
tfout=$(tfchk); echo "tf: $tfout"
# FORCE_INIT=1：即使首检通过也强制发一次 /initialpose（专验"启动保持"路径）
if ! echo "$tfout" | grep -q "ok 1" || [ "${FORCE_INIT:-0}" = "1" ]; then
  QY=$(python3 - "$REFYAW" <<'PY'
import math, sys
y = float(sys.argv[1])
print(f"z: {math.sin(y / 2.0):.6f}, w: {math.cos(y / 2.0):.6f}")
PY
)
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: $REFX, y: $REFY}, orientation: {$QY}}, covariance: [0.25,0,0,0,0,0,0,0.25,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.07]}}" 2>&1 | tail -1
  # 手动初值可能被 gicp 拒（inlier<0.85），随后由全局重定位恢复（实测约 8 s）。
  # 轮询最多 40 s，等 dev 收敛到 ≤0.20 m 再继续。
  for i in $(seq 1 20); do
    sleep 2; tfout=$(tfchk); echo "  poll $i: $tfout"
    echo "$tfout" | grep -q "ok 1" && break
  done
  echo "$tfout" | grep -q "ok 1" || { echo "ANCHOR/TF STILL OFF -> ABORT"; exit 1; }
fi

# 阶段 67：先重定位成功，再开小陀螺（NAV_MODE=3 时）
if [ "$NAV_MODE" = "3" ]; then
  echo "anchor ok -> switch to HOLD(3) $(date +%T)"
  ros2 topic pub --once /host_mode std_msgs/msg/Int32 "{data: 3}" >/dev/null 2>&1
  sleep 3
  grep -q "主机模式 3 未到位" "$LOG" && echo "WARN: 切 HOLD 后固件模式未确认"
fi

# 手动模式：只起栈/锚定，不自动录包、不自动发目标，由用户在 RViz 发目标
if [ "${AUTO_GOALS:-1}" = "0" ]; then
  echo "READY: 定位栈已就绪（$( [ "$NAV_MODE" = "3" ] && echo HOLD || echo CRUISE )），不自动录制/不发目标 $(date +%T)"
  echo "终端保持前台显示日志；Ctrl-C 停止导航栈"
  manual_cleanup() {
    trap - INT TERM HUP
    echo
    echo "停止导航栈..."
    bash "$PWD/tools/kill_nav_stack.sh" >/dev/null 2>&1 || true
    exit 0
  }
  trap manual_cleanup INT TERM HUP
  tail -n 50 -f --pid="$STACK_PID" "$LOG"
  exit 0
fi

TOPICS="/unified_cmd /chassis/state /usb_bridge/state /tf /tf_static /odometry /plan /cmd_vel /cmd_vel_controller /cmd_vel_nav2_result /lookahead_point /global_costmap/costmap /local_costmap/costmap /goal_pose /terrain_map /terrain_map_ext /diagnostics /gimbal/state /behavior_tree_log"
BAD_BAGS=0
for run in a b; do
  echo "=== run $run start $(date +%T)"
  nohup ros2 bag record -o ~/bags/${RUN}_$run $TOPICS > /tmp/rec_${RUN}_$run.log 2>&1 &
  rec=$!
  sleep 2
  python3 "$TOOLS/send_goal.py" $GX $GY --yaw $YAW_OUT --timeout 120; rc1=$?
  echo "  out rc=$rc1 $(date +%T)"
  python3 "$TOOLS/send_goal.py" $BX $BY --yaw $YAW_BACK --timeout 120; rc2=$?
  echo "  back rc=$rc2 $(date +%T)"
  sleep 1; kill -INT $rec 2>/dev/null; sleep 2
  # 录后 TF 频率/帧数门槛（pitfalls #54）
  gate=$(python3 - "$HOME/bags/${RUN}_$run" <<'EOF' 2>/dev/null
import sys, os
sys.path.insert(0, os.environ["TOOLS"])
import nav_score as N
d = N.load(sys.argv[1]); b = d["base"]
if not b: print("FAIL 0 帧"); sys.exit(1)
dur = b[-1][0] - b[0][0]
hz = len(b)/max(dur,1e-6)
ok = len(b) >= 200 and hz >= 10.0
print(f"{'OK' if ok else 'FAIL'} {len(b)} 帧 {hz:.1f} Hz")
sys.exit(0 if ok else 1)
EOF
)
  echo "  TF gate: $gate"
  [ "${gate%% *}" = "OK" ] || BAD_BAGS=$((BAD_BAGS+1))
  [ $rc1 -eq 0 ] && [ $rc2 -eq 0 ] || BAD_BAGS=$((BAD_BAGS+1))
done
echo "ALL DONE $(date +%T) bad=$BAD_BAGS"
[ $BAD_BAGS -eq 0 ]
