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
GX=${2:-5.109}; GY=${3:--0.44}
BX=${4:-0.0};   BY=${5:--0.2}
REFX=${REFX:--0.05}; REFY=${REFY:--0.05}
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
  auto_lift_roll:=true auto_nav_ready:=true gimbal_spin_rate:=3.14 \
  visualization:=headless \
  map:=$PWD/src/sentry_navigation/pb2025_nav_bringup/map/reality/lab_1121.yaml \
  prior_pcd_file:=$PWD/src/sentry_navigation/pb2025_nav_bringup/pcd/reality/lab_1121.pcd \
  > "$LOG" 2>&1 &

for i in $(seq 1 90); do grep -q "切模式 4" "$LOG" && break; sleep 1; done
grep -q "切模式 4" "$LOG" || { echo "NO MODE4 IN 90 s -> ABORT"; tail -20 "$LOG"; exit 1; }
echo "mode4 $(date +%T)"
sleep 8

if grep -q "定位状态 DEGRADED" "$LOG"; then
  for i in $(seq 1 70); do
    grep -qE "全局重定位成功|定位恢复 NORMAL" "$LOG" && { echo "anchored $(date +%T)"; break; }
    sleep 1
  done
fi

getpose(){ timeout 5 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -m1 Translation | sed 's/.*\[\(.*\)\]/\1/'; }
devof(){ python3 -c "import math
s='$1'.replace('[','').replace(']','').split(',')
try: print(f'{math.hypot(float(s[0])-($REFX),float(s[1])-($REFY)):.2f}')
except Exception: print('9.99')"; }

p=$(getpose); d=$(devof "$p")
echo "start pose $p dev ${d} m (ref $REFX,$REFY)"
if python3 -c "import sys;sys.exit(0 if float('${d:-9}')>0.20 else 1)"; then
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{header: {frame_id: map}, pose: {pose: {position: {x: $REFX, y: $REFY}, orientation: {z: -0.0400, w: 0.9992}}, covariance: [0.25,0,0,0,0,0,0,0.25,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.07]}}" 2>&1 | tail -1
  # 2026-11-23：手动初值可能被 gicp 拒（inlier<0.85），随后由全局重定位恢复（实测约 8 s）。
  # 因此这里轮询最多 40 s，等 dev 收敛到 ≤0.20 m 再继续。
  for i in $(seq 1 20); do
    sleep 2
    p=$(getpose); d=$(devof "$p")
    echo "  anchor poll $i: $p dev ${d} m"
    python3 -c "import sys;sys.exit(0 if float('${d:-9}')<=0.20 else 1)" && break
  done
  python3 -c "import sys;sys.exit(0 if float('${d:-9}')>0.20 else 1)" && { echo "ANCHOR STILL OFF -> ABORT"; exit 1; }
  echo "after initialpose $p dev ${d} m"
fi

echo "== TF preflight"
o=$(timeout 5 ros2 topic echo --once /odometry --field pose.pose.position 2>/dev/null | tr '\n' ' ')
t=$(timeout 5 ros2 run tf2_ros tf2_echo odom base_footprint 2>/dev/null | grep -m1 Translation | sed 's/.*\[\(.*\)\]/\1/')
echo "odometry: $o | tf base: $t"
ok=$(python3 -c "
import math
o='$o'.replace('x:','').replace('y:','').replace('z:','').split()
t='$t'.replace('[','').replace(']','').split(',')
d=math.hypot(float(o[0])-float(t[0]), float(o[1])-float(t[1]))
print(f'{d:.2f}', 'OK' if d<=0.3 else 'BAD')
" 2>/dev/null)
echo "diff $ok"
case "$ok" in *BAD*) echo "TF INCONSISTENT -> ABORT"; exit 1;; esac

TOPICS="/unified_cmd /chassis/state /usb_bridge/state /tf /tf_static /odometry /plan /cmd_vel /cmd_vel_controller /cmd_vel_nav2_result /lookahead_point /global_costmap/costmap /local_costmap/costmap /goal_pose /terrain_map /terrain_map_ext /diagnostics /gimbal/state /behavior_tree_log"
BAD_BAGS=0
for run in a b; do
  echo "=== run $run start $(date +%T)"
  nohup ros2 bag record -o ~/bags/${RUN}_$run $TOPICS > /tmp/rec_${RUN}_$run.log 2>&1 &
  rec=$!
  sleep 2
  python3 "$TOOLS/send_goal.py" $GX $GY --timeout 120; rc1=$?
  echo "  out rc=$rc1 $(date +%T)"
  python3 "$TOOLS/send_goal.py" $BX $BY --timeout 120; rc2=$?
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
