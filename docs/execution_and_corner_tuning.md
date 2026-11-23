# 底盘执行度量化与弯道提速实车 A/B（2026-11-22 ~ 11-23）

> 读者：接手本工程导航调参的 agent 或人。本文只记录**实测数字与结论**，
> 过程细节见 `docs/pitfalls.md` #44–#48、`tools/` 下的分析脚本与 `~/bags/*`。

## 1. 底盘执行度（开环实测，`chassis_motion_probe.py --direct`）

| 项目 | 实测 | 说明 |
|---|---|---|
| 指令→四轮速度稳态增益 | **0.8 指令 0.34；1.2 指令 0.54–0.59** | 四轮一致，极差 ≤0.05；低速（<1 m/s）明显偏低 |
| 轮级滞后 | 0.16–0.26 s | 编码器反馈相对 `/unified_cmd` |
| 机体级滞后 | 0.22–0.44 s | TF odom→base 速度对统一指令 |
| 制动减速度 | **0.9–1.1 m/s²** | 0.65–0.70 m/s 刹停距离 0.22–0.26 m |
| 制动电流峰值 | 4.0–4.8 A | 固件动态限幅 ≈6.5 A（4.5 基础 + 8 池均分），**未饱和** |

结论：**下肢不是"执行不到位"，而是低速增益低 + 制动能力由控制律决定**；刹车电流补偿
（`CHASSIS_BRAKE_CURRENT_EXTRA_A`）按现实现无效（限流未饱和）。

## 2. 实车 A/B（同一路线：起点 → (5.109,−0.44) → 回起点）

所有组：单目标（NavigateToPose action）、慢扫 3.14、裁判/决策关闭、`auto_nav_ready` 抬 roll；
每组先做起始位姿门槛（0.15–0.20 m，超差发 `/initialpose`）。

| 组 | 参数（相对 C0） | 用时 去/回 | 弯速 p50 去/回 | 弯偏 p90 去/回 | 规划间距 去/回 | 0.12 m 安全门 |
|---|---|---|---|---|---|---|
| C0 基线 | 原参数（reduction 0.4/approach 0.05/rate 0.9） | 13.2 / 15.7 s | 0.43 / 0.40 | 11.6 / 9.9 cm | 0.25 / 0.25 | 0/23, 0/28 |
| EF3 | reduction 0.6 + approach 0.20 | 11.8 / 14.0 s | 0.56 / 0.53 | 10.0 / 12.9 | 0.32 / 0.25 | 0/20, 0/24 |
| **PX1** | EF3 + rate 1.5 | 12.1 / 11.6 s | 0.54 / 0.60 | 8.7 / **6.8** | 0.25 / **0.35** | 0/21, 0/19 |
| PX2a | PX1 + curvature_min 0.4 | 13.6 / 11.2 s | 0.53 / 0.59 | **13.1** / 9.7 | 0.22 / 0.27 | 0/23, 0/20 |
| PX2b | PX1 + approach 0.30（弯道下限 0.6） | **8.5 / 9.7 s** | **0.84** / 0.68 | 10.4 / **13.5** | **0.10** / 0.32 | **1/14 破门**, 0/17 |
| **PX2d 采用** | PX1 + approach 0.25（弯道下限 0.5） | **11.1 / 10.5 s** | 0.63 / **0.70** | 9.8 / 13.0 | 0.27 / 0.25 | 0/20, 0/17 |

采用 **PX2d**（`nav2_params.yaml` 当前值；备份 `~/nav2_params_px2d.yaml`）：
- 比 PX1 快 8–10%，弯速 +17%，`0.12 m` 安全门保持 0 帧；
- 已知代价：回程弯偏 p90 13.0 cm（略超 12 cm）、弯道间距降到 0.21–0.27 m；
- 已知遗留：回程在 (2.95,−1.28) 有一次 1.9 s"有指令不动"（PX2b 同样出现，PX1 没有），
  待单独排查局部代价图/底盘死区。

PX2b 虽然最快（−30%），但规划间距掉到 0.10 m、有 1 帧进 0.12 m，按安全门否决。

## 3. 回放 plant 升级与保真度上限

- `tools/replay/kinematic_sim.py` 新增 `accel_limit/decel_limit`（速度矢量变化率限制）；
- `plant_brake1122.json`：decel 1.1 m/s²、latency 0.15 s、lag_tau 0.2、v_gain 0.55、
  cmd_scale 1.5、cmd_max 1.4、v_max 1.3；
- 仍复现不了实车"偏航外扩/贴墙"：回放的车横向理想，且实车的 0.4 m 偏差来自指令链与底盘状态，
  不在运动学模型里。回放只用于**相对排序**。

## 4. 固件侧记录

- 本轮固件改动：主机导航摩擦前馈 ×6（仅模式 3/4 且遥控未接管）、制动电流额外量（默认 0）、
  0x83 力矩字段改回传电流 mA；
- 用 HEAD 固件与当前源码分别烧录测试，遥控行为均正常，未复现"云台角度异常"，固件改动排除；
- 烧录/回滚：`openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c "program
  stm32_ws/sentinel/gcc/build/sentinel_fw.elf verify reset exit"`；当前版二进制备份在
  `/tmp/sentinel_current.bin`。

## 5. 工具

| 工具 | 用途 |
|---|---|
| `tools/nav_tune/chassis_exec_score.py` | 轮级/机体级增益、滞后、制动事件 |
| `tools/nav_tune/corner_score.py` | 弯道横偏、弯速、弯道间距 |
| `tools/nav_tune/doctor.py` | 车体致命格、0.12/0.30 m 接触、有指令不动 |
| `tools/calib/chassis_motion_probe.py --direct` | 开环阶跃/制动标定 |
| `tools/replay/` | 虚拟回放（plant/变体/metrics） |

**实车 A/B 的固定流程**：发射端断电 → 起栈（`enable_referee:=false enable_decision:=false
auto_lift_roll:=true auto_nav_ready:=true gimbal_spin_rate:=3.14`）→ `切模式 4` 后 8 s →
起始位姿门槛 → 起录 → `ros2 action send_goal /navigate_to_pose` → 到点 → 回程 → 停录。
