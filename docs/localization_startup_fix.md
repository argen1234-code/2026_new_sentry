# 起跑锚定修复（阶段 65，2026-11-24）

> 起因：2026-11-24 深夜实车连续 6 次起跑锚点失败（错位 0.6 / 1.7 / 2.7 m），
> 其中一次带 **28° 朝向误差**通过位置门后上路撞车。本文记录根因、修复与验证。

## 一、现象与证据链

| 时间 | 表现 | inlier | 结论 |
|---|---|---|---|
| 00:25 | 锁定 (0.86,−2.04)，独立扫描打分更支持该位姿 | 0.92–0.97 | 车确实被移动过 |
| 01:02 / 01:33 | 锁定 yaw≈0.3、y≈−0.66，与成功轮（yaw −1.20）差 ~85° | 0.83–0.89 | 首次接受无修正门限，滑位被锁死 |
| 02:20 | 手动初值 inlier 0.93 但 `converged=0` → 被拒 | 0.93 | 手动初值分支要求 `converged`，与连续跟踪路径不一致 |
| 02:26（对齐北极熊后） | 接受 0.5 rad 朝向错的位姿 → 上路撞车 | 0.85 | 关闭 `max_correction_yaw` 后，错误位姿被直接接受 |

三条独立证据（规则 15）：

1. **代码**：`small_gicp_relocalization.cpp` 的 `initialPoseCallback` 用
   `lookupTransform(robot_base_frame_, …)` 合成初值；`robot_base_frame: gimbal_yaw`。
2. **URDF**：`gimbal_yaw` 挂在 `gimbal_big_yaw` 之下
   （`sentry_description/urdf/sentry_2026_full.urdf:27985-27999`），
   而 `gimbal_big_yaw` 在导航慢扫时以 3.14 rad/s 旋转。
3. **诊断日志**（回放 S6d，修复前）：
   `初值合成：T_map_base=(0,0,0°) T_base_odom=(−0.08,−0.06, **−94.55°**) → seed (−0.08,−0.06,−94.55°)`
   ——手动初值被云台关节角拧了约 95°，配准必然滑到 1.2–1.7 m 外。

## 二、修复（`ros_ws/src/sentry_localization/small_gicp_relocalization/`）

1. **初值按底盘帧合成**：`lookupTransform(base_frame_, odom_frame_)`（`base_footprint` 时间不变），
   不再用随云台旋转的 `gimbal_yaw`。诊断日志保留 `T_map_base / T_base_odom / seed / 当前 T_map_odom`。
2. **手动初值"接近真值"验收**：初值只作 GICP 种子，注册结果必须
   `inlier ≥ 0.85（或 converged）` 且 `|注册结果 − 初值| ≤ init_max_shift 0.60 m / 0.25 rad`；
   否则拒绝并保持原锚点（不让局部极小上位）。
3. **锚点取用户位姿**：验收通过时 `result_t_ = pending_init_t_`（启动 hint），
   配准只用于合理性判定——走廊启动是弱可观场景，配准结果不可信。
4. **启动保持（借鉴东北大学 z-localization "初始化要求完整位姿"）**：
   走出 `startup_hold_dist 1.5 m` 或 `startup_hold_time 8 s` 之前只接受
   `≤0.12 m / 0.08 rad` 的修正，期间禁止"判为真实位移"式重锚。
5. **验收闸门恢复**（`nav2_params.yaml` + `localization_launch.py` 内联覆盖双写）：
   `min_inlier_ratio 0.60 / recovery 0.85 / max_correction 0.30 m, 0.20 rad / degraded_after_rejects 6`。

## 三、回放验证（`tools/loc/replay.py`，私有网络命名空间）

新增场景（`tools/loc/scenarios.json`）：S4 参数偏移 0.5 m、S5 手动初值偏 0.5 m、S6 手动初值贴近真值。
回放支持在播放后注入 `/initialpose`（`manual_init: [x, y, yaw]`）。

| 场景 | 内容 | 结果 |
|---|---|---|
| S1 | 正常起步 | PASS，80 帧全 NORMAL，连续拒绝 0 |
| S4 | 参数注入 0.5 m 偏移 | PASS，0.5→0.005 收敛，单次修正 p50 0.019 m |
| S5 | 手动初值偏 0.5 m | PASS：`注册偏离初值 0.47 m → 拒绝`，不产生错误锚点 |
| S6 | 手动初值贴近真值 | PASS：`inlier 1.00 → 接受 → 启动保持开启 → 8 s 后结束` |

修复前 S5b（同 S5 数据）：DEGRADED 23 帧、连续拒绝 20、修正 p90 1.75 m、`map→odom` yaw 到 −123°、verdict FAIL。

## 四、实车验证（2026-11-24 02:52，`~/bags/r66b_real_seed_{a,b}`）

- 起点锚定 (−0.05, −0.14, **−1.26**)：位置 dev **0.09 m**、朝向 dev **0.08 rad**；
- 4/4 SUCCEEDED，TF 512/563 帧（20 Hz），doctor 0.12 m 门 **0 FAIL**；
- 车心到墙 min **0.45–0.48 m**；过弯 **3.85 s/腿**、弯速 p50 **0.64–0.67**；
- 手动初值本轮被拒（`注册偏离初值 1.15 m`），随后常规配准自行收敛到正确位姿——
  与回放 S5 的行为一致，"锚点取用户位姿"分支本轮未被触发。

## 五、遗留与下一步

1. **注入初值瞬间 `T_base_odom` 的 yaw 曾为 43.69°**（静止车应≈0）。本轮不影响最终锚点，
   但应把 `odom→base_footprint` 的 yaw 一并打进日志，确认是 TF 时序抖动还是另一处帧语义问题。
2. 实车上"锚点取用户位姿"分支尚未被触发，可用 `FORCE_INIT=1` + 摆正的车再验一次。
3. 相关工具：`tools/nav_tune/tf_check.py`（锚点位置+朝向判据）、
   `tools/nav_tune/scan_score.py`（独立于 GICP 的扫描对地图打分）。
