# 定位鲁棒性大改计划（参考东北大学 TDT Z-Localization）

> 本文是**给执行 agent 的交接计划**，不是已完成的结论。执行前先读工程根目录 `CLAUDE.md` 的 15 条规则。
> 目标：把本工程定位鲁棒性从当前评估（约 TDT 的 65%）提到 **85–90%**，优先解决已实测的失败模式。
> 参考实现（只读）：`reference/z-localization/`（2026-11-12 克隆，commit `76e1263`）。

## 0. 背景：已实测的失败模式（2026-11-23）

| 现象 | 根因（已核实） |
|---|---|
| 起栈后锚点反复不收敛：gicp 的修正量 ~0.35 m、`inlier` 0.91–0.97 很高却 `converged=0`，超过 `max_correction_trans 0.30` → 连续拒绝 → DEGRADED | 验收是**各向同性**的（不分强/弱方向）；走廊纵向的偏差属弱方向，TDT 会放行，我们拒了 |
| DEGRADED 后触发全局重定位（75 个网格初值），在重复走廊里**锚到 1.5 m 外的相似位置** | 重定位候选来自**均匀网格**而非描述子；歧义判据只有 inlier gap |
| 车**静止**在起点时锚定 | TDT 明确：静止时 yaw 不可观测，要求**位移 ≥3 m** 才进入可信状态 |
| 连续拒绝 6 次 → 直接 DEGRADED，无中间层 | TDT 分 `OBS_DEGRADED`（拒绝冲突、沿用相对运动）/`SUSPECT`（重定位）/`LOST`（重置前端） |

## 1. 关键文件（开工前逐一看过）

| 角色 | 路径 |
|---|---|
| GICP 配准 / 验收 / DEGRADED / 全局重定位 | `ros_ws/src/sentry_localization/small_gicp_relocalization/src/small_gicp_relocalization.cpp`（`performRegistration()` ~L200、参数声明 L50–72、`publishDiagnostics`、`computeObservationCoverage`）与同名 `include/.../small_gicp_relocalization.hpp`（成员 `degraded_`、`consecutive_rejects_`、`obs_weak_`、`have_accepted_` 等） |
| 参数 | `ros_ws/src/sentry_localization/sentry_localization_bringup/config/small_gicp.yaml`（当前：`min_inlier_ratio 0.60`、`min_inlier_ratio_recovery 0.85`、`relocalize_min_inlier_gap 0.10`、`max_correction_trans 0.30`、`max_correction_yaw 0.20`、`relocalize_after_s 10`、`relocalize_grid_xy 1.0`/`yaw 0.5`、`steps 5/3`、`min_agreement 2`） |
| 状态消费 | `ros_ws/src/sentry_safety/sentry_safety/localization_supervisor.py`（NORMAL / OBS_WEAK / DEGRADED） |
| 打分 | `ros_ws/tools/nav_tune/loc_scorecard.py`（读 `/diagnostics` 的 `localization/gicp` + TF `map→odom`） |
| TDT 参考 | `reference/z-localization/src/backend/src/registration_quality.cpp`（`ObservabilityQuality`：对应比/覆盖扇区/RMSE/Hessian 特征值谱/条件数/弱方向/可观测秩）、`src/backend/src/localization_state.cpp`、`include/backend/localization_state.hpp`（五态 + 阈值成员） |

## 2. 阶段划分（每阶段独立可测、可回滚；P0 之前不做任何行为改变）

### P0 · 验证设施与基线（1–2 天，不改行为）
1. 建立**定位回放台**：只用定位相关节点（`point_lio` + `small_gicp_relocalization` + `localization_supervisor`），由
   `ros2 bag play` 播放已有含 `/livox/lidar`、`/livox/imu` 的包（`~/bags/lab1121_*`，已验证存在）。
2. 建立**场景电池**（每个场景给出真值 = 录包时的 TF）：
   - S1 静止起点（复现 0.35 m 歧义）：车在走廊起点静止 10 s；
   - S2 遮挡搬移（11-13 的 T2c 类）；
   - S3 长时慢扫 + 自由行驶；
   - S4 起点偏 0.3–1.0 m（初始位姿错）。
3. 用 `loc_scorecard.py` 出基线：time-to-NORMAL、首次接受延迟、首次接受后与真值偏差、重定位成功率、
   `map→odom` 跳变、拒绝连续段长度。
4. **验收**：同一包重放两次，指标差异 <10%；基线数值存档（后续每阶段对比）。

### P1 · 修正量按方向白化（2–3 天，最高优先）
- 在 `performRegistration()` 里拿到配准的海森/信息矩阵（small_gicp 返回值里取，取不到则用对应点的
  归一化协方差构造），对**平移 3×3** 做特征分解：强方向（大特征值）保留 `max_correction_trans`；
  **弱方向（最小特征值）放行到 0.6–0.8 m**（仅当 `inlier ≥ recovery 门限` 且对应比/覆盖不差）。
- 先做 **shadow 模式**（只记录"若白化会接受/拒绝"，不改 TF），用 P0 的电池对照；确认不引入伪锚点后再启用。
- 参数化：`weak_dir_correction_max`、`weak_dir_min_eigen_ratio`（默认关闭=旧行为）。
- **验收**：S1 首次接受发生（旧版被拒）；S4 不因白化接受错误锚点（首次接受偏差不增大）；
  S3 正常跟踪的修正/跳变统计不劣化。

### P2 · 状态机拆层（3–4 天）
- 在 gicp 节点内实现 `NORMAL / OBS_DEGRADED / SUSPECT / LOST`（参考 TDT 的 `localization_state`）：
  - 连续冲突（修正被拒）→ `OBS_DEGRADED`：**拒绝冲突校正、沿用 LIO 相对运动**，不发 `map→odom` 新值；
  - 冲突持续（阈值）→ `SUSPECT`：进入描述子重定位（P3），期间输出冻结；
  - 重定位连续失败 → `LOST`：请求前端（`point_lio`）重置/重启，再重定位。
- 阈值全部参数化（`conflicts_before_obs_degraded`、`obs_degraded_before_suspect`、`suspect_failures_before_lost`）。
- `/diagnostics` 与 supervisor 同步扩展（`OBS_WEAK` 保留为观测弱，区别于位姿冲突）。
- **验收**：S1 在 `OBS_DEGRADED` 停留、不再误触全局重定位；S2 的重定位路径走 `SUSPECT` 且有冻结输出。

### P3 · Scan Context 描述子重定位（4–5 天）
- 离线：从先验 PCD 生成 ~200–500 个 SC 描述子（按 1–2 m 网格；重力对齐；保存为 pcd+索引）。
  工具放 `ros_ws/tools/loc/`；先验图更新时离线重生成。
- 在线：`SUSPECT` 时用当前扫描查询 top-k 候选（位置+yaw 初值），逐一 GICP 精配；
  用 **best−second inlier gap ≥0.10** 判歧义，且要求**全位姿可观**（P1 的秩=6 等价判据）才建立锚点。
- 失败记入 `SUSPECT` 计数 → `LOST`。
- **验收**：S1/S4 的重定位成功率 ≥90%；重复走廊的误锚率 0（与真值偏差 >0.2 m 记误锚）。

### P4 · 初始化位移规则 + 导航侧暖机（1 天）
- 后端：首次锁定到锚定之间设 `provisional`（未完全可信）状态，位移 <3 m 或累计 NIS 不足时
  不向导航提供"完全可信"标志（supervisor 可据此禁止发目标）。
- 导航侧（不依赖后端改造也可先做）：`nav_round.sh` 加可选 `--warmup`：低速发一个 1.5–2 m 近点，
  完成后回起点再跑正式两腿。
- **验收**：S1 场景不再产生误锚；A/B 轮不再被锚点门槛反复拦。

### P5 ·（可选/远期）UWB 无图定位
不在本阶段范围，仅在 P0–P4 完成后评估。

## 3. 全局验收（与 TDT 的能力对照）
1. `loc_scorecard.py` 的 6 项（正常跟踪/退化检测/输出有界/恢复/歧义/断流）逐项 ≥ TDT 参考值的 90%；
2. S1–S4 电池的 time-to-NORMAL、误锚率、重定位成功率全部达标；
3. **不许回归**：S3 正常跟踪的修正/跳变不劣化；实车 A/B 的导航指标（同速度带）不劣化。

## 4. 执行纪律（必读）
- 逐条遵守 `CLAUDE.md`：先读后改、不越界、不主动 commit、不烧固件；
- P0–P3 全部在**录包回放**上完成，不要求实车；P4 的实车暖机需按规则 1/11 征得同意并交代检测方案；
- 每次只启用一个阶段的**行为改变**，shadow 先行；
- 阶段成功后再更新 `docs/` 与本计划的状态；每踩一坑记 `docs/pitfalls.md`（六要素）；
- 关键判断做交叉验证（规则 15）：至少一路独立来源（真值 TF / 另一场景 / TDT 参考实现）。

## 5. 交付物
- P0：定位回放台脚本 + 4 个场景定义 + 基线分数表；
- P1：白化验收（shadow + 启用）+ 参数说明 + S1/S4 前后对比；
- P2：状态机（代码 + 阈值）+ supervisor/诊断扩展 + S1/S2 前后对比；
- P3：SC 离线生成工具 + 在线候选检索 + 重定位成功率表；
- P4：provisional 锚定 + `nav_round.sh --warmup` + 实车验证记录；
- 每阶段一份 1 页报告（改动/验证/回滚/风险）。

## 6. 风险登记
| 风险 | 处置 |
|---|---|
| 白化放行导致伪锚点 | shadow 先行；S4 场景把关；误锚 >0.2 m 一票否决 |
| 状态机引入死锁/长期冻结 | 冻结期间仍输出相对运动供 LIO；超时强制 LOST |
| SC 在对称走廊误匹配 | 候选需全位姿可观 + gap 判据；离线描述子需重力对齐 |
| 前端重置（LOST）导致 TF 断链 | 重置期间冻结输出并保持 TF 时间戳新鲜；supervisor 停车 |
| 回放与实车差异 | P0 场景尽量用实录包；P4 必须实车复核 |
