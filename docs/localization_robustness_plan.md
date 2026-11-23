# 定位鲁棒性大改计划（参考东北大学 TDT Z-Localization）

> 本文是**给执行 agent 的交接计划**，不是已完成的结论。执行前先读工程根目录 `CLAUDE.md` 的 15 条规则。
> 目标：以 TDT 的可观测性、歧义拒绝、故障有界输出和可验证恢复为基准。相对比例需用同一场景和指标实测。
> 参考实现（只读）：`reference/z-localization/`（2026-11-12 克隆，commit `76e1263`）。

## 0. 背景：已实测的失败模式（2026-11-23）

| 现象 | 证据与待核实项 |
|---|---|
| 起栈后锚点反复不收敛，实车日志出现 0.351 m、inlier 0.88、`converged=0` | 已有锚点后的各向同性修正门限会拒绝这组结果。首次接受会绕过该门限。该实车包缺原始传感器与配准扫描，走廊弱方向归因待测。 |
| 重复走廊有相似位姿，现用 75 个局部网格初值 | 对照 [既有实车证据](robustness_scorecard.md#二实车证据)。区分普通接受、连续重锚与网格重定位三条路径，按实际提交事件归因。 |
| 静止起点有可能出现歧义 | [TDT 的 3 m 门槛](../reference/z-localization/config/backend.yaml#L245) 用于无先验图的 UWB/里程计对齐。地图匹配是否能静止初始化由几何可观性和候选歧义决定。 |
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
2. 建立**场景电池**。录包 TF 用于回归参考。用于误锚判定的真值需来自独立测量，例如已测量的位置标记或外部定位：
   - S1 静止起点（复现 0.35 m 歧义）：车在走廊起点静止 10 s；
   - S2 遮挡搬移（11-13 的 T2c 类）；
   - S3 长时慢扫 + 自由行驶；
   - S4 起点偏 0.3–1.0 m（初始位姿错）。
3. 用 `loc_scorecard.py` 出基线，记录 time-to-NORMAL、首次接受延迟、拒绝段、恢复和诊断断流。冻结和误锚看同刻 `map→base_footprint`。另报 `map→odom` 跳变，避免把冻结补偿当成全局位姿跳变。
4. **验收**：同包两次重放比较事件序列和连续指标。连续指标相对差 <10%，跳变、误锚和超时同时报告计数和时间。GICP 使用 wall timer，1× 回放的扫帧窗口仍有启动相位差。

### P1 · 可观测性诊断与部分位姿约束
- 从 small_gicp 取实际对应点的 6×6 Hessian。分别按旋转和平移块缩放，报告有效秩与谱。下一步以 Schur 补处理平移和转动耦合，在候选位姿相同的右扰动坐标中投影创新。
- 跟踪时由 LIO 预测保留弱方向，只在有信息的子空间校正。首次锚定与重定位继续使用完整验收。保留 0.30 m 硬上限，弱方向 0.6–0.8 m 放行方案取消。
- `observability_shadow` 默认关闭。先记录 Hessian 和真实接受结果。影子门限使用独立真值标注的好坏候选评估后再设定。
- **验收**：正确的可观方向改善，S1 对歧义保守，S4 无 >0.2 m 误锚，S3 跟踪与跳变无回归。

### P2 · 状态机拆层（3–4 天）
- 在 gicp 节点内实现 `INITIALIZING / NORMAL / OBS_DEGRADED / SUSPECT / LOST`（参考 TDT 的 `localization_state`）：
  - 连续冲突（修正被拒）→ `OBS_DEGRADED`：**拒绝冲突校正、沿用 LIO 相对运动**，不发 `map→odom` 新值；
  - 有持续冲突且出现独立的位姿失效证据 → `SUSPECT`，冻结最后可信 `map→base_footprint`，尝试重定位。静止弱观测单独计数。
  - 上游明确失效或重定位连续失败 → `LOST`，先验证带代次的重置握手、旧帧丢弃、超时回退和 TF 交接。便携试验可用假的重置端点。现有 point_lio 仅有内部的 rosbag 时间回跳重置分支。
- 阈值全部参数化（`conflicts_before_obs_degraded`、`obs_degraded_before_suspect`、`suspect_failures_before_lost`）。
- `/diagnostics` 与 supervisor 同步扩展，分别表示观测质量、位姿可信与新鲜度。取消服务迟到或拒绝时须可重试并检查响应。导航入口需消费可信状态，supervisor 的取消服务只处理已有目标。
- **验收**：S1 在 `OBS_DEGRADED` 停留、不再误触全局重定位；S2 的重定位路径走 `SUSPECT` 且有冻结输出。

### P3 · Scan Context 描述子重定位（4–5 天）
- 离线优先用实录、经校验的局部关键帧建索引。仅有先验 PCD 时使用可达视点与可见性约束切子图，索引与点云地图版本绑定。描述子数量由覆盖率决定。
- 在线用重力对齐、回到传感器或车体局部坐标的查询扫描召回候选，再做 GICP。先把相同物理位姿的结果聚类，再比较相互分离的假设。验收同时看重叠、残差、有效可观测性和跨扫描一致性。数值 Hessian 秩 6 与 inlier gap 0.10 分别作为诊断量。
- 失败记入 `SUSPECT` 计数 → `LOST`。
- **验收**：可解的 S2/S4 重定位成功率 ≥90%。歧义 S1 允许保持未定位。用独立真值统计成功、拒绝和误锚的分母，并记录 0 次误锚对应的样本数。任一 >0.2 m 误锚即否决。

### P4 · 初始化信任门与导航复测
- 后端将未通过几何验收的候选标记为 `INITIALIZING` 或 provisional。导航入口仅在可信且数据新鲜时受理目标。
- 暖机作为可信定位后的可选实车工况。若需要先改变视角，由操作员使用已有手动流程，复核锚点后再启动导航。
- **验收**：静止且几何可解时可可信初始化，歧义时导航入口保持关闭。随后按同速度带复测正式 A/B。

### P5 ·（可选/远期）UWB 无图定位
不在本阶段范围，仅在 P0–P4 完成后评估。

## 3. 全局验收（与 TDT 的能力对照）
1. 同场景分别比较正常跟踪、退化检测、输出有界、恢复、歧义、断流和重置。只有可比的实测基线才计算相对 TDT 的比例。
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
- P1：可观测性诊断、影子验收与 S1/S4 对比。经独立真值验收后启用有观测方向校正。
- P2：状态机（代码 + 阈值）+ supervisor/诊断扩展 + S1/S2 前后对比；
- P3：SC 离线生成工具 + 在线候选检索 + 重定位成功率表；
- P4：初值信任门、导航入口状态消费和同速度带实车验证记录。
- 每阶段一份 1 页报告（改动/验证/回滚/风险）。

## 6. 风险登记
| 风险 | 处置 |
|---|---|
| 白化放行导致伪锚点 | shadow 先行；S4 场景把关；误锚 >0.2 m 一票否决 |
| 状态机引入死锁/长期冻结 | 设重定位超时与重试预算，冻结可信全局位姿。无新鲜里程计时令消费者进入失效状态。 |
| SC 在对称走廊误匹配 | 合并同址候选，比较异址候选，核对多帧一致性。 |
| 前端重置（LOST）导致 TF 断链 | 验证新旧代次交接、时标与导航禁用。无新样本时保留真实数据时标。 |
| 回放与实车差异 | P0 场景尽量用实录包；P4 必须实车复核 |
