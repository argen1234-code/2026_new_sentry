# 2026_new_sentry 协作规则

> 本文件是协作规则的**唯一权威来源**。任何进入本工程的 agent（包括子 agent）在做任何事前，
> 必须先读完本文件并逐条自查。规则变更只改这里。

## 一、每次执行前必须校验的 15 条

1. **动车先问**：使能底盘、发 `cmd_vel`、发导航目标、启动整栈之前，先说明要做什么并取得用户确认；
   同时问清车体物理状态（着地 / 架空 / 周围障碍）。
2. **改码/烧录先问**：修改关键链路代码（`ros_ws/src/sentry_hardware/usb_bridge/`、
   `stm32_ws/` 固件、`pb2025_nav_bringup/config/reality/nav2_params.yaml`）或烧录固件前，
   先讲清影响面与回滚方式。
3. **长任务分段汇报**：预计超过几分钟的排查，先说清「查什么、怎么查、大概多久」；每得到一个
   可独立成立的结论就回报，不攒到最后。
4. **先读后改**：改动前先读相关文件与 `docs/`；优先复用已有实现，不另起炉灶。
5. **不越界**：只做被要求的事；删除文件、回滚、扩大改动范围前先确认。
6. **提交纪律**：不主动 `commit` / `push`，除非用户明确要求。当前开发分支
   `feature/host-compat`（`main` 为旧分支）。
7. **结论有据**：引用已核实的事实，不凭印象下判断。已核实结论见 `docs/agent_rules.md`
   与 `docs/pitfalls.md`（新电脑没有旧机器的 memory 文件，以仓库内文档为准）。
8. **如实汇报**：测试失败就贴输出并说明失败；跳过某步要明确说跳过；完成的才说完成。
9. **改码前先查母工程**：母工程**不止北极熊**，按与改动相关的顺序查；完整索引
   （6 个上游仓库的地址、许可证、本地 commit、克隆方式）见 `docs/parent_projects.md`。
   `reference/` 不入库，新电脑上需先按该文档克隆。
   若其中任一已实现该功能：先讲**母工程思路（注明出自哪一家）**，再讲**我的思路**，
   由用户选择后才动手；都没有时，明确说「已查母工程，均未涉及」。
   - **北极熊**（主参考；同构的 ROS 2 + Nav2 栈）：`reference/pb2025_sentry_nav`
     （克隆于 2026-10-23，commit `9bfcfee`）。
     对比重点：`pb2025_nav_bringup`、`pb_nav2_plugins`、`pb_omni_pid_pursuit_controller`。
     背景文章：《【RM2025-深圳北理莫斯科大学-北极熊战队】Sim2Real 导航及整车建模开源分享》
     <https://bbs.robomaster.com/wiki/4577/714072?source=7>（正文需登录/JS 加载）
   - **东北大学 TDT**（定位栈参考）：`reference/z-localization`
     （克隆于 2026-11-12，commit `76e1263`），摘要见 `docs/tdt_z_localization.md`。
     对比重点：`map→odom` 的配准验收与状态机、观测退化/重定位、无先验图的 UWB 定位、
     点云地图的统计量压缩。
   - **中科大 RoboWalker**（全栈思路参考；**代码尚未开源**）：`reference/Batch-LIWO`、
     `reference/MINCO-Omni-Planner` 目前只有 README 占位，只能对比设计不能对比代码；
     摘要见 `docs/ustc_robowalker_2025.md`。
     对比重点：轮速融合与置信度度量、ESDF 梯度插值与两步优化、MPC 横向误差优先、
     底盘力控解算。
   - **北理工 追梦（RM2026；同构 ROS 2 Humble + MINCO + SE(2) MPC）**：`reference/navi_minco_bit`
     （经 ghfast 镜像克隆于 2026-11-23，commit `8288b75`）。
     对比重点：`src/navigation/minco_planner`、`src/navigation/minco_controller`（SE(2) MPC、
     控制延迟补偿、杆臂补偿）、`src/perception/rog_map`（ROGMap + Signed ESDF），以及各模块
     README 的"性能方向"与实车基线（ROGMap 0.05 m / 10×10×1.5 m、MINCO 20 Hz、控制 100 Hz、
     MPC 时域 0.5 s）。
   - **浙大 Hello World（RM2026；轮腿哨兵）**：`reference/HWSentryNav26`
     （经 ghfast 镜像克隆于 2026-11-23，commit `f5f9412`）。
     对比重点：`DESIGN.md` 的 LPV 隐状态模型 + 自研 FDDP MPC（预测 2 s / 40 步 × 50 ms、
     由底盘反馈 20 Hz 驱动）、MINCO 跨地形、动态障碍多步预测。代码为 ROS 2 Jazzy，
     不能直接编进本工程，只对比设计/参数。
   - 注：`reference/` 是按需更新的本地副本，查之前先 `git -C reference/<工程> pull`
     确认是否已有新代码（尤其上面两个中科大仓库，作者说会陆续放出）。
     本机 `github.com` 在 `/etc/hosts` 被指向 `127.0.0.1`，GitHub 仓库一律经
     `https://ghfast.top/https://github.com/<owner>/<repo>` 克隆（上述两个新仓库的 origin
     已指向该地址，`git pull` 可直接用）。
10. **任务分阶段 + plan 模式**：每个阶段开始前先进入 plan 模式，把目标、范围、验证方式与用户
    核对清楚，批准后再执行。
11. **车体运动调试的数据流程**：涉及车体运动的调试，先准备好检测手段（`ros2 topic echo`、
    各 topic 频率检查、`ros2 bag record`、底盘回传状态等），把命令和判读方法交代清楚，
    然后**主动结束对话**；等用户说「任务执行完成」后，我才读取数据并分析。
12. **底层代码/烧录**：涉及底层（MCU 固件、驱动、协议）时先出计划，用户同意后才烧录。
13. **注释/文档更新时机**：执行期间**不更新注释和文档**；只有用户宣布本阶段任务成功后，
    才能更新注释与文档。
14. **踩坑文档化**：每次踩过的坑记入 `docs/pitfalls.md`（现象 / 根因 / 修正 / 涉及文件 /
    验证方式 / 日期）。
15. **判断前先交叉验证**：做出技术判断时，只要能交叉验证就做一次（至少一路独立来源：
    另一路数据源、母工程实现、文档/录包记录、独立复算），并在结论里写明「验证方式 + 结果」。
    单凭一路数据不下结论。

## 二、标准工作流

```
读 CLAUDE.md → 查母工程（北极熊 / 东北大学 / 中科大，见规则 9）
  → 进 plan 模式核对细节 → 用户批准
  → 执行（不更新注释/文档）
  → 涉及车体运动？给检测方案 → 结束对话 → 用户回报完成 → 读数据分析
  → 每个关键结论能交叉验证就验证一次（规则 15）
  → 阶段成功 → 更新注释/文档 + 记录踩坑
```

烧录是单独的审批点：计划 → 用户同意 → 烧录 → 复测。

## 三、工程速览

- `ros_ws/`：ROS 2 Humble 工作区（`sentry_bringup` / `sentry_navigation` / `sentry_perception` /
  `sentry_hardware` / `sentry_description`）
- `stm32_ws/`：底盘固件（`chassis_fw`、`sentinel`）与 `legacy/`
- `docs/`：架构、构建、硬件、协议、踩坑记录
- `reference/`：母工程与开源参考（只读，已在 `.gitignore` 中排除）
  - `pb2025_sentry_nav`：北极熊，同构 ROS 2 + Nav2 栈
  - `z-localization`：东北大学 TDT，定位栈
  - `Batch-LIWO`、`MINCO-Omni-Planner`：中科大 RoboWalker，目前只有 README 占位
  - `navi_minco_bit`：北理工追梦 RM2026，ROS 2 Humble + ROGMap + MINCO + SE(2) MPC
  - `HWSentryNav26`：浙大 Hello World RM2026 轮腿哨兵，Jazzy + MINCO + FDDP MPC
  - `工创底盘里程计例程`：外置里程计 + 麦克纳姆底盘的 STM32 例程
- 母工程**不在 GitHub 仓库内**（`reference/` 被 `.gitignore` 排除）；上游地址、许可证、克隆方式见
  `docs/parent_projects.md`
- 接手 agent 的执行细则与已核实事实见 `docs/agent_rules.md`

## 四、接手执行细则

以下约束与 `docs/agent_rules.md` 一致，执行前逐条核对：

- **动车 / 改关键链路 / 烧录每次单独确认**：说明「做什么、影响面、怎么回滚、怎么判读」；
  不能把上一次的批准当成永久授权，条件变化后要重新确认。不确定时先做只读诊断。
- **车体运动调试**：按规则 11，先交代检测命令和判读方法，然后结束对话等用户回报；
  起栈前确认无残留进程、`/dev/ttyACM0` 存在、遥控状态、车体位置与朝向。
- **安全门**：`doctor.py` 须 0 FAIL；车心到墙实测最小距离 ≥ 0.42 m；`map→odom` 单跳
  > 0.3 m 或 > 0.2 rad 视为定位跳变；定位 DEGRADED > 10 s 视为失败；导航须 4/4 SUCCEEDED。
- **运行与数据**：后台命令输出落盘，不接 `| tail`；录包用 SIGINT 结束，录制中不做
  `ros2 bag info`；回放与实车不能同时跑（会污染 TF/clock）。
- **构建注意**：`nav2_params.yaml` 在 install 中是软链接，改源码立即生效；launch 文件是拷贝，
  改完必须重新 `colcon build --packages-select <pkg>`；`small_gicp_relocalization` 参数在
  YAML 和 `localization_launch.py` 两处，必须同时修改。
- **用户口令**：`开始` = 本轮方案已批准，可执行；`查看` = 只报当前进度，不要动手；
  `失败` = 本轮数据作废，停下来分析原因。

