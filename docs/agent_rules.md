# 接手 Agent 工作规则与操作约束（从中总结）

> **权威关系**：`CLAUDE.md` 是协作规则的唯一权威来源；本文是**执行细则与踩坑后的硬约束**，
> 是从 2026-11 到 12 月的实战中总结出来的。若与 `CLAUDE.md` 冲突，以 `CLAUDE.md` 为准。
> 新接手的 agent 开工前请按顺序读：`CLAUDE.md` → 本文 → `docs/pitfalls.md`（至少读最近 #59–#64）→
> `docs/parent_projects.md`（母工程去哪找）→ 任务相关的 `docs/`。

---

## 1. 开工三件事

1. 读 `CLAUDE.md` 的 15 条并向用户复述"本轮会守哪些"；
2. 查母工程（规则 9，`docs/parent_projects.md` 有地址）；已实现的先说"母工程思路 + 我的思路"让用户选；
3. 本机 `~/.claude/projects/-home-gzu-prink-2026-new-sentry/memory/MEMORY.md` 是已验证结论索引
   （新电脑上没有这份，靠 `docs/`）。

## 2. 硬约束（血泪总结，违反会被用户当场纠正）

### 2.1 动车与改动
- **动车/改关键链路/烧录，每次都要单独说明并取得确认**——包括"同一轮里改了条件之后"要重新确认；
  不能拿上一次的「开始」当永久授权（教训：改了慢扫/测试条件后直接重跑被批）。
- 说明要包含四件事：**做什么、影响面、怎么回滚、怎么判读**。
- 停关键节点/改关键参数（如 `cmd_vel_to_unified`、`nav2_params.yaml`、固件）按规则 2 先讲影响+回滚。
- 不确定的步骤先做**只读诊断**（起栈不发目标 / 录 10 s 状态），不要一上来就动车。
- 车失控时用户会**遥控接管**（`rc_takeover_guard` 会立即停栈）。不要把它当成"发射端上电"下结论——
  先看日志与 RC 状态位（0x04/0x20 可能是接管后的锁存）。

### 2.2 运行与数据
- 后台命令输出**落盘**（`> /tmp/xxx.log 2>&1`）**不要接 `| tail`**（会缓冲，运行中看不到进度）。
- 录包：停录用 SIGINT（不要强杀，否则 sqlite 损坏 `disk I/O error`）；录制中**不要** `ros2 bag info`（锁库），
  只 `ls *.db3` 检查；包损坏后不影响已录数据的教训——先验证能读再开始。
- **回放与实车不能同时跑**（同 ROS_DOMAIN_ID 会互相污染 TF/clock；曾导致车失控）。
  `tools/loc/replay.py` 用私有网络命名空间隔离。
- 运动调试遵循规则 11：先交代检测命令与判读方法 → **结束对话** → 用户说完成 → 再读数据分析。
- 起栈前检查：无残留栈（`pgrep` UTF-8 注意，用 `[s]entry.launch` 写法避免自杀）、`/dev/ttyACM0` 在、
  roll 已放下、遥控断电、车摆回起点且**车头朝走廊**（起点 ≈ (−0.05,−0.05)，朝向沿走廊 ≈ −1.18 rad）。
- 原地复位/烧录会让 roll 掉保持；达妙电机 `state=13` 锁存时 roll 抬不起 → **整车断电重启**（踩坑 #37/#38）。
- 起栈后等日志里的 `切模式 CRUISE`（或 `切模式 HOLD`），不是旧串 `切模式 4`（2026-11-24 后日志带模式名）。

### 2.3 安全门（每次实车都看）
- `doctor.py <bag> --contact-radius 0.12`：**0 FAIL**；车心 0.12 m 内致命格 0–1 帧可接受（瞬态幽灵格），成片要查。
- 车心到墙（2D 地图占用格实测）**min ≥ 0.42 m**（车体外接圆 0.386 m）；弯内横偏 p90 10–14 cm，
  名义余量应 ≥0.54 m。
- `map→odom` 单跳 >0.3 m 或 >0.2 rad 视为定位跳变；定位 DEGRADED >10 s 视为失败。
- 4/4 SUCCEEDED、TF ≥200 帧且 ≥10 Hz（`nav_round.sh` 自带门）。

### 2.4 版本与构建
- 分支 `feature/host-compat`（`main` 是旧的）。当前已推 commit `4923845`（2026-12-24）。
- **`nav2_params.yaml` 在 install 是 symlink**：改源码立即生效，**不需要** build。
- **`usb_bridge.launch.py` 等 launch 是拷贝**：改完必须 `colcon build --packages-select usb_bridge`
  （同理 `sentry_bringup`）；否则跑的是旧值。
- **`small_gicp_relocalization`**：参数既写在 `nav2_params.yaml` 的 `small_gicp_relocalization` 块，
  又在 `ros_navigation/pb2025_nav_bringup/launch/localization_launch.py` 的 `gicp_overrides` 内联覆盖
  （因为 YAML 块在部分启动路径下没生效过）。**改参数要两处同时改**
  （`ros_ws/src/sentry_navigation/pb2025_nav_bringup/launch/localization_launch.py`）。
- 改 C++ 后 `colcon build --packages-select <pkg>`，并用 `strings <so> | grep <新符号>` 确认装进去了。
- 提交/推送必须用户明确要求；推送通道：Watt Toolkit 本地代理（`github.com → 127.0.0.1`）下
  `git push https://github.com/argen1234-code/2026_new_sentry.git <branch>` 可用，
  凭据用用户给的 PAT（放在环境变量/askpass 临时脚本，不要写进仓库；用完删临时文件）。
- 直连真实 GitHub IP 常超时；`ghfast.top` 现重定向到 `ghproxy.io`（**只读**）；SSH-over-443 能认证为
  `HuChun-01` 但对该仓库无写权限。

### 2.5 结论纪律
- **单路数据不下结论**（规则 15 的真实现）：例如 `enc_yaw_udeg` 只是关节角，不是世界 yaw，曾据此
  误判"大 yaw 没转"——必须用 TF 的 `odom→base_footprint` yaw 交叉验证（底盘 167°/s + 关节 10.5°/s
  = 177.5°/s ≈ 指令 180°/s，是对的）。
- 判定要区分"**指令**（/cmd_vel、/unified_cmd）"、"**实速**（TF 轨迹）"、"**来源**（哪个节点发的）"。
- 记录失败就贴原始输出；跳过就明说；不要含糊。

## 3. 已核实的关键事实（别重踩）

| 事实 | 证据/影响 |
|---|---|
| **CRUISE 下 Nav2 的 ω 被桥丢弃**：`cmd_vel_to_unified.py` 把 wz 覆盖为云台慢扫转速；固件 CRUISE 下底盘 YAW_HOLD 不转向 | 打分 i5 是空转指标 → 已标 N/A；旋转类参数（rotation_kp/kd、v_angular_max、smoother 角加速度）对实车无效 → 别调 |
| **HOLD(3) 底盘小陀螺** = 固件正弦 2.2–3.28 rad/s、1 s 周期，host 改不了速率；**HOLD 分支不检查 `motion_enable`**（安全缺口，待修） | A2 实测底盘 167°/s、调制周期 ~0.9 s |
| **HOLD 下大 yaw 世界速率 = 底盘自转 + 关节补差**：yaw 电机是 GYRO 稳像，host 给的是世界角增量 | 实测 167+10.5=177.5°/s；所以"慢扫没体现"是错觉，不是故障 |
| **pitch 扫描**：固件 HOLD 下 1.60–2.15 rad、2 s 周期、800 ms 平滑进入（实测 2.00 s / 37.8°）；小 yaw ±30°/4 s | 固件常量在 `robot_param.h:113-120` |
| **HOLD 平移方向补偿**：2026-11-24 实车边转边走方向错→撞墙；桥侧 HOLD 分支原用旧 `frame_yaw=-135°`，**已改 `cruise_frame_yaw`(+90°)**（与 CRUISE 同安装角，关节由固件补） | **尚未实车验证**（改完后未跑过），下一步做微测试 |
| **起跑锚定**：`/initialpose` 必须用 `base_footprint` 合成（不是随云台转的 `gimbal_yaw`，曾拧偏 95°）；初值只当种子需"贴近初值"验收（`init_max_shift 0.60 m/0.25 rad`）；通过后锚点取用户位姿；启动保持 1.5 m/8 s 只接受 ≤0.12 m；验收闸门 `0.60/0.85/0.30/0.20/6` | 回放 S1/S4/S5/S6 全 PASS；实车 dev 0.09 m / yaw 0.08 rad |
| **HOLD 起跑自转会让配准失败**（inlier 0.78–0.91、连续拒绝→DEGRADED） | 所以哨兵模式改为"先 CRUISE 锚定再切 HOLD"（`nav_round.sh NAV_MODE=3`） |
| **过弯采用 E6**：`lookahead_time 0.70` / `min_lookahead_dist 0.45`、`inflation_radius 1.04` / `cost_scaling_factor 3.0`、桥 `speed_scale 1.7`、smoother `max_accel [1.5,1.5,2.5]` | 实车两栈验证：过弯 3.75–3.85 s/腿、车心到墙 min 0.45–0.50 m |
| **已否决**：C1 路径平滑（变慢）、C2 前瞻 0.8/0.5（切角 30 cm）、C3 curvature 0.85/0.65（更慢）、E1 横向修正（无收益）、E3 膨胀 0.55（墙距 0.36–0.40 m 不安全）、E4 0.62+1.7（车心致命格 FAIL）、VR2 | 不要再重测 |
| **电池衰减污染跨时间 A/B**：直道速度 0.68→0.49 一晚内单调下滑 | 跨轮只比过弯秒表/墙距等弱速度依赖指标；同轮 a/b 背靠背 |
| **0.62 m 门洞在代价地图里不可通过**（三种膨胀下都是 99/100），路线绕岛 | 想用门洞需先解决可规划性 |
| **大 yaw 世界目标漂移未解决**（`docs/gimbal_yaw_target.md`，修复已回滚） | 长时扫描会累积；转速别盲目加 |
| **固件树**：`stm32_ws/sentinel` = 实车树（当前烧的 `sentinel_fw.elf`，2026-11-23 23:04 回滚版，与源码一致） | 两棵树的常量不同（chassis_fw 的 SPIN_SPEED=25）；别混 |

## 4. 工具速查

> 以下命令都在 `ros_ws/` 目录下执行（先 `source /opt/ros/humble/setup.bash && source install/setup.bash`）。

| 用途 | 命令 |
|---|---|
| 一轮实车 A/B（起栈→锚点→2 遍去回→TF 门） | `NAV_MODE=4 bash tools/nav_tune/nav_round.sh <run> [gx gy] [bx by]`；环境变量 `NAV_MODE=3` 哨兵(HOLD，先锚定后切)、`FORCE_INIT=1` 强制发 `/initialpose`、`YAW=-1.174`、`REFX/REFY=-0.05` |
| 发目标（带朝向） | `python3 tools/nav_tune/send_goal.py X Y --yaw -1.174 --timeout 120` |
| 锚点/TF 门 | `python3 tools/nav_tune/tf_check.py --ref -0.05 -0.05 --ref-yaw -1.18` |
| 19 项打分（i5 标 N/A，新增 i20 过弯段速度） | `python3 tools/nav_tune/nav_score.py --bags B... --route R0bag` |
| 过弯秒表（弧长投影，弯区固定取参考包） | `python3 tools/nav_tune/segment_time.py --route R0bag --bags B...` |
| 弯内横偏/弯速/净空 | `python3 tools/nav_tune/corner_score.py <bag>` |
| 安全门 | `python3 tools/nav_tune/doctor.py <bag> --contact-radius 0.12` |
| 独立扫描-地图打分（验证起跑位姿） | `python3 tools/nav_tune/scan_score.py X Y YAW ...` |
| 底盘标定探针 | `chassis_motion_probe.py --direct --vx 0.6 --run2m --fuse 3.2`（绕过 smoother/桥）或 chain 模式；`translation_probe.py`；`speed_sweep_report.py <bag>` |
| 定位回放 | `python3 tools/loc/replay.py S1 /tmp/out`（S1 正常、S4 参数偏移、S5 坏初值、S6 好初值+启动保持） |
| 停栈 | `tools/stop_nav_safe.sh`（roll 由遥控收，脚本不碰 roll） |
| 烧录 | `openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c "program gcc/build/sentinel_fw.elf verify reset exit"`；烧后 `arm-none-eabi-objcopy -O binary` 与 flash 回读逐字节 `cmp` |

## 5. 交接现状（2026-12-24）

- 分支 `feature/host-compat`，本地 = 远端 = `4923845`；工作区除新增文档外干净。
- 刚做完：起跑锚定修复（实车验证通过）、过弯 E6 采用、哨兵模式 Phase A 静态验证（HOLD 小陀螺/慢扫/pitch 扫描均确认）、
  `nav_mode` 透传、HOLD 平移方向补偿改为 `cruise_frame_yaw`（**未实车验证**）。
- **未完成**：
  1. **哨兵模式导航跑通**（当前主线）：上一轮"先锚定后切 HOLD"因 HOLD 方向错撞墙（用户遥控停下）；
     已改 `cmd_vel_to_unified.py` 的 HOLD 分支，下一步做"CRUISE vs HOLD 同一 0.1 m/s×0.3 m 指令比世界位移方向"微测试，
     通过了再跑 `NAV_MODE=3 bash tools/nav_tune/nav_round.sh r6x_sentry`；
  2. 固件 B1：`CHASSIS_SPIN` 分支加 `motion_enable` 门（防 stale 帧自转）——需烧录审批；
  3. 固件小陀螺恒定转速 3.14（对齐北极熊）——待定；
  4. big-yaw 目标漂移、0.62 m 门洞、电池衰减。
- 用户已确认的偏好：**过弯只压时间**；电池漂移先不管；**固定参数先跑通**；**哨兵模式=导航中边转边扫**。
- 用户口令「开始」= 该轮方案已批准可执行；口令「查看」= 只报当前进度不要动手；「失败」= 本轮数据作废并停下来分析原因。
- 另一 agent 在做的定位鲁棒性 P0–P4（`docs/localization_robustness_plan.md`）：改 `small_gicp_relocalization`、`localization_supervisor` 前先看它，别抢同一文件。
