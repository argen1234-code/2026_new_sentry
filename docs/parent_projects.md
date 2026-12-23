# 母工程（参考实现）去哪里找

> **重要**：`reference/` 在 `.gitignore` 里（第 63 行），**不随 GitHub 仓库分发**。
> 新接手的电脑 clone 本仓库后，`reference/` 是空的，需要按本文自行克隆这 6 个上游仓库。
> 它们只用于"改码前对照母工程"（规则 9）与阅读，不参与本工程编译。

## 1. 一览（2026-12-24 核对）

| 简称 | 上游地址（GitHub） | 许可证 | 本地目录 `reference/…` | 本地 commit（上游 HEAD） | 大小（工作树） | 与我们的关系 |
|---|---|---|---|---|---|---|
| 北极熊 | https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav | Apache-2.0 | `pb2025_sentry_nav` | `5b3241f`（上游 `7d9fd23`） | 1.4 MB | 主参考，同构 ROS 2 + Nav2 + pb_omni_pid_pursuit_controller |
| 东北大学 TDT | https://github.com/mozihe/z-localization | GPL-2.0 | `z-localization` | `76e1263`（一致） | 11 MB | 定位栈参考（配准验收/状态机/重定位/UWB） |
| 北理工 追梦 | https://github.com/Walker152/navi_minco_bit | Apache-2.0 | `navi_minco_bit` | `8288b75`（一致） | 180 MB（含 4 个 PCD 138 MB） | ROS 2 Humble + ROGMap + MINCO + SE(2) MPC |
| 浙大 Hello World | https://github.com/Polyacetone/HWSentryNav26 | MIT | `HWSentryNav26` | `f5f9412`（一致） | 2.7 MB | 轮腿哨兵，Jazzy + MINCO + FDDP MPC，只对比设计 |
| 中科大 RoboWalker | https://github.com/ZhangHaopeng-Dino/Batch-LIWO | GPL-3.0 | `Batch-LIWO` | `0edf61e`（一致） | 44 KB | **目前仅 README**，只能对比设计 |
| 中科大 RoboWalker | https://github.com/ZhangHaopeng-Dino/MINCO-Omni-Planner | AGPL-3.0 | `MINCO-Omni-Planner` | `9a023f4`（一致） | 44 KB | **目前仅 README**，只能对比设计 |

另有非"五家"但也在 `reference/` 里的两个（同样不入库）：

| 目录 | 来源 | 大小 | 说明 |
|---|---|---|---|
| `Sentinel_fw` | `stm32_ws/sentinel` 的上游移植来源（`threfire/Sentinel`） | 22 MB | 固件上游对照 |
| `工创底盘里程计例程` | 外置里程计 + 麦克纳姆底盘 STM32 例程 | 141 MB | 里程计参考 |

## 2. 怎么克隆（本机 GitHub 被 `/etc/hosts` 指向 `127.0.0.1`）

本机 `/etc/hosts` 把 `github.com` 指到 `127.0.0.1`，直接 `git clone https://github.com/...`
会失败。下面任一方式可用：

**A. Watt Toolkit 本地代理（本机已装，推荐）**：打开 Watt Toolkit 的 GitHub 加速后
`github.com → 127.0.0.1` 由本地 443 代理转发，直接 clone：

```bash
cd ~/2026_new_sentry
git clone --depth 1 https://github.com/<owner>/<repo>.git reference/<目录名>
```

**B. ghfast 镜像（无需 Watt）**：

```bash
git clone --depth 1 https://ghfast.top/https://github.com/<owner>/<repo>.git reference/<目录名>
```

**C. SSH over 443**（`ssh.github.com:443`，账号 `HuChun-01` 已配 key，只读够用）：

```bash
git clone --depth 1 ssh://git@ssh.github.com:443/<owner>/<repo>.git reference/<目录名>
```

> 如果新电脑能直连 github.com（或已有代理），把 A/B/C 的 URL 换成
> `https://github.com/<owner>/<repo>.git` 即可。

**拉完核对 commit**（确保与本文表里一致；若上游有新提交，先读 commit 再决定要不要更新）：

```bash
for d in pb2025_sentry_nav z-localization navi_minco_bit HWSentryNav26 Batch-LIWO MINCO-Omni-Planner; do
  echo -n "$d: "; git -C reference/$d log --oneline -1
done
```

## 3. 各家的对比重点（做改码前对照用）

- **北极熊 `pb2025_sentry_nav`**：`pb2025_nav_bringup`、`pb_nav2_plugins`、
  `pb_omni_pid_pursuit_controller`。背景文章：
  《【RM2025-深圳北理莫斯科大学-北极熊战队】Sim2Real 导航及整车建模开源分享》
  <https://bbs.robomaster.com/wiki/4577/714072?source=7>（需登录/JS）。
- **东北大学 `z-localization`**：`map→odom` 配准验收与状态机、观测退化/重定位、无先验图 UWB 定位、
  点云地图统计量压缩。摘要见 `docs/tdt_z_localization.md`。
- **北理工 `navi_minco_bit`**：`src/navigation/minco_planner`、`src/navigation/minco_controller`
  （SE(2) MPC、控制延迟补偿、杆臂补偿）、`src/perception/rog_map`（ROGMap + Signed ESDF）；
  实车基线：ROGMap 0.05 m / 10×10×1.5 m、MINCO 20 Hz、控制 100 Hz、MPC 时域 0.5 s。
- **浙大 `HWSentryNav26`**：`DESIGN.md`（LPV 隐状态模型 + 自研 FDDP MPC，预测 2 s / 40 步 × 50 ms、
  由底盘反馈 20 Hz 驱动）、MINCO 跨地形、动态障碍多步预测。ROS 2 Jazzy，不能直接编进本工程。
- **中科大 `Batch-LIWO` / `MINCO-Omni-Planner`**：目前只有 README 占位，只能对比设计；
  摘要见 `docs/ustc_robowalker_2025.md`。

## 4. 注意事项

- **不要把 `reference/` 提交进本仓库**（`.gitignore` 已排除；许可证也各不相同：
  GPL/AGPL 的代码再分发有义务，保持独立克隆最干净）。
- 写代码前按规则 9 先读母工程：若已实现，先讲"母工程思路（注明出自哪一家）"+ "我的思路"，
  由用户选；都没有就明说"已查三家，均未涉及"。
- 本地 `pb2025_sentry_nav` 比上游 HEAD 旧（`5b3241f` vs `7d9fd23`），如要用新内容先
  `git -C reference/pb2025_sentry_nav pull`。
- 两个中科大仓库作者说会陆续放出代码，`git pull` 前先看有没有新文件。
