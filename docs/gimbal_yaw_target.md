# 大 yaw 世界角目标与累计漂移（2026-11-23 分析；**状态：未解决，修复已回滚**）

> **2026-11-23 回滚**：本文的根因分析（1.6% 标度差）与三处折叠修复**存疑**，已按用户要求
> 回滚到修复前的固件（`sentinel_fw.elf` 与备份 `~/bags/r61_diag/sentinel_fw_before_fix.elf`
> 逐字节一致）。下面第 4–5 节的修复与验证仅作历史参考，不可当作当前结论。

> 读者：接手云台/导航联调的 agent 或人。本文记录 2026-11-23 的"抬 roll 后方向不对"
> 根因、修复与验证。踩坑摘要在 [`pitfalls.md`](pitfalls.md) #52。

## 1. 控制链路

```
遥控/主机 add_yaw → 行为 GIMBAL_RELATIVE_ANGLE
  → 大 yaw 电机 GYRO 模式（roll 抬起后）
  → gimbal_absolute_angle_limit() 由"底盘航向"反推世界角目标
  → 绝对角 PID（反馈 = 头部 HWT906 连续 yaw）→ MIT 电流
```

- 躺下/抬放过程走 ENCODE 分支，目标 = `SAFE − FWD = +6.26°`（安全角，不动）；
- **抬起且空闲**时目标 = 0°，即大 yaw 朝前（`gimbal_control.c` 的 `hold_angle = 0.0f`；
  ROS 侧关节零点也按"抬起朝前 = 0"标定，见 `usb_bridge.yaml`）。

## 2. 目标怎么算（问题所在）

```c
chassis_yaw = absolute_angle - relative_angle_unwrapped;   // 旧代码
```

- `absolute_angle` = 头部 HWT906 IMU 的**连续** yaw（`hwt_imu.c` 逐帧累加，
  全局量 `hwt906_info`，只在上电时初始化一次）；
- `relative_angle_unwrapped` = 大 yaw 编码器的**解缠**连续角（`gimbal_motor_unwrap()`，
  同样是只初始化一次的全局量 `gimbal_control`）；
- 跟随模式初始化（`gimbal_target_transit()`）把这个 `chassis_yaw` 直接当世界角目标
  （`rc_absolute_angle_set = chassis_yaw`），随后 `gimbal_absolute_angle_limit()`
  每周期用同一公式维持。

## 3. 现象与根因

**现象**：抬 roll 后大 yaw 停在一个偏掉的角度（2026-11-23 实测关节 −80.5°，离朝前 81°），
底盘前进方向与头朝向对不上；断电/复位/重烧后消失，跑一轮导航后再次出现。

**根因**：两个累计角的**标度差 1.6%**，差值 `chassis_yaw` 随累计转动一路漂移：

| 证据 | 数值 |
|---|---|
| 一个 25 s 慢扫包（`s2c_1123_a`）同段转动 | 编码器 −4500.6° vs IMU +4575.4°（比值 0.984） |
| 两次 DAP 快照之间头转 75.6° | `chassis_yaw` 变化 0.84°（1.9%） |
| 一轮导航的累计误差 | ≈ 1.6% × 4500° ≈ **72°** |
| 一天累计（约 2000 rad） | ≈ **29 rad（4.6 圈）** |

抬 roll 时 `chassis_yaw` 偏离真实底盘航向（本次 75.6°，取模后任意），世界角目标随之偏；
GYRO 环的误差用 `rad_format(目标 − 反馈)` 计算，318 圈的差被折叠成 0.4°，PID 判定"到位"，
于是把错误姿态保持住。复位把两个累计器清零 → 差值 0 → 恢复正常。

DAP 实测（抬 roll、保持）：

| 变量 | 值 |
|---|---|
| `mode` | **GYRO**（符合预期） |
| `relative_angle` | −1.4057 rad（−80.5°） |
| `relative_angle_set` | +0.0159 rad（+0.9°） |
| `relative_angle_unwrapped` | +1998.0624 rad（≡ +0.5° mod 2π） |
| `absolute_angle` | +2027.3152 rad |
| `absolute_angle_set` | +29.2687 rad |
| `chassis_yaw = absolute − unwrapped` | 29.2528 rad（真实值应 ≈0.1 rad） |

## 4. 修复（2026-11-23，已烧录验证）

只依赖**当前测量**的折叠角，不依赖累计历史：

| 文件 | 位置 | 改动 |
|---|---|---|
| `User/APP_Support/gimbal/gimbal_behaviour.c` | `gimbal_target_transit()` 跟随原点 | `chassis_yaw = rad_format(absolute − rad_format(relative))` |
| `User/APP/gimbal_task.c` | `gimbal_absolute_angle_limit()` | 同上 |
| `User/APP/gimbal_task.c` | `gimbal_feedforward_track_target()` | `ref_vel_cmd = rad_format(target − last) / dt`（目标跨 ±π/重基准时无假速度前馈） |

为什么这样够：`rad_format` 把 2π 整数倍抹平，误差只取决于此刻两个传感器测到的角度
（量级 0.1°），与"转过多少圈"无关。前馈差分同理；慢扫 180°/s 时每毫秒 0.18 rad，
折叠是空操作。

## 5. 验证

- 烧录（`openocd ... program sentinel_fw.elf verify reset`，verify OK）后，先慢扫累计
  **约 9700°**（桥侧关节连续值 +9720° 可证），再抬 roll：
  `raw = −176.16°`（朝前 −175.60°）、`raw − FWD = −0.56°` → **回朝前**；
- 同一累计量下旧固件会偏 ~155° 量级；
- 导航态一致性：慢扫角速度 **−177.8 vs −177.7 °/s**（新/旧固件），gimbal 模式同为 `0x12`；
- 编译体积：text −16 B，data/bss 不变。

## 6. 残留与后续

- **1.6% 标度差本身没有消除**：`Omni_chassis.c:74` 的底盘航向仍用解缠角，估计值仍会漂。
  核对过三个下游都对常量漂移不敏感：平移方向 `hwt − chassis_yaw` = 关节角（抵消）、
  航向保持的 target/fdb 同源（抵消）、CRUISE 强制 `CHASSIS_YAW_HOLD`（航向纠偏移被禁用）；
- 建议后续核对大 yaw 传动（皮带/齿比）是否真有 1.6% 偏差，或给编码器角加标度校正；
- 若再出现类似"抬 roll 姿态不对"，先断电/`reset run` 复位验证，再用
  `~/bags/r61_diag/dap_dump.sh` + `decode_gc.py` 抓 `gimbal_control` 快照。

## 7. 相关

- [`pitfalls.md`](pitfalls.md) #52（本条摘要）、#47（遥控接管与 roll 跟随）
- 回滚镜像：`~/bags/r61_diag/sentinel_fw_before_fix.elf`；现版：`sentinel_fw_fix3.elf`
