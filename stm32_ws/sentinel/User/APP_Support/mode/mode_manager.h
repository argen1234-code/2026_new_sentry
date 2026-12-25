/**
  * @file       mode_manager.h
  * @brief      控制源仲裁与统一车辆命令发布
  * @note       优先级：接管等待 > 主机（链路有效且未被遥控接管）> 遥控 > 失效保护。
  */
#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <stdint.h>
#include "vehicle_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化模式层、仲裁状态和安全默认命令。 */
void vehicle_mode_init(void);

/** @brief 在云台 1 kHz 任务周期中调用：刷新仲裁结果并发布统一命令快照。 */
void vehicle_mode_update(void);

/** @brief 从其他任务读取一致的车辆命令快照。 */
void vehicle_cmd_get(vehicle_cmd_t *out);

/** @brief 云台任务内部读取当前命令（同一写者上下文，无撕裂）。 */
const vehicle_cmd_t *vehicle_cmd_active(void);

/** @brief 遥控/主机链路至少一路在线（用于云台/底盘控制许可）。 */
uint8_t vehicle_mode_link_ready(void);

/** @brief 兼容旧 gimbal_total_mode_get() 上报值：0 MOTIONLESS / 1 FOLLOW / 2 SPIN / 3 AUTO_SENTINEL。 */
vehicle_report_mode_e vehicle_mode_report_get(void);

/** @brief 当前是否处于遥控接管等待（主机 roll 动作尚未完成）。 */
uint8_t vehicle_takeover_pending_is_active(void);

#ifdef __cplusplus
}
#endif

#endif /* MODE_MANAGER_H */
