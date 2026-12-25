/**
  * @file       host_mode.h
  * @brief      上位机模式层：把 host_ctrl_t 解析成统一 vehicle_cmd_t
  * @note       协议模式号 0..5 的整车语义全部集中在本文件；行为层不再判断 host->mode。
  */
#ifndef HOST_MODE_H
#define HOST_MODE_H

#include <stdint.h>
#include "legacy_bridge.h"
#include "vehicle_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 清空主机 roll_toggle 边沿历史。 */
void host_mode_init(void);

/**
  * @brief 将一帧主机控制输入展开为车辆命令。
  * @param[in]  host 主机控制缓存（由 legacy_bridge 维护）
  * @param[out] out  输出的车辆命令
  */
void host_mode_apply(const host_ctrl_t *host, vehicle_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* HOST_MODE_H */
