/**
  * @file       legacy_bridge.h
  * @brief      上位机（Jetson）USB 桥：与遥控并列的输入 + 状态回传
  * @details    设计原则（重要）：
  *              - 上位机只提供“次顶层”语义：底盘平移速度、大 yaw 角速度、高层模式；
  *              - 不写关节角、不写电流、不绕过任何机械联锁（抬放安全角/反馈/底盘静止等）；
  *              - 遥控优先：遥控摇杆有输入或拨杆变化时，上位机命令立即失效并上报；
  *              - 上位机链路有效时，可代替 DBUS 作为“在线”依据（比赛时遥控被收走）。
  */

#ifndef LEGACY_BRIDGE_H
#define LEGACY_BRIDGE_H

#include <stdint.h>

#include "legacy_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 命令/链路超时（毫秒） */
#define LEGACY_BRIDGE_CMD_TIMEOUT_MS      100u
#define LEGACY_BRIDGE_LINK_TIMEOUT_MS     500u

/* 状态回传周期（毫秒） */
#define LEGACY_BRIDGE_STATE_PERIOD_MS     20u
#define LEGACY_BRIDGE_GIMBAL_PERIOD_MS    10u
#define LEGACY_BRIDGE_HEARTBEAT_PERIOD_MS 100u

/* 遥控接管判据：摇杆超过该计数视为人在操作 */
#define LEGACY_BRIDGE_RC_DEADBAND         40

/**
 * @brief 上位机控制输入（behavior 层读取）
 */
typedef struct
{
    uint8_t active;         /**< 命令新鲜且 VALID：可以读取数值 */
    uint8_t motion_enable;  /**< 允许运动：MOTION_ENABLE + 版本匹配 + 未被遥控接管 */
    uint8_t mode;           /**< LEGACY_HOST_MODE_*（上位机专用模式） */
    uint8_t overridden;     /**< 1 = 已被遥控接管，上位机命令失效 */
    float vx_mps;           /**< 底盘平移 x（车体系） */
    float vy_mps;           /**< 底盘平移 y（车体系） */
    float yaw_rate_rps;     /**< 展开态：大 yaw 角速度 */
    uint32_t last_cmd_ms;   /**< 最近一次有效命令的时间戳 */
    uint8_t roll_toggle;    /**< gimbal_status bit0：roll 抬起/收起请求电平（上升沿触发） */
} host_ctrl_t;

/** @brief 初始化 */
void legacy_bridge_init(void);

/**
 * @brief 喂入 USB CDC 收到的字节
 * @param[in] data 字节
 * @param[in] len  长度
 * @param[in] pass 非本协议字节的透传回调（交给 uproto），可为 NULL
 * @param[in] user 透传回调上下文
 */
void legacy_bridge_feed_rx(const uint8_t *data,
                           uint32_t len,
                           legacy_pass_fn pass,
                           void *user);

/**
 * @brief 周期调用（建议 10 ms 以内）：超时判定、遥控优先级、状态帧发送
 */
void legacy_bridge_tick(void);

/** @brief 读取上位机控制输入（只读，永不为 NULL） */
const host_ctrl_t *legacy_bridge_host_ctrl(void);

/** @brief 上位机链路是否有效（用于代替 DBUS 在线判定） */
uint8_t legacy_bridge_host_link_active(void);

/** @brief 是否已被遥控接管 */
uint8_t legacy_bridge_rc_override_active(void);

#ifdef __cplusplus
}
#endif

#endif /* LEGACY_BRIDGE_H */
