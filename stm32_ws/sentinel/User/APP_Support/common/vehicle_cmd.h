/**
  * @file       vehicle_cmd.h
  * @brief      模式层与行为层之间的统一车辆命令接口
  * @note       模式层（遥控/上位机）只负责把各自输入解析成 vehicle_cmd_t；
  *             行为层只消费 vehicle_cmd_t 和硬件反馈，不读取遥控拨杆或主机模式。
  *             角度单位统一为 rad、rad/s，速度单位统一为 m/s，长度 m。
  */
#ifndef VEHICLE_CMD_H
#define VEHICLE_CMD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 当前生效的控制源。 */
typedef enum
{
    CONTROL_SOURCE_NONE = 0,
    CONTROL_SOURCE_RC,
    CONTROL_SOURCE_HOST,
    CONTROL_SOURCE_TAKEOVER_WAIT,
    CONTROL_SOURCE_FAILSAFE,
} control_source_e;

/** @brief 云台执行行为意图。 */
typedef enum
{
    GIMBAL_CMD_STOP = 0,
    GIMBAL_CMD_FOLLOW,
    GIMBAL_CMD_SCAN,
} gimbal_cmd_e;

/** @brief 云台电机力矩/姿态授权。 */
typedef enum
{
    GIMBAL_AUTHORITY_ZERO_TORQUE = 0, /* 全轴零力矩 */
    GIMBAL_AUTHORITY_HOLD_POSTURE,    /* 姿态保持停止：roll 保持目标姿态，大 yaw 零速保持 */
    GIMBAL_AUTHORITY_ACTIVE,          /* 正常执行云台行为 */
} gimbal_authority_e;

/** @brief roll 姿态请求（持久请求或边沿脉冲）。 */
typedef enum
{
    ROLL_POSTURE_NO_CHANGE = 0,
    ROLL_POSTURE_TOGGLE, /* 上升沿/边沿触发，翻转当前 roll 目标 */
    ROLL_POSTURE_LOWER,  /* 请求 roll 落到收起位（过洞模式使用） */
    ROLL_POSTURE_LIFT,   /* 请求 roll 抬到抬起位 */
} roll_posture_cmd_e;

/** @brief 底盘行为意图。 */
typedef enum
{
    CHASSIS_CMD_STOP = 0,
    CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL, /* 平移；roll 收起时行为层落为 YAW_HOLD，抬起时跟随云台 yaw */
    CHASSIS_CMD_TRANSLATE_YAW_HOLD,      /* 平移 + 航向保持 */
    CHASSIS_CMD_SPIN,                    /* 平移 + 小陀螺 */
} chassis_cmd_e;

/** @brief 兼容旧协议/gimbal_total_mode 的上报模式值。 */
typedef enum
{
    VEHICLE_REPORT_MOTIONLESS = 0,
    VEHICLE_REPORT_FOLLOW = 1,
    VEHICLE_REPORT_SPIN = 2,
    VEHICLE_REPORT_AUTO_SENTINEL = 3,
} vehicle_report_mode_e;

/** @brief 一帧完整、来源无关的车辆命令。 */
typedef struct
{
    control_source_e source;
    uint8_t link_ready; /* 遥控或主机链路至少一路在线 */

    /* 云台意图 */
    gimbal_cmd_e gimbal_cmd;
    gimbal_authority_e gimbal_authority;
    uint8_t gimbal_requires_lifted; /* 1: 仅 roll 抬起时执行，否则安全保持停止 */
    float gimbal_yaw_rate_rps;      /* 手动/主机注入大 yaw 角速度，rad/s */
    float gimbal_pitch_rate_rps;    /* 手动 pitch 角速度，rad/s */

    /* roll 姿态意图 */
    uint8_t roll_control_allowed;
    roll_posture_cmd_e roll_posture_cmd;

    /* 底盘意图 */
    chassis_cmd_e chassis_cmd;
    uint8_t chassis_requires_lifted; /* 1: roll 未抬起时底盘停止 */
    uint8_t chassis_requires_lowered;/* 1: roll 未收起时底盘停止（过洞模式） */
    uint8_t yaw_hold_passive;        /* 1: YAW_HOLD 不主动纠偏（主机 CRUISE 兼容行为） */
    uint8_t nav_ff_boost;            /* 1: 启用主机导航摩擦前馈倍率 */
    float chassis_vx_mps;            /* 车体系平移 x，m/s */
    float chassis_vy_mps;            /* 车体系平移 y，m/s */
    float chassis_yaw_rate_rps;      /* 航向保持模式手动角速度，rad/s */

    /* 发射意图 */
    uint8_t shooter_friction_enable;
    uint8_t shooter_strum_enable;
} vehicle_cmd_t;

#ifdef __cplusplus
}
#endif

#endif /* VEHICLE_CMD_H */
