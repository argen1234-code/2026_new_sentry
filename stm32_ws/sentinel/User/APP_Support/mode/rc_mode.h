/**
  * @file       rc_mode.h
  * @brief      遥控器模式层：把遥控拨杆/摇杆/鼠标解析成统一 vehicle_cmd_t
  * @note       本层只做模式与输入映射，不读取电机反馈、不直接写 roll 姿态；
  *             roll 安全角/抬放联锁由行为层统一执行。
  */
#ifndef RC_MODE_H
#define RC_MODE_H

#include <stdint.h>
#include "vehicle_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 模式层需要的归一化遥控输入（由 mode_manager 从 RC_ctrl_t 填充）。 */
typedef struct
{
    uint8_t online;       /* 1: 遥控链路有效 */
    uint16_t s0;          /* GIMBAL_MODE_CHANNEL 原始值：1=up 2=down 3=mid */
    uint16_t s1;          /* SHOOT_RC_MODE_CHANNEL 原始值 */
    int16_t yaw_ch;       /* 云台 yaw 通道计数 */
    int16_t pitch_ch;     /* 云台 pitch 通道计数 */
    int16_t chassis_x_ch; /* 底盘 x 通道计数 */
    int16_t chassis_y_ch; /* 底盘 y 通道计数 */
    int16_t chassis_wz_ch;/* 底盘旋转/航向保持通道计数 */
    int16_t mouse_x;
    int16_t mouse_y;
    uint8_t front_key;
    uint8_t back_key;
    uint8_t left_key;
    uint8_t right_key;
} rc_mode_input_t;

/** @brief 清空拨杆历史、摩擦轮/拨弹状态和底盘摇杆滤波器。 */
void rc_mode_init(void);

/** @brief 主机接管或接管等待期间调用：关闭拨弹/摩擦轮，保留拨杆历史。 */
void rc_mode_suspend(void);

/**
  * @brief 更新遥控器模式层。
  * @param[in]  in      归一化遥控输入，可为 NULL
  * @param[in]  now_ms  当前时间戳 ms
  * @param[out] out     输出车辆命令
  */
void rc_mode_update(const rc_mode_input_t *in, uint32_t now_ms, vehicle_cmd_t *out);

#ifdef __cplusplus
}
#endif

#endif /* RC_MODE_H */
