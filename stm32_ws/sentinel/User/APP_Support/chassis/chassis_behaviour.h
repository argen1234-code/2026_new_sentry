/**
  * @file       chassis_behaviour.h
  * @brief      底盘行为层接口声明
  * @note       行为层只消费统一 vehicle_cmd_t 和 roll 姿态联锁，不读取遥控/主机模式。
  */
#ifndef CHASSIS_BEHAVIOUR_H
#define CHASSIS_BEHAVIOUR_H

#include "chassis_task.h"
#include "struct_typedef.h"
#include "vehicle_cmd.h"

typedef enum
{
    CHASSIS_NO_MOVE,            // 底盘保持静止
    CHASSIS_FOLLOW_GIMBAL_YAW,  // 底盘跟随云台 yaw 角度
    CHASSIS_YAW_HOLD,           // 底盘 yaw 目标角闭环
    CHASSIS_SPIN,               // 旋转模式
} chassis_behaviour_e;

/**
  * @brief          根据统一车辆命令和 roll 联锁设置底盘行为模式
  * @retval         none
  */
extern void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode);

/**
  * @brief          根据当前底盘行为模式生成速度给定
  * @retval         none
  */
extern void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *angle_set,
                                          chassis_move_t *chassis_move_rc_to_vector);

/**
  * @brief          读取本轮底盘行为使用的命令快照（供控制层读取航向/前馈标志）
  * @retval         只读命令快照；在 chassis_behaviour_mode_set() 后有效
  */
extern const vehicle_cmd_t *chassis_behaviour_command(void);

// 全局变量，用于存储底盘行为模式
extern chassis_behaviour_e chassis_behaviour_mode;

#endif
