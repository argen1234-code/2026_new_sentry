/**
  * @file       chassis_behaviour.c
  * @brief      底盘行为层实现
  * @note       输入只有统一 vehicle_cmd_t 快照、roll 姿态/安全联锁和本车参数；
  *             不再包含遥控通道解析、主机模式判断或 RC 输入滤波。
  */
#include "chassis_behaviour.h"

#include <math.h>
#include <stdbool.h>

#include "gimbal_behaviour.h"
#include "mode_manager.h"
#include "robot_param.h"
#include "stm32h7xx_hal.h"

static vehicle_cmd_t s_chassis_cmd;

chassis_behaviour_e chassis_behaviour_mode = CHASSIS_NO_MOVE;

const vehicle_cmd_t *chassis_behaviour_command(void)
{
    return &s_chassis_cmd;
}

/**
  * @brief          设置底盘行为模式
  * @retval         none
  */
void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode)
{
    chassis_behaviour_e next_mode = CHASSIS_NO_MOVE;

    if (chassis_move_mode == NULL)
    {
        return;
    }

    vehicle_cmd_get(&s_chassis_cmd);

    /* roll 安全角对齐或抬放动作期间底盘禁止平移；但主动 YAW_HOLD(过洞/出洞过渡)
     * 在 roll 抬起/放下期间仍允许保持航向，避免抬 roll 反作用力矩把底盘拧偏。 */
    if (!gimbal_roll_safe_yaw_request_is_active())
    {
        if (gimbal_roll_motion_is_active() &&
            s_chassis_cmd.chassis_cmd == CHASSIS_CMD_TRANSLATE_YAW_HOLD &&
            s_chassis_cmd.yaw_hold_passive == 0u)
        {
            next_mode = CHASSIS_YAW_HOLD;
        }
        else if (!gimbal_roll_motion_is_active())
        {
        switch (s_chassis_cmd.chassis_cmd)
        {
        case CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL:
            if ((s_chassis_cmd.chassis_requires_lifted != 0u) &&
                !gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_NO_MOVE;
            }
            else if (!gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_YAW_HOLD;
            }
            else
            {
                next_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            }
            break;

        case CHASSIS_CMD_TRANSLATE_YAW_HOLD:
            if ((s_chassis_cmd.chassis_requires_lifted != 0u) &&
                !gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_NO_MOVE;
            }
            else if ((s_chassis_cmd.chassis_requires_lowered != 0u) &&
                     gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_NO_MOVE;
            }
            else
            {
                next_mode = CHASSIS_YAW_HOLD;
            }
            break;

        case CHASSIS_CMD_SPIN:
            if ((s_chassis_cmd.chassis_requires_lifted != 0u) &&
                !gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_NO_MOVE;
            }
            else if ((s_chassis_cmd.chassis_requires_lowered != 0u) &&
                     gimbal_roll_is_lifted())
            {
                next_mode = CHASSIS_NO_MOVE;
            }
            else
            {
                next_mode = CHASSIS_SPIN;
            }
            break;

        case CHASSIS_CMD_STOP:
        default:
            next_mode = CHASSIS_NO_MOVE;
            break;
        }
        }
    }

    chassis_behaviour_mode = next_mode;

    switch (chassis_behaviour_mode)
    {
    case CHASSIS_NO_MOVE:
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_NO_MOVE;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_FOLLOW_GIMBAL_YAW;
        break;
    case CHASSIS_YAW_HOLD:
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_YAW_HOLD;
        break;
    case CHASSIS_SPIN:
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_SPIN;
        break;
    default:
        chassis_behaviour_mode = CHASSIS_NO_MOVE;
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_NO_MOVE;
        break;
    }
}

/**
  * @brief          根据当前行为模式生成底盘速度给定
  * @retval         none
  */
void chassis_behaviour_control_set(fp32 *vx_set, fp32 *vy_set, fp32 *wz_set,
                                   chassis_move_t *chassis_move_rc_to_vector)
{
    uint32_t elapsed_ms;
    float phase;

    if ((vx_set == NULL) || (vy_set == NULL) || (wz_set == NULL) ||
        (chassis_move_rc_to_vector == NULL))
    {
        return;
    }

    *vx_set = 0.0f;
    *vy_set = 0.0f;
    *wz_set = 0.0f;

    if (chassis_behaviour_mode != CHASSIS_SPIN)
    {
        chassis_move_rc_to_vector->spin_wave_active = 0U;
    }

    switch (chassis_behaviour_mode)
    {
    case CHASSIS_NO_MOVE:
        break;

    case CHASSIS_FOLLOW_GIMBAL_YAW:
        *vx_set = s_chassis_cmd.chassis_vx_mps;
        *vy_set = s_chassis_cmd.chassis_vy_mps;
        break;

    case CHASSIS_YAW_HOLD:
        *vx_set = gimbal_roll_motion_is_active() ? 0.0f : s_chassis_cmd.chassis_vx_mps;
        *vy_set = gimbal_roll_motion_is_active() ? 0.0f : s_chassis_cmd.chassis_vy_mps;
        *wz_set = s_chassis_cmd.chassis_yaw_rate_rps;
        break;

    case CHASSIS_SPIN:
        *vx_set = s_chassis_cmd.chassis_vx_mps;
        *vy_set = s_chassis_cmd.chassis_vy_mps;
        if (!chassis_move_rc_to_vector->spin_wave_active)
        {
            chassis_move_rc_to_vector->spin_start_tick = HAL_GetTick();
            chassis_move_rc_to_vector->spin_wave_active = 1U;
        }
        elapsed_ms = HAL_GetTick() - chassis_move_rc_to_vector->spin_start_tick;
        phase = 2.0f * PI *
                ((float)(elapsed_ms % CHASSIS_SPIN_PERIOD_MS) /
                 (float)CHASSIS_SPIN_PERIOD_MS);
        *wz_set = CHASSIS_SPIN_DIRECTION *
                  (CHASSIS_SPIN_MIN_SPEED +
                   0.5f * (CHASSIS_SPIN_SPEED - CHASSIS_SPIN_MIN_SPEED) *
                   (1.0f + sinf(phase)));
        break;

    default:
        break;
    }
}
