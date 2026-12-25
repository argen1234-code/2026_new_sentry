/**
  * @file       gimbal_behaviour.c
  * @brief      云台行为模式控制
  * @note       将遥控器、自瞄和 roll 状态转换为模式、目标来源、安全姿态与扫描目标。
  */
#include "gimbal_behaviour.h"
#include "auto_aim.h"
#include "target_curve.h"
#include "bsp_fdcan.h"
#include "detect_task.h"
#include "user_lib.h"
#include "stm32h7xx_hal.h"
#include "../mode/mode_manager.h"
#include "../common/vehicle_cmd.h"
#include <math.h>

volatile gimbal_behaviour_e gimbal_behaviour = GIMBAL_ZERO_FORCE;
#define gimbal_roll_lifted           (gimbal_control.behaviour_state.roll_lifted)
#define gimbal_roll_target_lifted    (gimbal_control.behaviour_state.roll_target_lifted)
#define gimbal_roll_motion_active    (gimbal_control.behaviour_state.roll_motion_active)
#define gimbal_roll_state_initialized (gimbal_control.behaviour_state.roll_state_initialized)
#define gimbal_roll_control_allowed  (gimbal_control.behaviour_state.roll_control_allowed)
#define gimbal_roll_safe_yaw_request (gimbal_control.behaviour_state.roll_safe_yaw_pending)

/* ========================= roll 姿态状态机（行为层内部） =========================
 * 只消费 vehicle_cmd_t 的 roll_control_allowed / roll_posture_cmd 与射手使能，
 * 负责安全角对齐、抬放动作和反馈位置同步；不读取遥控拨杆或主机模式。
 */
static bool s_roll_pending_target_lifted = false;

static bool gimbal_roll_feedback_valid(void)
{
    const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
    const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
    const uint32_t now = HAL_GetTick();

    return !toe_is_error(YAW_GIMBAL_MOTOR_TOE) &&
           !toe_is_error(ROLL_GIMBAL_MOTOR_TOE) &&
           (yaw_measure->fdb.last_fdb_time != 0U) &&
           (roll_measure->fdb.last_fdb_time != 0U) &&
           ((now - yaw_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS) &&
           ((now - roll_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS);
}

static void gimbal_posture_apply_command(const vehicle_cmd_t *cmd)
{
    roll_posture_cmd_e req;
    bool desired_target;

    if (cmd == 0)
    {
        gimbal_roll_control_allowed = false;
        gimbal_roll_safe_yaw_request = false;
        return;
    }

    gimbal_roll_control_allowed =
        (uint8_t)((cmd->roll_control_allowed != 0u) &&
                  (cmd->gimbal_authority != GIMBAL_AUTHORITY_ZERO_TORQUE));
    if (gimbal_roll_control_allowed == false)
    {
        gimbal_roll_safe_yaw_request = false;
        return;
    }

    req = cmd->roll_posture_cmd;
    if (req == ROLL_POSTURE_NO_CHANGE)
    {
        return;
    }

    if (gimbal_roll_motion_active)
    {
        return;
    }

    if (req == ROLL_POSTURE_TOGGLE)
    {
        desired_target = !gimbal_roll_lifted;
    }
    else if (req == ROLL_POSTURE_LOWER)
    {
        desired_target = false;
        if ((gimbal_roll_lifted == false) && (gimbal_roll_target_lifted == false))
        {
            return;
        }
    }
    else if (req == ROLL_POSTURE_LIFT)
    {
        desired_target = true;
        if ((gimbal_roll_lifted != false) && (gimbal_roll_target_lifted != false))
        {
            return;
        }
    }
    else
    {
        return;
    }

    if ((gimbal_roll_safe_yaw_request != false) &&
        (s_roll_pending_target_lifted == desired_target))
    {
        return;
    }

    if (!gimbal_roll_feedback_valid())
    {
        return;
    }
    if (gimbal_roll_lifted &&
        ((cmd->shooter_friction_enable != 0u) || (cmd->shooter_strum_enable != 0u)))
    {
        return;
    }

    s_roll_pending_target_lifted = desired_target;
    gimbal_roll_safe_yaw_request = true;
}

static void gimbal_roll_safe_yaw_process(const vehicle_cmd_t *cmd)
{
    const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
    const float angle_error = rad_format(yaw_measure->fdb.pos - GIMBAL_ROLL_YAW_SAFE_ANGLE_RAD);

    if (gimbal_roll_safe_yaw_request == false)
    {
        return;
    }

    if ((cmd == 0) || (!gimbal_roll_feedback_valid()) ||
        (gimbal_roll_lifted &&
         ((cmd->shooter_friction_enable != 0u) || (cmd->shooter_strum_enable != 0u))))
    {
        gimbal_roll_safe_yaw_request = false;
    }
    else if (!gimbal_roll_motion_active &&
             (fabsf(angle_error) <= GIMBAL_ROLL_YAW_TRIGGER_TOLERANCE_RAD))
    {
        gimbal_roll_target_lifted = s_roll_pending_target_lifted;
        gimbal_roll_motion_active = true;
        gimbal_roll_safe_yaw_request = false;
    }
}

static void gimbal_roll_update_feedback(void)
{
    const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
    const uint32_t now = HAL_GetTick();
    const bool feedback_ready =
        !toe_is_error(ROLL_GIMBAL_MOTOR_TOE) &&
        (roll_measure->fdb.last_fdb_time != 0U) &&
        ((now - roll_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS);

    if (gimbal_roll_motion_active || !feedback_ready)
    {
        return;
    }

    if (fabsf(roll_measure->fdb.pos - GIMBAL_ROLL_LIFT_ANGLE_RAD) <=
        GIMBAL_ROLL_ARRIVE_ERROR_RAD)
    {
        gimbal_roll_lifted = true;
        gimbal_roll_target_lifted = true;
        gimbal_roll_state_initialized = true;
    }
    else if (fabsf(roll_measure->fdb.pos - GIMBAL_ROLL_LOWER_ANGLE_RAD) <=
             GIMBAL_ROLL_ARRIVE_ERROR_RAD)
    {
        gimbal_roll_lifted = false;
        gimbal_roll_target_lifted = false;
        gimbal_roll_state_initialized = true;
    }
}

bool gimbal_roll_is_lifted(void)
{
    return gimbal_roll_lifted;
}

bool gimbal_roll_target_is_lifted(void)
{
    return gimbal_roll_target_lifted;
}

bool gimbal_roll_motion_is_active(void)
{
    return gimbal_roll_motion_active;
}

bool gimbal_roll_control_is_allowed(void)
{
    return gimbal_roll_control_allowed;
}

bool gimbal_roll_safe_yaw_request_is_active(void)
{
    return gimbal_roll_safe_yaw_request;
}

bool gimbal_small_yaw_control_is_allowed(void)
{
    const bool roll_motion_hold = gimbal_roll_motion_active;

    return gimbal_roll_control_allowed &&
           (roll_motion_hold || !gimbal_roll_target_lifted ||
            !gimbal_roll_lifted ||
            ((gimbal_behaviour != GIMBAL_MOTIONLESS) &&
             (gimbal_behaviour != GIMBAL_ZERO_FORCE)));
}

void gimbal_roll_motion_complete(void)
{
    gimbal_roll_lifted = gimbal_roll_target_lifted;
    gimbal_roll_motion_active = false;
}

void gimbal_roll_motion_cancel(void)
{
    gimbal_roll_target_lifted = gimbal_roll_lifted;
    gimbal_roll_motion_active = false;
}

/**
  * @brief          读取模式层给出的云台手动角速度并转换为每周期角度增量
  * @retval         none
  */
static void gimbal_read_manual_input(float *yaw, float *pitch, gimbal_control_t *control)
{
    const vehicle_cmd_t *cmd;
    const float control_dt = (float)GIMBAL_CONTROL_TIME * 0.001f;

    (void)control;
    if ((yaw == 0) || (pitch == 0))
    {
        return;
    }

    cmd = vehicle_cmd_active();
    if (cmd == 0)
    {
        *yaw = 0.0f;
        *pitch = 0.0f;
        return;
    }

    *yaw = cmd->gimbal_yaw_rate_rps * control_dt;
    *pitch = cmd->gimbal_pitch_rate_rps * control_dt;
}

/**
  * @brief          设置云台行为模式对应的电机控制模式
  * @retval         none
  */
void gimbal_behaviour_mode_set(gimbal_control_t *control)
{
    if (control == 0)
    {
        return;
    }

    gimbal_behavour_set(control);

    switch (gimbal_behaviour)
    {
    case GIMBAL_ZERO_FORCE:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_RAW;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_RAW;
        break;

    case GIMBAL_INIT:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
        break;

    case GIMBAL_CALI:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_RAW;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_RAW;
        break;

    case GIMBAL_ABSOLUTE_ANGLE:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
        break;

    case GIMBAL_RELATIVE_ANGLE:
        control->gimbal_yaw_motor.mode = gimbal_roll_lifted ?
                                         GIMBAL_MOTOR_GYRO : GIMBAL_MOTOR_ENCODE;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
        break;

    case GIMBAL_AUTO_SENTINEL:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
        break;

    case GIMBAL_DEBUG:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
        control->gimbal_pitch_motor.mode = GIMBAL_MOTOR_ENCODE;
        break;

    case GIMBAL_MOTIONLESS:
    default:
        if (gimbal_roll_control_allowed &&
            (gimbal_roll_motion_active || !gimbal_roll_lifted))
        {
            control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_ENCODE;
        }
        else if (gimbal_roll_control_allowed && gimbal_roll_lifted)
        {
            /* 姿态保持停止：大 yaw 以当前绝对航向为目标，保持 0 角速度不转动。 */
            control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
        }
        else
        {
            control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_RAW;
        }
        control->gimbal_pitch_motor.mode =
            gimbal_roll_motion_active ?
            GIMBAL_MOTOR_ENCODE : GIMBAL_MOTOR_RAW;
        break;
    }
    if (gimbal_roll_control_allowed &&
        (gimbal_roll_safe_yaw_request || gimbal_roll_motion_active))
    {
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_ENCODE;
    }
}

/**
  * @brief          根据云台行为模式生成两轴角度增量
  * @retval         none
  */
void gimbal_behaviour_control_set(float *add_yaw, float *add_pitch, gimbal_control_t *control)
{
    if (add_yaw == 0 || add_pitch == 0 || control == 0)
    {
        return;
    }

    switch (gimbal_behaviour)
    {
    case GIMBAL_ZERO_FORCE:
        gimbal_zero_force_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_INIT:
        gimbal_init_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_CALI:
        gimbal_cali_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_ABSOLUTE_ANGLE:
        gimbal_absolute_angle_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_RELATIVE_ANGLE:
        gimbal_relative_angle_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_MOTIONLESS:
        gimbal_motionless_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_AUTO_SENTINEL:
        gimbal_auto_sentinel_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_DEBUG:
        gimbal_motionless_control(add_yaw, add_pitch, control);
        break;
    default:
        *add_yaw = 0.0f;
        *add_pitch = 0.0f;
        break;
    }
}

/**
  * @brief          输出云台对底盘停止的联动请求
  * @retval         none
  */
bool gimbal_cmd_to_chassis_stop(void)
{
    return (gimbal_behaviour == GIMBAL_INIT ||
            gimbal_behaviour == GIMBAL_CALI ||
            gimbal_behaviour == GIMBAL_MOTIONLESS ||
            gimbal_behaviour == GIMBAL_ZERO_FORCE);
}

/**
  * @brief          输出云台对底盘停止的联动请求
  * @retval         none
  */
bool gimbal_cmd_to_shoot_stop(void)
{
    return (gimbal_behaviour == GIMBAL_INIT ||
            gimbal_behaviour == GIMBAL_CALI ||
            gimbal_behaviour == GIMBAL_ZERO_FORCE ||
            gimbal_behaviour == GIMBAL_MOTIONLESS);
}

/* 达妙电机反馈 state 高 4 位是故障码：1 = 已使能，13(0xD) = 通讯丢失（锁存故障）。
 * 锁存后单发 0xFC 使能无效，必须先发 0xFB 清除错误、再发 0xFC 使能；两帧连续下发，
 * 与电控 double_yaw_pitch.c 的 Motor_clear_err() + Motor_enable() 做法一致
 * （实测清错后 state 会先变 0=无故障未使能，所以使能不能以 state==13 为前提）。
 * 只对进入时 state==13 的电机动作；其他故障码（8..12、14）与健康电机一律不碰。 */
#define DM_FEEDBACK_STATE_NOT_ENABLED 13U

static const struct
{
    uint8_t index;
    FDCAN_HandleTypeDef *hcan;
    uint16_t can_id;
} gimbal_enable_motors[] = {
    {SHOOT_STRUM_MIT_INDEX, &hfdcan2, DM_STRUM_CAN_ID},
    {GIMBAL_YAW_MIT_INDEX, &hfdcan1, DM_BIG_YAW_CAN_ID},
    {GIMBAL_PITCH_MIT_INDEX, &hfdcan2, DM_PIT_CAN_ID},
    {GIMBAL_ROLL_MIT_INDEX, &hfdcan2, DM_ROLL_CAN_ID},
};

#define GIMBAL_ENABLE_MOTOR_NUM \
    ((uint8_t)(sizeof(gimbal_enable_motors) / sizeof(gimbal_enable_motors[0])))

static bool gimbal_motor_feedback_fresh(const MITMeasure_t *m, uint32_t now)
{
    return (m->fdb.last_fdb_time != 0U) &&
           ((uint32_t)(now - m->fdb.last_fdb_time) <= 100U);
}

/**
  * @brief          模式切换时检查锁存故障的云台电机：清错 + 使能
  * @note           仅当反馈新鲜（≤100 ms）且进入时 state==13：先发 0xFB 再发 0xFC，
  *                 两帧连续下发（清错后电机上报 0，不能拿 state==13 作为使能前提）。
  *                 200 ms 防抖，避免同一轮反复发送。
  */
static void gimbal_motor_enable_check(void)
{
    static uint32_t last_check_ms = 0U;
    const uint32_t now = HAL_GetTick();

    if ((last_check_ms != 0U) && ((uint32_t)(now - last_check_ms) < 200U))
    {
        return; /* 200 ms 防抖，避免同一轮反复发送 */
    }
    last_check_ms = now;

    for (uint8_t i = 0U; i < GIMBAL_ENABLE_MOTOR_NUM; i++)
    {
        const MITMeasure_t *m = &MIT_MOTOR_MEASURE[gimbal_enable_motors[i].index];

        if (gimbal_motor_feedback_fresh(m, now) &&
            (m->fdb.state == DM_FEEDBACK_STATE_NOT_ENABLED))
        {
            Motor_Clear_err(gimbal_enable_motors[i].hcan, gimbal_enable_motors[i].can_id);
            Motor_ENABLE(gimbal_enable_motors[i].hcan, gimbal_enable_motors[i].can_id);
        }
    }
}

/**
  * @brief          更新云台行为状态机
  * @retval         none
  */
void gimbal_behavour_set(gimbal_control_t *control)
{
    static unsigned int init_time = 0U;
    static unsigned int init_stop_time = 0U;
    static bool yaw_origin_allowed = false;
    const vehicle_cmd_t *cmd;

    if (control == 0)
    {
        return;
    }

    cmd = vehicle_cmd_active();
    gimbal_posture_apply_command(cmd);

    if ((cmd == 0) ||
        (cmd->gimbal_authority == GIMBAL_AUTHORITY_ZERO_TORQUE) ||
        (cmd->source == CONTROL_SOURCE_FAILSAFE) ||
        (cmd->source == CONTROL_SOURCE_NONE))
    {
        gimbal_behaviour = GIMBAL_ZERO_FORCE;
        gimbal_roll_safe_yaw_request = false;
        yaw_origin_allowed = false;
        init_time = 0U;
        init_stop_time = 0U;
        gimbal_roll_update_feedback();
        return;
    }

    gimbal_roll_safe_yaw_process(cmd);

    /* 检查并补发丢失的使能帧（仅 state==13，健康电机不碰；函数内 200 ms 防抖）。 */
    gimbal_motor_enable_check();
    gimbal_roll_update_feedback();

    {
        const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
        const uint32_t now = HAL_GetTick();
        const float yaw_error = rad_format(yaw_measure->fdb.pos - GIMBAL_ROLL_YAW_SAFE_ANGLE_RAD);
        const bool yaw_feedback_ready =
            !toe_is_error(YAW_GIMBAL_MOTOR_TOE) &&
            (yaw_measure->fdb.last_fdb_time != 0U) &&
            ((now - yaw_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS);

        if (!yaw_feedback_ready || (gimbal_roll_control_allowed == false))
        {
            yaw_origin_allowed = false;
        }
        else if ((fabsf(yaw_error) <= GIMBAL_YAW_ORIGIN_TOLERANCE) ||
                 (gimbal_roll_motion_active && !gimbal_roll_target_lifted))
        {
            yaw_origin_allowed = true;
        }

        /* 安全角只决定首次使能；使能后由编码器闭环持续回位。 */
        if (!gimbal_roll_lifted && !gimbal_roll_motion_active &&
            !yaw_origin_allowed && !gimbal_roll_safe_yaw_request)
        {
            gimbal_behaviour = GIMBAL_ZERO_FORCE;
            return;
        }
    }

    if (gimbal_roll_motion_active && gimbal_behaviour == GIMBAL_ZERO_FORCE)
    {
        gimbal_behaviour = GIMBAL_MOTIONLESS;
    }

    if (gimbal_behaviour == GIMBAL_CALI &&
        control->gimbal_cali.step != 0U &&
        control->gimbal_cali.step != GIMBAL_CALI_END_STEP)
    {
        return;
    }

    if (control->gimbal_cali.step == GIMBAL_CALI_START_STEP)
    {
        gimbal_behaviour = GIMBAL_CALI;
        return;
    }

    if (gimbal_behaviour == GIMBAL_INIT)
    {
        if (fabsf(control->gimbal_yaw_motor.relative_angle - INIT_YAW_SET) < GIMBAL_INIT_ANGLE_ERROR &&
            fabsf(control->gimbal_pitch_motor.relative_angle - INIT_PITCH_SET) < GIMBAL_INIT_ANGLE_ERROR)
        {
            if (init_stop_time < GIMBAL_INIT_STOP_TIME)
            {
                init_stop_time++;
            }
        }
        else
        {
            if (init_time < GIMBAL_INIT_TIME)
            {
                init_time++;
            }
        }

        if (init_time < GIMBAL_INIT_TIME && init_stop_time < GIMBAL_INIT_STOP_TIME)
        {
            return;
        }

        init_time = 0U;
        init_stop_time = 0U;
    }

    if ((cmd->gimbal_authority == GIMBAL_AUTHORITY_HOLD_POSTURE) ||
        (cmd->gimbal_cmd == GIMBAL_CMD_STOP) ||
        ((cmd->gimbal_requires_lifted != 0u) && (gimbal_roll_lifted == false)))
    {
        gimbal_behaviour = GIMBAL_MOTIONLESS;
        return;
    }

    switch (cmd->gimbal_cmd)
    {
    case GIMBAL_CMD_FOLLOW:
        gimbal_behaviour = GIMBAL_RELATIVE_ANGLE;
        break;
    case GIMBAL_CMD_SCAN:
        gimbal_behaviour = GIMBAL_AUTO_SENTINEL;
        break;
    case GIMBAL_CMD_STOP:
    default:
        gimbal_behaviour = GIMBAL_MOTIONLESS;
        break;
    }
}

/**
  * @brief          无力模式云台角度增量清零
  * @retval         none
  */
void gimbal_zero_force_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    (void)control;

    if (yaw == 0 || pitch == 0)
    {
        return;
    }

    *yaw = 0.0f;
    *pitch = 0.0f;
}

/**
  * @brief          初始化模式云台回中控制量生成
  * @retval         none
  */
void gimbal_init_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    *yaw = (INIT_YAW_SET - control->gimbal_yaw_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;
    *pitch = (INIT_PITCH_SET - control->gimbal_pitch_motor.relative_angle) * GIMBAL_INIT_PITCH_SPEED;
}

/**
  * @brief          云台校准模式控制量生成
  * @retval         none
  */
void gimbal_cali_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    switch (control->gimbal_cali.step)
    {
    case GIMBAL_CALI_PITCH_MAX_STEP:
        *yaw = 0.0f;
        *pitch = GIMBAL_CALI_MOTOR_SET;
        break;
    case GIMBAL_CALI_PITCH_MIN_STEP:
        *yaw = 0.0f;
        *pitch = -GIMBAL_CALI_MOTOR_SET;
        break;
    case GIMBAL_CALI_YAW_MAX_STEP:
        *yaw = GIMBAL_CALI_MOTOR_SET;
        *pitch = 0.0f;
        break;
    case GIMBAL_CALI_YAW_MIN_STEP:
        *yaw = -GIMBAL_CALI_MOTOR_SET;
        *pitch = 0.0f;
        break;
    default:
        *yaw = 0.0f;
        *pitch = 0.0f;
        break;
    }
}

/**
  * @brief          绝对角模式云台角度增量生成
  * @retval         none
  */
void gimbal_absolute_angle_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    gimbal_read_manual_input(yaw, pitch, control);
}

/**
  * @brief          绝对角模式云台角度增量生成
  * @retval         none
  */
void gimbal_relative_angle_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    gimbal_read_manual_input(yaw, pitch, control);
}

/**
  * @brief          无力模式云台角度增量清零
  * @retval         none
  */
void gimbal_motionless_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    (void)control;

    if (yaw == 0 || pitch == 0)
    {
        return;
    }

    *yaw = 0.0f;
    *pitch = 0.0f;
}

/**
  * @brief          自动哨兵扫描模式的云台手动输入生成
  * @retval         none
  */
void gimbal_auto_sentinel_control(float *yaw, float *pitch, gimbal_control_t *control)
{
    float manual_yaw = 0.0f;
    float manual_pitch = 0.0f;

    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    gimbal_read_manual_input(&manual_yaw, &manual_pitch, control);
    *yaw = manual_yaw;
    *pitch = manual_pitch;
}

/* 行为目标：切换过渡、目标来源选择和扫描跟踪。 */

/**
 * @brief 处理跟随航向初始化与 roll 抬升后的 pitch 目标过渡。
 */
void gimbal_target_transit(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }
    gimbal_motor_t *yaw_motor = &control->gimbal_yaw_motor;
    gimbal_motor_t *pitch_motor = &control->gimbal_pitch_motor;
    gimbal_target_state_t *target = &control->target;
    const uint8_t auto_enable = (uint8_t)(gimbal_behaviour == GIMBAL_AUTO_SENTINEL && auto_aim_is_active());

    if ((gimbal_behaviour != GIMBAL_RELATIVE_ANGLE) || (gimbal_roll_is_lifted() == 0u))
    {
        target->follow_origin_init = 0u;
    }
    else if (target->follow_origin_init == 0u)
    {
        const float chassis_yaw = yaw_motor->absolute_angle - yaw_motor->relative_angle_unwrapped;
        yaw_motor->rc_absolute_angle_set = (target->last_behaviour == GIMBAL_AUTO_SENTINEL || target->last_behaviour == GIMBAL_DEBUG) ? yaw_motor->absolute_angle : chassis_yaw;
        yaw_motor->auto_absolute_angle_set = yaw_motor->rc_absolute_angle_set;
        if (target->last_behaviour == GIMBAL_AUTO_SENTINEL || target->last_behaviour == GIMBAL_DEBUG)
        {
            gimbal_feedforward_clear(yaw_motor);
        }
        target->follow_origin_init = 1u;
    }
    if ((gimbal_behaviour == GIMBAL_MOTIONLESS) &&
        (target->last_behaviour != GIMBAL_MOTIONLESS))
    {
        /* 进入姿态保持停止时把大 yaw 绝对目标锁在当前航向，实现零角速度保持。 */
        yaw_motor->rc_absolute_angle_set = yaw_motor->absolute_angle;
        yaw_motor->auto_absolute_angle_set = yaw_motor->absolute_angle;
        gimbal_feedforward_clear(yaw_motor);
    }
    target->last_behaviour = gimbal_behaviour;

    if (gimbal_roll_motion_is_active())
    {
        target->pitch_lift_mid_pending = (uint8_t)gimbal_roll_target_is_lifted();
    }
    else if (!gimbal_roll_is_lifted())
    {
        target->pitch_lift_mid_pending = 0U;
    }
    if (gimbal_feedback_ready(GIMBAL_AXIS_PITCH) && pitch_motor->mode == GIMBAL_MOTOR_ENCODE)
    {
        if (auto_enable && !pitch_motor->auto_control_enable)
        {
            pitch_motor->auto_relative_angle_set = pitch_motor->relative_angle;
            gimbal_feedforward_clear_source(pitch_motor, GIMBAL_CONTROL_SOURCE_AUTO);
        }
        if (gimbal_roll_motion_is_active())
        {
            pitch_motor->rc_relative_angle_set = PITCH_ROLL_SAFE_CONTROL_ANGLE_RAD;
            pitch_motor->auto_relative_angle_set = PITCH_ROLL_SAFE_CONTROL_ANGLE_RAD;
        }
        else if (target->pitch_lift_mid_pending)
        {
            pitch_motor->rc_relative_angle_set = PITCH_LIFT_MID_CONTROL_ANGLE_RAD;
            pitch_motor->auto_relative_angle_set = PITCH_LIFT_MID_CONTROL_ANGLE_RAD;
            gimbal_feedforward_clear(pitch_motor);
            target->pitch_lift_mid_pending = 0U;
        }
    }
}

/** @brief 设置单轴 RAW 目标并清除前馈来源。 */
void gimbal_motor_raw_target(gimbal_motor_t *motor, float add)
{
    if (motor == NULL)
    {
        return;
    }
    if (motor->axis == GIMBAL_AXIS_YAW || motor->axis == GIMBAL_AXIS_PITCH)
    {
        auto_aim_reset_delta_accum();
    }
    gimbal_feedforward_clear(motor);
    motor->rc_control_enable = 0U;
    motor->auto_control_enable = 0U;
    motor->raw_cmd = add;
}

/**
  * @brief          按轴设置编码角目标并执行对应限幅与目标规划
  * @retval         none
  */
void gimbal_relative_angle_limit(gimbal_motor_t *motor, float add)
{
    const uint8_t auto_enable = (uint8_t)(gimbal_behaviour == GIMBAL_AUTO_SENTINEL && auto_aim_is_active());
    const uint8_t rc_enable = (uint8_t)(!auto_enable || add != 0.0f);
    float rc_relative_angle_set;
    float desired_relative_angle;
    float auto_relative_angle_set;
    const float control_dt = (float)GIMBAL_CONTROL_TIME * 0.001f;

    if (motor == NULL)
    {
        return;
    }

    if (motor->axis != GIMBAL_AXIS_PITCH)
    {
        motor->rc_control_enable = 0U;
        motor->auto_control_enable = 0U;
        motor->relative_angle_set = add;
        motor->rc_relative_angle_set = add;
        motor->auto_relative_angle_set = add;
        gimbal_feedforward_clear(motor);
        return;
    }
    motor->rc_control_enable = rc_enable;
    motor->auto_control_enable = auto_enable;

    if (rc_enable != 0u)
    {
        rc_relative_angle_set = motor->rc_relative_angle_set + add;
    }
    else
    {
        rc_relative_angle_set = motor->relative_angle;
        gimbal_feedforward_clear_source(motor, GIMBAL_CONTROL_SOURCE_RC);
    }

    motor->rc_relative_angle_set = fp32_constrain(rc_relative_angle_set, motor->min_relative_angle, motor->max_relative_angle);
    motor->rc_absolute_angle_set = motor->rc_relative_angle_set;

    if (auto_enable != 0u)
    {
        desired_relative_angle = motor->relative_angle + auto_aim_get_pitch_err_rad();
        desired_relative_angle = fp32_constrain(desired_relative_angle, motor->min_relative_angle, motor->max_relative_angle);
        auto_relative_angle_set = TargetCurve_PlanAngle(motor->auto_relative_angle_set, desired_relative_angle, &motor->auto_target_vel, GIMBAL_AUTO_AIM_PITCH_KP, GIMBAL_AUTO_AIM_PITCH_MAX_SPEED, GIMBAL_AUTO_AIM_PITCH_MAX_ACCEL, control_dt);
        motor->auto_relative_angle_set = fp32_constrain(auto_relative_angle_set, motor->min_relative_angle, motor->max_relative_angle);
    }
    else
    {
        motor->auto_relative_angle_set = motor->rc_relative_angle_set;
    }

    motor->auto_absolute_angle_set = motor->auto_relative_angle_set;
    motor->relative_angle_set = motor->rc_relative_angle_set + ((auto_enable != 0u) ? (motor->auto_relative_angle_set - motor->relative_angle) : 0.0f);
    motor->absolute_angle_set = motor->relative_angle_set;
    if (rc_enable)
    {
        gimbal_feedforward_track_target(motor, motor->rc_relative_angle_set, GIMBAL_CONTROL_SOURCE_RC);
    }
    gimbal_feedforward_track_target(motor, motor->auto_relative_angle_set, GIMBAL_CONTROL_SOURCE_AUTO);
}

/** @brief 在目标层生成正弦扫描或视觉跟踪目标。 */
void gimbal_scan_target_update(gimbal_control_t *control)
{
    if (control == NULL)
    {
        return;
    }
    gimbal_target_state_t *target = &control->target;
    gimbal_motor_t *small = &control->small_yaw.motor;
    const uint8_t auto_enable = (uint8_t)(gimbal_behaviour == GIMBAL_AUTO_SENTINEL && auto_aim_is_active());
    const uint8_t scan_allowed = (uint8_t)(!gimbal_roll_safe_yaw_request_is_active() && !gimbal_roll_motion_is_active() && gimbal_feedback_ready(GIMBAL_AXIS_PITCH));
    const uint8_t scan_enable = (uint8_t)(scan_allowed && (gimbal_behaviour == GIMBAL_DEBUG || (gimbal_behaviour == GIMBAL_AUTO_SENTINEL && !auto_enable)));
    const uint32_t now_ms = HAL_GetTick();
    uint32_t elapsed_ms;
    float blend;
    float small_yaw_sine_value;
    float pitch_sine_value;
    gimbal_motor_t *pitch_motor;

    if (!scan_enable)
    {
        target->scan_active = 0U;
        if (scan_allowed && auto_enable)
        {
            small->relative_angle_set = fp32_constrain( small->relative_angle + auto_aim_get_yaw_err_rad(), -SMALL_YAW_SCAN_LIMIT_RAD, SMALL_YAW_SCAN_LIMIT_RAD);
        }
        return;
    }

    pitch_motor = &control->gimbal_pitch_motor;
    if (target->scan_active == 0u)
    {
        target->scan_start_tick = now_ms;
        target->small_yaw_start_rad = small->relative_angle;
        target->pitch_start_rad = pitch_motor->relative_angle;
        gimbal_feedforward_clear(pitch_motor);
        target->scan_active = 1u;
    }

    elapsed_ms = now_ms - target->scan_start_tick;
    blend = fp32_constrain((float)elapsed_ms / (float)GIMBAL_DEBUG_SINE_ENTRY_MS, 0.0f, 1.0f);
    blend = blend * blend * (3.0f - 2.0f * blend);
    small_yaw_sine_value = sinf(2.0f * GIMBAL_PI * (float)(elapsed_ms % SMALL_YAW_DEBUG_SINE_PERIOD_MS) / (float)SMALL_YAW_DEBUG_SINE_PERIOD_MS);
    pitch_sine_value = sinf(2.0f * GIMBAL_PI * (float)(elapsed_ms % PITCH_DEBUG_SINE_PERIOD_MS) / (float)PITCH_DEBUG_SINE_PERIOD_MS);

#if (GIMBAL_DEBUG_SMALL_YAW_SINE_ENABLE != 0U)
    small->relative_angle_set = target->small_yaw_start_rad + blend * (SMALL_YAW_SCAN_LIMIT_RAD * small_yaw_sine_value - target->small_yaw_start_rad);
#endif

#if (GIMBAL_DEBUG_PITCH_SINE_ENABLE != 0U)
    {
        const float pitch_raw_target = PITCH_DEBUG_SINE_LOWER_ANGLE_RAD + 0.5f * (PITCH_DEBUG_SINE_UPPER_ANGLE_RAD - PITCH_DEBUG_SINE_LOWER_ANGLE_RAD) * (1.0f + pitch_sine_value);
        const float pitch_sine_target = fp32_constrain( PITCH_FEEDBACK_SIGN * pitch_raw_target + PITCH_FEEDBACK_OFFSET_RAD, pitch_motor->min_relative_angle, pitch_motor->max_relative_angle);
        const float pitch_angle = target->pitch_start_rad + blend * (pitch_sine_target - target->pitch_start_rad);

        pitch_motor->rc_relative_angle_set = pitch_angle;
        pitch_motor->auto_relative_angle_set = pitch_angle;
        pitch_motor->relative_angle_set = pitch_angle;
        pitch_motor->absolute_angle_set = pitch_angle;
    }
#else
    (void)pitch_motor;
#endif
}
