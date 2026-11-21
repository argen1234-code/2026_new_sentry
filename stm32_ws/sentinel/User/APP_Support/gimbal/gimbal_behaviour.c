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
#include "../../Communication/legacy/legacy_bridge.h"
#include <math.h>

#ifndef SHOOT_RC_MODE_CHANNEL
#define SHOOT_RC_MODE_CHANNEL 1
#endif

volatile gimbal_behaviour_e gimbal_behaviour = GIMBAL_ZERO_FORCE;
#define gimbal_total_mode            (gimbal_control.behaviour_state.total_mode)
#define gimbal_roll_lifted           (gimbal_control.behaviour_state.roll_lifted)
#define gimbal_roll_target_lifted    (gimbal_control.behaviour_state.roll_target_lifted)
#define gimbal_roll_motion_active    (gimbal_control.behaviour_state.roll_motion_active)
#define gimbal_roll_state_initialized (gimbal_control.behaviour_state.roll_state_initialized)
#define gimbal_roll_control_allowed  (gimbal_control.behaviour_state.roll_control_allowed)
#define gimbal_roll_safe_yaw_request (gimbal_control.behaviour_state.roll_safe_yaw_pending)
#define gimbal_friction_enabled      (gimbal_control.behaviour_state.friction_enabled)
#define gimbal_strum_enabled         (gimbal_control.behaviour_state.strum_enabled)

/* ========================= 遥控接管保护 =========================
 * 与行为分派解耦的纯策略：只回答"遥控接管是否要等主机动作完成"。
 * 进入条件：遥控在场 + 主机 roll 动作正在执行；
 * 退出条件：动作完成 / 超时（零力 2 s、普通 3 s）/ 遥控再次离线。
 * pending 期间由调用方负责：底盘停、跳过拨杆推导、动作继续跑。
 */
#define GIMBAL_TAKEOVER_SETTLE_MS            3000U
#define GIMBAL_TAKEOVER_SETTLE_ZERO_FORCE_MS 2000U

typedef struct
{
    bool pending;
    bool forced;      /* 本次接管已超时强制；动作结束前不再重新武装 */
    uint32_t since_ms;
} gimbal_takeover_t;

static gimbal_takeover_t g_gimbal_takeover = {false, false, 0U};

bool gimbal_takeover_pending_is_active(void)
{
    return g_gimbal_takeover.pending;
}

static bool gimbal_takeover_update(bool rc_present, bool zero_force,
                                   bool motion_active, uint32_t now)
{
    gimbal_takeover_t *t = &g_gimbal_takeover;

    if (!rc_present || !motion_active)
    {
        t->pending = false;
        t->forced = false;
        return false;
    }

    if (!t->pending && !t->forced)
    {
        t->pending = true;
        t->since_ms = now;
    }

    if (t->pending)
    {
        const uint32_t limit = zero_force ? GIMBAL_TAKEOVER_SETTLE_ZERO_FORCE_MS
                                          : GIMBAL_TAKEOVER_SETTLE_MS;
        if ((uint32_t)(now - t->since_ms) >= limit)
        {
            t->pending = false;
            t->forced = true;
        }
    }

    return t->pending;
}

/**
  * @brief          roll 安全角对齐完成后触发抬起/收起（遥控与主机共用）
  * @note           只处理 gimbal_roll_safe_yaw_request，不依赖遥控拨杆。
  */
static void gimbal_roll_safe_yaw_process(void)
{
    if (gimbal_roll_safe_yaw_request == false)
    {
        return;
    }

    const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
    const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
    const uint32_t now = HAL_GetTick();
    const float angle_error = rad_format(yaw_measure->fdb.pos - GIMBAL_ROLL_YAW_SAFE_ANGLE_RAD);
    if (toe_is_error(YAW_GIMBAL_MOTOR_TOE) ||
        toe_is_error(ROLL_GIMBAL_MOTOR_TOE) ||
        yaw_measure->fdb.last_fdb_time == 0U ||
        roll_measure->fdb.last_fdb_time == 0U ||
        now - yaw_measure->fdb.last_fdb_time > GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS ||
        now - roll_measure->fdb.last_fdb_time > GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS ||
        (gimbal_roll_lifted &&
         (gimbal_friction_enabled || gimbal_strum_enabled)))
    {
        gimbal_roll_safe_yaw_request = false;
    }
    else if (!gimbal_roll_motion_active &&
             fabsf(angle_error) <= GIMBAL_ROLL_YAW_TRIGGER_TOLERANCE_RAD)
    {
        gimbal_roll_target_lifted = !gimbal_roll_lifted;
        gimbal_roll_motion_active = true;
        gimbal_roll_safe_yaw_request = false;
    }
}

static void gimbal_remote_state_update(const gimbal_control_t *control)
{
    static bool initialized = false;
    static uint16_t last_s0 = RC_SW_MID;
    static uint16_t last_s1 = RC_SW_MID;
    static uint8_t s0_up_count = 0U;
    static uint8_t s1_down_count = 0U;
    static bool s1_up_seen = false;
    static uint32_t last_s0_up_tick = 0U;
    static uint32_t last_s1_down_tick = 0U;
    static uint32_t s1_down_tick = 0U;
    uint16_t s0;
    uint16_t s1;
    uint32_t now;

    if (control == 0 || control->gimbal_rc_ctrl == 0)
    {
        return;
    }

    s0 = control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL];
    s1 = control->gimbal_rc_ctrl->rc.s[SHOOT_RC_MODE_CHANNEL];
    now = HAL_GetTick();
    gimbal_roll_control_allowed = !switch_is_down(s0);
    if (!gimbal_roll_control_allowed)
    {
        gimbal_roll_safe_yaw_request = false;
    }

    if (!initialized)
    {
        initialized = true;
        last_s0 = s0;
        last_s1 = s1;
        s1_up_seen = switch_is_up(s1);
    }

    if (switch_is_up(s0) && switch_is_mid(last_s0))
    {
        if (s0_up_count == 1U && (now - last_s0_up_tick) <= GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS)
        {
            gimbal_total_mode = gimbal_roll_lifted ?
                                 GIMBAL_TOTAL_AUTO_SENTINEL :
                                 GIMBAL_TOTAL_MOTIONLESS;
            s0_up_count = 0U;
        }
        else
        {
            s0_up_count = 1U;
            last_s0_up_tick = now;
        }
    }
    if (s0_up_count == 1U &&
        (now - last_s0_up_tick) > GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS)
    {
        s0_up_count = 0U;
    }

    if (switch_is_down(s0))
    {
        s0_up_count = 0U;
        gimbal_total_mode = GIMBAL_TOTAL_MOTIONLESS;
    }
    else if (switch_is_mid(s0))
    {
        gimbal_total_mode = GIMBAL_TOTAL_FOLLOW;
    }
    else if (switch_is_up(s0) && gimbal_total_mode != GIMBAL_TOTAL_AUTO_SENTINEL)
    {
        gimbal_total_mode = gimbal_roll_lifted ?
                             (s0_up_count == 1U ? GIMBAL_TOTAL_FOLLOW : GIMBAL_TOTAL_SPIN) :
                             GIMBAL_TOTAL_MOTIONLESS;
    }

    /* [上位机桥] 链路有效时用“上位机专用模式”覆盖总模式，只在上面遥控推导之后生效：
     *   HOST_STOP      -> MOTIONLESS（底盘 NO_MOVE）
     *   HOST_TRANSLATE -> FOLLOW（收起态下底盘为 YAW_HOLD：只平移、航向锁定）
     * 遥控接管（overridden）时立即还原为遥控推导结果。原有模式的行为一行未改。 */
    {
        const host_ctrl_t *host = legacy_bridge_host_ctrl();
        if ((legacy_bridge_host_link_active() != 0u) && (host->overridden == 0u))
        {
            gimbal_total_mode = (host->mode == LEGACY_HOST_MODE_TRANSLATE) ?
                                GIMBAL_TOTAL_FOLLOW : GIMBAL_TOTAL_MOTIONLESS;
        }
    }

    if (switch_is_up(s1))
    {
        s1_up_seen = true;
    }

    if (gimbal_roll_control_allowed && s1_up_seen &&
        switch_is_mid(s1) && switch_is_up(last_s1))
    {
        const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
        const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
        if (!gimbal_roll_motion_active &&
            !toe_is_error(YAW_GIMBAL_MOTOR_TOE) &&
            !toe_is_error(ROLL_GIMBAL_MOTOR_TOE) &&
            yaw_measure->fdb.last_fdb_time != 0U &&
            roll_measure->fdb.last_fdb_time != 0U &&
            now - yaw_measure->fdb.last_fdb_time <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS &&
            now - roll_measure->fdb.last_fdb_time <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS &&
            (!gimbal_roll_lifted ||
             (!gimbal_friction_enabled && !gimbal_strum_enabled)))
        {
            gimbal_roll_safe_yaw_request = true;
            s1_up_seen = false;
        }
    }

    if (s1_down_count != 0U &&
        (now - last_s1_down_tick) > GIMBAL_FRICTION_REPEAT_WINDOW_MS)
    {
        s1_down_count = 0U;
    }
    if (switch_is_up(s1) || switch_is_down(s0))
    {
        s1_down_count = 0U;
    }
    if (switch_is_down(s1) && switch_is_mid(last_s1) && !switch_is_down(s0))
    {
        s1_down_tick = now;
        if (s1_down_count == 1U)
        {
            gimbal_friction_enabled = !gimbal_friction_enabled;
            s1_down_count = 0U;
        }
        else
        {
            s1_down_count = 1U;
            last_s1_down_tick = now;
        }
    }
    if (switch_is_down(s0))
    {
        gimbal_friction_enabled = false;
    }
    gimbal_strum_enabled = gimbal_friction_enabled && switch_is_down(s1) &&
                           (now - s1_down_tick) >= SHOOT_STRUM_LONG_PRESS_MS;

    last_s0 = s0;
    last_s1 = s1;
}

gimbal_total_mode_e gimbal_total_mode_get(void)
{
    return (gimbal_total_mode_e)gimbal_total_mode;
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
            (gimbal_total_mode != GIMBAL_TOTAL_MOTIONLESS));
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

bool gimbal_friction_is_enabled(void)
{
    return gimbal_friction_enabled;
}

bool gimbal_strum_is_enabled(void)
{
    return gimbal_strum_enabled;
}

/**
  * @brief          对遥控器通道值执行死区处理
  * @retval         死区处理后的通道值
  */
static int16_t gimbal_apply_deadband(int16_t value)
{
    if (value > RC_DEADBAND || value < -RC_DEADBAND)
    {
        return value;
    }
    return 0;
}

/**
  * @brief          读取遥控器和鼠标输入并转换为云台角度增量
  * @retval         none
  */
static void gimbal_read_manual_input(float *yaw, float *pitch, gimbal_control_t *control)
{
    int16_t yaw_channel = 0;
    int16_t pitch_channel = 0;
    int mouse_x = 0;
    int mouse_y = 0;

    if (yaw == 0 || pitch == 0 || control == 0)
    {
        return;
    }

    *yaw = 0.0f;
    *pitch = 0.0f;

    if (control->gimbal_rc_ctrl == 0)
    {
        return;
    }

    yaw_channel = gimbal_apply_deadband(control->gimbal_rc_ctrl->rc.ch[YAW_CHANNEL]);
    pitch_channel = gimbal_apply_deadband(control->gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL]);
    mouse_x = control->gimbal_rc_ctrl->mouse.x;
    mouse_y = control->gimbal_rc_ctrl->mouse.y;

    *yaw = yaw_channel * YAW_RC_SEN - (float)mouse_x * YAW_MOUSE_SEN;
    *pitch = pitch_channel * PITCH_RC_SEN + (float)mouse_y * PITCH_MOUSE_SEN;

    /* [上位机桥] 展开态（roll 已抬）且处于 FOLLOW / AUTO_SENTINEL 时，大 yaw 角速度由上位机给：
     * add_yaw 是“每个控制周期的角度增量”，故 = 角速度 × 控制周期。
     * 两种主机模式都要让大 yaw 绕世界 yaw 恒速慢扫（对齐北极熊）：
     *   4 CRUISE -> FOLLOW（底盘只平移）     3 HOLD -> AUTO_SENTINEL（底盘小陀螺 + 小 yaw 扫描）
     * 收起态固件本来就把大 yaw 锁在安全角（ENCODE），这里的值不会产生运动。 */
    {
        const host_ctrl_t *host = legacy_bridge_host_ctrl();
        const uint8_t total_mode = gimbal_total_mode_get();
        if ((host->motion_enable != 0u) && (host->overridden == 0u) &&
            gimbal_roll_is_lifted() &&
            ((total_mode == GIMBAL_TOTAL_FOLLOW) ||
             (total_mode == GIMBAL_TOTAL_AUTO_SENTINEL)))
        {
            *yaw = host->yaw_rate_rps * LEGACY_HOST_YAW_SIGN *
                   (float)GIMBAL_CONTROL_TIME * 0.001f;
        }
    }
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

    case GIMBAL_SPIN:
        control->gimbal_yaw_motor.mode = GIMBAL_MOTOR_GYRO;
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
        control->gimbal_yaw_motor.mode = (gimbal_roll_control_allowed &&
                                          (gimbal_roll_motion_active ||
                                           !gimbal_roll_lifted)) ?
                                         GIMBAL_MOTOR_ENCODE : GIMBAL_MOTOR_RAW;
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
    case GIMBAL_SPIN:
        gimbal_spin_control(add_yaw, add_pitch, control);
        break;
    case GIMBAL_AUTO_SENTINEL:
        gimbal_spin_control(add_yaw, add_pitch, control);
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
    uint8_t host_mode_active = 0u;
    bool takeover_pending;

    if (control == 0)
    {
        return;
    }

    /* 遥控接管保护：遥控在场且主机 roll 动作未完成时，先让动作跑完（有上限）。 */
    takeover_pending = gimbal_takeover_update(
        (legacy_bridge_rc_override_active() != 0u),
        ((legacy_bridge_rc_override_active() != 0u) &&
         (control->gimbal_rc_ctrl != 0) &&
         switch_is_down(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL])),
        gimbal_roll_motion_active,
        HAL_GetTick());

    if (takeover_pending)
    {
        /* 接管等待：底盘立即停，云台动作继续；拨杆与主机模式都暂不生效。 */
        gimbal_total_mode = GIMBAL_TOTAL_MOTIONLESS;
        gimbal_roll_control_allowed = true;
        host_mode_active = 2u;
    }
    /* 主机的两条判据分开：
     *   host_hold——上位机链路在线即可（保持云台/roll 位置）；
     *   遥控接管——SBUS 帧新鲜（legacy_bridge 的 rc_override，含 1 s 退避），此期间主机一律让位。
     * 不能只看 toe_is_error(DBUS_TOE)：遥控关机后 UART5 DMA 仍可能被噪声触发，误判为在线。 */
    else if ((legacy_bridge_host_link_active() != 0u) &&
             (legacy_bridge_rc_override_active() == 0u))
    {
        const host_ctrl_t *host = legacy_bridge_host_ctrl();

        host_mode_active = 1u;
        switch (host->mode)
        {
        case LEGACY_HOST_MODE_FOLLOW:
            gimbal_total_mode = GIMBAL_TOTAL_FOLLOW;
            break;
        case LEGACY_HOST_MODE_SPIN:
            gimbal_total_mode = gimbal_roll_lifted ?
                                GIMBAL_TOTAL_SPIN : GIMBAL_TOTAL_MOTIONLESS;
            break;
        case LEGACY_HOST_MODE_HOLD:
            gimbal_total_mode = gimbal_roll_lifted ?
                                GIMBAL_TOTAL_AUTO_SENTINEL : GIMBAL_TOTAL_MOTIONLESS;
            break;
        case LEGACY_HOST_MODE_CRUISE:
            /* 导航专用：底盘只平移，大 yaw 走主机角速度；必须 roll 已抬起 */
            gimbal_total_mode = gimbal_roll_lifted ?
                                GIMBAL_TOTAL_FOLLOW : GIMBAL_TOTAL_MOTIONLESS;
            break;
        case LEGACY_HOST_MODE_STOP:
        default:
            gimbal_total_mode = GIMBAL_TOTAL_MOTIONLESS;
            break;
        }
        gimbal_roll_control_allowed = true;
        gimbal_friction_enabled = false;
        gimbal_strum_enabled = false;

        /* 主机 roll 抬起/收起：与遥控 s1 上->中 触发等价（上升沿）。 */
        {
            static uint8_t last_roll_toggle = 0u;

            if ((host->roll_toggle != 0u) && (last_roll_toggle == 0u))
            {
                const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
                const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
                const uint32_t now = HAL_GetTick();

                if (!gimbal_roll_motion_active &&
                    !toe_is_error(YAW_GIMBAL_MOTOR_TOE) &&
                    !toe_is_error(ROLL_GIMBAL_MOTOR_TOE) &&
                    yaw_measure->fdb.last_fdb_time != 0U &&
                    roll_measure->fdb.last_fdb_time != 0U &&
                    now - yaw_measure->fdb.last_fdb_time <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS &&
                    now - roll_measure->fdb.last_fdb_time <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS &&
                    (!gimbal_roll_lifted ||
                     (!gimbal_friction_enabled && !gimbal_strum_enabled)))
                {
                    gimbal_roll_safe_yaw_request = true;
                }
            }
            last_roll_toggle = host->roll_toggle;
        }
        /* 不 return：继续走下方共用的 roll 状态机、模式映射与使能检查。 */
    }
    else if (control->gimbal_rc_ctrl == 0 || toe_is_error(DBUS_TOE) ||
             !(switch_is_up(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) ||
               switch_is_mid(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL]) ||
               switch_is_down(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL])) ||
             !(switch_is_up(control->gimbal_rc_ctrl->rc.s[SHOOT_RC_MODE_CHANNEL]) ||
               switch_is_mid(control->gimbal_rc_ctrl->rc.s[SHOOT_RC_MODE_CHANNEL]) ||
               switch_is_down(control->gimbal_rc_ctrl->rc.s[SHOOT_RC_MODE_CHANNEL])))
    {
        gimbal_behaviour = GIMBAL_ZERO_FORCE;
        gimbal_total_mode = GIMBAL_TOTAL_MOTIONLESS;
        gimbal_roll_control_allowed = false;
        gimbal_roll_safe_yaw_request = false;
        gimbal_friction_enabled = false;
        gimbal_strum_enabled = false;
        yaw_origin_allowed = false;
        init_time = 0U;
        init_stop_time = 0U;
        return;
    }

    if (host_mode_active == 0u)
    {
        gimbal_remote_state_update(control);
    }

    gimbal_roll_safe_yaw_process();


    /* 检查并补发丢失的使能帧（仅 state==13，健康电机不碰；函数内 200 ms 防抖）。
     * 2026-11-21：原来只在“模式切换沿”调用一次。实测抬 roll 失败时大 yaw/roll 两个
     * 达妙电机都停在 state=13（未使能），yaw 挪不到安全角 → 抬起判据永远不成立；
     * 而模式自开机起一直是 FOLLOW、没有新的沿，就再也救不回来。改为每周期调用。 */
    gimbal_motor_enable_check();

    if (!gimbal_roll_motion_active)
    {
        const MITMeasure_t *roll_measure = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
        const uint32_t now = HAL_GetTick();
        const bool feedback_ready =
            !toe_is_error(ROLL_GIMBAL_MOTOR_TOE) &&
            roll_measure->fdb.last_fdb_time != 0U &&
            (now - roll_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS;

        if (feedback_ready)
        {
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
    }

    {
        const MITMeasure_t *yaw_measure = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
        const uint32_t now = HAL_GetTick();
        const float yaw_error = rad_format(yaw_measure->fdb.pos - GIMBAL_ROLL_YAW_SAFE_ANGLE_RAD);
        const bool yaw_feedback_ready =
            !toe_is_error(YAW_GIMBAL_MOTOR_TOE) &&
            yaw_measure->fdb.last_fdb_time != 0U &&
            (now - yaw_measure->fdb.last_fdb_time) <= GIMBAL_ROLL_FEEDBACK_TIMEOUT_MS;

        if (!yaw_feedback_ready ||
            ((host_mode_active == 0u) &&
             switch_is_down(control->gimbal_rc_ctrl->rc.s[GIMBAL_MODE_CHANNEL])))
        {
            yaw_origin_allowed = false;
        }
        else if (fabsf(yaw_error) <= GIMBAL_YAW_ORIGIN_TOLERANCE ||
                 (gimbal_roll_motion_active && !gimbal_roll_target_lifted))
        {
            yaw_origin_allowed = true;
        }

        /* 安全角只决定首次使能；使能后由编码器闭环持续回位。 */
        if (!gimbal_roll_lifted && !gimbal_roll_motion_active &&
            !yaw_origin_allowed && !gimbal_roll_safe_yaw_request)
        {
            gimbal_total_mode = GIMBAL_TOTAL_MOTIONLESS;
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

    switch (gimbal_total_mode)
    {
    case GIMBAL_TOTAL_FOLLOW:
        gimbal_behaviour = GIMBAL_RELATIVE_ANGLE;
        break;
    case GIMBAL_TOTAL_SPIN:
        gimbal_behaviour = GIMBAL_SPIN;
        break;
    case GIMBAL_TOTAL_AUTO_SENTINEL:
        gimbal_behaviour = GIMBAL_AUTO_SENTINEL;
        break;
    case GIMBAL_TOTAL_MOTIONLESS:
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
  * @brief          自旋模式云台角度增量生成
  * @retval         none
  */
void gimbal_spin_control(float *yaw, float *pitch, gimbal_control_t *control)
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
        yaw_motor->rc_absolute_angle_set = (target->last_behaviour == GIMBAL_SPIN || target->last_behaviour == GIMBAL_AUTO_SENTINEL || target->last_behaviour == GIMBAL_DEBUG) ? yaw_motor->absolute_angle : chassis_yaw;
        yaw_motor->auto_absolute_angle_set = yaw_motor->rc_absolute_angle_set;
        if (target->last_behaviour == GIMBAL_SPIN || target->last_behaviour == GIMBAL_AUTO_SENTINEL || target->last_behaviour == GIMBAL_DEBUG)
        {
            gimbal_feedforward_clear(yaw_motor);
        }
        target->follow_origin_init = 1u;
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
