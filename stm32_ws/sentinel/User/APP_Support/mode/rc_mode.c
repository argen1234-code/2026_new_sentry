/**
  * @file       rc_mode.c
  * @brief      遥控器模式层实现
  * @note       从旧 gimbal_behaviour.c 迁出的 s0/s1 拨杆状态机、遥控输入映射和
  *             摩擦轮/拨弹状态。输出统一 vehicle_cmd_t，不直接操作机构。
  */
#include "rc_mode.h"

#include <math.h>
#include <string.h>

#include "robot_param.h"
#include "user_lib.h"

#define RC_SW_UP_VALUE   1U
#define RC_SW_DOWN_VALUE 2U
#define RC_SW_MID_VALUE  3U

#ifndef GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS
#define GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS 500U
#endif
#ifndef GIMBAL_FRICTION_REPEAT_WINDOW_MS
#define GIMBAL_FRICTION_REPEAT_WINDOW_MS 800U
#endif
#ifndef SHOOT_STRUM_LONG_PRESS_MS
#define SHOOT_STRUM_LONG_PRESS_MS 500U
#endif

typedef enum
{
    RC_BASE_MOTIONLESS = 0,
    RC_BASE_FOLLOW,
    RC_BASE_SPIN,
    RC_BASE_AUTO_SENTINEL,
} rc_base_mode_e;

typedef struct
{
    uint16_t last_s0;
    uint16_t last_s1;
    uint8_t initialized;
    uint8_t s0_up_count;
    uint32_t last_s0_up_tick;
    uint8_t s1_down_count;
    uint32_t last_s1_down_tick;
    uint32_t s1_down_tick;
    uint8_t s1_up_seen;
    rc_base_mode_e base_mode;
    uint8_t friction_enabled;
    uint8_t strum_enabled;
    uint8_t orientation_count[4];
    first_order_filter_type_t filter_vx;
    first_order_filter_type_t filter_vy;
} rc_mode_state_t;

static rc_mode_state_t s_state;

static uint8_t rc_switch_is_up(uint16_t s)
{
    return (s == RC_SW_UP_VALUE) ? 1u : 0u;
}

static uint8_t rc_switch_is_mid(uint16_t s)
{
    return (s == RC_SW_MID_VALUE) ? 1u : 0u;
}

static uint8_t rc_switch_is_down(uint16_t s)
{
    return (s == RC_SW_DOWN_VALUE) ? 1u : 0u;
}

static uint8_t rc_switch_valid(uint16_t s)
{
    return (rc_switch_is_up(s) || rc_switch_is_mid(s) || rc_switch_is_down(s)) ? 1u : 0u;
}

static int16_t rc_apply_deadband(int16_t value)
{
    if ((value > RC_DEADBAND) || (value < -RC_DEADBAND))
    {
        return value;
    }
    return 0;
}

static int16_t rc_deadband_limit_value(int16_t value, int16_t deadband)
{
    if ((value > deadband) || (value < -deadband))
    {
        return value;
    }
    return 0;
}

static void rc_cmd_clear(vehicle_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    out->source = CONTROL_SOURCE_RC;
    out->gimbal_cmd = GIMBAL_CMD_STOP;
    out->gimbal_authority = GIMBAL_AUTHORITY_ZERO_TORQUE;
    out->chassis_cmd = CHASSIS_CMD_STOP;
    out->roll_control_allowed = 1u;
    out->roll_posture_cmd = ROLL_POSTURE_NO_CHANGE;
}

static void rc_cmd_failsafe(vehicle_cmd_t *out)
{
    rc_cmd_clear(out);
    out->source = CONTROL_SOURCE_FAILSAFE;
    out->gimbal_cmd = GIMBAL_CMD_STOP;
    out->gimbal_authority = GIMBAL_AUTHORITY_ZERO_TORQUE;
    out->roll_control_allowed = 0u;
    out->chassis_cmd = CHASSIS_CMD_STOP;
    out->shooter_friction_enable = 0u;
    out->shooter_strum_enable = 0u;
}

static void rc_update_chassis_stick(vehicle_cmd_t *out, const rc_mode_input_t *in)
{
    int16_t vx_channel;
    int16_t vy_channel;
    fp32 vx_set_channel;
    fp32 vy_set_channel;
    const fp32 slope_percentage = 0.30f;

    vx_channel = rc_deadband_limit_value(in->chassis_x_ch, CHASSIS_RC_DEADLINE);
    vy_channel = rc_deadband_limit_value(in->chassis_y_ch, CHASSIS_RC_DEADLINE);
    vx_set_channel = (fp32)vx_channel * CHASSIS_VX_RC_SEN;
    vy_set_channel = (fp32)vy_channel * CHASSIS_VY_RC_SEN;

    if (in->front_key != 0u)
    {
        if (s_state.orientation_count[0] < 210u)
        {
            s_state.orientation_count[0]++;
        }
        vx_set_channel = NORMAL_MAX_CHASSIS_SPEED_X *
                         (slope_percentage + ((fp32)s_state.orientation_count[0] / 300.0f));
    }
    else if (in->back_key != 0u)
    {
        if (s_state.orientation_count[1] < 210u)
        {
            s_state.orientation_count[1]++;
        }
        vx_set_channel = -NORMAL_MAX_CHASSIS_SPEED_X *
                         (slope_percentage + ((fp32)s_state.orientation_count[1] / 300.0f));
    }

    if (in->left_key != 0u)
    {
        if (s_state.orientation_count[2] < 210u)
        {
            s_state.orientation_count[2]++;
        }
        vy_set_channel = NORMAL_MAX_CHASSIS_SPEED_Y *
                         (slope_percentage + ((fp32)s_state.orientation_count[2] / 300.0f));
    }
    else if (in->right_key != 0u)
    {
        if (s_state.orientation_count[2] < 210u)
        {
            s_state.orientation_count[3]++;
        }
        vy_set_channel = -NORMAL_MAX_CHASSIS_SPEED_Y *
                         (slope_percentage + ((fp32)s_state.orientation_count[2] / 300.0f));
    }

    if (in->front_key == 0u)
    {
        s_state.orientation_count[0] = 0u;
    }
    if (in->back_key == 0u)
    {
        s_state.orientation_count[1] = 0u;
    }
    if (in->left_key == 0u)
    {
        s_state.orientation_count[2] = 0u;
    }
    if (in->right_key == 0u)
    {
        s_state.orientation_count[3] = 0u;
    }

    first_order_filter_cali(&s_state.filter_vx, vx_set_channel);
    first_order_filter_cali(&s_state.filter_vy, vy_set_channel);

    if ((vx_set_channel < (CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN)) &&
        (vx_set_channel > -(CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN)))
    {
        s_state.filter_vx.out = 0.0f;
    }
    if ((vy_set_channel < (CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN)) &&
        (vy_set_channel > -(CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN)))
    {
        s_state.filter_vy.out = 0.0f;
    }

    out->chassis_vx_mps = s_state.filter_vx.out;
    out->chassis_vy_mps = -s_state.filter_vy.out;
}

void rc_mode_init(void)
{
    static const fp32 vx_num = CHASSIS_ACCEL_X_NUM;
    static const fp32 vy_num = CHASSIS_ACCEL_Y_NUM;

    memset(&s_state, 0, sizeof(s_state));
    s_state.last_s0 = RC_SW_MID_VALUE;
    s_state.last_s1 = RC_SW_MID_VALUE;
    s_state.base_mode = RC_BASE_MOTIONLESS;
    first_order_filter_init(&s_state.filter_vx, CHASSIS_CONTROL_TIME, &vx_num);
    first_order_filter_init(&s_state.filter_vy, CHASSIS_CONTROL_TIME, &vy_num);
}

void rc_mode_suspend(void)
{
    s_state.friction_enabled = 0u;
    s_state.strum_enabled = 0u;
}

void rc_mode_update(const rc_mode_input_t *in, uint32_t now_ms, vehicle_cmd_t *out)
{
    uint16_t s0;
    uint16_t s1;
    uint8_t roll_allowed;
    float control_dt;
    float yaw_step;
    float pitch_step;
    int16_t wz_channel;

    if (out == 0)
    {
        return;
    }

    if ((in == 0) || (in->online == 0u) ||
        (rc_switch_valid(in->s0) == 0u) || (rc_switch_valid(in->s1) == 0u))
    {
        /* 与旧逻辑一致：失效时清发射状态并进入全轴零力矩；不更新拨杆历史。 */
        s_state.friction_enabled = 0u;
        s_state.strum_enabled = 0u;
        rc_cmd_failsafe(out);
        return;
    }

    s0 = in->s0;
    s1 = in->s1;
    roll_allowed = (rc_switch_is_down(s0) == 0u) ? 1u : 0u;

    if (s_state.initialized == 0u)
    {
        s_state.initialized = 1u;
        s_state.last_s0 = s0;
        s_state.last_s1 = s1;
        s_state.s1_up_seen = rc_switch_is_up(s1);
    }

    /* s0 中→上窗口与双击：沿用旧 gimbal_remote_state_update 的时序。 */
    if ((rc_switch_is_up(s0) != 0u) && (rc_switch_is_mid(s_state.last_s0) != 0u))
    {
        if ((s_state.s0_up_count == 1u) &&
            ((now_ms - s_state.last_s0_up_tick) <= GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS))
        {
            s_state.base_mode = RC_BASE_AUTO_SENTINEL;
            s_state.s0_up_count = 0u;
        }
        else
        {
            s_state.s0_up_count = 1u;
            s_state.last_s0_up_tick = now_ms;
        }
    }
    if ((s_state.s0_up_count == 1u) &&
        ((now_ms - s_state.last_s0_up_tick) > GIMBAL_AUTO_SENTINEL_REPEAT_WINDOW_MS))
    {
        s_state.s0_up_count = 0u;
    }

    if (rc_switch_is_down(s0) != 0u)
    {
        s_state.s0_up_count = 0u;
        s_state.base_mode = RC_BASE_MOTIONLESS;
    }
    else if (rc_switch_is_mid(s0) != 0u)
    {
        s_state.base_mode = RC_BASE_FOLLOW;
    }
    else if ((rc_switch_is_up(s0) != 0u) && (s_state.base_mode != RC_BASE_AUTO_SENTINEL))
    {
        s_state.base_mode = (s_state.s0_up_count == 1u) ? RC_BASE_FOLLOW : RC_BASE_SPIN;
    }

    /* s1 up 记录，up→mid 产生 roll 翻转请求；硬件安全条件由行为层判断。 */
    if (rc_switch_is_up(s1) != 0u)
    {
        s_state.s1_up_seen = 1u;
    }

    if (s_state.s1_down_count != 0u)
    {
        if ((now_ms - s_state.last_s1_down_tick) > GIMBAL_FRICTION_REPEAT_WINDOW_MS)
        {
            s_state.s1_down_count = 0u;
        }
    }
    if ((rc_switch_is_up(s1) != 0u) || (rc_switch_is_down(s0) != 0u))
    {
        s_state.s1_down_count = 0u;
    }
    if ((rc_switch_is_down(s1) != 0u) &&
        (rc_switch_is_mid(s_state.last_s1) != 0u) &&
        (rc_switch_is_down(s0) == 0u))
    {
        s_state.s1_down_tick = now_ms;
        if (s_state.s1_down_count == 1u)
        {
            s_state.friction_enabled = !s_state.friction_enabled;
            s_state.s1_down_count = 0u;
        }
        else
        {
            s_state.s1_down_count = 1u;
            s_state.last_s1_down_tick = now_ms;
        }
    }
    if (rc_switch_is_down(s0) != 0u)
    {
        s_state.friction_enabled = 0u;
    }
    s_state.strum_enabled =
        (uint8_t)((s_state.friction_enabled != 0u) &&
                  (rc_switch_is_down(s1) != 0u) &&
                  ((now_ms - s_state.s1_down_tick) >= SHOOT_STRUM_LONG_PRESS_MS));

    rc_cmd_clear(out);
    out->shooter_friction_enable = s_state.friction_enabled;
    out->shooter_strum_enable = s_state.strum_enabled;

    control_dt = (float)GIMBAL_CONTROL_TIME * 0.001f;
    yaw_step = ((float)rc_apply_deadband(in->yaw_ch) * YAW_RC_SEN) -
               ((float)in->mouse_x * YAW_MOUSE_SEN);
    pitch_step = ((float)rc_apply_deadband(in->pitch_ch) * PITCH_RC_SEN) +
                 ((float)in->mouse_y * PITCH_MOUSE_SEN);
    out->gimbal_yaw_rate_rps = yaw_step / control_dt;
    out->gimbal_pitch_rate_rps = pitch_step / control_dt;

    wz_channel = rc_deadband_limit_value(in->chassis_wz_ch, CHASSIS_RC_DEADLINE);
    out->chassis_yaw_rate_rps = -(float)wz_channel * CHASSIS_YAW_HOLD_RC_SEN;

    out->roll_control_allowed = roll_allowed;

    if (rc_switch_is_down(s0) != 0u)
    {
        /* 遥控 s0=down：全轴零力矩，底盘停。 */
        out->gimbal_cmd = GIMBAL_CMD_STOP;
        out->gimbal_authority = GIMBAL_AUTHORITY_ZERO_TORQUE;
        out->gimbal_requires_lifted = 0u;
        out->chassis_cmd = CHASSIS_CMD_STOP;
        out->shooter_friction_enable = 0u;
        out->shooter_strum_enable = 0u;
    }
    else
    {
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->chassis_cmd = CHASSIS_CMD_STOP;
        out->gimbal_requires_lifted = 0u;
        out->chassis_requires_lifted = 0u;

        if (s_state.base_mode == RC_BASE_FOLLOW)
        {
            out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
            out->chassis_cmd = CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL;
            if (rc_switch_is_up(s0) != 0u)
            {
                /* s0 单次上拨的短暂 FOLLOW：仅在 roll 抬起时有效。 */
                out->gimbal_requires_lifted = 1u;
                out->chassis_requires_lifted = 1u;
            }
            rc_update_chassis_stick(out, in);
        }
        else if (s_state.base_mode == RC_BASE_SPIN)
        {
            /* 小陀螺是底盘行为；云台只保持跟随/世界航向。 */
            out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
            out->gimbal_requires_lifted = 1u;
            out->chassis_cmd = CHASSIS_CMD_SPIN;
            out->chassis_requires_lifted = 1u;
            rc_update_chassis_stick(out, in);
        }
        else if (s_state.base_mode == RC_BASE_AUTO_SENTINEL)
        {
            out->gimbal_cmd = GIMBAL_CMD_SCAN;
            out->gimbal_requires_lifted = 1u;
            /* 遥控 AUTO_SENTINEL 的底盘保持 NO_MOVE（主机 HOLD 才走 SPIN）。 */
            out->chassis_cmd = CHASSIS_CMD_STOP;
        }
        else
        {
            /* s0=up 且 roll 未抬起等回落为姿态保持停止。 */
            out->gimbal_cmd = GIMBAL_CMD_STOP;
            out->gimbal_authority = GIMBAL_AUTHORITY_HOLD_POSTURE;
            out->chassis_cmd = CHASSIS_CMD_STOP;
        }
    }

    if ((roll_allowed != 0u) && (s_state.s1_up_seen != 0u) &&
        (rc_switch_is_mid(s1) != 0u) && (rc_switch_is_up(s_state.last_s1) != 0u))
    {
        out->roll_posture_cmd = ROLL_POSTURE_TOGGLE;
        s_state.s1_up_seen = 0u;
    }

    s_state.last_s0 = s0;
    s_state.last_s1 = s1;
}
