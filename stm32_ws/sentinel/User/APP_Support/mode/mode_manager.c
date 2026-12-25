/**
  * @file       mode_manager.c
  * @brief      控制源仲裁与统一车辆命令发布实现
  */
#include "mode_manager.h"

#include <string.h>

#include "chassis_power_control.h"
#include "detect_task.h"
#include "gimbal_behaviour.h"
#include "host_mode.h"
#include "legacy_bridge.h"
#include "legacy_proto.h"
#include "rc_mode.h"
#include "remote_control.h"
#include "robot_param.h"
#include "stm32h7xx_hal.h"

#ifndef SHOOT_RC_MODE_CHANNEL
#define SHOOT_RC_MODE_CHANNEL 1U
#endif

#define GIMBAL_TAKEOVER_SETTLE_MS            3000U
#define GIMBAL_TAKEOVER_SETTLE_ZERO_FORCE_MS 2000U

extern super_cap_mode_e super_cap_mode;

typedef struct
{
    uint8_t pending;
    uint8_t forced;
    uint32_t since_ms;
} takeover_state_t;

static takeover_state_t s_takeover;
static vehicle_cmd_t s_cmd;
static volatile uint32_t s_cmd_seq;
static uint8_t s_q_pressed_prev;

static uint8_t takeover_update(uint8_t rc_present,
                               uint8_t zero_force,
                               uint8_t motion_active,
                               uint32_t now_ms)
{
    if ((rc_present == 0u) || (motion_active == 0u))
    {
        s_takeover.pending = 0u;
        s_takeover.forced = 0u;
        return 0u;
    }

    if ((s_takeover.pending == 0u) && (s_takeover.forced == 0u))
    {
        s_takeover.pending = 1u;
        s_takeover.since_ms = now_ms;
    }

    if (s_takeover.pending != 0u)
    {
        const uint32_t limit = (zero_force != 0u) ? GIMBAL_TAKEOVER_SETTLE_ZERO_FORCE_MS
                                                  : GIMBAL_TAKEOVER_SETTLE_MS;
        if ((uint32_t)(now_ms - s_takeover.since_ms) >= limit)
        {
            s_takeover.pending = 0u;
            s_takeover.forced = 1u;
        }
    }

    return s_takeover.pending;
}

static void cmd_failsafe(vehicle_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    out->source = CONTROL_SOURCE_FAILSAFE;
    out->gimbal_cmd = GIMBAL_CMD_STOP;
    out->gimbal_authority = GIMBAL_AUTHORITY_ZERO_TORQUE;
    out->chassis_cmd = CHASSIS_CMD_STOP;
    out->roll_control_allowed = 0u;
}

static void cmd_takeover_wait(vehicle_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    out->source = CONTROL_SOURCE_TAKEOVER_WAIT;
    out->gimbal_cmd = GIMBAL_CMD_STOP;
    out->gimbal_authority = GIMBAL_AUTHORITY_HOLD_POSTURE;
    out->roll_control_allowed = 1u;
    out->chassis_cmd = CHASSIS_CMD_STOP;
    out->link_ready = 1u;
}

static void fill_rc_input(const RC_ctrl_t *rc, uint8_t online, rc_mode_input_t *in)
{
    memset(in, 0, sizeof(*in));
    in->online = online;
    if (rc == 0)
    {
        return;
    }

    in->s0 = (uint16_t)(uint8_t)rc->rc.s[GIMBAL_MODE_CHANNEL];
    in->s1 = (uint16_t)(uint8_t)rc->rc.s[SHOOT_RC_MODE_CHANNEL];
    in->yaw_ch = rc->rc.ch[YAW_CHANNEL];
    in->pitch_ch = rc->rc.ch[PITCH_CHANNEL];
    in->chassis_x_ch = rc->rc.ch[CHASSIS_X_CHANNEL];
    in->chassis_y_ch = rc->rc.ch[CHASSIS_Y_CHANNEL];
    in->chassis_wz_ch = rc->rc.ch[CHASSIS_WZ_CHANNEL];
    in->mouse_x = rc->mouse.x;
    in->mouse_y = rc->mouse.y;
    in->front_key = ((rc->key.v & KEY_PRESSED_OFFSET_W) != 0u) ? 1u : 0u;
    in->back_key = ((rc->key.v & KEY_PRESSED_OFFSET_S) != 0u) ? 1u : 0u;
    in->left_key = ((rc->key.v & KEY_PRESSED_OFFSET_A) != 0u) ? 1u : 0u;
    in->right_key = ((rc->key.v & KEY_PRESSED_OFFSET_D) != 0u) ? 1u : 0u;
}

static void update_supercap_key(const RC_ctrl_t *rc)
{
    uint8_t pressed = 0u;

    if (rc != 0)
    {
        pressed = ((rc->key.v & KEY_PRESSED_OFFSET_Q) != 0u) ? 1u : 0u;
    }
    if ((pressed != 0u) && (s_q_pressed_prev == 0u) &&
        (super_cap_mode >= SUPER_CAP_PREPARED))
    {
        super_cap_mode = (super_cap_mode == SUPER_CAP_PREPARED) ?
                         SUPER_CAP_USING : SUPER_CAP_PREPARED;
    }
    s_q_pressed_prev = pressed;
}

void vehicle_mode_init(void)
{
    memset(&s_takeover, 0, sizeof(s_takeover));
    memset(&s_cmd, 0, sizeof(s_cmd));
    s_cmd.source = CONTROL_SOURCE_FAILSAFE;
    s_cmd.gimbal_cmd = GIMBAL_CMD_STOP;
    s_cmd.gimbal_authority = GIMBAL_AUTHORITY_ZERO_TORQUE;
    s_cmd.chassis_cmd = CHASSIS_CMD_STOP;
    s_cmd_seq = 0u;
    s_q_pressed_prev = 0u;
    rc_mode_init();
    host_mode_init();
}

void vehicle_mode_update(void)
{
    const uint32_t now_ms = HAL_GetTick();
    const RC_ctrl_t *rc = get_remote_control_point();
    const host_ctrl_t *host = legacy_bridge_host_ctrl();
    const uint8_t host_link = legacy_bridge_host_link_active();
    const uint8_t rc_override = legacy_bridge_rc_override_active();
    const uint8_t rc_online = ((rc != 0) && (toe_is_error(DBUS_TOE) == 0u)) ? 1u : 0u;
    uint8_t rc_s0_down = 0u;
    uint8_t takeover_pending;
    vehicle_cmd_t cmd;
    uint32_t primask;

    if (rc != 0)
    {
        rc_s0_down = (uint8_t)((uint8_t)rc->rc.s[GIMBAL_MODE_CHANNEL] == RC_SW_DOWN);
    }

    takeover_pending = takeover_update(
        rc_override,
        (uint8_t)((rc_override != 0u) && (rc_s0_down != 0u)),
        (uint8_t)(gimbal_roll_motion_is_active() != false),
        now_ms);

    memset(&cmd, 0, sizeof(cmd));

    if (takeover_pending != 0u)
    {
        cmd_takeover_wait(&cmd);
    }
    else if ((host_link != 0u) && (rc_override == 0u))
    {
        host_mode_apply(host, &cmd);
        cmd.source = CONTROL_SOURCE_HOST;
        cmd.link_ready = 1u;
        /* 主机在线时关闭遥控发射状态（与旧主机分支一致）。 */
        rc_mode_suspend();
    }
    else
    {
        rc_mode_input_t rc_in;
        fill_rc_input(rc, rc_online, &rc_in);
        rc_mode_update(&rc_in, now_ms, &cmd);
    }

    cmd.link_ready = vehicle_mode_link_ready();
    update_supercap_key(rc);

    primask = __get_PRIMASK();
    __disable_irq();
    s_cmd = cmd;
    s_cmd_seq++;
    __set_PRIMASK(primask);
}

void vehicle_cmd_get(vehicle_cmd_t *out)
{
    uint32_t seq1;
    uint32_t seq2;
    uint32_t primask;

    if (out == 0)
    {
        return;
    }

    do
    {
        seq1 = s_cmd_seq;
        primask = __get_PRIMASK();
        __disable_irq();
        *out = s_cmd;
        seq2 = s_cmd_seq;
        __set_PRIMASK(primask);
    } while (seq1 != seq2);
}

const vehicle_cmd_t *vehicle_cmd_active(void)
{
    return &s_cmd;
}

uint8_t vehicle_mode_link_ready(void)
{
    if (toe_is_error(DBUS_TOE) == 0u)
    {
        return 1u;
    }
    return (legacy_bridge_host_link_active() != 0u) ? 1u : 0u;
}

vehicle_report_mode_e vehicle_mode_report_get(void)
{
    vehicle_cmd_t cmd;

    vehicle_cmd_get(&cmd);

    switch (gimbal_behaviour)
    {
    case GIMBAL_RELATIVE_ANGLE:
        /* 小陀螺属于底盘行为；为兼容旧协议上报，底盘 SPIN 时仍上报 SPIN(2)。 */
        return (cmd.chassis_cmd == CHASSIS_CMD_SPIN) ?
               VEHICLE_REPORT_SPIN : VEHICLE_REPORT_FOLLOW;
    case GIMBAL_AUTO_SENTINEL:
        return VEHICLE_REPORT_AUTO_SENTINEL;
    case GIMBAL_MOTIONLESS:
    case GIMBAL_ZERO_FORCE:
    case GIMBAL_INIT:
    case GIMBAL_CALI:
    case GIMBAL_ABSOLUTE_ANGLE:
    case GIMBAL_DEBUG:
    default:
        return VEHICLE_REPORT_MOTIONLESS;
    }
}

uint8_t vehicle_takeover_pending_is_active(void)
{
    return s_takeover.pending;
}
