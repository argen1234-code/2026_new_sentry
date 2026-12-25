/**
  * @file       legacy_bridge.c
  * @brief      上位机 USB 桥：命令缓存、遥控优先级、状态回传
  * @details    只读写“次顶层”输入/状态：
  *              - 下行：底盘平移速度、大 yaw 角速度、上位机专用模式；
  *              - 上行：模式、IMU、云台角、底盘速度、链路/接管/收起状态。
  *             不直接写电机、不写关节角、不绕过任何联锁。
  */

#include "legacy_bridge.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "Safewarning.h"
#include "gimbal_control.h"
#include "bsp_usart.h"
#include "chassis_task.h"
#include "detect_task.h"
#include "gimbal_behaviour.h"
#include "mode_manager.h"
#include "vehicle_cmd.h"
#include "gimbal_task.h"
#include "hwt_imu.h"
#include "motor_feedback.h"
#include "remote_control.h"
#include "robot_map.h"
#include "robot_param.h"
#include "stm32h7xx_hal.h"
#include "usbd_cdc_if.h"

/* chassis_task.c 中的全局底盘控制结构（与旧版桥一致） */
extern chassis_move_t chassis_move;

#define BRIDGE_PI 3.14159265358979323846f
#define BRIDGE_RAD_TO_UDEG (180000000.0f / BRIDGE_PI)   /* rad -> 微度 */
#define BRIDGE_MDEG_TO_RAD 0.000017453292519943295f     /* 毫度 -> rad */

/* 第二拨杆（发射模式）通道，与 gimbal_behaviour.c 保持一致 */
#define LEGACY_RC_SW1_CHANNEL 1

static legacy_parser_t s_parser;
static host_ctrl_t s_ctrl;

static uint8_t s_hello_seen;
static uint8_t s_version_ok;
static uint8_t s_motion_bit;   /* 最近一帧 UnifiedCmd 的 MOTION_ENABLE 位 */
static uint32_t s_link_last_ms;
static uint32_t s_cmd_rx_ms;

static uint8_t s_rc_override;
static uint8_t s_rc_override_prev;
static uint32_t s_rc_last_ms;
static uint8_t s_sw_prev_valid;
static uint8_t s_sw0_prev;
static uint8_t s_sw1_prev;

static uint8_t s_seq_state;
static uint8_t s_seq_hb;
static uint8_t s_seq_gimbal;
static uint8_t s_seq_rolldbg;
static uint8_t s_seq_wheel;
static uint8_t s_seq_odom;
static uint32_t s_last_state_ms;
static uint32_t s_last_hb_ms;
static uint32_t s_last_gimbal_ms;
static uint32_t s_last_rolldbg_ms;
static uint32_t s_last_wheel_ms;
static uint32_t s_last_odom_ms;

/* ========================= 工具 ========================= */

/* 只判断是否到期；时间戳必须由调用方在“发送成功”后更新，
 * 否则 CDC 忙时被丢弃的帧要再等一个周期（0x83/0x82 曾因此永远发不出去）。 */
static uint8_t bridge_due(uint32_t now_ms, const uint32_t *last_ms, uint32_t period_ms)
{
    return ((*last_ms == 0u) || ((uint32_t)(now_ms - *last_ms) >= period_ms)) ? 1u : 0u;
}

static uint8_t bridge_send(uint8_t msg_id, uint8_t *seq,
                           const uint8_t *payload, uint16_t payload_len)
{
    /* 必须是静态缓冲：USB FS 的发送是异步的（DMA/中断在函数返回后还在读它），
     * 之前用栈上数组，长帧（0x83，64 字节）会在传输途中被覆盖而丢失。 */
    static uint8_t frame[LEGACY_MAX_FRAME];
    const uint16_t len = legacy_encode_frame(frame, msg_id, (*seq)++, payload, (uint8_t)payload_len);
    if (len != 0u)
    {
        return (CDC_Transmit_HS(frame, len) == USBD_OK) ? 0u : 1u;
    }
    return 1u;
}

/* ========================= 下行帧 ========================= */

static void bridge_on_frame(const legacy_frame_t *frame, void *user)
{
    const uint32_t now_ms = HAL_GetTick();
    (void)user;

    s_link_last_ms = (now_ms != 0u) ? now_ms : 1u;

    if (frame->msg_id == LEGACY_ID_HOST_HELLO)
    {
        legacy_host_hello_t hello;
        if (legacy_decode_host_hello(frame, &hello) != 0u)
        {
            s_hello_seen = 1u;
            s_version_ok = (hello.version == LEGACY_PROTOCOL_VERSION) ? 1u : 0u;
        }
        return;
    }

    if (frame->msg_id == LEGACY_ID_UNIFIED_CMD)
    {
        legacy_unified_cmd_t cmd;
        if (legacy_decode_unified_cmd(frame, &cmd) == 0u)
        {
            return;
        }

        /* 上位机专用模式：未知编号一律按 STOP 处理（安全优先） */
        /* 模式表与遥控共用：0 STOP / 1 FOLLOW / 2 SPIN / 3 HOLD 驻守 / 4 CRUISE 巡航；未知一律 STOP */
        s_ctrl.mode = ((cmd.chassis_mode >= LEGACY_HOST_MODE_STOP) &&
                       (cmd.chassis_mode <= LEGACY_HOST_MODE_TUNNEL_EXIT)) ?
                      (uint8_t)cmd.chassis_mode : (uint8_t)LEGACY_HOST_MODE_STOP;

        s_ctrl.vx_mps = (float)cmd.vx_mm_s * 0.001f;
        s_ctrl.vy_mps = (float)cmd.vy_mm_s * 0.001f;
        s_ctrl.yaw_rate_rps = (float)cmd.wz_mdeg_s * BRIDGE_MDEG_TO_RAD;

        s_ctrl.active = ((cmd.chassis_status & LEGACY_CMD_VALID) != 0u) ? 1u : 0u;
        s_motion_bit = ((cmd.chassis_status & LEGACY_CMD_MOTION_ENABLE) != 0u) ? 1u : 0u;
        s_ctrl.roll_toggle = ((cmd.gimbal_status & LEGACY_GIMBAL_CMD_ROLL_TOGGLE) != 0u) ? 1u : 0u;

        s_cmd_rx_ms = (now_ms != 0u) ? now_ms : 1u;
        s_ctrl.last_cmd_ms = s_cmd_rx_ms;
    }
}

/* ========================= 遥控优先级 ========================= */

static void bridge_update_rc_priority(uint32_t now_ms)
{
    const RC_ctrl_t *rc = get_remote_control_point();
    uint8_t rc_cmd = 0u;

    if (rc != NULL)
    {
        const int16_t x = rc->rc.ch[CHASSIS_X_CHANNEL];
        const int16_t y = rc->rc.ch[CHASSIS_Y_CHANNEL];
        const int16_t w = rc->rc.ch[CHASSIS_WZ_CHANNEL];

        if ((abs(x) > LEGACY_BRIDGE_RC_DEADBAND) ||
            (abs(y) > LEGACY_BRIDGE_RC_DEADBAND) ||
            (abs(w) > LEGACY_BRIDGE_RC_DEADBAND))
        {
            rc_cmd = 1u;
        }

        {
            const uint8_t s0 = (uint8_t)rc->rc.s[GIMBAL_MODE_CHANNEL];
            const uint8_t s1 = (uint8_t)rc->rc.s[LEGACY_RC_SW1_CHANNEL];
            const uint8_t valid = ((s0 >= 1u) && (s0 <= 3u) && (s1 >= 1u) && (s1 <= 3u)) ? 1u : 0u;

            if (valid != 0u)
            {
                if ((s_sw_prev_valid != 0u) && ((s0 != s_sw0_prev) || (s1 != s_sw1_prev)))
                {
                    rc_cmd = 1u; /* 拨杆变化 = 操作手介入 */
                }
                s_sw0_prev = s0;
                s_sw1_prev = s1;
                s_sw_prev_valid = 1u;
            }
            else
            {
                s_sw_prev_valid = 0u;
            }
        }
    }
    else
    {
        s_sw_prev_valid = 0u;
    }

    /* [策略] 遥控器一开机就接管：只要 SBUS 帧新鲜（RC_PRESENT），立即判为遥控接管，
     * 不等摇杆动作。遥控关闭（帧超时）1 s 后自动交还主机。 */
    {
        uint32_t rc_fdb = rc_ctrl.last_fdb;
        if (remoter.sbus_recever_time > rc_fdb) rc_fdb = remoter.sbus_recever_time;
        if ((rc_fdb != 0u) && ((uint32_t)(now_ms - rc_fdb) <= 100u))
        {
            rc_cmd = 1u;
        }
    }

    if (rc_cmd != 0u)
    {
        s_rc_override = 1u;
        s_rc_last_ms = now_ms;
    }
    else if ((s_rc_override != 0u) && ((uint32_t)(now_ms - s_rc_last_ms) > 1000u))
    {
        s_rc_override = 0u;
    }
}

/* ========================= 状态组装 ========================= */

static uint8_t bridge_state_status(uint32_t now_ms)
{
    uint8_t status = 0u;
    const bool ins_ok = (get_INS_angle_point() != NULL);
    const uint32_t yaw_fdb = MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX].fdb.last_fdb_time;
    const uint32_t pitch_fdb = MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX].fdb.last_fdb_time;

    if (legacy_bridge_host_link_active() != 0u) status |= LEGACY_STATE_HOST_ONLINE;
    if (ins_ok) status |= LEGACY_STATE_INS_OK;
    if ((yaw_fdb != 0u) && ((uint32_t)(now_ms - yaw_fdb) <= 100u) &&
        (pitch_fdb != 0u) && ((uint32_t)(now_ms - pitch_fdb) <= 100u))
    {
        status |= LEGACY_STATE_GIMBAL_FB_OK;
    }
    if (toe_is_error(DBUS_TOE) == 0u) status |= LEGACY_STATE_RC_ONLINE;
    {
        /* 真实遥控在位：只看 SBUS 帧时间戳，不受主机代填影响 */
        uint32_t rc_fdb = rc_ctrl.last_fdb;
        if (remoter.sbus_recever_time > rc_fdb) rc_fdb = remoter.sbus_recever_time;
        if ((rc_fdb != 0u) && ((uint32_t)(now_ms - rc_fdb) <= 100u))
        {
            status |= LEGACY_STATE_RC_PRESENT;
        }
    }
    if (s_rc_override != 0u) status |= LEGACY_STATE_RC_OVERRIDE;
    if (!gimbal_roll_is_lifted()) status |= LEGACY_STATE_STOWED;
    if (vehicle_takeover_pending_is_active() != 0u) status |= LEGACY_STATE_TAKEOVER_PENDING;
    return status;
}

static uint8_t bridge_mode_byte(void)
{
    const uint8_t gimbal = (uint8_t)(vehicle_mode_report_get() & 0x0Fu);
    const uint8_t chassis = (uint8_t)((uint8_t)chassis_move.chassis_mode & 0x0Fu);
    return (uint8_t)((gimbal << 4) | chassis);
}

static uint8_t bridge_send_state(uint32_t now_ms)
{
    uint8_t payload[LEGACY_MCU_STATE_LEN];
    const float *imu = get_INS_angle_point();
    const float gimbal_yaw = MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX].fdb.pos;
    const float gimbal_pitch = MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX].fdb.pos;

    legacy_write_u32(&payload[0], now_ms);
    legacy_write_f32(&payload[4], (imu != NULL) ? imu[INS_ROLL_ADDRESS_OFFSET] : 0.0f);
    legacy_write_f32(&payload[8], (imu != NULL) ? imu[INS_PITCH_ADDRESS_OFFSET] : 0.0f);
    legacy_write_f32(&payload[12], (imu != NULL) ? imu[INS_YAW_ADDRESS_OFFSET] : 0.0f);
    legacy_write_f32(&payload[16], gimbal_yaw);
    legacy_write_f32(&payload[20], gimbal_pitch);
    legacy_write_f32(&payload[24], chassis_move.vx);
    legacy_write_f32(&payload[28], chassis_move.vy);
    legacy_write_f32(&payload[32], chassis_move.wz);
    payload[36] = bridge_mode_byte();
    payload[37] = bridge_state_status(now_ms);
    legacy_write_u16(&payload[38], 0u);

    return bridge_send(LEGACY_ID_MCU_STATE, &s_seq_state, payload, LEGACY_MCU_STATE_LEN);
}

static uint8_t bridge_send_gimbal_state(uint32_t now_ms)
{
    uint8_t payload[LEGACY_GIMBAL_STATE_LEN];
    const MITMeasure_t *yaw = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
    const MITMeasure_t *pitch = &MIT_MOTOR_MEASURE[GIMBAL_PITCH_MIT_INDEX];
    uint8_t flags = 0u;

    if ((yaw->fdb.last_fdb_time != 0u) &&
        ((uint32_t)(now_ms - yaw->fdb.last_fdb_time) <= 100u))
    {
        flags |= LEGACY_GIMBAL_FLAG_ENCODER_OK;
    }
    if (gimbal_roll_is_lifted()) flags |= LEGACY_GIMBAL_FLAG_LIFTED;
    if (legacy_bridge_host_link_active() != 0u) flags |= LEGACY_GIMBAL_FLAG_HOST_ACTIVE;

    legacy_write_u32(&payload[0], now_ms);
    legacy_write_i32(&payload[4], (int32_t)(yaw->fdb.pos * BRIDGE_RAD_TO_UDEG));
    legacy_write_i32(&payload[8], (int32_t)(yaw->fdb.vel * 57295.77951308232f));
    legacy_write_i32(&payload[12], (int32_t)(pitch->fdb.pos * BRIDGE_RAD_TO_UDEG));
    payload[16] = bridge_mode_byte();
    payload[17] = flags;
    legacy_write_u16(&payload[18], 0u);

    return bridge_send(LEGACY_ID_GIMBAL_STATE, &s_seq_gimbal, payload, LEGACY_GIMBAL_STATE_LEN);
}

/* [临时诊断] roll 控制量/反馈原始快照，供录包分析 */
static uint8_t bridge_send_roll_debug(uint32_t now_ms)
{
    uint8_t payload[LEGACY_ROLL_DEBUG_LEN];
    const MITMeasure_t *roll = &MIT_MOTOR_MEASURE[GIMBAL_ROLL_MIT_INDEX];
    const MITMeasure_t *yaw = &MIT_MOTOR_MEASURE[GIMBAL_YAW_MIT_INDEX];
    const gimbal_motor_t *roll_motor = &gimbal_control.roll;
    uint16_t flags = 0u;

    vehicle_cmd_t cmd;

    vehicle_cmd_get(&cmd);
    if (gimbal_control.behaviour_state.roll_target_lifted) flags |= 0x0001u;
    if (gimbal_control.behaviour_state.roll_motion_active) flags |= 0x0002u;
    if (roll_motor->control_allowed) flags |= 0x0004u;
    if (roll_motor->feedback_ready) flags |= 0x0008u;
    if (gimbal_control.behaviour_state.roll_lifted) flags |= 0x0010u;
    if (legacy_bridge_host_link_active() != 0u) flags |= 0x0020u;
    if (s_rc_override != 0u) flags |= 0x0040u;
    if (cmd.shooter_friction_enable != 0u) flags |= 0x0080u;
    if (cmd.shooter_strum_enable != 0u) flags |= 0x0100u;

    legacy_write_u32(&payload[0], now_ms);
    legacy_write_i32(&payload[4], (int32_t)(roll->fdb.pos * BRIDGE_RAD_TO_UDEG));
    legacy_write_i32(&payload[8], (int32_t)(roll_motor->relative_angle_set * BRIDGE_RAD_TO_UDEG));
    legacy_write_i32(&payload[12], (int32_t)(roll->fdb.vel * 57295.77951308232f));
    legacy_write_i32(&payload[16], (int32_t)(roll->fdb.tor * 1000.0f));
    legacy_write_i32(&payload[20], (int32_t)(yaw->fdb.pos * BRIDGE_RAD_TO_UDEG));
    legacy_write_u16(&payload[24], flags);
    payload[26] = (uint8_t)roll->fdb.state;
    payload[27] = (uint8_t)roll_motor->mode;
    legacy_write_u32(&payload[28], 0u);

    return bridge_send(LEGACY_ID_ROLL_DEBUG, &s_seq_rolldbg, payload, LEGACY_ROLL_DEBUG_LEN);
}

/* 四轮 3508 状态（0x83）：速度 m/s、编码器角 0..2π、温度；力矩暂不标定，发 0。 */
static uint8_t bridge_send_wheel_state(uint32_t now_ms)
{
    uint8_t payload[LEGACY_WHEEL_STATE_LEN];
    uint8_t online_mask = 0u;

    for (uint8_t i = 0U; i < CHASSIS_MODULE_NUM; i++)
    {
        const motor_measure_t *m = chassis_move.chassis_3508[i].chassis_motor_measure;

        if ((m != NULL) && (m->last_fdb_time != 0U) &&
            ((uint32_t)(now_ms - m->last_fdb_time) <= 100U))
        {
            online_mask |= (uint8_t)(1u << i);
        }
    }

    legacy_write_u32(&payload[0], now_ms);
    payload[4] = online_mask;
    payload[5] = (uint8_t)(chassis_move.chassis_mode & 0x0Fu);
    legacy_write_u16(&payload[6], 0u);
    legacy_write_u16(&payload[8], 0u);

    for (uint8_t i = 0U; i < CHASSIS_MODULE_NUM; i++)
    {
        const motor_measure_t *m = chassis_move.chassis_3508[i].chassis_motor_measure;
        const float speed = chassis_move.chassis_3508[i].speed_filtered;
        const float pos = (m != NULL) ?
                          ((float)m->ecd * (2.0f * 3.14159265f / 8192.0f)) : 0.0f;
        const uint8_t temp = (m != NULL) ? m->temperate : 0u;

        legacy_write_f32(&payload[10U + (4U * i)], speed);
        legacy_write_f32(&payload[26U + (4U * i)], pos);
        payload[42U + i] = temp;
        payload[46U + i] = temp;
        /* 4×int16：0x83 原力矩字段，2026-11-22 起填电机实测电流（mA）。
         * given_current 是 C620 反馈的转矩电流（-16384..16384 对应 ±20 A）。 */
        {
            int32_t cur_ma = 0;
            if (m != NULL)
            {
                cur_ma = ((int32_t)m->given_current * 20000) / 16384;
            }
            legacy_write_u16(&payload[50U + (2U * i)], (uint16_t)(int16_t)cur_ma);
        }
    }

    return bridge_send(LEGACY_ID_WHEEL_STATE, &s_seq_wheel, payload, LEGACY_WHEEL_STATE_LEN);
}

static uint8_t bridge_send_odom_state(uint32_t now_ms)
{
    uint8_t payload[LEGACY_ODOM_STATE_LEN];
    const chassis_odometer_t *odom = &chassis_move.odometer;
    uint32_t age_ms = 0u;
    uint8_t valid = 0u;

    if (odom->valid != 0u)
    {
        age_ms = (uint32_t)(now_ms - odom->last_update_tick);
        valid = (age_ms <= CHASSIS_ODOMETER_TIMEOUT_MS) ? 1u : 0u;
    }
    if (age_ms > 0xFFFFu)
    {
        age_ms = 0xFFFFu;
    }

    legacy_write_u32(&payload[0], now_ms);
    legacy_write_f32(&payload[4], odom->x_mm * ODOM_MM_TO_M);
    legacy_write_f32(&payload[8], odom->y_mm * ODOM_MM_TO_M);
    legacy_write_f32(&payload[12], odom->yaw_deg * ODOM_DEG_TO_RAD);
    legacy_write_f32(&payload[16], odom->gyro_dps * ODOM_DEG_TO_RAD);
    legacy_write_f32(&payload[20], odom->vx_mps);
    legacy_write_f32(&payload[24], odom->vy_mps);
    legacy_write_u32(&payload[28], odom->update_sequence);
    legacy_write_u16(&payload[32], (uint16_t)age_ms);
    payload[34] = valid;
    payload[35] = 0u;

    return bridge_send(LEGACY_ID_ODOM_STATE, &s_seq_odom, payload, LEGACY_ODOM_STATE_LEN);
}

static uint8_t bridge_send_heartbeat(uint32_t now_ms)
{
    uint8_t payload[LEGACY_MCU_HEARTBEAT_LEN];

    legacy_write_u32(&payload[0], now_ms);
    payload[4] = bridge_mode_byte();
    payload[5] = LEGACY_STATE_HOST_ONLINE | LEGACY_STATE_RC_ONLINE;
    legacy_write_u16(&payload[6], 0u);

    return bridge_send(LEGACY_ID_MCU_HEARTBEAT, &s_seq_hb, payload, LEGACY_MCU_HEARTBEAT_LEN);
}

/* ========================= 对外接口 ========================= */

void legacy_bridge_init(void)
{
    legacy_parser_init(&s_parser);
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    s_hello_seen = 0u;
    s_version_ok = 0u;
    s_motion_bit = 0u;
    s_link_last_ms = 0u;
    s_cmd_rx_ms = 0u;
    s_rc_override = 0u;
    s_rc_override_prev = 0u;
    s_rc_last_ms = 0u;
    s_sw_prev_valid = 0u;
    s_sw0_prev = 0u;
    s_sw1_prev = 0u;
    s_seq_state = 0u;
    s_seq_hb = 0u;
    s_seq_gimbal = 0u;
    s_seq_rolldbg = 0u;
    s_last_state_ms = 0u;
    s_last_hb_ms = 0u;
    s_last_gimbal_ms = 0u;
    s_last_rolldbg_ms = 0u;
    s_last_wheel_ms = 0u;
    s_seq_odom = 0u;
    s_last_odom_ms = 0u;
}

void legacy_bridge_feed_rx(const uint8_t *data,
                           uint32_t len,
                           legacy_pass_fn pass,
                           void *user)
{
    legacy_parser_feed(&s_parser, data, len, pass, bridge_on_frame, NULL);
}

void legacy_bridge_tick(void)
{
    const uint32_t now_ms = HAL_GetTick();
    const uint8_t link_ok = legacy_bridge_host_link_active();

    bridge_update_rc_priority(now_ms);

    /* 遥控接管/交还时给一声提示：接管 = 短按音，交还 = 连按音。
     * 只在状态变化沿触发，不重复响。 */
    if (s_rc_override != s_rc_override_prev)
    {
        Beep_Play((s_rc_override != 0u) ? BEEP_SHORT_PRESS : BEEP_DOUBLE_PRESS);
        s_rc_override_prev = s_rc_override;
    }

    if (link_ok != 0u)
    {
        if (bridge_due(now_ms, &s_last_state_ms, LEGACY_BRIDGE_STATE_PERIOD_MS))
        {
            if (bridge_send_state(now_ms) == 0u)
            {
                s_last_state_ms = now_ms;
            }
        }
        if (bridge_due(now_ms, &s_last_gimbal_ms, LEGACY_BRIDGE_GIMBAL_PERIOD_MS))
        {
            if (bridge_send_gimbal_state(now_ms) == 0u)
            {
                s_last_gimbal_ms = now_ms;
            }
        }
        /* 0x87 与 0x86 共用 CDC：同一 tick 第二条会 BUSY 被丢，改为失败不更新时间戳、
         * 下个循环重试，从而自然错开到不同 tick。 */
        if ((uint32_t)(now_ms - s_last_rolldbg_ms) >= (LEGACY_BRIDGE_GIMBAL_PERIOD_MS * 2u))
        {
            if (bridge_send_roll_debug(now_ms) == 0u)
            {
                s_last_rolldbg_ms = now_ms;
            }
        }
        /* 0x83 轮速：与其它帧共用 CDC，发送失败不更新时间戳，下个循环重试。 */
        if (bridge_due(now_ms, &s_last_wheel_ms, LEGACY_BRIDGE_STATE_PERIOD_MS))
        {
            if (bridge_send_wheel_state(now_ms) == 0u)
            {
                s_last_wheel_ms = now_ms;
            }
        }
        if (bridge_due(now_ms, &s_last_odom_ms, LEGACY_BRIDGE_STATE_PERIOD_MS))
        {
            if (bridge_send_odom_state(now_ms) == 0u)
            {
                s_last_odom_ms = now_ms;
            }
        }
        if (bridge_due(now_ms, &s_last_hb_ms, LEGACY_BRIDGE_HEARTBEAT_PERIOD_MS))
        {
            if (bridge_send_heartbeat(now_ms) == 0u)
            {
                s_last_hb_ms = now_ms;
            }
        }
    }

    /* 命令新鲜度：超时后清空数值，behavior 层自动回落到遥控/停止 */
    if ((s_ctrl.active != 0u) &&
        ((uint32_t)(now_ms - s_cmd_rx_ms) > LEGACY_BRIDGE_CMD_TIMEOUT_MS))
    {
        s_ctrl.active = 0u;
    }
    s_ctrl.overridden = s_rc_override;
    s_ctrl.motion_enable = (uint8_t)(((s_ctrl.active != 0u) &&
                                      (s_version_ok != 0u) &&
                                      (s_rc_override == 0u) &&
                                      (s_motion_bit != 0u)) ? 1u : 0u);
}

const host_ctrl_t *legacy_bridge_host_ctrl(void)
{
    return &s_ctrl;
}

uint8_t legacy_bridge_host_link_active(void)
{
    const uint32_t now_ms = HAL_GetTick();
    if ((s_link_last_ms == 0u) || (s_hello_seen == 0u))
    {
        return 0u;
    }
    return ((uint32_t)(now_ms - s_link_last_ms) <= LEGACY_BRIDGE_LINK_TIMEOUT_MS) ? 1u : 0u;
}

uint8_t legacy_bridge_rc_override_active(void)
{
    return s_rc_override;
}
