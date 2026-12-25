/**
  * @file       host_mode.c
  * @brief      上位机模式层实现
  * @note       模式 0..5 的展开表：
  *               0 STOP   安全停止：底盘零速，云台姿态保持（roll 保持目标，大 yaw 零速）
  *               1 FOLLOW 云台跟随 + 底盘跟随/锁航向
  *               2 SPIN   云台定角 + 底盘小陀螺（需 roll 抬起）
  *               3 HOLD   云台扫描 + 底盘小陀螺 + 导航前馈
  *               4 CRUISE 云台大 yaw 主机注入 + 底盘只平移（锁航向）
  *               5 TUNNEL 过洞：roll 下放并保持、大 yaw 锁安全角、底盘平移 + 航向保持
  *               6 TUNNEL_ALIGN 洞对准：roll 下放并保持、底盘平移 + 主机角速度旋转对准
  */
#include "host_mode.h"

#include <string.h>

#include "legacy_proto.h"

static uint8_t s_last_roll_toggle = 0u;

void host_mode_init(void)
{
    s_last_roll_toggle = 0u;
}

static void host_cmd_stop(vehicle_cmd_t *out)
{
    memset(out, 0, sizeof(*out));
    out->source = CONTROL_SOURCE_HOST;
    out->link_ready = 1u;
    out->gimbal_cmd = GIMBAL_CMD_STOP;
    out->gimbal_authority = GIMBAL_AUTHORITY_HOLD_POSTURE;
    out->roll_control_allowed = 1u;
    out->chassis_cmd = CHASSIS_CMD_STOP;
    out->roll_posture_cmd = ROLL_POSTURE_NO_CHANGE;
}

void host_mode_apply(const host_ctrl_t *host, vehicle_cmd_t *out)
{
    uint8_t mode;
    uint8_t motion_enable;
    uint8_t roll_toggle_pulse = 0u;

    if (out == 0)
    {
        return;
    }

    host_cmd_stop(out);
    if (host == 0)
    {
        return;
    }

    mode = host->mode;
    if ((mode > LEGACY_HOST_MODE_TUNNEL_EXIT) && (mode != LEGACY_HOST_MODE_STOP))
    {
        mode = LEGACY_HOST_MODE_STOP;
    }
    motion_enable = (host->motion_enable != 0u) ? 1u : 0u;

    if ((host->roll_toggle != 0u) && (s_last_roll_toggle == 0u))
    {
        roll_toggle_pulse = 1u;
    }
    s_last_roll_toggle = (host->roll_toggle != 0u) ? 1u : 0u;

    switch (mode)
    {
    case LEGACY_HOST_MODE_FOLLOW:
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 0u;
        out->gimbal_yaw_rate_rps =
            (motion_enable != 0u) ? (host->yaw_rate_rps * LEGACY_HOST_YAW_SIGN) : 0.0f;
        out->chassis_cmd = CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL;
        out->chassis_requires_lifted = 0u;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_SPIN:
        /* 小陀螺只属于底盘行为：底盘旋转，云台保持世界航向不主动转动。 */
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 1u;
        out->chassis_cmd = CHASSIS_CMD_SPIN;
        out->chassis_requires_lifted = 1u;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_HOLD:
        out->gimbal_cmd = GIMBAL_CMD_SCAN;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 1u;
        out->gimbal_yaw_rate_rps =
            (motion_enable != 0u) ? (host->yaw_rate_rps * LEGACY_HOST_YAW_SIGN) : 0.0f;
        out->chassis_cmd = CHASSIS_CMD_SPIN;
        out->chassis_requires_lifted = 1u;
        out->nav_ff_boost = 1u;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_CRUISE:
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 1u;
        out->gimbal_yaw_rate_rps =
            (motion_enable != 0u) ? (host->yaw_rate_rps * LEGACY_HOST_YAW_SIGN) : 0.0f;
        out->chassis_cmd = CHASSIS_CMD_TRANSLATE_YAW_HOLD;
        out->chassis_requires_lifted = 1u;
        out->yaw_hold_passive = 1u;
        out->nav_ff_boost = 1u;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_TUNNEL:
        /* 过洞：进入即请求 roll 下放并保持；大 yaw 不下发角速度，由收起姿态锁安全角。 */
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 0u;
        out->roll_posture_cmd = ROLL_POSTURE_LOWER;
        out->chassis_cmd = CHASSIS_CMD_TRANSLATE_YAW_HOLD;
        out->chassis_requires_lowered = 1u;
        out->yaw_hold_passive = 0u;
        out->nav_ff_boost = 1u;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_TUNNEL_ALIGN:
        /* 洞对准：和遥控收 roll 后一样，底盘可平移 + 主机角速度旋转对准。
         * roll 下放并保持；底盘主动 YAW_HOLD，chassis_yaw_rate_rps 来自主机 wz。 */
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 0u;
        out->roll_posture_cmd = ROLL_POSTURE_LOWER;
        out->chassis_cmd = CHASSIS_CMD_TRANSLATE_YAW_HOLD;
        out->chassis_requires_lowered = 1u;
        out->yaw_hold_passive = 0u;  /* 模式6恢复主动航向闭环，跟踪 Nav2 下发的角速度/航向 */
        out->nav_ff_boost = 1u;
        out->chassis_yaw_rate_rps = (motion_enable != 0u) ? host->yaw_rate_rps : 0.0f;
        out->chassis_vx_mps = (motion_enable != 0u) ? host->vx_mps : 0.0f;
        out->chassis_vy_mps = (motion_enable != 0u) ? host->vy_mps : 0.0f;
        break;

    case LEGACY_HOST_MODE_TUNNEL_EXIT:
        /* 出洞过渡：不强制 roll 姿态（允许 toggle 抬 roll），底盘禁止平移，
         * 仅保留主动 YAW_HOLD，roll 抬放期间仍锁住底盘航向。 */
        out->gimbal_cmd = GIMBAL_CMD_FOLLOW;
        out->gimbal_authority = GIMBAL_AUTHORITY_ACTIVE;
        out->gimbal_requires_lifted = 0u;
        out->chassis_cmd = CHASSIS_CMD_TRANSLATE_YAW_HOLD;
        out->chassis_requires_lifted = 0u;
        out->chassis_requires_lowered = 0u;
        out->yaw_hold_passive = 0u;
        out->nav_ff_boost = 1u;
        out->chassis_yaw_rate_rps = (motion_enable != 0u) ? host->yaw_rate_rps : 0.0f;
        out->chassis_vx_mps = 0.0f;
        out->chassis_vy_mps = 0.0f;
        break;

    case LEGACY_HOST_MODE_STOP:
    default:
        /* 保持 host_cmd_stop() 的安全停止语义。 */
        break;
    }

    if ((mode != LEGACY_HOST_MODE_TUNNEL) &&
        (mode != LEGACY_HOST_MODE_TUNNEL_ALIGN) &&
        (roll_toggle_pulse != 0u))
    {
        out->roll_posture_cmd = ROLL_POSTURE_TOGGLE;
    }

    /* 主机控制源始终关闭发射机构。 */
    out->shooter_friction_enable = 0u;
    out->shooter_strum_enable = 0u;
}
