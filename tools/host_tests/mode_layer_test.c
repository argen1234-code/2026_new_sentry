/*
 * Host-side unit test for the separated remote/host mode layers.
 *
 * Build:
 *   cc -std=c11 -Wall -Wextra \
 *      -I stm32_ws/sentinel/User/APP_Support/common \
 *      -I stm32_ws/sentinel/User/APP_Support/mode \
 *      -I stm32_ws/sentinel/User/Algorithm \
 *      -I stm32_ws/sentinel/User/Communication/legacy \
 *      tools/host_tests/mode_layer_test.c \
 *      stm32_ws/sentinel/User/APP_Support/mode/rc_mode.c \
 *      stm32_ws/sentinel/User/APP_Support/mode/host_mode.c \
 *      stm32_ws/sentinel/User/Algorithm/user_lib.c \
 *      -lm -o /tmp/mode_layer_test
 */
#include "host_mode.h"
#include "rc_mode.h"

#include <stdio.h>
#include <string.h>

static int failures;

static void check(int cond, const char *name)
{
    if (cond) {
        printf("PASS %s\n", name);
    } else {
        printf("FAIL %s\n", name);
        failures++;
    }
}

static rc_mode_input_t rc_input(uint8_t online, uint16_t s0, uint16_t s1)
{
    rc_mode_input_t in;
    memset(&in, 0, sizeof(in));
    in.online = online;
    in.s0 = s0;
    in.s1 = s1;
    return in;
}

static void test_host_modes(void)
{
    host_ctrl_t h;
    vehicle_cmd_t c;

    host_mode_init();
    memset(&h, 0, sizeof(h));
    h.active = 1u;
    h.motion_enable = 1u;
    h.vx_mps = 0.8f;
    h.vy_mps = -0.3f;
    h.yaw_rate_rps = 1.2f;

    h.mode = 0u;
    host_mode_apply(&h, &c);
    check(c.source == CONTROL_SOURCE_HOST, "host STOP source");
    check(c.gimbal_cmd == GIMBAL_CMD_STOP, "host STOP gimbal STOP");
    check(c.gimbal_authority == GIMBAL_AUTHORITY_HOLD_POSTURE, "host STOP hold posture");
    check(c.roll_control_allowed == 1u, "host STOP roll allowed");
    check(c.chassis_cmd == CHASSIS_CMD_STOP, "host STOP chassis STOP");
    check(c.chassis_vx_mps == 0.0f && c.chassis_vy_mps == 0.0f, "host STOP zero velocity");
    check(c.shooter_friction_enable == 0u, "host STOP shooter off");

    h.mode = 1u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host FOLLOW gimbal");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL, "host FOLLOW chassis");
    check(c.gimbal_yaw_rate_rps == 1.2f, "host FOLLOW yaw rate");
    check(c.chassis_vx_mps == 0.8f && c.chassis_vy_mps == -0.3f, "host FOLLOW velocity");

    h.mode = 2u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host SPIN keeps gimbal follow/hold heading");
    check(c.gimbal_requires_lifted == 1u, "host SPIN requires lifted");
    check(c.chassis_cmd == CHASSIS_CMD_SPIN, "host SPIN chassis");
    check(c.gimbal_yaw_rate_rps == 0.0f, "host SPIN ignores host yaw rate");

    h.mode = 3u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_SCAN, "host HOLD scan");
    check(c.chassis_cmd == CHASSIS_CMD_SPIN, "host HOLD chassis spin");
    check(c.nav_ff_boost == 1u, "host HOLD nav ff boost");
    check(c.gimbal_yaw_rate_rps == 1.2f, "host HOLD yaw rate");

    h.mode = 4u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host CRUISE follow");
    check(c.gimbal_requires_lifted == 1u, "host CRUISE requires lifted");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_YAW_HOLD, "host CRUISE chassis hold");
    check(c.yaw_hold_passive == 1u, "host CRUISE passive yaw hold");
    check(c.nav_ff_boost == 1u, "host CRUISE nav ff boost");

    h.mode = 5u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host TUNNEL follow");
    check(c.roll_posture_cmd == ROLL_POSTURE_LOWER, "host TUNNEL lowers roll");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_YAW_HOLD, "host TUNNEL chassis hold");
    check(c.chassis_requires_lowered == 1u, "host TUNNEL requires lowered");
    check(c.yaw_hold_passive == 0u, "host TUNNEL active yaw hold");

    h.mode = 6u;
    host_mode_apply(&h, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host TUNNEL_ALIGN follow");
    check(c.roll_posture_cmd == ROLL_POSTURE_LOWER, "host TUNNEL_ALIGN lowers roll");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_YAW_HOLD, "host TUNNEL_ALIGN chassis hold");
    check(c.chassis_requires_lowered == 1u, "host TUNNEL_ALIGN requires lowered");
    check(c.yaw_hold_passive == 0u, "host TUNNEL_ALIGN active yaw hold");
    check(c.chassis_yaw_rate_rps == 1.2f, "host TUNNEL_ALIGN passes yaw rate");
    check(c.chassis_vx_mps == 0.8f && c.chassis_vy_mps == -0.3f,
          "host TUNNEL_ALIGN velocity");

    h.motion_enable = 0u;
    h.mode = 4u;
    host_mode_apply(&h, &c);
    check(c.chassis_vx_mps == 0.0f && c.chassis_vy_mps == 0.0f, "host motion disabled zero v");
    check(c.gimbal_yaw_rate_rps == 0.0f, "host motion disabled zero yaw rate");
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "host motion disabled keeps mode");

    h.motion_enable = 1u;
    h.mode = 9u;
    host_mode_apply(&h, &c);
    check(c.gimbal_authority == GIMBAL_AUTHORITY_HOLD_POSTURE, "host unknown mode falls back STOP");

    host_mode_init();
    memset(&h, 0, sizeof(h));
    h.active = 1u;
    h.motion_enable = 1u;
    h.mode = 1u;
    h.roll_toggle = 0u;
    host_mode_apply(&h, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_NO_CHANGE, "host roll_toggle low no pulse");
    h.roll_toggle = 1u;
    host_mode_apply(&h, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_TOGGLE, "host roll_toggle rising edge pulse");
    host_mode_apply(&h, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_NO_CHANGE, "host roll_toggle held no repeat");
    h.mode = 5u;
    host_mode_apply(&h, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_LOWER, "host TUNNEL ignores toggle and stays lower");
    h.mode = 6u;
    host_mode_apply(&h, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_LOWER, "host TUNNEL_ALIGN ignores toggle and stays lower");
}

static void test_remote_modes(void)
{
    vehicle_cmd_t c;
    rc_mode_input_t in;

    rc_mode_init();
    in = rc_input(1u, 3u, 1u); /* s0=mid, s1=up */
    rc_mode_update(&in, 0u, &c);
    check(c.source == CONTROL_SOURCE_RC, "rc mid source");
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "rc mid follow");
    check(c.gimbal_authority == GIMBAL_AUTHORITY_ACTIVE, "rc mid active");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL, "rc mid chassis follow");
    check(c.roll_control_allowed == 1u, "rc mid roll allowed");

    in.s1 = 3u; /* s1 up->mid */
    rc_mode_update(&in, 10u, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_TOGGLE, "rc s1 up->mid roll toggle pulse");
    rc_mode_update(&in, 20u, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_NO_CHANGE, "rc s1 stay mid no repeat pulse");

    in.s1 = 1u;
    rc_mode_update(&in, 21u, &c);
    in.s1 = 3u;
    rc_mode_update(&in, 22u, &c);
    check(c.roll_posture_cmd == ROLL_POSTURE_TOGGLE, "rc s1 new up->mid toggles again");

    in = rc_input(1u, 2u, 3u); /* s0=down */
    rc_mode_update(&in, 100u, &c);
    check(c.gimbal_authority == GIMBAL_AUTHORITY_ZERO_TORQUE, "rc s0 down zero torque");
    check(c.roll_control_allowed == 0u, "rc s0 down roll disallowed");
    check(c.chassis_cmd == CHASSIS_CMD_STOP, "rc s0 down chassis stop");
    check(c.shooter_friction_enable == 0u, "rc s0 down friction off");

    rc_mode_init();
    in = rc_input(1u, 3u, 3u);
    rc_mode_update(&in, 0u, &c);
    in.s0 = 1u; /* single mid->up */
    rc_mode_update(&in, 100u, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "rc single up transient follow");
    check(c.gimbal_requires_lifted == 1u, "rc single up requires lifted");
    check(c.chassis_requires_lifted == 1u, "rc single up chassis requires lifted");
    rc_mode_update(&in, 601u, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_FOLLOW, "rc single up -> gimbal follows while chassis spins");
    check(c.chassis_cmd == CHASSIS_CMD_SPIN, "rc single up -> chassis spin");

    rc_mode_init();
    in = rc_input(1u, 3u, 3u);
    rc_mode_update(&in, 0u, &c);
    in.s0 = 1u;
    rc_mode_update(&in, 100u, &c);
    in.s0 = 3u;
    rc_mode_update(&in, 200u, &c);
    in.s0 = 1u;
    rc_mode_update(&in, 300u, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_SCAN, "rc double up enters scan");
    check(c.chassis_cmd == CHASSIS_CMD_STOP, "rc scan chassis stop (no host spin)");
    rc_mode_update(&in, 900u, &c);
    check(c.gimbal_cmd == GIMBAL_CMD_SCAN, "rc scan persists while up");

    /* 摩擦轮双击：mid->down->mid->down（800 ms 内）翻转使能；按住 >=500 ms 拨弹 */
    rc_mode_init();
    in = rc_input(1u, 3u, 3u);
    rc_mode_update(&in, 0u, &c);
    in.s1 = 2u;
    rc_mode_update(&in, 100u, &c);
    in.s1 = 3u;
    rc_mode_update(&in, 200u, &c);
    in.s1 = 2u;
    rc_mode_update(&in, 300u, &c);
    check(c.shooter_friction_enable == 1u, "rc s1 double down enables friction");
    check(c.shooter_strum_enable == 0u, "rc strum not yet");
    rc_mode_update(&in, 800u, &c);
    check(c.shooter_strum_enable == 1u, "rc long press enables strum");
    check(c.chassis_cmd == CHASSIS_CMD_TRANSLATE_FOLLOW_GIMBAL, "rc mid still follows with friction on");

    in.online = 0u;
    rc_mode_update(&in, 800u, &c);
    check(c.source == CONTROL_SOURCE_FAILSAFE, "rc offline failsafe");
    check(c.gimbal_authority == GIMBAL_AUTHORITY_ZERO_TORQUE, "rc offline zero torque");
    check(c.roll_control_allowed == 0u, "rc offline roll disallowed");
    check(c.shooter_friction_enable == 0u && c.shooter_strum_enable == 0u, "rc offline shooter off");

    rc_mode_init();
    in = rc_input(1u, 3u, 3u);
    in.yaw_ch = 100;
    rc_mode_update(&in, 0u, &c);
    check(c.gimbal_yaw_rate_rps < 0.0f, "rc yaw channel produces rate with configured sign");
    check(c.gimbal_yaw_rate_rps < -0.1f && c.gimbal_yaw_rate_rps > -1.0f, "rc yaw rate magnitude sane");

    /* 无效拨杆值 */
    in = rc_input(1u, 7u, 3u);
    rc_mode_update(&in, 1u, &c);
    check(c.source == CONTROL_SOURCE_FAILSAFE, "rc invalid switch failsafe");
}

int main(void)
{
    test_host_modes();
    test_remote_modes();
    if (failures != 0) {
        printf("FAILED: %d case(s)\n", failures);
        return 1;
    }
    printf("ALL PASS\n");
    return 0;
}
