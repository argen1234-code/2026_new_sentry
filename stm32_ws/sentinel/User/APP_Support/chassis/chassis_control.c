/**
  * @file       chassis_control.c
  * @brief      全向底盘公共控制运算
  * @note       实现反馈辅助、航向闭环、速度规划、轮速控制和电流限幅。
  */
#include "bsp_usart.h"
#include "bsp_fdcan.h"
#include "chassis_behaviour.h"
#include "chassis_calculate.h"
#include "chassis_control.h"
#include "chassis_power_control.h"
#include "Omni_chassis.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "hwt_imu.h"
#include "gimbal_behaviour.h"
#include "pid.h"
#include "robot_param.h"
#include "remote_control.h"
#include "user_lib.h"
#include "../../Communication/legacy/legacy_bridge.h"
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

#if (ROBOT_CHASSIS == ROBOT_CHASSIS_OMNI)

static const fp32 chassis_yaw_set_vel_filter_tau = CHASSIS_YAW_RATE_FILTER_TAU;

static void chassis_body_velocity_brake_clear(chassis_move_t *chassis_move_brake);
static fp32 chassis_wz_speed_pi_calc(chassis_move_t *chassis_move_pi, fp32 target_wz, fp32 actual_wz);

/**
  * @brief          判断底盘 HWT906 航向角是否可用
  * @retval         1 表示可用，0 表示不可用
  */
static uint8_t chassis_hwt906_yaw_ready(void)
{
	const hwt_imu_info_t *hwt906 = hwt906_get_info();

	if ((hwt906 != NULL) && (hwt906->angle.yaw_init_flag != 0u))
	{
		return 1u;
	}

	return 0u;
}

/**
  * @brief          判断底盘控制链路是否在线
  * @retval         1 表示在线，0 表示离线
  */
uint8_t chassis_control_online(void)
{
	/* 遥控离线时，只要上位机链路在线就允许底盘控制（比赛全自动运行）。 */
	if ((toe_is_error(DBUS_TOE) != 0U) && (legacy_bridge_host_link_active() == 0u)) return 0u;
	if (toe_is_error(CHASSIS_MOTOR1_TOE) != 0U) return 0u;
	if (toe_is_error(CHASSIS_MOTOR2_TOE) != 0U) return 0u;
	if (toe_is_error(CHASSIS_MOTOR3_TOE) != 0U) return 0u;
	if (toe_is_error(CHASSIS_MOTOR4_TOE) != 0U) return 0u;

	return 1u;
}

/**
  * @brief          清除整车前馈和速度制动补偿状态
  * @retval         none
  */
void chassis_body_feedforward_clear(chassis_move_t *chassis_move_ff)
{
	uint8_t i;

	if (chassis_move_ff == NULL) return;

	chassis_move_ff->last_vx_plan_ff = 0.0f;
	chassis_move_ff->last_vy_plan_ff = 0.0f;
	chassis_move_ff->last_wz_plan_ff = 0.0f;
	chassis_move_ff->body_ff_ax = 0.0f;
	chassis_move_ff->body_ff_ay = 0.0f;
	chassis_move_ff->body_ff_alpha = 0.0f;
	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_ff->body_ff_current[i] = 0.0f;
	}
	chassis_body_velocity_brake_clear(chassis_move_ff);
	chassis_move_ff->body_ff_init = 0u;
}

/**
  * @brief          清除底盘控制状态并置零电机输出
  * @retval         none
  */
void chassis_zero_force_clear(chassis_move_t *chassis_move_zero)
{
	uint8_t i;

	if (chassis_move_zero == NULL) return;

	chassis_move_zero->vx_set = 0.0f;
	chassis_move_zero->vy_set = 0.0f;
	chassis_move_zero->wz_set = 0.0f;
	chassis_move_zero->vx_plan = 0.0f;
	chassis_move_zero->vy_plan = 0.0f;
	chassis_move_zero->wz_plan = 0.0f;
	chassis_move_zero->vx_plan_accel = 0.0f;
	chassis_move_zero->vy_plan_accel = 0.0f;
	chassis_move_zero->wz_plan_accel = 0.0f;
	chassis_move_zero->chassis_cmd_slow_set_vx.out = 0.0f;
	chassis_move_zero->chassis_cmd_slow_set_vy.out = 0.0f;
	PID_clear(&chassis_move_zero->chassis_angle_pid);
	chassis_wz_speed_pi_clear(chassis_move_zero);
	chassis_yaw_set_vel_filter_clear(chassis_move_zero);
	chassis_body_feedforward_clear(chassis_move_zero);

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_zero->chassis_3508[i].speed_set = 0.0f;
		chassis_move_zero->chassis_3508[i].give_current = 0;
		chassis_move_zero->model_3508_out[i] = 0.0f;
		chassis_move_zero->model_accel[i] = 0.0f;
		chassis_move_zero->model_last_speed_set[i] = 0.0f;
		chassis_move_zero->speed_pi_iout[i] = 0.0f;
		chassis_move_zero->speed_pid_last_error[i] = 0.0f;
		chassis_move_zero->stop_brake_active[i] = 0u;
	}
}

/**
  * @brief          将轮端力换算为 3508 电流命令
  * @retval         电流命令值
  */
static fp32 chassis_body_force_to_current_cmd(fp32 force_n)
{
	fp32 torque_output;
	fp32 current_a;
	fp32 current_cmd;

	torque_output = (force_n * Wheel_Radius) / CHASSIS_EFFICIENCY;
	torque_output = chassis_limit_abs(torque_output, M3508_MAX_CONT_TORQUE * M3508_REDUCTION_RATIO);
	current_a = torque_output / M3508_TORQUE_CONSTANT;
	current_cmd = current_a * (CHASSIS_CURRENT_CMD_FULL_SCALE / CHASSIS_CURRENT_FULL_SCALE_A);

	return chassis_limit_abs(current_cmd, CHASSIS_BODY_FF_MAX_CURRENT_CMD);
}

/**
  * @brief          根据整车加速度规划更新轮端前馈电流
  * @retval         none
  */
void chassis_body_feedforward_update(chassis_move_t *chassis_move_ff)
{
	fp32 ax;
	fp32 ay;
	fp32 alpha;
	fp32 force_x;
	fp32 force_y;
	fp32 drive_x;
	fp32 drive_y;
	fp32 torque_z;
	fp32 yaw_force;
	fp32 wheel_force[CHASSIS_MODULE_NUM] = {0.0f};
	const fp32 accel_limit = (CHASSIS_STOP_DECEL > CHASSIS_MAX_ACCEL) ? CHASSIS_STOP_DECEL : CHASSIS_MAX_ACCEL;

	if (chassis_move_ff == NULL) return;

	if (chassis_move_ff->body_ff_init == 0u)
	{
		chassis_move_ff->last_vx_plan_ff = chassis_move_ff->vx_plan;
		chassis_move_ff->last_vy_plan_ff = chassis_move_ff->vy_plan;
		chassis_move_ff->last_wz_plan_ff = chassis_move_ff->wz_plan;
		chassis_move_ff->body_ff_init = 1u;
		return;
	}

	ax = (chassis_move_ff->vx_plan - chassis_move_ff->last_vx_plan_ff) / CHASSIS_CONTROL_TIME;
	ay = (chassis_move_ff->vy_plan - chassis_move_ff->last_vy_plan_ff) / CHASSIS_CONTROL_TIME;
	alpha = (chassis_move_ff->wz_plan - chassis_move_ff->last_wz_plan_ff) / CHASSIS_CONTROL_TIME;
	ax = chassis_limit_abs(ax, accel_limit);
	ay = chassis_limit_abs(ay, accel_limit);
	alpha = chassis_limit_abs(alpha, CHASSIS_BODY_FF_YAW_ACCEL_LIMIT);

	chassis_move_ff->last_vx_plan_ff = chassis_move_ff->vx_plan;
	chassis_move_ff->last_vy_plan_ff = chassis_move_ff->vy_plan;
	chassis_move_ff->last_wz_plan_ff = chassis_move_ff->wz_plan;
	chassis_move_ff->vx_plan_accel = ax;
	chassis_move_ff->vy_plan_accel = ay;
	chassis_move_ff->wz_plan_accel = alpha;
	chassis_move_ff->body_ff_ax = ax;
	chassis_move_ff->body_ff_ay = ay;
	chassis_move_ff->body_ff_alpha = alpha;

	force_x = ROBOT_MASS * ax;
	force_y = ROBOT_MASS * ay;
	drive_x = -force_y;
	drive_y = force_x;
	torque_z = CHASSIS_BODY_FF_YAW_INERTIA_KGM2 * alpha;
	yaw_force = (fabsf(CHASSIS_OMNI_ROTATE_RADIUS) > 0.0001f) ? (torque_z / CHASSIS_OMNI_ROTATE_RADIUS) : 0.0f;

	wheel_force[WHEEL_REAR_205]  = (0.5f * (drive_x + drive_y) + 0.25f * yaw_force) * CHASSIS_WHEEL_205_DIRECTION;
	wheel_force[WHEEL_RIGHT_206] = (0.5f * (drive_x - drive_y) - 0.25f * yaw_force) * CHASSIS_WHEEL_206_DIRECTION;
	wheel_force[WHEEL_FRONT_207] = (0.5f * (drive_x + drive_y) - 0.25f * yaw_force) * CHASSIS_WHEEL_207_DIRECTION;
	wheel_force[WHEEL_LEFT_208]  = (0.5f * (drive_x - drive_y) + 0.25f * yaw_force) * CHASSIS_WHEEL_208_DIRECTION;

	for (uint8_t i = 0U; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_ff->body_ff_current[i] = chassis_body_force_to_current_cmd(wheel_force[i]);
	}
}

/**
  * @brief          判断单轴速度制动补偿是否激活
  * @retval         1 表示激活，0 表示退出
  */
static uint8_t chassis_body_velocity_brake_axis_active(fp32 target, fp32 actual, fp32 deadband)
{
	if (fabsf(actual) < deadband)
	{
		return 0u;
	}

	if (fabsf(target) < deadband)
	{
		return 1u;
	}

	if ((target * actual) < 0.0f)
	{
		return 1u;
	}

	return 0u;
}

/**
  * @brief          清除整车速度制动补偿状态
  * @retval         none
  */
static void chassis_body_velocity_brake_clear(chassis_move_t *chassis_move_brake)
{
	uint8_t i;

	if (chassis_move_brake == NULL) return;

	chassis_move_brake->body_vel_brake_error_vx = 0.0f;
	chassis_move_brake->body_vel_brake_error_vy = 0.0f;
	chassis_move_brake->body_vel_brake_error_wz = 0.0f;
	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_brake->body_vel_brake_current[i] = 0.0f;
	}
}

/**
  * @brief          根据目标速度和正解车速更新制动补偿
  * @retval         none
  */
void chassis_body_velocity_brake_update(chassis_move_t *chassis_move_brake)
{
#if (CHASSIS_BODY_VEL_BRAKE_ENABLE != 0U)
	fp32 ax = 0.0f;
	fp32 ay = 0.0f;
	fp32 alpha = 0.0f;
	fp32 force_x;
	fp32 force_y;
	fp32 drive_x;
	fp32 drive_y;
	fp32 torque_z;
	fp32 yaw_force;
	fp32 wheel_force[CHASSIS_MODULE_NUM] = {0.0f};
	fp32 xy_speed;
	fp32 xy_kp;
	fp32 xy_kp_ratio;
	uint8_t i;

	if (chassis_move_brake == NULL) return;

	chassis_body_velocity_brake_clear(chassis_move_brake);
	xy_speed = sqrtf(chassis_move_brake->vx * chassis_move_brake->vx + chassis_move_brake->vy * chassis_move_brake->vy);
	if (xy_speed <= CHASSIS_BODY_VEL_BRAKE_LOW_SPEED)
	{
		xy_kp = CHASSIS_BODY_VEL_BRAKE_XY_KP_LOW;
	}
	else if (xy_speed >= CHASSIS_BODY_VEL_BRAKE_HIGH_SPEED)
	{
		xy_kp = CHASSIS_BODY_VEL_BRAKE_XY_KP_HIGH;
	}
	else
	{
		xy_kp_ratio = (xy_speed - CHASSIS_BODY_VEL_BRAKE_LOW_SPEED) / (CHASSIS_BODY_VEL_BRAKE_HIGH_SPEED - CHASSIS_BODY_VEL_BRAKE_LOW_SPEED);
		xy_kp = CHASSIS_BODY_VEL_BRAKE_XY_KP_LOW + (CHASSIS_BODY_VEL_BRAKE_XY_KP_HIGH - CHASSIS_BODY_VEL_BRAKE_XY_KP_LOW) * xy_kp_ratio;
	}

	if (chassis_body_velocity_brake_axis_active(chassis_move_brake->vx_set, chassis_move_brake->vx, CHASSIS_BODY_VEL_BRAKE_SPEED_EPS) != 0u)
	{
		chassis_move_brake->body_vel_brake_error_vx = chassis_move_brake->vx_set - chassis_move_brake->vx;
		ax = chassis_limit_abs(chassis_move_brake->body_vel_brake_error_vx * xy_kp, CHASSIS_BODY_VEL_BRAKE_ACCEL_LIMIT);
	}

	if (chassis_body_velocity_brake_axis_active(chassis_move_brake->vy_set, chassis_move_brake->vy, CHASSIS_BODY_VEL_BRAKE_SPEED_EPS) != 0u)
	{
		chassis_move_brake->body_vel_brake_error_vy = chassis_move_brake->vy_set - chassis_move_brake->vy;
		ay = chassis_limit_abs(chassis_move_brake->body_vel_brake_error_vy * xy_kp, CHASSIS_BODY_VEL_BRAKE_ACCEL_LIMIT);
	}

	if ((chassis_move_brake->spin_exit_transition_active == 0U) && chassis_body_velocity_brake_axis_active(chassis_move_brake->wz_set, chassis_move_brake->wz, CHASSIS_BODY_VEL_BRAKE_WZ_EPS) != 0u)
	{
		chassis_move_brake->body_vel_brake_error_wz = chassis_move_brake->wz_set - chassis_move_brake->wz;
		alpha = chassis_limit_abs(chassis_move_brake->body_vel_brake_error_wz * CHASSIS_BODY_VEL_BRAKE_WZ_KP, CHASSIS_BODY_VEL_BRAKE_WZ_ACCEL_LIMIT);
	}

	force_x = ROBOT_MASS * ax;
	force_y = ROBOT_MASS * ay;
	drive_x = -force_y;
	drive_y = force_x;
	torque_z = CHASSIS_BODY_FF_YAW_INERTIA_KGM2 * alpha;
	yaw_force = (fabsf(CHASSIS_OMNI_ROTATE_RADIUS) > 0.0001f) ? (torque_z / CHASSIS_OMNI_ROTATE_RADIUS) : 0.0f;

	wheel_force[WHEEL_REAR_205]  = (0.5f * (drive_x + drive_y) + 0.25f * yaw_force) * CHASSIS_WHEEL_205_DIRECTION;
	wheel_force[WHEEL_RIGHT_206] = (0.5f * (drive_x - drive_y) - 0.25f * yaw_force) * CHASSIS_WHEEL_206_DIRECTION;
	wheel_force[WHEEL_FRONT_207] = (0.5f * (drive_x + drive_y) - 0.25f * yaw_force) * CHASSIS_WHEEL_207_DIRECTION;
	wheel_force[WHEEL_LEFT_208]  = (0.5f * (drive_x - drive_y) + 0.25f * yaw_force) * CHASSIS_WHEEL_208_DIRECTION;

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_brake->body_vel_brake_current[i] = chassis_limit_abs(chassis_body_force_to_current_cmd(wheel_force[i]), CHASSIS_BODY_VEL_BRAKE_CURRENT_CMD_LIMIT);
		chassis_move_brake->body_ff_current[i] = chassis_limit_abs(chassis_move_brake->body_ff_current[i] + chassis_move_brake->body_vel_brake_current[i], CHASSIS_BODY_FF_MAX_CURRENT_CMD);
	}
#else
	chassis_body_velocity_brake_clear(chassis_move_brake);
#endif
}

/**
  * @brief          计算底盘航向角 PD 输出
  * @retval         PD 输出
  */
static fp32 chassis_angle_pd_calc(pid_type_def *pd, fp32 actual, fp32 target, uint8_t wrap_enable, fp32 target_vel, fp32 actual_vel)
{
	fp32 error;

	if (pd == NULL) return 0.0f;

	error = target - actual;
	if (wrap_enable != 0u)
	{
		error = rad_format(error);
	}
	if (fabsf(error) < CHASSIS_ANGLE_PD_DEADBAND)
	{
		error = 0.0f;
	}

	pd->set = target;
	pd->fdb = actual;
	pd->error[2] = pd->error[1];
	pd->error[1] = pd->error[0];
	pd->error[0] = error;
	pd->Pout = pd->Kp * error;
	pd->Iout = 0.0f;
	pd->Dout = pd->Kd * (target_vel - actual_vel);
	pd->out = pd->Pout + pd->Dout;
	pd->out = chassis_limit_abs(pd->out, pd->max_out);

	return pd->out;
}

/**
  * @brief          计算云台跟随模式底盘自转速度
  * @retval         自转速度给定
  */
fp32 chassis_follow_yaw_control(chassis_move_t *chassis_move_follow, fp32 manual_wz)
{
	fp32 pd_out;
	fp32 wz_cmd;

	if (chassis_move_follow == NULL) return 0.0f;

	if ((chassis_hwt906_yaw_ready() == 0u) || (chassis_move_follow->chassis_yaw_motor == NULL) || (chassis_move_follow->chassis_yaw_motor->angle_offset_init == 0u))
	{
		PID_clear(&chassis_move_follow->chassis_angle_pid);
		chassis_wz_speed_pi_clear(chassis_move_follow);
		chassis_yaw_set_vel_filter_clear(chassis_move_follow);
		return 0.0f;
	}

	if (gimbal_roll_is_lifted() == false || gimbal_roll_motion_is_active())
	{
		chassis_move_follow->chassis_yaw_target = chassis_move_follow->chassis_yaw;
		chassis_move_follow->chassis_yaw_set = chassis_move_follow->chassis_yaw;
		chassis_move_follow->chassis_yaw_set_vel = 0.0f;
		PID_clear(&chassis_move_follow->chassis_angle_pid);
		chassis_wz_speed_pi_clear(chassis_move_follow);
		chassis_yaw_set_vel_filter_clear(chassis_move_follow);
		return 0.0f;
	}

	(void)manual_wz;
	/* 跟随使用云台实测航向，避免把云台目标轨迹延迟引入底盘环。 */
	chassis_move_follow->chassis_yaw_set = chassis_move_follow->chassis_yaw_motor->absolute_angle;
	chassis_move_follow->chassis_yaw_target = chassis_move_follow->chassis_yaw_set;
	chassis_move_follow->chassis_yaw_set_vel = CHASSIS_YAW_RATE_FEEDBACK_SIGN * chassis_move_follow->chassis_yaw_motor->gyro;
	first_order_filter_cali(&chassis_move_follow->chassis_yaw_set_vel_filter, chassis_move_follow->chassis_yaw_set_vel);
	chassis_move_follow->chassis_yaw_set_vel_filtered = chassis_move_follow->chassis_yaw_set_vel_filter.out;

	pd_out = chassis_angle_pd_calc(&chassis_move_follow->chassis_angle_pid, chassis_move_follow->chassis_yaw, chassis_move_follow->chassis_yaw_set, 1u, chassis_move_follow->chassis_yaw_set_vel_filtered, chassis_move_follow->chassis_yaw_rate_filtered);
	wz_cmd = pd_out;
	if (chassis_move_follow->spin_exit_transition_active == 0U)
	{
		wz_cmd += chassis_wz_speed_pi_calc(chassis_move_follow, pd_out, chassis_move_follow->wz);
	}
	wz_cmd = chassis_limit_abs(wz_cmd, CHASSIS_WZ_MAX_SPEED);
	if (fabsf(wz_cmd) < CHASSIS_WZ_OUTPUT_DEADBAND)
	{
		wz_cmd = 0.0f;
		chassis_wz_speed_pi_clear(chassis_move_follow);
	}
	return wz_cmd;
}

/**
  * @brief          计算底盘航向保持模式自转速度
  * @retval         自转速度给定
  */
fp32 chassis_yaw_hold_control(chassis_move_t *chassis_move_yaw_hold, fp32 manual_wz)
{
	fp32 yaw_rate_set;
	fp32 pd_out;
	fp32 wz_cmd;
	fp32 wz_limit;

	if (chassis_move_yaw_hold == NULL) return 0.0f;

	/* [主机导航模式] 巡航（只平移）不做航向纠偏。
	 * 固件的“底盘航向”= HWT906 − 大yaw关节角，而编码器与头部 IMU 的转速标度差约 1%
	 * （cruise_dry2_1600：17.6 vs 17.5 °/s），大 yaw 慢扫时会留下约 0.15°/s 的假漂移；
	 * YAW_HOLD 会去“纠正”这个假漂移，结果底盘被慢慢带着自转。
	 * 巡航的语义就是“底盘只平移、航向不主动控制”，这里直接输出 0，
	 * 航向交给麦轮静摩擦保持。 */
	{
		const host_ctrl_t *host = legacy_bridge_host_ctrl();
		if ((legacy_bridge_host_link_active() != 0u) &&
		    (legacy_bridge_rc_override_active() == 0u) &&
		    (host->mode == LEGACY_HOST_MODE_CRUISE))
		{
			PID_clear(&chassis_move_yaw_hold->chassis_angle_pid);
			chassis_move_yaw_hold->chassis_yaw_target = chassis_move_yaw_hold->chassis_yaw;
			chassis_move_yaw_hold->chassis_yaw_set = chassis_move_yaw_hold->chassis_yaw;
			chassis_move_yaw_hold->chassis_yaw_set_vel = 0.0f;
			chassis_yaw_set_vel_filter_clear(chassis_move_yaw_hold);
			return 0.0f;
		}
	}

	if (chassis_hwt906_yaw_ready() == 0u)
	{
		PID_clear(&chassis_move_yaw_hold->chassis_angle_pid);
		chassis_move_yaw_hold->chassis_yaw_target = chassis_move_yaw_hold->chassis_yaw;
		chassis_move_yaw_hold->chassis_yaw_set = chassis_move_yaw_hold->chassis_yaw;
		chassis_move_yaw_hold->chassis_yaw_set_vel = 0.0f;
		chassis_yaw_set_vel_filter_clear(chassis_move_yaw_hold);
		return 0.0f;
	}

	yaw_rate_set = -manual_wz * CHASSIS_YAW_HOLD_RC_SEN;
	yaw_rate_set = chassis_limit_wz_by_lateral_accel(chassis_move_yaw_hold->vx_plan, chassis_move_yaw_hold->vy_plan, yaw_rate_set);
	yaw_rate_set = fp32_constrain(yaw_rate_set, -CHASSIS_WZ_MAX_SPEED, CHASSIS_WZ_MAX_SPEED);

	chassis_move_yaw_hold->chassis_yaw_target += yaw_rate_set * CHASSIS_CONTROL_TIME;
	chassis_move_yaw_hold->chassis_yaw_set = chassis_move_yaw_hold->chassis_yaw_target;
	chassis_move_yaw_hold->chassis_yaw_set_vel = yaw_rate_set;
	first_order_filter_cali(&chassis_move_yaw_hold->chassis_yaw_set_vel_filter, chassis_move_yaw_hold->chassis_yaw_set_vel);
	chassis_move_yaw_hold->chassis_yaw_set_vel_filtered = chassis_move_yaw_hold->chassis_yaw_set_vel_filter.out;

	pd_out = chassis_angle_pd_calc(&chassis_move_yaw_hold->chassis_angle_pid, chassis_move_yaw_hold->chassis_yaw, chassis_move_yaw_hold->chassis_yaw_set, 0u, chassis_move_yaw_hold->chassis_yaw_set_vel_filtered, chassis_move_yaw_hold->chassis_yaw_rate_filtered);
	/* [主机导航模式] 只平移时底盘只需微纠偏：输出限幅到 1.0 rad/s。
	 * 任何航向估计异常最坏也只是慢转，不会再像 probe_2301 那样打满 3.28 rad/s
	 * 把整车转飞、把 LIO 甩丢。 */
	wz_limit = CHASSIS_WZ_MAX_SPEED;
	{
		const host_ctrl_t *host = legacy_bridge_host_ctrl();
		if ((legacy_bridge_host_link_active() != 0u) &&
		    (legacy_bridge_rc_override_active() == 0u) &&
		    (host->mode == LEGACY_HOST_MODE_CRUISE))
		{
			wz_limit = CHASSIS_NAV_YAW_HOLD_MAX_SPEED;
		}
	}
	wz_cmd = chassis_limit_abs(pd_out, wz_limit);
	if (fabsf(wz_cmd) < CHASSIS_WZ_OUTPUT_DEADBAND)
	{
		wz_cmd = 0.0f;
	}
	return wz_cmd;
}

/**
  * @brief          对数值执行对称限幅
  * @retval         限幅后的数值
  */
fp32 chassis_limit_abs(fp32 value, fp32 max_abs)
{
	if (value > max_abs)
	{
		return max_abs;
	}
	else if (value < -max_abs)
	{
		return -max_abs;
	}

	return value;
}

/**
  * @brief          清除整车 wz 速度 PI 积分
  * @retval         none
  */
void chassis_wz_speed_pi_clear(chassis_move_t *chassis_move_clear)
{
	if (chassis_move_clear == NULL) return;

	chassis_move_clear->wz_speed_pi_iout = 0.0f;
}

void chassis_yaw_set_vel_filter_clear(chassis_move_t *chassis_move_clear)
{
	if (chassis_move_clear == NULL) return;

	first_order_filter_init(&chassis_move_clear->chassis_yaw_set_vel_filter, CHASSIS_CONTROL_TIME, &chassis_yaw_set_vel_filter_tau);
	chassis_move_clear->chassis_yaw_set_vel_filtered = 0.0f;
}

/**
  * @brief          计算整车 wz 速度 PI 修正量
  * @retval         wz 速度修正量，单位 rad/s
  */
static fp32 chassis_wz_speed_pi_calc(chassis_move_t *chassis_move_pi, fp32 target_wz, fp32 actual_wz)
{
	fp32 error_wz;
	fp32 iout_candidate;
	fp32 out_raw;
	fp32 out;

	if (chassis_move_pi == NULL) return 0.0f;

	error_wz = target_wz - actual_wz;
	iout_candidate = chassis_move_pi->wz_speed_pi_iout + CHASSIS_WZ_SPEED_PI_KI * error_wz * CHASSIS_CONTROL_TIME;
	iout_candidate = chassis_limit_abs(iout_candidate, CHASSIS_WZ_SPEED_PI_MAX_IOUT);
	out_raw = CHASSIS_WZ_SPEED_PI_KP * error_wz + iout_candidate;
	out = chassis_limit_abs(out_raw, CHASSIS_WZ_SPEED_PI_MAX_OUT);

	/* 修正量饱和且误差仍推动同向时冻结积分，误差反向时允许积分释放。 */
	if (!((out_raw > CHASSIS_WZ_SPEED_PI_MAX_OUT && error_wz > 0.0f) || (out_raw < -CHASSIS_WZ_SPEED_PI_MAX_OUT && error_wz < 0.0f)))
	{
		chassis_move_pi->wz_speed_pi_iout = iout_candidate;
	}

	return out;
}

/**
  * @brief          按速度、加速度和 jerk 约束更新 S 曲线规划
  * @retval         更新后的规划速度
  */
fp32 chassis_s_curve_update(fp32 cmd, fp32 *plan, fp32 *accel, fp32 max_speed, fp32 max_accel, fp32 max_jerk, fp32 stop_accel, fp32 stop_jerk)
{
	fp32 accel_target;
	fp32 accel_step;
	fp32 next_plan;
	fp32 target;
	fp32 decel_limit;
	fp32 jerk_limit;
	const fp32 stop_epsilon = 0.0001f;
	uint8_t brake_to_zero;

	if (plan == NULL || accel == NULL) return 0.0f;

	target = chassis_limit_abs(cmd, max_speed);
	brake_to_zero = ((fabsf(target) < stop_epsilon) || ((*plan) * target < 0.0f)) ? 1u : 0u;
	if (brake_to_zero != 0u)
	{
		decel_limit = (stop_accel > 0.0f) ? stop_accel : max_accel;
		jerk_limit = (stop_jerk > 0.0f) ? stop_jerk : max_jerk;
		jerk_limit = fabsf(jerk_limit);

		if (fabsf(*plan) <= decel_limit * CHASSIS_CONTROL_TIME + stop_epsilon)
		{
			*plan = 0.0f;
			*accel = 0.0f;
			return 0.0f;
		}

		if ((*plan) * (*accel) > 0.0f)
		{
			*accel = 0.0f;
		}

		accel_target = (*plan > 0.0f) ? -decel_limit : decel_limit;
		accel_step = chassis_limit_abs(accel_target - *accel, jerk_limit * CHASSIS_CONTROL_TIME);
		*accel = chassis_limit_abs(*accel + accel_step, decel_limit);
		next_plan = *plan + *accel * CHASSIS_CONTROL_TIME;
		if ((*plan) * next_plan <= 0.0f)
		{
			next_plan = 0.0f;
			*accel = 0.0f;
		}

		*plan = chassis_limit_abs(next_plan, max_speed);
		return *plan;
	}

	accel_target = chassis_limit_abs((target - *plan) / CHASSIS_CONTROL_TIME, max_accel);
	accel_step = chassis_limit_abs(accel_target - *accel, max_jerk * CHASSIS_CONTROL_TIME);
	*accel = chassis_limit_abs(*accel + accel_step, max_accel);

	next_plan = *plan + *accel * CHASSIS_CONTROL_TIME;
	if (((target - *plan) * (target - next_plan) <= 0.0f) && (fabsf(target - *plan) <= fabsf(*accel * CHASSIS_CONTROL_TIME) + 0.0001f))
	{
		next_plan = target;
		*accel = 0.0f;
	}

	*plan = chassis_limit_abs(next_plan, max_speed);
	return *plan;
}

/**
  * @brief          计算单个底盘电机速度 PID 输出
  * @retval         速度环输出
  */
static fp32 chassis_speed_pi_calc(chassis_move_t *chassis_move_pi, uint8_t motor_idx, fp32 error_v)
{
	fp32 error_d;
	fp32 out;

	if (chassis_move_pi == NULL || motor_idx >= CHASSIS_MODULE_NUM) return 0.0f;

	chassis_move_pi->speed_pi_iout[motor_idx] += CHASSIS_SPEED_PI_KI * error_v * CHASSIS_CONTROL_TIME;
	chassis_move_pi->speed_pi_iout[motor_idx] = chassis_limit_abs(chassis_move_pi->speed_pi_iout[motor_idx], CHASSIS_SPEED_PI_MAX_IOUT);
	error_d = -(chassis_move_pi->chassis_3508[motor_idx].speed_filtered - chassis_move_pi->speed_pid_last_error[motor_idx]) / CHASSIS_CONTROL_TIME;
	chassis_move_pi->speed_pid_last_error[motor_idx] = chassis_move_pi->chassis_3508[motor_idx].speed_filtered;
	out = CHASSIS_SPEED_PI_KP * error_v + chassis_move_pi->speed_pi_iout[motor_idx] + CHASSIS_SPEED_PI_KD * error_d;

	return chassis_limit_abs(out, CHASSIS_SPEED_PI_MAX_OUT);
}

/**
  * @brief          判断底盘是否处于零速目标
  * @retval         1 表示零速目标，0 表示存在运动目标
  */
static uint8_t chassis_zero_speed_set(const chassis_move_t *chassis_move_zero_check)
{
	if (chassis_move_zero_check == NULL) return 0u;

	if ((fabsf(chassis_move_zero_check->vx_set) < 0.0001f) && (fabsf(chassis_move_zero_check->vy_set) < 0.0001f) && (fabsf(chassis_move_zero_check->wz_set) < 0.0001f))
	{
		return 1u;
	}

	return 0u;
}

/**
  * @brief          计算单轮模型前馈和速度环合成输出
  * @retval         none
  */
static fp32 Model_Based_Control(uint8_t motor_idx, fp32 set_speed, fp32 ref_speed)
{
	fp32 error_v = set_speed - ref_speed;
	fp32 accel_raw = 0.0f;
	fp32 I_accel = 0.0f;
	fp32 I_viscous = 0.0f;
	fp32 I_coulomb = 0.0f;
	fp32 I_static = 0.0f;
	fp32 I_brake = 0.0f;
	fp32 I_pi = 0.0f;
	fp32 out = 0.0f;
	fp32 friction_ff_scale = 1.0f;
	uint8_t brake_mode = 0u;
	uint8_t zero_speed_target;

	if (motor_idx >= CHASSIS_MODULE_NUM) return 0.0f;
	zero_speed_target = chassis_zero_speed_set(&chassis_move);
	if (zero_speed_target == 0u)
	{
		chassis_move.stop_brake_active[motor_idx] = 0u;
	}
	else if (chassis_move.stop_brake_active[motor_idx] == 2u)
	{
		return 0.0f;
	}

	if ((zero_speed_target != 0u) && (fabsf(set_speed) < 0.0001f) && (fabsf(ref_speed) < CHASSIS_BRAKE_RELEASE_SPEED_EPS))
	{
		chassis_move.model_accel[motor_idx] = 0.0f;
		chassis_move.model_last_speed_set[motor_idx] = 0.0f;
		chassis_move.speed_pi_iout[motor_idx] = 0.0f;
		chassis_move.speed_pid_last_error[motor_idx] = 0.0f;
		chassis_move.stop_brake_active[motor_idx] = 2u;
		return 0.0f;
	}

	accel_raw = (set_speed - chassis_move.model_last_speed_set[motor_idx]) / CHASSIS_CONTROL_TIME;
	if ((fabsf(ref_speed) >= CHASSIS_BRAKE_ENTER_SPEED_EPS) && (((accel_raw * ref_speed) < 0.0f) || (zero_speed_target != 0u)))
	{
		chassis_move.stop_brake_active[motor_idx] = 1u;
	}
	else if ((chassis_move.stop_brake_active[motor_idx] != 0u) && ((fabsf(set_speed) >= 0.0001f) || (fabsf(ref_speed) < CHASSIS_BRAKE_RELEASE_SPEED_EPS)))
	{
		chassis_move.stop_brake_active[motor_idx] = 0u;
	}
	brake_mode = chassis_move.stop_brake_active[motor_idx];

	if (brake_mode != 0u)
	{
		friction_ff_scale = CHASSIS_BRAKE_FRICTION_FF_SCALE;
	}
	if (chassis_host_nav_active() != 0u)
	{
		friction_ff_scale *= CHASSIS_HOST_NAV_FRICTION_FF_SCALE;
	}

	chassis_move.model_last_speed_set[motor_idx] = set_speed;

	I_accel = chassis_move.body_ff_current[motor_idx];
	if (zero_speed_target == 0u)
	{
		I_viscous = friction_ff_scale * CHASSIS_FF_VISCOUS_GAIN * set_speed;
		I_coulomb = friction_ff_scale * CHASSIS_FF_COULOMB_CURRENT * tanhf(set_speed / CHASSIS_FF_COULOMB_SPEED_EPS);
		I_static = friction_ff_scale * CHASSIS_FF_STATIC_CURRENT * tanhf(set_speed / CHASSIS_FF_STATIC_SPEED_EPS);
	}
	if (brake_mode != 0u)
	{
		I_brake = -(CHASSIS_BRAKE_FF_CURRENT_A / CHASSIS_CURRENT_CMD_TO_A) * tanhf(ref_speed / CHASSIS_BRAKE_FF_SPEED_EPS);
	}

	I_pi = chassis_speed_pi_calc(&chassis_move, motor_idx, error_v);
	out = I_accel + I_viscous + I_coulomb + I_static + I_brake + I_pi;

	if (out > M3505_MOTOR_SPEED_PID_MAX_OUT)
	{
		out = M3505_MOTOR_SPEED_PID_MAX_OUT;
	}
	else if (out < -M3505_MOTOR_SPEED_PID_MAX_OUT)
	{
		out = -M3505_MOTOR_SPEED_PID_MAX_OUT;
	}

	return out;
}

/**
  * @brief          计算底盘四轮速度环输出
  * @retval         none
  */
static void PID_Calc_Jump(chassis_move_t *chassis_pid_calc)
{
	uint8_t i;
	uint8_t set_speed_all_zero = 1u;
	static uint16_t zero_speed_i_clear_count = 0u;

	if (chassis_pid_calc == NULL) return;

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		if (chassis_pid_calc->chassis_mode == CHASSIS_VECTOR_NO_MOVE)
		{
			chassis_pid_calc->chassis_3508[i].speed_set = 0.0f;
		}
		if (fabsf(chassis_pid_calc->chassis_3508[i].speed_set) >= 0.0001f)
		{
			set_speed_all_zero = 0u;
		}
		if ((chassis_zero_speed_set(chassis_pid_calc) != 0u) && (fabsf(chassis_pid_calc->chassis_3508[i].speed_set) < 0.0001f) && (fabsf(chassis_pid_calc->chassis_3508[i].speed_filtered) < CHASSIS_BRAKE_RELEASE_SPEED_EPS))
		{
			chassis_pid_calc->model_accel[i] = 0.0f;
			chassis_pid_calc->model_last_speed_set[i] = 0.0f;
			chassis_pid_calc->speed_pid_last_error[i] = 0.0f;
		}
	}

	if ((chassis_zero_speed_set(chassis_pid_calc) != 0u) && (set_speed_all_zero != 0u))
	{
		if (zero_speed_i_clear_count < CHASSIS_ZERO_SPEED_I_CLEAR_CYCLES)
		{
			zero_speed_i_clear_count++;
		}
	}
	else
	{
		zero_speed_i_clear_count = 0u;
	}

	if (zero_speed_i_clear_count >= CHASSIS_ZERO_SPEED_I_CLEAR_CYCLES)
	{
		for (i = 0; i < CHASSIS_MODULE_NUM; i++)
		{
			chassis_pid_calc->speed_pi_iout[i] = 0.0f;
			chassis_pid_calc->speed_pid_last_error[i] = 0.0f;
			chassis_pid_calc->model_accel[i] = 0.0f;
			chassis_pid_calc->model_last_speed_set[i] = 0.0f;
		}
	}

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_pid_calc->model_3508_out[i] = Model_Based_Control(i, chassis_pid_calc->chassis_3508[i].speed_set, chassis_pid_calc->chassis_3508[i].speed_filtered);
	}
}

static void chassis_dynamic_current_limit_update(chassis_move_t *chassis_move_limit)
{
	fp32 demand_a[CHASSIS_MODULE_NUM] = {0.0f};
	fp32 total_demand_a = 0.0f;
	fp32 max_step_a = CHASSIS_CURRENT_LIMIT_SLEW_A_PER_S * CHASSIS_CONTROL_TIME;
	uint8_t i;

	if (chassis_move_limit == NULL) return;

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		demand_a[i] = fabsf(chassis_move_limit->model_3508_out[i]) * CHASSIS_CURRENT_CMD_TO_A;
		total_demand_a += demand_a[i];
	}

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		fp32 target_limit_a = CHASSIS_CURRENT_BASE_LIMIT_A;
		fp32 limit_step_a;
		fp32 limit_cmd;

		if (total_demand_a > CHASSIS_CURRENT_DEMAND_EPS_A)
		{
			target_limit_a += CHASSIS_CURRENT_DYNAMIC_POOL_A * demand_a[i] / total_demand_a;
		}

		/* 制动实验：默认 0，不改变现有行为；启用后放宽刹车可用电流。 */
		if (chassis_move_limit->stop_brake_active[i] != 0u)
		{
			target_limit_a += CHASSIS_BRAKE_CURRENT_EXTRA_A;
		}

		target_limit_a = fp32_constrain(target_limit_a, CHASSIS_CURRENT_BASE_LIMIT_A, CHASSIS_CURRENT_SINGLE_MAX_A);
		limit_step_a = fp32_constrain(target_limit_a - chassis_move_limit->last_motor_current_limit_a[i], -max_step_a, max_step_a);
		chassis_move_limit->motor_current_limit_a[i] = chassis_move_limit->last_motor_current_limit_a[i] + limit_step_a;
		chassis_move_limit->last_motor_current_limit_a[i] = chassis_move_limit->motor_current_limit_a[i];

		limit_cmd = chassis_move_limit->motor_current_limit_a[i] / CHASSIS_CURRENT_CMD_TO_A;
		chassis_move_limit->model_3508_out[i] = fp32_constrain(chassis_move_limit->model_3508_out[i], -limit_cmd, limit_cmd);
	}
}

/**
  * @brief          将规划车速转换为四轮电流，依次执行速度环、限流和功率处理
  */
void chassis_wheel_control_update(chassis_move_t *chassis_move_control_loop)
{
	fp32 wheel_speed[CHASSIS_MODULE_NUM] = {0.0f};
	uint8_t i;

	chas_inv_cal(chassis_move_control_loop->vx_plan, chassis_move_control_loop->vy_plan, chassis_move_control_loop->wz_plan, wheel_speed);

	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_control_loop->chassis_3508[i].speed_set = wheel_speed[i];
	}

	PID_Calc_Jump(chassis_move_control_loop);
	chassis_dynamic_current_limit_update(chassis_move_control_loop);
	for (i = 0; i < CHASSIS_MODULE_NUM; i++)
	{
		chassis_move_control_loop->chassis_3508[i].give_current = (int16_t)chassis_move_control_loop->model_3508_out[i];
	}
	chassis_power_control(chassis_move_control_loop);
}
#endif
