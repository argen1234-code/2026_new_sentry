/**
  * @file       chassis_task.c
  * @brief      底盘任务入口与弱接口
  * @note       串联底盘模式、反馈、控制、发送的周期任务链路。
  */
#include "chassis_task.h"
#include "bmi088_imu.h"
#include "imu_interface.h"
#include "Omni_chassis.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include <string.h>

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif

chassis_move_t chassis_move;

#define CHASSIS_ODOMETER_CAN_ID       0x321U
#define CHASSIS_ODOMETER_FRAME_MAX   48U

static uint8_t chassis_odometer_rx_buffer[CHASSIS_ODOMETER_FRAME_MAX];
static uint8_t chassis_odometer_rx_length;
static uint8_t chassis_odometer_rx_expected_length;
static uint8_t chassis_odometer_rx_crc_enabled;
static uint32_t chassis_odometer_rx_last_tick;

static uint8_t chassis_odometer_frame_size(uint8_t header, uint8_t *crc_enabled)
{
    *crc_enabled = 1U;
    switch (header)
    {
        case 0x5AU: return 28U; /* 用户帧，带 CRC */
        case 0x59U: *crc_enabled = 0U; return 26U;
        case 0x5DU: return 32U; /* 用户帧，带时间戳和 CRC */
        case 0x5EU: *crc_enabled = 0U; return 30U;
        case 0x58U: return 44U; /* 开发帧，带 CRC */
        case 0x57U: *crc_enabled = 0U; return 42U;
        case 0x56U: return 48U; /* 开发帧，带时间戳和 CRC */
        case 0x55U: *crc_enabled = 0U; return 46U;
        default: return 0U;
    }
}

static uint16_t chassis_odometer_crc16(const uint8_t *data, uint8_t len)
{

    uint16_t crc = 0xFFFFU;
    uint8_t i;
    uint8_t bit;
    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 1U) != 0U ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

void chassis_odometer_can_rx(uint16_t can_id, const uint8_t *data, uint8_t len)
{
    uint8_t i;
    uint32_t now;

    if (data == NULL || len == 0U)
    {
        return;
    }

    if (can_id != CHASSIS_ODOMETER_CAN_ID || len > 8U)
    {
        return;
    }

    now = HAL_GetTick();
    if ((chassis_odometer_rx_length != 0U) &&
        ((now - chassis_odometer_rx_last_tick) > CHASSIS_ODOMETER_RX_TIMEOUT_MS))
    {
        chassis_odometer_rx_length = 0U;
        chassis_odometer_rx_expected_length = 0U;
        chassis_odometer_rx_crc_enabled = 0U;
    }
    chassis_odometer_rx_last_tick = now;

    /* 每个标准 CAN 帧最多 8 字节，按帧流重组完整遥测包。 */
    for (i = 0U; i < len; i++)
    {
        uint8_t byte = data[i];

        if (chassis_odometer_rx_length == 0U)
        {
            if (byte == 0xA5U)
            {
                chassis_odometer_rx_buffer[0] = byte;
                chassis_odometer_rx_length = 1U;
            }
            continue;
        }

        if (chassis_odometer_rx_length == 1U)
        {
            chassis_odometer_rx_expected_length = chassis_odometer_frame_size(byte, &chassis_odometer_rx_crc_enabled);
            if (chassis_odometer_rx_expected_length == 0U)
            {
                chassis_odometer_rx_length = (byte == 0xA5U) ? 1U : 0U;
                if (chassis_odometer_rx_length != 0U)
                {
                    chassis_odometer_rx_buffer[0] = byte;
                }
                continue;
            }
        }

        chassis_odometer_rx_buffer[chassis_odometer_rx_length++] = byte;
        if (chassis_odometer_rx_length == chassis_odometer_rx_expected_length)
        {
            uint8_t payload_size = (uint8_t)(chassis_odometer_rx_expected_length -
                                             ((chassis_odometer_rx_crc_enabled != 0U) ? 2U : 0U));
            uint8_t valid_crc = 1U;

            if (chassis_odometer_rx_crc_enabled != 0U)
            {
                uint16_t crc = chassis_odometer_crc16(chassis_odometer_rx_buffer, (uint8_t)(chassis_odometer_rx_expected_length - 2U));
                uint16_t frame_crc = (uint16_t)chassis_odometer_rx_buffer[chassis_odometer_rx_expected_length - 2U] |
                                     ((uint16_t)chassis_odometer_rx_buffer[chassis_odometer_rx_expected_length - 1U] << 8U);
                valid_crc = (crc == frame_crc) ? 1U : 0U;
            }

            if ((valid_crc != 0U) && (payload_size >= 26U))
            {
                chassis_move.odometer.update_sequence++;
                memcpy(chassis_move.odometer.raw, chassis_odometer_rx_buffer, chassis_odometer_rx_expected_length);
                memcpy(&chassis_move.odometer.x_mm, &chassis_odometer_rx_buffer[2], sizeof(fp32));
                memcpy(&chassis_move.odometer.y_mm, &chassis_odometer_rx_buffer[6], sizeof(fp32));
                memcpy(&chassis_move.odometer.yaw_deg, &chassis_odometer_rx_buffer[10], sizeof(fp32));
                memcpy(&chassis_move.odometer.gyro_dps, &chassis_odometer_rx_buffer[14], sizeof(fp32));
                memcpy(&chassis_move.odometer.vx_mps, &chassis_odometer_rx_buffer[18], sizeof(fp32));
                memcpy(&chassis_move.odometer.vy_mps, &chassis_odometer_rx_buffer[22], sizeof(fp32));
                chassis_move.odometer.vx_mps *= 0.001f;
                chassis_move.odometer.vy_mps *= 0.001f;
                chassis_move.odometer.can_id = can_id;
                chassis_move.odometer.data_len = chassis_odometer_rx_expected_length;
                chassis_move.odometer.last_update_tick = now;
                chassis_move.odometer.valid = 1U;
                chassis_move.odometer.update_sequence++;
            }

            chassis_odometer_rx_length = 0U;
            chassis_odometer_rx_expected_length = 0U;
            chassis_odometer_rx_crc_enabled = 0U;
        }
    }
}

/**
  * @brief          底盘任务入口
  * @retval         none
  */
void chassis_task(void *pvParameters)
{
	vTaskDelay(CHASSIS_TASK_INIT_TIME);
	#if (IMU_DATA_SOURCE == IMU_SOURCE_BMI088)
	(void)bmi088_imu_init();
	#endif
	chassis_init(&chassis_move);

	while (1)
	{
		#if (IMU_DATA_SOURCE == IMU_SOURCE_BMI088)
		if (bmi088_initialized != 0U) bmi088_imu_update();
		#endif
		chassis_set_mode(&chassis_move);
		chassis_mode_change_control_transit(&chassis_move);
		chassis_feedback_update(&chassis_move);
		chassis_set_contorl(&chassis_move);
		chassis_control_loop(&chassis_move);
		chassis_send_cmd(&chassis_move);

		osDelay(CHASSIS_CONTROL_TIME_MS);

#if INCLUDE_uxTaskGetStackHighWaterMark
		chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
	}
}

/**
  * @brief          底盘初始化弱接口
  * @retval         none
  */
__weak void chassis_init(chassis_move_t *chassis_move_init)
{
	(void)chassis_move_init;
}

/**
  * @brief          底盘模式设置弱接口
  * @retval         none
  */
__weak void chassis_set_mode(chassis_move_t *chassis_move_mode)
{
	(void)chassis_move_mode;
}

/**
  * @brief          底盘模式切换过渡弱接口
  * @retval         none
  */
__weak void chassis_mode_change_control_transit(chassis_move_t *chassis_move_transit)
{
	(void)chassis_move_transit;
}

/**
  * @brief          底盘反馈更新弱接口
  * @retval         none
  */
__weak void chassis_feedback_update(chassis_move_t *chassis_move_update)
{
	(void)chassis_move_update;
}

/**
  * @brief          底盘控制量设置弱接口
  * @retval         none
  */
__weak void chassis_set_contorl(chassis_move_t *chassis_move_control)
{
	(void)chassis_move_control;
}

/**
  * @brief          底盘闭环控制弱接口
  * @retval         none
  */
__weak void chassis_control_loop(chassis_move_t *chassis_move_control_loop)
{
	(void)chassis_move_control_loop;
}

/**
  * @brief          底盘电机命令发送弱接口
  * @retval         none
  */
__weak void chassis_send_cmd(chassis_move_t *chassis_move_send)
{
	(void)chassis_move_send;
}
