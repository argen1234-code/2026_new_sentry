/**
  * @file       bmi088_imu.c
  * @brief      BMI088 六轴数据采集、姿态解算与现有 IMU 接口发布。
  * @note       姿态处理沿用开发板 Quaternion EKF 与轴向映射。
  */
#include "bmi088_imu.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "hwt_imu.h"
#include "imu_interface.h"
#include <math.h>

#define BMI088_IMU_PI 3.14159265358979323846f
#define BMI088_IMU_DEG_TO_RAD (BMI088_IMU_PI / 180.0f)
#define BMI088_GYRO_CAL_MAX_RADPS 0.04f
#define BMI088_ACCEL_STATIONARY_MIN_MPS2 9.3f
#define BMI088_ACCEL_STATIONARY_MAX_MPS2 10.3f
#define BMI088_TEMP_STABLE_S 3.0f
#define BMI088_TEMP_STABLE_SPAN_C 0.25f
#define BMI088_GYRO_BIAS_CALIBRATION_S 3.0f
#define BMI088_YAW_STILL_CONFIRM_S 0.2f
#define BMI088_YAW_DEADBAND_MAX_RADPS 0.00436f
#define BMI088_YAW_STILL_FILTER_S 0.03f

float bmi088_gyro[3];
float bmi088_accel[3];
float bmi088_temperature;
float bmi088_gyro_bias[3];
float bmi088_yaw_deadband_radps;
static float bmi088_yaw;
static float bmi088_yaw_total;
static uint32_t bmi088_last_sample_cycles;
static float bmi088_gyro_bias_sum[3];
static float bmi088_gyro_z_mean;
static float bmi088_gyro_z_m2;
static float bmi088_calibration_s;
static uint32_t bmi088_gyro_bias_samples;
static float bmi088_temp_min_c;
static float bmi088_temp_max_c;
static float bmi088_temp_stable_s;
static float bmi088_still_s;
static float bmi088_yaw_rate_mean_radps;
uint8_t bmi088_initialized;
uint8_t bmi088_bias_calibrated;

static void bmi088_reset_bias_window(void)
{
    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        bmi088_gyro_bias_sum[axis] = 0.0f;
    }
    bmi088_gyro_z_mean = 0.0f;
    bmi088_gyro_z_m2 = 0.0f;
    bmi088_calibration_s = 0.0f;
    bmi088_gyro_bias_samples = 0U;
}

static void bmi088_calibrate_bias(float dt, float gyro_norm, uint8_t accel_stable)
{
    float z_delta;

    if (bmi088_temp_stable_s == 0.0f)
    {
        bmi088_temp_min_c = bmi088_temperature;
        bmi088_temp_max_c = bmi088_temperature;
    }
    bmi088_temp_min_c = fminf(bmi088_temp_min_c, bmi088_temperature);
    bmi088_temp_max_c = fmaxf(bmi088_temp_max_c, bmi088_temperature);
    if (!isfinite(bmi088_temperature) ||
        bmi088_temp_max_c - bmi088_temp_min_c > BMI088_TEMP_STABLE_SPAN_C)
    {
        bmi088_temp_stable_s = 0.0f;
        bmi088_reset_bias_window();
        return;
    }
    if (bmi088_temp_stable_s < BMI088_TEMP_STABLE_S)
    {
        bmi088_temp_stable_s += dt;
        return;
    }
    if (!accel_stable || !(gyro_norm < BMI088_GYRO_CAL_MAX_RADPS))
    {
        bmi088_reset_bias_window();
        return;
    }

    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        bmi088_gyro_bias_sum[axis] += bmi088_gyro[axis];
    }
    bmi088_gyro_bias_samples++;
    bmi088_calibration_s += dt;
    /* 在线估计 Z 轴方差，用于设置航向积分死区。 */
    z_delta = bmi088_gyro[2] - bmi088_gyro_z_mean;
    bmi088_gyro_z_mean += z_delta / (float)bmi088_gyro_bias_samples;
    bmi088_gyro_z_m2 += z_delta * (bmi088_gyro[2] - bmi088_gyro_z_mean);

    if (bmi088_calibration_s >= BMI088_GYRO_BIAS_CALIBRATION_S)
    {
        const float sigma = sqrtf(fmaxf(0.0f, bmi088_gyro_z_m2 /
                                      (float)bmi088_gyro_bias_samples));
        for (uint8_t axis = 0U; axis < 3U; axis++)
        {
            bmi088_gyro_bias[axis] = bmi088_gyro_bias_sum[axis] /
                                    (float)bmi088_gyro_bias_samples;
        }
        bmi088_yaw_deadband_radps = fminf(BMI088_YAW_DEADBAND_MAX_RADPS,
                                         fmaxf(BMI088_GYRO_2000_SEN, 3.0f * sigma));
        bmi088_bias_calibrated = 1U;
    }
}

uint8_t bmi088_imu_init(void)
{
    uint8_t status = BMI088_init();

    if (status != BMI088_NO_ERROR)
    {
        bmi088_initialized = 0U;
        return status;
    }

    bmi088_gyro_bias[0] = 0.0f;
    bmi088_gyro_bias[1] = 0.0f;
    bmi088_gyro_bias[2] = 0.0f;
    bmi088_reset_bias_window();
    bmi088_temp_stable_s = 0.0f;
    bmi088_still_s = 0.0f;
    bmi088_yaw_rate_mean_radps = 0.0f;
    bmi088_yaw_deadband_radps = 0.0f;
    bmi088_bias_calibrated = 0U;
    bmi088_yaw = 0.0f;
    bmi088_yaw_total = 0.0f;
    bmi088_last_sample_cycles = DWT->CYCCNT;
    IMU_QuaternionEKF_Init(10.0f, 0.001f, 10000000.0f, 1.0f, 0.0f);
    bmi088_initialized = 1U;
    return BMI088_NO_ERROR;
}

void bmi088_imu_update(void)
{
    float corrected_gyro[3];
    float accel_norm;
    float dt;
    uint32_t sample_cycles;
    uint8_t accel_stable;

    if (bmi088_initialized == 0U)
    {
        return;
    }

    BMI088_read(bmi088_gyro, bmi088_accel, &bmi088_temperature);
    sample_cycles = DWT->CYCCNT;
    dt = (float)(uint32_t)(sample_cycles - bmi088_last_sample_cycles) / (float)SystemCoreClock;
    bmi088_last_sample_cycles = sample_cycles;
    if (!(dt > 0.0f && dt <= 0.020f))
    {
        bmi088_reset_bias_window();
        bmi088_temp_stable_s = 0.0f;
        bmi088_still_s = 0.0f;
        bmi088_yaw_rate_mean_radps = 0.0f;
        return;
    }
    accel_norm = sqrtf(bmi088_accel[0] * bmi088_accel[0] +
                       bmi088_accel[1] * bmi088_accel[1] +
                       bmi088_accel[2] * bmi088_accel[2]);
    accel_stable = (uint8_t)(accel_norm > BMI088_ACCEL_STATIONARY_MIN_MPS2 &&
                              accel_norm < BMI088_ACCEL_STATIONARY_MAX_MPS2);

    if (bmi088_bias_calibrated == 0U)
    {
        const float gyro_norm = sqrtf(bmi088_gyro[0] * bmi088_gyro[0] +
                                      bmi088_gyro[1] * bmi088_gyro[1] +
                                      bmi088_gyro[2] * bmi088_gyro[2]);
        bmi088_calibrate_bias(dt, gyro_norm, accel_stable);
    }
    for (uint8_t axis = 0U; axis < 3U; axis++)
    {
        corrected_gyro[axis] = bmi088_gyro[axis] - bmi088_gyro_bias[axis];
    }

    IMU_QuaternionEKF_Update(corrected_gyro[0], corrected_gyro[1], corrected_gyro[2],
                             bmi088_accel[0], bmi088_accel[1], bmi088_accel[2], dt);

    {
        /* 航向由去零偏后的角速度积分，重力校正只用于倾角。 */
        float yaw_rate_radps = QEKF_INS.Gyro[2];
        /* 用有符号均值判断静止，避免单个噪声尖峰重置计时。 */
        bmi088_yaw_rate_mean_radps += dt / (BMI088_YAW_STILL_FILTER_S + dt) *
                                     (yaw_rate_radps - bmi088_yaw_rate_mean_radps);
        if (bmi088_bias_calibrated && accel_stable &&
            fabsf(corrected_gyro[0]) <= BMI088_GYRO_CAL_MAX_RADPS &&
            fabsf(corrected_gyro[1]) <= BMI088_GYRO_CAL_MAX_RADPS &&
            fabsf(bmi088_yaw_rate_mean_radps) <= bmi088_yaw_deadband_radps)
        {
            bmi088_still_s = fminf(bmi088_still_s + dt, BMI088_YAW_STILL_CONFIRM_S);
            if (bmi088_still_s >= BMI088_YAW_STILL_CONFIRM_S)
            {
                yaw_rate_radps = 0.0f;
            }
        }
        else
        {
            bmi088_still_s = 0.0f;
        }
        const float yaw_step_rad = yaw_rate_radps * dt;
        bmi088_yaw += yaw_step_rad;
        bmi088_yaw_total += yaw_step_rad;
        if (bmi088_yaw > BMI088_IMU_PI)
        {
            bmi088_yaw -= 2.0f * BMI088_IMU_PI;
        }
        else if (bmi088_yaw < -BMI088_IMU_PI)
        {
            bmi088_yaw += 2.0f * BMI088_IMU_PI;
        }

        hwt906_publish_ins(bmi088_yaw, bmi088_yaw_total,
                           -QEKF_INS.Pitch * BMI088_IMU_DEG_TO_RAD,
                           QEKF_INS.Roll * BMI088_IMU_DEG_TO_RAD,
                           QEKF_INS.Gyro[1], -QEKF_INS.Gyro[0], yaw_rate_radps,
                           -bmi088_accel[1], -bmi088_accel[0], bmi088_accel[2]);
        imu_interface_publish(IMU_SOURCE_BMI088,
                              bmi088_yaw, bmi088_yaw_total,
                              -QEKF_INS.Pitch * BMI088_IMU_DEG_TO_RAD,
                              QEKF_INS.Roll * BMI088_IMU_DEG_TO_RAD,
                              QEKF_INS.Gyro[1], -QEKF_INS.Gyro[0], yaw_rate_radps,
                              -bmi088_accel[1], -bmi088_accel[0], bmi088_accel[2], 1U);
    }
}
