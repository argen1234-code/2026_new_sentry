/**
  * @file       bmi088_imu.h
  * @brief      BMI088 六轴采样与姿态解算任务接口。
  * @note       采样结果通过既有 HWT IMU 数据接口发布，保持控制层接口不变。
  */
#ifndef BMI088_IMU_H
#define BMI088_IMU_H

#include "struct_typedef.h"
#include "BMI088driver.h"

extern float bmi088_gyro[3];
extern float bmi088_accel[3];
extern float bmi088_temperature;
extern float bmi088_gyro_bias[3];
extern float bmi088_yaw_deadband_radps;
extern uint8_t bmi088_initialized;
extern uint8_t bmi088_bias_calibrated;

uint8_t bmi088_imu_init(void);
void bmi088_imu_update(void);

#endif
