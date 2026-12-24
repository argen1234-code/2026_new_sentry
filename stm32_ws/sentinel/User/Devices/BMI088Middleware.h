/**
  * @file       BMI088Middleware.h
  * @brief      BMI088 SPI 与片选接口。
  * @note       SPI2 连接加速度计和陀螺仪，片选分别使用 PC0 与 PC3。
  */
#ifndef BMI088_MIDDLEWARE_H
#define BMI088_MIDDLEWARE_H

#include "main.h"

void BMI088_GPIO_init(void);
void BMI088_com_init(void);
void BMI088_delay_ms(uint16_t ms);
void BMI088_delay_us(uint16_t us);
void BMI088_ACCEL_NS_L(void);
void BMI088_ACCEL_NS_H(void);
void BMI088_GYRO_NS_L(void);
void BMI088_GYRO_NS_H(void);
uint8_t BMI088_read_write_byte(uint8_t txdata);

#endif
