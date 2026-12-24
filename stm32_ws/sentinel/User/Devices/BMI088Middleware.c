/**
  * @file       BMI088Middleware.c
  * @brief      BMI088 SPI2 字节传输和片选控制。
  * @note       传感器片选空闲时保持高电平。
  */
#include "BMI088Middleware.h"
#include "FreeRTOS.h"
#include "task.h"

extern SPI_HandleTypeDef hspi2;

void BMI088_GPIO_init(void)
{
}

void BMI088_com_init(void)
{
}

void BMI088_delay_ms(uint16_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void BMI088_delay_us(uint16_t us)
{
    uint32_t start;
    uint32_t cycles;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    start = DWT->CYCCNT;
    cycles = (SystemCoreClock / 1000000U) * (uint32_t)us;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}

void BMI088_ACCEL_NS_L(void)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET);
}

void BMI088_ACCEL_NS_H(void)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
}

void BMI088_GYRO_NS_L(void)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_RESET);
}

void BMI088_GYRO_NS_H(void)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
}

uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data = 0U;

    (void)HAL_SPI_TransmitReceive(&hspi2, &txdata, &rx_data, 1U, 10U);
    return rx_data;
}
