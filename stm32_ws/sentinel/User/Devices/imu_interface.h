#ifndef IMU_INTERFACE_H
#define IMU_INTERFACE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_SOURCE_HWT906 0U
#define IMU_SOURCE_BMI088 1U

#ifndef IMU_DATA_SOURCE
#define IMU_DATA_SOURCE IMU_SOURCE_BMI088
#endif

typedef struct
{
    float angle_rad[3];
    float yaw_total_rad;
    float gyro_radps[3];
    float accel_mps2[3];
    uint8_t ready;
    uint32_t update_count;
} imu_data_t;

extern imu_data_t imu_data;

void imu_interface_publish(uint8_t source,
                           float yaw_rad, float yaw_total_rad,
                           float pitch_rad, float roll_rad,
                           float gyro_x_radps, float gyro_y_radps, float gyro_z_radps,
                           float accel_x_mps2, float accel_y_mps2, float accel_z_mps2,
                           uint8_t ready);
const imu_data_t *imu_get_data(void);
const float *imu_get_angle_point(void);
const float *imu_get_gyro_point(void);
const float *imu_get_accel_point(void);

#ifdef __cplusplus
}
#endif

#endif
