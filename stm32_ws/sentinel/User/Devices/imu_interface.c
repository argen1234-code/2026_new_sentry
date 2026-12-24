#include "imu_interface.h"

imu_data_t imu_data;

static float imu_gimbal_angle[3];

void imu_interface_publish(uint8_t source,
                           float yaw_rad, float yaw_total_rad,
                           float pitch_rad, float roll_rad,
                           float gyro_x_radps, float gyro_y_radps, float gyro_z_radps,
                           float accel_x_mps2, float accel_y_mps2, float accel_z_mps2,
                           uint8_t ready)
{
    if (source != IMU_DATA_SOURCE)
    {
        return;
    }

    imu_data.angle_rad[0] = roll_rad;
    imu_data.angle_rad[1] = pitch_rad;
    imu_data.angle_rad[2] = yaw_rad;
    imu_data.yaw_total_rad = yaw_total_rad;
    imu_data.gyro_radps[0] = gyro_x_radps;
    imu_data.gyro_radps[1] = gyro_y_radps;
    imu_data.gyro_radps[2] = gyro_z_radps;
    imu_data.accel_mps2[0] = accel_x_mps2;
    imu_data.accel_mps2[1] = accel_y_mps2;
    imu_data.accel_mps2[2] = accel_z_mps2;
    imu_data.ready = ready;
    imu_data.update_count++;

    imu_gimbal_angle[0] = yaw_total_rad;
    imu_gimbal_angle[1] = pitch_rad;
    imu_gimbal_angle[2] = roll_rad;
}

const imu_data_t *imu_get_data(void)
{
    return &imu_data;
}

const float *imu_get_angle_point(void)
{
    return imu_gimbal_angle;
}

const float *imu_get_gyro_point(void)
{
    return imu_data.gyro_radps;
}

const float *imu_get_accel_point(void)
{
    return imu_data.accel_mps2;
}
