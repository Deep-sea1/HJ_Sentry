//
// Created by star on 2026/4/28.
//

#include "External_IMU.h"

#include <math.h>
#include <stdbool.h>

EXTERNAL_IMU External_IMU;

static IMU_UART_PACK rx_imu_pack;
static EXTERNAL_IMU imu_data_cache;
static uint8_t imu_data_valid = false;
static volatile uint32_t gyro_update_sequence = 0;


void Unpack_IMU_Data(const uint8_t *imu_data)
{
    int16_t yaw_raw = (int16_t)(imu_data[0] << 8 |imu_data[1]);
    int16_t pitch_raw = (int16_t)(imu_data[2] << 8 | imu_data[3]);
    int16_t roll_raw = (int16_t)(imu_data[4] << 8 | imu_data[5]);

    float yaw_temp = (float)yaw_raw / 1000.0f;
    float pitch_temp = (float)pitch_raw / 1000.0f;
    float roll_temp = (float)roll_raw / 1000.0f;

    if (yaw_temp > -M_PI && yaw_temp < M_PI) {
        External_IMU.yaw = yaw_temp;
    }
    if (pitch_temp > -M_PI_2 && pitch_temp < M_PI_2) {
        External_IMU.pitch = pitch_temp;
    }
    if (roll_temp > -M_PI && roll_temp < M_PI) {
        External_IMU.roll = roll_temp;
    }
}

void Unpack_quat_Data(const uint8_t *imu_data)
{
    int16_t q0_raw = (int16_t)(imu_data[0] << 8 | imu_data[1]);
    int16_t q1_raw = (int16_t)(imu_data[2] << 8 | imu_data[3]);
    int16_t q2_raw = (int16_t)(imu_data[4] << 8 | imu_data[5]);
    int16_t q3_raw = (int16_t)(imu_data[6] << 8 | imu_data[7]);

    External_IMU.q0 = (float)q0_raw / 10000.0f;
    External_IMU.q1 = (float)q1_raw / 10000.0f;
    External_IMU.q2 = (float)q2_raw / 10000.0f;
    External_IMU.q3 = (float)q3_raw / 10000.0f;
}

void Unpack_GYRO_Data(const uint8_t *imu_data)
{
    int16_t gyrox_raw = (int16_t)(imu_data[0] << 8 | imu_data[1]);
    int16_t gyroy_raw = (int16_t)(imu_data[2] << 8 | imu_data[3]);
    int16_t gyroz_raw = (int16_t)(imu_data[4] << 8 | imu_data[5]);

    External_IMU.gyro.x = (float)gyrox_raw / 100.0f;
    External_IMU.gyro.y = (float)gyroy_raw / 100.0f;
    External_IMU.gyro.z = (float)gyroz_raw / 100.0f;
    gyro_update_sequence++;
}

uint32_t External_IMU_GetGyroUpdateSequence(void)
{
    return gyro_update_sequence;
}

void External_IMU_CalculateAngularAccel(const float gyro[3], float previous_gyro[3],
                                        float delta_time, float angular_accel[3])
{
    for (uint8_t i = 0; i < 3; i++)
    {
        if (delta_time > 0.0f)
        {
            angular_accel[i] = (gyro[i] - previous_gyro[i]) / delta_time;
        }
        else
        {
            angular_accel[i] = 0.0f;
        }

        previous_gyro[i] = gyro[i];
    }
}

uint8_t IMU_UART_ParseData(uint8_t *buffer, uint16_t len)
{
    if (!buffer || len < IMU_FRAME_SIZE) return false;

    uint8_t found = false;
    uint16_t i = 0;

    while (i <= len - IMU_FRAME_SIZE) {
        if (buffer[i] == IMU_FRAME_HEADER &&
            buffer[i + IMU_FRAME_SIZE - 1] == IMU_FRAME_FOOTER) {

            memcpy(&rx_imu_pack, &buffer[i], sizeof(IMU_UART_PACK));

            imu_data_cache.gyro.x = rx_imu_pack.gyro.x;
            imu_data_cache.gyro.y = rx_imu_pack.gyro.y;
            imu_data_cache.gyro.z = rx_imu_pack.gyro.z;
            imu_data_cache.q0 = rx_imu_pack.q0;
            imu_data_cache.q1 = rx_imu_pack.q1;
            imu_data_cache.q2 = rx_imu_pack.q2;
            imu_data_cache.q3 = rx_imu_pack.q3;
            imu_data_valid = true;

            found = true;

            i += IMU_FRAME_SIZE;
            } else {
                i++;
            }
    }

    return found;
}


uint8_t IMU_UART_GetData(void)
{
    if (imu_data_valid)
    {
        External_IMU.gyro.x = imu_data_cache.gyro.x;
        External_IMU.gyro.y = imu_data_cache.gyro.y;
        External_IMU.gyro.z = imu_data_cache.gyro.z;
        External_IMU.q0 = imu_data_cache.q0;
        External_IMU.q1 = imu_data_cache.q1;
        External_IMU.q2 = imu_data_cache.q2;
        External_IMU.q3 = imu_data_cache.q3;

        imu_data_valid = false;

        return true;
    }

    return false;
}

// ... existing code ...
