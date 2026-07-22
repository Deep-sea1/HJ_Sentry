//
// Created by star on 2026/4/28.
//

#include "external_imu.h"

#include "FreeRTOS.h"
#include <math.h>

EXTERNAL_IMU External_IMU;

static IMU_UART_PACK rx_imu_pack;
static EXTERNAL_IMU imu_data_cache;
static uint8_t imu_data_valid = false;

static int16_t external_imu_unpack_i16_be(const uint8_t *data)
{
    return (int16_t)((data[0] << 8) | data[1]);
}

static bool external_imu_quat_valid(float q0, float q1, float q2, float q3)
{
    float norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;

    return isfinite(q0) && isfinite(q1) && isfinite(q2) && isfinite(q3) &&
           norm_sq > 0.25f && norm_sq < 2.25f;
}

static void external_imu_quat_store(float q0, float q1, float q2, float q3)
{
    float norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);

    External_IMU.q0 = q0 / norm;
    External_IMU.q1 = q1 / norm;
    External_IMU.q2 = q2 / norm;
    External_IMU.q3 = q3 / norm;
    External_IMU.quat_tick = HAL_GetTick();
    External_IMU.quat_valid = true;
}

void Unpack_IMU_Data(const uint8_t *imu_data)
{
    float yaw_temp = (float)external_imu_unpack_i16_be(&imu_data[0]) / 1000.0f;
    float pitch_temp = (float)external_imu_unpack_i16_be(&imu_data[2]) / 1000.0f;
    float roll_temp = (float)external_imu_unpack_i16_be(&imu_data[4]) / 1000.0f;

    if (yaw_temp > -M_PI && yaw_temp < M_PI)
    {
        External_IMU.yaw = yaw_temp;
    }
    if (pitch_temp > -M_PI_2 && pitch_temp < M_PI_2)
    {
        External_IMU.pitch = pitch_temp;
    }
    if (roll_temp > -M_PI && roll_temp < M_PI)
    {
        External_IMU.roll = roll_temp;
    }
}

void Unpack_quat_Data(const uint8_t *imu_data)
{
    float q0 = (float)external_imu_unpack_i16_be(&imu_data[0]) / 10000.0f;
    float q1 = (float)external_imu_unpack_i16_be(&imu_data[2]) / 10000.0f;
    float q2 = (float)external_imu_unpack_i16_be(&imu_data[4]) / 10000.0f;
    float q3 = (float)external_imu_unpack_i16_be(&imu_data[6]) / 10000.0f;

    if (external_imu_quat_valid(q0, q1, q2, q3))
    {
        external_imu_quat_store(q0, q1, q2, q3);
    }
}

void Unpack_GYRO_Data(const uint8_t *imu_data)
{
    float gyro_x = (float)external_imu_unpack_i16_be(&imu_data[0]) / 100.0f;
    float gyro_y = (float)external_imu_unpack_i16_be(&imu_data[2]) / 100.0f;
    float gyro_z = (float)external_imu_unpack_i16_be(&imu_data[4]) / 100.0f;

    if (isfinite(gyro_x) && isfinite(gyro_y) && isfinite(gyro_z))
    {
        External_IMU.gyro.x = gyro_x;
        External_IMU.gyro.y = gyro_y;
        External_IMU.gyro.z = gyro_z;
        External_IMU.gyro_tick = HAL_GetTick();
        External_IMU.gyro_valid = true;
    }
}

bool External_IMU_ReceiveCanFrame(uint16_t std_id, const uint8_t *imu_data, uint8_t dlc)
{
    if (imu_data == NULL)
    {
        return false;
    }

    switch (std_id)
    {
        case IMU_CAN_ID:
            if (dlc != 6U)
            {
                return false;
            }
            Unpack_IMU_Data(imu_data);
            return true;

        case INS_Q_CAN_ID:
            if (dlc != 8U)
            {
                return false;
            }
            Unpack_quat_Data(imu_data);
            return External_IMU.quat_valid;

        case INS_GYRO_CAN_ID:
            if (dlc != 6U)
            {
                return false;
            }
            Unpack_GYRO_Data(imu_data);
            return External_IMU.gyro_valid;

        default:
            return false;
    }
}

bool External_IMU_IsReady(void)
{
    uint32_t now = HAL_GetTick();

    return External_IMU.quat_valid && External_IMU.gyro_valid &&
           (now - External_IMU.quat_tick <= EXTERNAL_IMU_TIMEOUT_MS) &&
           (now - External_IMU.gyro_tick <= EXTERNAL_IMU_TIMEOUT_MS);
}

bool External_IMU_GetSnapshot(EXTERNAL_IMU *snapshot)
{
    if (snapshot == NULL || !External_IMU_IsReady())
    {
        return false;
    }

    portENTER_CRITICAL();
    memcpy(snapshot, &External_IMU, sizeof(*snapshot));
    portEXIT_CRITICAL();

    return true;
}

uint8_t IMU_UART_ParseData(uint8_t *buffer, uint16_t len)
{
    uint8_t found = false;
    uint16_t i = 0;

    if (buffer == NULL || len < IMU_FRAME_SIZE)
    {
        return false;
    }

    while (i <= len - IMU_FRAME_SIZE)
    {
        if (buffer[i] == IMU_FRAME_HEADER &&
            buffer[i + IMU_FRAME_SIZE - 1U] == IMU_FRAME_FOOTER)
        {
            memcpy(&rx_imu_pack, &buffer[i], sizeof(IMU_UART_PACK));
            imu_data_cache.gyro = rx_imu_pack.gyro;
            imu_data_cache.q0 = rx_imu_pack.q0;
            imu_data_cache.q1 = rx_imu_pack.q1;
            imu_data_cache.q2 = rx_imu_pack.q2;
            imu_data_cache.q3 = rx_imu_pack.q3;
            imu_data_valid = true;
            found = true;
            i += IMU_FRAME_SIZE;
        }
        else
        {
            i++;
        }
    }

    return found;
}

uint8_t IMU_UART_GetData(void)
{
    if (!imu_data_valid || !external_imu_quat_valid(
            imu_data_cache.q0, imu_data_cache.q1,
            imu_data_cache.q2, imu_data_cache.q3))
    {
        return false;
    }

    External_IMU.gyro = imu_data_cache.gyro;
    External_IMU.gyro_tick = HAL_GetTick();
    External_IMU.gyro_valid = true;
    external_imu_quat_store(
        imu_data_cache.q0, imu_data_cache.q1,
        imu_data_cache.q2, imu_data_cache.q3);
    imu_data_valid = false;

    return true;
}
