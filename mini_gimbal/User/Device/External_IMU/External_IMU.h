//
// Created by star on 2026/4/28.
//

#ifndef EXTERNAL_IMU_H
#define EXTERNAL_IMU_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define IMU_FRAME_HEADER    0xAA
#define IMU_FRAME_FOOTER    0x55
#define IMU_FRAME_SIZE      sizeof(IMU_UART_PACK)
#define IMU_RX_BUFFER_SIZE  256

typedef struct axis_3f_def {
    float x, y, z;
} axis_3f_t;

typedef struct
{
    uint8_t header;
    axis_3f_t gyro;
    float q0;
    float q1;
    float q2;
    float q3;
    uint8_t footer;
} __attribute__((packed)) IMU_UART_PACK;

typedef enum
{
    IMU_CAN_ID   = 0x305,
    INS_Q_CAN_ID = 0x304,
    INS_GYRO_CAN_ID = 0x303,
}EXTERNAL_IMU_CANID;

typedef struct
{
    axis_3f_t gyro;
    float yaw;
    float pitch;
    float roll;
    float q0;
    float q1;
    float q2;
    float q3;
}EXTERNAL_IMU;

extern EXTERNAL_IMU External_IMU;

void Unpack_IMU_Data(const uint8_t *imu_data);
void Unpack_quat_Data(const uint8_t *imu_data);
void Unpack_GYRO_Data(const uint8_t *imu_data);
uint8_t IMU_UART_ParseData(uint8_t *buffer, uint16_t len);
uint8_t IMU_UART_GetData(void);
uint32_t External_IMU_GetGyroUpdateSequence(void);
void External_IMU_CalculateAngularAccel(const float gyro[3], float previous_gyro[3],
                                        float delta_time, float angular_accel[3]);

#endif //EXTERNAL_IMU_H
