//
// Created by star on 2026/4/28.
//

#ifndef EXTERNAL_IMU_H
#define EXTERNAL_IMU_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define IMU_FRAME_HEADER            0xAA
#define IMU_FRAME_FOOTER            0x55
#define IMU_FRAME_SIZE              sizeof(IMU_UART_PACK)
#define IMU_RX_BUFFER_SIZE          256
#define EXTERNAL_IMU_TIMEOUT_MS     100U

typedef struct axis_3f_def
{
    float x;
    float y;
    float z;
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
    IMU_CAN_ID      = 0x305,
    INS_Q_CAN_ID    = 0x304,
    INS_GYRO_CAN_ID = 0x303,
} EXTERNAL_IMU_CANID;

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
    uint32_t quat_tick;
    uint32_t gyro_tick;
    uint8_t quat_valid;
    uint8_t gyro_valid;
} EXTERNAL_IMU;

extern EXTERNAL_IMU External_IMU;

bool External_IMU_ReceiveCanFrame(uint16_t std_id, const uint8_t *imu_data, uint8_t dlc);
bool External_IMU_GetSnapshot(EXTERNAL_IMU *snapshot);
bool External_IMU_IsReady(void);
void Unpack_IMU_Data(const uint8_t *imu_data);
void Unpack_quat_Data(const uint8_t *imu_data);
void Unpack_GYRO_Data(const uint8_t *imu_data);
uint8_t IMU_UART_ParseData(uint8_t *buffer, uint16_t len);
uint8_t IMU_UART_GetData(void);

#endif // EXTERNAL_IMU_H
