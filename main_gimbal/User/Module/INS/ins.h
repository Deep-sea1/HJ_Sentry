#ifndef MAIN_GIMBAL_INS_H
#define MAIN_GIMBAL_INS_H

#include "struct_typedef.h"

/* ================================ 宏定义 ================================ */
/* SPI DMA 传输长度 */
#define SPI_DMA_GYRO_LENGHT       8
#define SPI_DMA_ACCEL_LENGHT      9
#define SPI_DMA_ACCEL_TEMP_LENGHT 4

/* IMU 数据更新标志位 */
#define IMU_DR_SHFITS             0
#define IMU_SPI_SHFITS            1
#define IMU_UPDATE_SHFITS         2
#define IMU_NOTIFY_SHFITS         3

/* BMI088 DMA 接收缓冲区数据偏移 */
#define BMI088_GYRO_RX_BUF_DATA_OFFSET  1
#define BMI088_ACCEL_RX_BUF_DATA_OFFSET 2

/* IST8310 数据在 DMA 缓冲区中的偏移 */
#define IST8310_RX_BUF_DATA_OFFSET      16

/* 温控 PID 参数 */
#define TEMPERATURE_PID_KP              1600.0f
#define TEMPERATURE_PID_KI              0.2f
#define TEMPERATURE_PID_KD              0.0f

/* 温控 PID 输出限制 */
#define TEMPERATURE_PID_MAX_OUT         4500.0f
#define TEMPERATURE_PID_MAX_IOUT        4400.0f

/* IMU 加热 PWM 上限 */
#define MPU6500_TEMP_PWM_MAX            5000

/* 任务启动前的初始化延时 */
#define INS_TASK_INIT_TIME              7

/* ================================ 类型定义 ================================ */
typedef struct
{
    fp32 yaw;
    fp32 pitch;
    fp32 roll;
} Eulr_t;

/* ================================ 接口声明 ================================ */
extern void ins_init(void);
extern void ins_wait_update(void);
extern void ins_update(void);
extern void ins_publish(void);
extern void ins_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);
extern void ins_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);


#endif //MAIN_GIMBAL_INS_H