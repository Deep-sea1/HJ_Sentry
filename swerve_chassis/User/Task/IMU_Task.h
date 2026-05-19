#ifndef _ATTI_H_
#define _ATTI_H_

#include "Struct_Typedef.h"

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
/* IMU 主任务：完成 BMI088 初始化、姿态解算与数据更新 */
extern uint8_t imu_done_flag;                         // 首帧 AHRS 解算完成标志，底盘自动模式据此判断 IMU 是否可用
extern void IMU_Task(void const *pvParameters);

/* 陀螺仪标定接口：输出比例与零漂标定结果 */
extern void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);

/* 写入陀螺仪标定结果：同步比例与零漂参数 */
extern void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);

/* 获取当前四元数解算结果 */
extern const fp32 *get_INS_quat_point(void);

/* 获取当前欧拉角解算结果，顺序为 yaw、pitch、roll，单位为 rad */
extern const fp32 *get_INS_angle_point(void);

/* 获取当前陀螺仪角速度，顺序为 x、y、z，单位为 rad/s */
extern const fp32 *get_gyro_data_point(void);

/* 获取当前加速度数据，顺序为 x、y、z，单位为 m/s2 */
extern const fp32 *get_accel_data_point(void);

#endif
