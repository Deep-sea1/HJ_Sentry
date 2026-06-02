#ifndef INS_BMI088_H
#define INS_BMI088_H

#include "bmi088_driver.h"

/* ================================ 宏定义 ================================ */
/* BMI088 SPI DMA 读帧长度 */
#define SPI_DMA_GYRO_LENGHT       8
#define SPI_DMA_ACCEL_LENGHT      9
#define SPI_DMA_ACCEL_TEMP_LENGHT 4

/* BMI088 数据更新状态位：DR -> SPI -> UPDATE -> NOTIFY */
#define IMU_DR_SHFITS             0
#define IMU_SPI_SHFITS            1
#define IMU_UPDATE_SHFITS         2
#define IMU_NOTIFY_SHFITS         3

/* DMA 接收缓冲区内有效数据起始偏移 */
#define BMI088_GYRO_RX_BUF_DATA_OFFSET  1
#define BMI088_ACCEL_RX_BUF_DATA_OFFSET 2

/* BMI088 恒温控制 PID 参数 */
#define TEMPERATURE_PID_KP              1600.0f
#define TEMPERATURE_PID_KI              0.2f
#define TEMPERATURE_PID_KD              0.0f

/* 恒温控制输出限幅 */
#define TEMPERATURE_PID_MAX_OUT         4500.0f
#define TEMPERATURE_PID_MAX_IOUT        4400.0f

/* BMI088 加热 PWM 上限 */
#define MPU6500_TEMP_PWM_MAX            5000

/* ================================ 初始化接口 ============================== */
/** @brief 阻塞初始化 BMI088，直到传感器返回成功 */
void ins_bmi088_init_sensor(void);

/** @brief 读取一帧 BMI088 原始数据，用于 INS 首次初始化 */
void ins_bmi088_read_once(void);

/** @brief 初始化 BMI088 温控 PID、SPI 速率和 DMA 首帧配置 */
void ins_bmi088_start_dma(void);

/** @brief 等待 DMA 完成后由软件中断发出的任务通知 */
void ins_bmi088_wait_update(void);

/** @brief 解析 DMA 结果并更新 BMI088 原始数据缓存 */
void ins_bmi088_handle_dma_result(void);

/** @brief 获取当前 BMI088 原始数据缓存 */
const bmi088_real_data_t *ins_bmi088_get_data(void);

#endif
