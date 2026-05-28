#ifndef INS_H
#define INS_H

#include "struct_typedef.h"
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

/* 预留磁力计数据偏移，当前 main_gimbal 未启用磁力计链路 */
#define IST8310_RX_BUF_DATA_OFFSET      16

/* BMI088 恒温控制 PID 参数 */
#define TEMPERATURE_PID_KP              1600.0f
#define TEMPERATURE_PID_KI              0.2f
#define TEMPERATURE_PID_KD              0.0f

/* 恒温控制输出限幅 */
#define TEMPERATURE_PID_MAX_OUT         4500.0f
#define TEMPERATURE_PID_MAX_IOUT        4400.0f

/* BMI088 加热 PWM 上限 */
#define MPU6500_TEMP_PWM_MAX            5000

/* 等待板级外设初始化稳定后再启动 INS，单位 ms */
#define INS_TASK_INIT_TIME              7

/* ================================ 类型定义 ================================ */
typedef struct
{
    fp32 yaw;      // 偏航角 (rad)
    fp32 pitch;    // 俯仰角 (rad)
    fp32 roll;     // 横滚角 (rad)
} Eulr_t;

/* ================================ 初始化与调度 ============================ */
/** @brief 初始化 BMI088、AHRS、滤波状态和 CAN 发布实例 */
extern void ins_init(void);

/** @brief 等待 BMI088 DMA 完成后产生的任务通知 */
extern void ins_wait_update(void);

/** @brief 处理最新 BMI088 采样结果并更新姿态解算 */
extern void ins_update(void);

/** @brief 发布当前姿态角并喂入在线检测 */
extern void ins_publish(void);

/* ================================ INS 内部流程 ============================ */
/**
 * @brief  初始化 INS 运行期状态
 * @note   首帧 BMI088 数据用于初始化 AHRS 四元数和加速度滤波器历史值。
 */
extern void ins_init_runtime(void);

/**
 * @brief  将 BMI088 原始数据转换到 INS 坐标系
 * @note   陀螺仪叠加零漂补偿；加速度只做安装矩阵转换和偏置补偿。
 */
extern void ins_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const bmi088_real_data_t *bmi088);

/** @brief 对加速度数据执行三阶低通滤波，降低 AHRS 输入噪声 */
extern void ins_update_accel_filter(void);

/**
 * @brief  更新 INS 姿态解算结果
 * @note   数据流为 BMI088 原始值 -> 坐标变换和零漂补偿 -> AHRS -> 欧拉角。
 */
extern void ins_update_attitude(void);

/** @brief 通过 CAN 发布 yaw 角，并喂入 IMU 在线检测 */
extern void ins_publish_state(void);

/* ================================ 标定接口 ================================ */
/** @brief 根据静止状态下的角速度积分估计陀螺仪零漂 */
extern void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count);

/** @brief 陀螺仪零漂标定迭代接口 */
extern void ins_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);

/** @brief 写入陀螺仪零漂标定结果 */
extern void ins_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);

/* ================================ 数据访问 ================================ */
/** @brief 获取当前四元数解算结果 */
extern const fp32 *get_ins_quat_point(void);

/** @brief 获取当前欧拉角，顺序为 yaw、pitch、roll，单位 rad */
extern const fp32 *get_ins_angle_point(void);

/** @brief 获取当前陀螺仪角速度，顺序为 x、y、z，单位 rad/s */
extern const fp32 *get_gyro_data_point(void);

/** @brief 获取当前加速度，顺序为 x、y、z */
extern const fp32 *get_accel_data_point(void);

#endif
