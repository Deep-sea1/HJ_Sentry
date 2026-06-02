#ifndef INS_H
#define INS_H

#include "struct_typedef.h"

/* ================================ 宏定义 ================================ */
/* 等待板级外设初始化稳定后再启动 INS，单位 ms */
#define INS_TASK_INIT_TIME              7

/* ================================ 类型定义 ================================ */
typedef struct
{
    fp32 yaw;
    fp32 pitch;
    fp32 roll;
} Eulr_t;

/* ================================ 初始化与调度 ============================ */
/** @brief 初始化 BMI088、AHRS 和滤波状态 */
extern void ins_init(void);

/** @brief 等待 BMI088 DMA 完成后产生的任务通知 */
extern void ins_wait_update(void);

/** @brief 处理最新 BMI088 采样结果并更新姿态解算 */
extern void ins_update(void);

/** @brief 发布当前 INS 本地状态并喂入在线检测 */
extern void ins_publish(void);

/* ================================ 标定接口 ================================ */
/** @brief 陀螺仪零漂标定迭代接口 */
extern void ins_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);

/** @brief 写入陀螺仪零漂标定结果 */
extern void ins_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);

/** @brief 兼容旧校准接口：陀螺仪零漂标定迭代接口 */
extern void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);

/** @brief 兼容旧校准接口：写入陀螺仪零漂标定结果 */
extern void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);

/* ================================ 数据访问 ================================ */
extern uint8_t imu_done_flag;                         // 首帧 AHRS 解算完成标志，底盘自动模式据此判断 IMU 是否可用

/** @brief 获取当前四元数解算结果 */
extern const fp32 *get_ins_quat_point(void);

/** @brief 获取当前欧拉角，顺序为 yaw、pitch、roll，单位 rad */
extern const fp32 *get_ins_angle_point(void);

/** @brief 兼容旧接口：获取当前四元数解算结果 */
extern const fp32 *get_INS_quat_point(void);

/** @brief 兼容旧接口：获取当前欧拉角，顺序为 yaw、pitch、roll，单位 rad */
extern const fp32 *get_INS_angle_point(void);

/** @brief 获取当前陀螺仪角速度，顺序为 x、y、z，单位 rad/s */
extern const fp32 *get_gyro_data_point(void);

/** @brief 获取当前加速度数据，顺序为 x、y、z，单位 m/s2 */
extern const fp32 *get_accel_data_point(void);

#endif
