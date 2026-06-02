#include "main.h"
#include "ahrs.h"
#include "detect_task.h"
#include "ins.h"
#include "ins_bmi088.h"

/* ================================ 宏定义 ================================ */
/* BMI088 安装坐标系到车体坐标系的旋转矩阵 */
#define BMI088_BOARD_INSTALL_SPIN_MATRIX \
    {0.0f, 1.0f, 0.0f},                  \
    {-1.0f, 0.0f, 0.0f},                 \
    {0.0f, 0.0f, 1.0f}

/* ================================ 内部函数声明 ============================ */
static void ins_init_runtime(void);
static void ins_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const bmi088_real_data_t *bmi088);
static void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count);
static void ins_update_accel_filter(void);
static void ins_update_attitude(void);
static void ins_publish_state(void);

/* ================================ 坐标标定 =============================== */
fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 gyro_offset[3];
fp32 gyro_cali_offset[3];

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_offset[3];
fp32 accel_cali_offset[3];

/* ================================ AHRS 状态 ============================== */
uint8_t imu_done_flag = 0;
Eulr_t Eulr;

fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};

static const float timing_time = 0.001f;

/* ================================ 加速度滤波 ============================= */
static fp32 accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32 fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

/**
 * @brief  将 BMI088 原始数据转换到 INS 坐标系
 * @note   陀螺仪叠加零漂补偿；加速度只做安装矩阵转换和偏置补偿。
 */
static void ins_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const bmi088_real_data_t *bmi088)
{
    (void)mag;

    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] =
            bmi088->gyro[0] * gyro_scale_factor[i][0] +
            bmi088->gyro[1] * gyro_scale_factor[i][1] +
            bmi088->gyro[2] * gyro_scale_factor[i][2] +
            gyro_offset[i];
        accel[i] =
            bmi088->accel[0] * accel_scale_factor[i][0] +
            bmi088->accel[1] * accel_scale_factor[i][1] +
            bmi088->accel[2] * accel_scale_factor[i][2] +
            accel_offset[i];
    }
}

/** @brief 根据静止状态下的角速度积分估计陀螺仪零漂 */
static void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count)
{
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
    {
        return;
    }

    gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
    gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
    gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
    (*offset_time_count)++;
}

/** @brief 陀螺仪零漂标定迭代接口 */
void ins_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
    if (*time_count == 0)
    {
        gyro_offset[0] = gyro_cali_offset[0];
        gyro_offset[1] = gyro_cali_offset[1];
        gyro_offset[2] = gyro_cali_offset[2];
    }

    gyro_offset_calc(gyro_offset, INS_gyro, time_count);

    cali_offset[0] = gyro_offset[0];
    cali_offset[1] = gyro_offset[1];
    cali_offset[2] = gyro_offset[2];
    cali_scale[0] = 1.0f;
    cali_scale[1] = 1.0f;
    cali_scale[2] = 1.0f;
}

/** @brief 写入陀螺仪零漂标定结果 */
void ins_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3])
{
    (void)cali_scale;

    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

/** @brief 兼容旧校准接口：陀螺仪零漂标定迭代接口 */
void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
    ins_cali_gyro(cali_scale, cali_offset, time_count);
}

/** @brief 兼容旧校准接口：写入陀螺仪零漂标定结果 */
void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3])
{
    ins_set_cali_gyro(cali_scale, cali_offset);
}

/** @brief 初始化 INS 运行期状态 */
static void ins_init_runtime(void)
{
    ins_bmi088_read_once();
    const bmi088_real_data_t *bmi088 = ins_bmi088_get_data();
    ins_cali_slove(INS_gyro, INS_accel, INS_mag, bmi088);

    AHRS_init(INS_quat, INS_accel, INS_mag);
    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    ins_bmi088_start_dma();
}

/** @brief 对加速度数据执行三阶低通滤波，降低 AHRS 输入噪声 */
static void ins_update_accel_filter(void)
{
    accel_fliter_1[0] = accel_fliter_2[0];
    accel_fliter_2[0] = accel_fliter_3[0];
    accel_fliter_3[0] =
        accel_fliter_2[0] * fliter_num[0] +
        accel_fliter_1[0] * fliter_num[1] +
        INS_accel[0] * fliter_num[2];

    accel_fliter_1[1] = accel_fliter_2[1];
    accel_fliter_2[1] = accel_fliter_3[1];
    accel_fliter_3[1] =
        accel_fliter_2[1] * fliter_num[0] +
        accel_fliter_1[1] * fliter_num[1] +
        INS_accel[1] * fliter_num[2];

    accel_fliter_1[2] = accel_fliter_2[2];
    accel_fliter_2[2] = accel_fliter_3[2];
    accel_fliter_3[2] =
        accel_fliter_2[2] * fliter_num[0] +
        accel_fliter_1[2] * fliter_num[1] +
        INS_accel[2] * fliter_num[2];
}

/** @brief 更新 INS 姿态解算结果 */
static void ins_update_attitude(void)
{
    const bmi088_real_data_t *bmi088 = ins_bmi088_get_data();

    ins_cali_slove(INS_gyro, INS_accel, INS_mag, bmi088);
    ins_update_accel_filter();
    AHRS_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
    get_angle(INS_quat, &INS_angle[0], &INS_angle[1], &INS_angle[2]);
}

/** @brief 发布底盘本地 INS 状态 */
static void ins_publish_state(void)
{
    imu_done_flag = 1;
    Detect_Handle(DETECT_IMU);
}

/** @brief 获取当前四元数解算结果 */
const fp32 *get_ins_quat_point(void)
{
    return INS_quat;
}

/** @brief 获取当前欧拉角解算结果 */
const fp32 *get_ins_angle_point(void)
{
    return INS_angle;
}

/** @brief 兼容旧接口：获取当前四元数解算结果 */
const fp32 *get_INS_quat_point(void)
{
    return get_ins_quat_point();
}

/** @brief 兼容旧接口：获取当前欧拉角解算结果 */
const fp32 *get_INS_angle_point(void)
{
    return get_ins_angle_point();
}

/** @brief 获取当前陀螺仪角速度 */
const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}

/** @brief 获取当前加速度 */
const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}

/** @brief 初始化 INS 模块及其依赖的 BMI088 采样链路 */
void ins_init(void)
{
    ins_bmi088_init_sensor();
    ins_init_runtime();
}

/** @brief 等待 BMI088 DMA 采样完成通知 */
void ins_wait_update(void)
{
    ins_bmi088_wait_update();
}

/** @brief 处理一轮 BMI088 采样结果并更新姿态 */
void ins_update(void)
{
    ins_bmi088_handle_dma_result();
    ins_update_attitude();
}

/** @brief 发布当前 INS 姿态状态 */
void ins_publish(void)
{
    ins_publish_state();
}
