#include "main.h"
#include "ahrs.h"
#include "../../Service/Detect/detect.h"
#include "can_common.h"
#include "ins.h"
#include "ins_bmi088.h"

/* ================================ 宏定义 ================================ */
/* BMI088 安装坐标系到车体坐标系的旋转矩阵 */
#define BMI088_BOARD_INSTALL_SPIN_MATRIX \
    { 0.0f, 1.0f, 0.0f},                 \
    {-1.0f, 0.0f, 0.0f},                 \
    { 0.0f, 0.0f, 1.0f}

/* ================================ 内部全貌声明 ============================ */
static void ins_init_runtime(void);
static void ins_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const bmi088_real_data_t *bmi088);
static void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count);
static void ins_update_accel_filter(void);
static void ins_update_attitude(void);
static void ins_publish_state(void);
void ins_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count);
void ins_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3]);
void ins_init(void);
void ins_wait_update(void);
void ins_update(void);
void ins_publish(void);
const fp32 *get_ins_quat_point(void);
const fp32 *get_ins_angle_point(void);
const fp32 *get_gyro_data_point(void);
const fp32 *get_accel_data_point(void);

/* ================================ 坐标标定 =============================== */
fp32 gyro_scale_factor[3][3]  = {BMI088_BOARD_INSTALL_SPIN_MATRIX}; // 陀螺仪安装矩阵
fp32 gyro_offset[3]           = {0.0f, 0.0f, 0.0f};                 // 当前陀螺仪零漂补偿量
fp32 gyro_cali_offset[3]      = {0.0f, 0.0f, 0.0f};                 // 标定任务保存的陀螺仪零漂

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX}; // 加速度计安装矩阵
fp32 accel_offset[3]          = {0.0f, 0.0f, 0.0f};                 // 加速度计安装偏置
fp32 accel_cali_offset[3]     = {0.0f, 0.0f, 0.0f};                 // 预留加速度计标定偏置

/* ================================ AHRS 状态 ============================== */
Eulr_t Eulr;

fp32 INS_gyro[3]              = {0.0f, 0.0f, 0.0f};                 // 校准后的角速度，单位 rad/s
static fp32 INS_accel[3]      = {0.0f, 0.0f, 0.0f};                 // 校准后的加速度
static fp32 INS_mag[3]        = {0.0f, 0.0f, 0.0f};                 // 当前未启用磁力计，保留给 AHRS 接口
fp32 INS_quat[4]              = {0.0f, 0.0f, 0.0f, 0.0f};           // AHRS 四元数
fp32 INS_angle[3]             = {0.0f, 0.0f, 0.0f};                 // yaw、pitch、roll，单位 rad

static const float timing_time = 0.001f;                            // AHRS 固定解算周期，单位 s

/* ================================ 加速度滤波 ============================= */
static fp32 accel_fliter_1[3]  = {0.0f, 0.0f, 0.0f};                 // 三阶滤波历史值 t-2
static fp32 accel_fliter_2[3]  = {0.0f, 0.0f, 0.0f};                 // 三阶滤波历史值 t-1
static fp32 accel_fliter_3[3]  = {0.0f, 0.0f, 0.0f};                 // 三阶滤波当前输出
static const fp32 fliter_num[3] = {
    1.929454039488895f,
    -0.93178349823448126f,
    0.002329458745586203f,
};

/* ================================ CAN 发布 =============================== */
static can_init_config_t ins_can_config = {
    .can_handle    = &hcan2,
    .tx_id         = 0x001,
    .send_data_len = sizeof(float),
    .recv_data_len = sizeof(float),
};
static can_comm_instance_t *ins_can = NULL;

/**
 * @brief  将 BMI088 原始数据转换到 INS 坐标系
 * @note   陀螺仪叠加零漂补偿；加速度只做安装矩阵转换和偏置补偿。
 */
static void ins_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], const bmi088_real_data_t *bmi088)
{
    (void)mag;

    for (uint8_t i = 0; i < 3; i++)
    {
        /* 安装矩阵负责把 BMI088 芯片坐标系旋到车体坐标系，零漂在同一坐标系内叠加。 */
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
        return; // 标定接口可能由任务调度触发，空指针直接退出避免写坏全局零漂。
    }

    /* 小步长迭代逼近静止角速度的反向补偿值，避免一次标定把噪声写入零漂。 */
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
        /* 第一次进入标定时恢复上次保存值，避免重复标定从已经迭代过的临时值开始。 */
        gyro_offset[0] = gyro_cali_offset[0];
        gyro_offset[1] = gyro_cali_offset[1];
        gyro_offset[2] = gyro_cali_offset[2];
    }

    gyro_offset_calc(gyro_offset, INS_gyro, time_count);

    cali_offset[0] = gyro_offset[0];
    cali_offset[1] = gyro_offset[1];
    cali_offset[2] = gyro_offset[2];
    cali_scale[0] = 1.0f; // 当前只标定零漂，比例系数保持默认。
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

    /* 运行期零漂同步更新，标定结果无需等下次重启才生效。 */
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

/**
 * @brief  初始化 INS 运行期状态
 * @note   首帧 BMI088 数据用于初始化 AHRS 四元数和加速度滤波器历史值。
 */
static void ins_init_runtime(void)
{
    ins_can = can_comm_init(&ins_can_config);

    /* 先同步读取一帧，保证 AHRS 初始化和滤波历史值都有有效输入。 */
    ins_bmi088_read_once();
    const bmi088_real_data_t *bmi088 = ins_bmi088_get_data();
    ins_cali_slove(INS_gyro, INS_accel, INS_mag, bmi088);

    ahrs_init(INS_quat, INS_accel, INS_mag);

    /* 三阶滤波器历史值全部填入首帧，避免启动瞬间出现人为阶跃。 */
    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    ins_bmi088_start_dma();
}

/** @brief 对加速度数据执行三阶低通滤波，降低 AHRS 输入噪声 */
static void ins_update_accel_filter(void)
{
    /* 三轴使用同一组滤波系数，保持 AHRS 输入的轴间相位特性一致。 */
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

/**
 * @brief  更新 INS 姿态解算结果
 * @note   数据流为 BMI088 原始值 -> 坐标变换和零漂补偿 -> AHRS -> 欧拉角。
 */
static void ins_update_attitude(void)
{
    const bmi088_real_data_t *bmi088 = ins_bmi088_get_data();

    ins_cali_slove(INS_gyro, INS_accel, INS_mag, bmi088);
    ins_update_accel_filter();

    /* AHRS 输入角速度单位为 rad/s，欧拉角输出顺序为 yaw、pitch、roll。 */
    ahrs_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
    get_angle(INS_quat, &INS_angle[0], &INS_angle[1], &INS_angle[2]);
}

/** @brief 通过 CAN 发布 yaw 角，并喂入 IMU 在线检测 */
static void ins_publish_state(void)
{
    if (ins_can != NULL)
    {
        CANCommSend(ins_can, (uint8_t *)&(INS_angle[0])); // 当前协议只发送 yaw，长度由 ins_can_config 限定为 1 个 float。
        detect_handle(DETECT_IMU);
    }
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