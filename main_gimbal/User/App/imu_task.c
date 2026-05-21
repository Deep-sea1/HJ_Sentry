#include "imu_task.h"
#include "main.h"
#include "cmsis_os.h"
#include "bsp_imu_pwm.h"
#include "bsp_spi.h"
#include "bmi088_driver.h"
#include "pid.h"
#include "ahrs.h"
#include "calibrate_task.h"
#include "detect_task.h"

/* ================================ 宏定义 ================================ */
#define IMU_temp_PWM(pwm)  imu_pwm_set(pwm)

#define BMI088_BOARD_INSTALL_SPIN_MATRIX \
    { 0.0f, 1.0f, 0.0f},                  \
    {-1.0f, 0.0f, 0.0f},                 \
    { 0.0f, 0.0f, 1.0f}

/* ================================ 内部函数声明 ================================ */
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088);
static void imu_temp_control(fp32 temp);
static void imu_cmd_spi_dma(void);

static void imu_init_sensor(void);
static can_comm_instance_t *imu_init_runtime(void);
static void imu_wait_for_update(void);
static void imu_handle_dma_result(void);
static void imu_update_accel_filter(void);
static void imu_update_attitude(void);
static void imu_publish_state(can_comm_instance_t *ins_can);

/* ================================ 外部变量 ================================ */
extern SPI_HandleTypeDef hspi1;

/* ================================ 全局变量 ================================ */
static TaskHandle_t INS_task_local_handler;

uint8_t gyro_dma_rx_buf[SPI_DMA_GYRO_LENGHT];
uint8_t gyro_dma_tx_buf[SPI_DMA_GYRO_LENGHT] = {0x82, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_dma_rx_buf[SPI_DMA_ACCEL_LENGHT];
uint8_t accel_dma_tx_buf[SPI_DMA_ACCEL_LENGHT] = {0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_temp_dma_rx_buf[SPI_DMA_ACCEL_TEMP_LENGHT];
uint8_t accel_temp_dma_tx_buf[SPI_DMA_ACCEL_TEMP_LENGHT] = {0xA2, 0xFF, 0xFF, 0xFF};

volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t accel_temp_update_flag = 0;
volatile uint8_t mag_update_flag = 0;
volatile uint8_t imu_start_dma_flag = 0;

Eulr_t Eulr;
bmi088_real_data_t bmi088_real_data;
fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 gyro_offset[3];
fp32 gyro_cali_offset[3];

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_offset[3];
fp32 accel_cali_offset[3];

static uint8_t first_temperate;
static const fp32 imu_temp_PID[3] = {TEMPERATURE_PID_KP, TEMPERATURE_PID_KI, TEMPERATURE_PID_KD};
static pid_t imu_temp_pid;

static const float timing_time = 0.001f;

static fp32 accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32 fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};

can_init_config_t INS_CAN_config = {
    .can_handle = &hcan2,
    .tx_id = 0x001,
    .send_data_len = sizeof(float),
    .recv_data_len = sizeof(float),
};

static void imu_init_sensor(void)
{
    /* 持续尝试初始化 BMI088，直到传感器准备就绪 */
    while (BMI088_init())
    {
        osDelay(100);
    }
}

static can_comm_instance_t *imu_init_runtime(void)
{
    /* 初始化 IMU 数据发送使用的 CAN 实例 */
    can_comm_instance_t *temp_can = can_comm_init(&INS_CAN_config);

    /* 读取首帧原始数据并完成一次初始校准 */
    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
    imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088_real_data);

    /* 初始化温控 PID、姿态解算与加速度滤波状态 */
    pid_init(
        &imu_temp_pid,
        TEMPERATURE_PID_MAX_OUT,
        TEMPERATURE_PID_MAX_IOUT,
        TEMPERATURE_PID_KP,
        TEMPERATURE_PID_KI,
        TEMPERATURE_PID_KD);
    ahrs_init(INS_quat, INS_accel, INS_mag);
    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    /* 初始化任务句柄、SPI 频率与 DMA 传输 */
    INS_task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
    SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
    imu_start_dma_flag = 1;

    return temp_can;
}

static void imu_wait_for_update(void)
{
    /* 等待一次 IMU 数据更新通知 */
    while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
    {
    }
}

static void imu_handle_dma_result(void)
{
    /* 解析 DMA 返回的陀螺仪数据 */
    if (gyro_update_flag & (1 << IMU_NOTIFY_SHFITS))
    {
        gyro_update_flag &= ~(1 << IMU_NOTIFY_SHFITS);
        BMI088_gyro_read_over(gyro_dma_rx_buf + BMI088_GYRO_RX_BUF_DATA_OFFSET, bmi088_real_data.gyro);
    }

    /* 解析 DMA 返回的加速度计数据 */
    if (accel_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_accel_read_over(
            accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET,
            bmi088_real_data.accel,
            &bmi088_real_data.time);
    }

    /* 解析 DMA 返回的温度数据并执行温控 */
    if (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_temperature_read_over(
            accel_temp_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET,
            &bmi088_real_data.temp);
        imu_temp_control(bmi088_real_data.temp);
    }
}

static void imu_update_accel_filter(void)
{
    /* 对加速度数据执行三阶低通滤波 */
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

static void imu_update_attitude(void)
{
    imu_update_accel_filter();
    /* 更新校准后的 IMU 三轴数据 */
    imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088_real_data);
    /* 更新四元数姿态解算结果 */
    ahrs_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
    /* 计算欧拉角并通过 CAN 链路发送 */
    get_angle(INS_quat, &INS_angle[0], &INS_angle[1], &INS_angle[2]);
}

static void imu_publish_state(can_comm_instance_t *INS_CAN)
{
    CANCommSend(INS_CAN, (uint8_t *)&(INS_angle[0]));
    /* 喂入 IMU 在线检测 */
    detect_handle(DETECT_IMU);
}

/* IMU 数据校准：根据安装矩阵完成坐标变换并叠加零漂补偿 */
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088)
{
    /* 按安装矩阵完成坐标变换，并叠加当前零漂补偿 */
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

/* IMU 温控：在预热阶段与恒温阶段之间切换控制输出 */
static void imu_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;

    /* 恒温阶段：进入 PID 闭环调温 */
    if (first_temperate)
    {
        pid_calc(&imu_temp_pid, temp, get_control_temperature());
        if (imu_temp_pid.out < 0.0f)
        {
            imu_temp_pid.out = 0.0f;
        }
        tempPWM = (uint16_t)imu_temp_pid.out;
        IMU_temp_PWM(tempPWM);
    }
    else
    {
        /* 预热阶段：未到目标温度前保持最大功率加热 */
        if (temp > get_control_temperature())
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                /* 温度稳定后切入 PID，并预充积分项缩短收敛时间 */
                first_temperate = 1;
                imu_temp_pid.iout = MPU6500_TEMP_PWM_MAX / 2.0f;
            }
        }
        IMU_temp_PWM(MPU6500_TEMP_PWM_MAX - 1);
    }
}

/* 陀螺仪零漂迭代更新 */
void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count)
{
    /* 指针无效时直接退出 */
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
    {
        return;
    }

    /* 根据静止角速度积分估计零漂 */
    gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
    gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
    gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
    (*offset_time_count)++;
}

/* 陀螺仪标定接口：输出比例与零漂标定结果 */
void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
    /* 标定首帧先恢复历史零漂 */
    if (*time_count == 0)
    {
        gyro_offset[0] = gyro_cali_offset[0];
        gyro_offset[1] = gyro_cali_offset[1];
        gyro_offset[2] = gyro_cali_offset[2];
    }

    /* 持续累加新的零漂估计 */
    gyro_offset_calc(gyro_offset, INS_gyro, time_count);

    /* 输出当前标定结果 */
    cali_offset[0] = gyro_offset[0];
    cali_offset[1] = gyro_offset[1];
    cali_offset[2] = gyro_offset[2];
    cali_scale[0] = 1.0f;
    cali_scale[1] = 1.0f;
    cali_scale[2] = 1.0f;
}

/* 写入陀螺仪标定结果：同步比例与零漂参数 */
void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3])
{
    /* 同步外部传入的零漂参数 */
    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

/* 获取当前四元数解算结果 */
const fp32 *get_INS_quat_point(void)
{
    return INS_quat;
}

/* 获取当前欧拉角解算结果 */
const fp32 *get_INS_angle_point(void)
{
    return INS_angle;
}

/* 获取当前陀螺仪角速度数据 */
extern const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}

/* 获取当前加速度数据 */
extern const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}

/* IMU 外部中断回调：置位数据更新标志并在需要时启动 DMA */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    /* 加速度计数据就绪：同时触发加速度与温度采样 */
    if (GPIO_Pin == INT1_ACCEL_Pin)
    {
        accel_update_flag |= 1 << IMU_DR_SHFITS;
        accel_temp_update_flag |= 1 << IMU_DR_SHFITS;
        if (imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    /* 陀螺仪数据就绪：触发陀螺仪采样 */
    else if (GPIO_Pin == INT1_GYRO_Pin)
    {
        gyro_update_flag |= 1 << IMU_DR_SHFITS;
        if (imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    /* 软件中断：唤醒 IMU 任务处理本轮数据 */
    else if (GPIO_Pin == GPIO_PIN_0)
    {
        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        {
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(INS_task_local_handler, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

/* SPI DMA 调度：按标志位顺序启动陀螺仪、加速度计与温度采样 */
static void imu_cmd_spi_dma(void)
{
    UBaseType_t uxSavedInterruptStatus;
    uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();

    /* 优先启动陀螺仪 DMA 读取 */
    if ((gyro_update_flag & (1 << IMU_DR_SHFITS)) &&
        !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) &&
        !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) &&
        !(accel_update_flag & (1 << IMU_SPI_SHFITS)) &&
        !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        gyro_update_flag &= ~(1 << IMU_DR_SHFITS);
        gyro_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }

    /* 其次启动加速度计 DMA 读取 */
    if ((accel_update_flag & (1 << IMU_DR_SHFITS)) &&
        !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) &&
        !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) &&
        !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) &&
        !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }

    /* 最后启动温度 DMA 读取 */
    if ((accel_temp_update_flag & (1 << IMU_DR_SHFITS)) &&
        !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) &&
        !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) &&
        !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) &&
        !(accel_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_temp_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_temp_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable(
            (uint32_t)accel_temp_dma_tx_buf,
            (uint32_t)accel_temp_dma_rx_buf,
            SPI_DMA_ACCEL_TEMP_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }

    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
}

/* DMA 接收完成中断：更新标志位并唤醒 IMU 任务 */
void DMA2_Stream2_IRQHandler(void)
{
    /* 仅在本次 DMA 传输完成后继续后续处理 */
    if (__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        /* 标记陀螺仪 DMA 传输完成 */
        if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
        }

        /* 标记加速度计 DMA 传输完成 */
        if (accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }

        /* 标记温度 DMA 传输完成 */
        if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }

        /* 尝试继续调度下一笔 SPI DMA 读取 */
        imu_cmd_spi_dma();

        /* 当陀螺仪数据准备完成后，唤醒任务进入解算流程 */
        if (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            gyro_update_flag |= (1 << IMU_NOTIFY_SHFITS);
            __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
        }
    }
}

/* IMU 主任务：完成传感器初始化、姿态解算与在线更新 */
void IMU_Task(void const *pvParameters)
{
    osDelay(INS_TASK_INIT_TIME);
    imu_init_sensor();
    can_comm_instance_t *ins_can = imu_init_runtime();

    while (1)
    {
        imu_wait_for_update();
        imu_handle_dma_result();
        imu_update_attitude();
        imu_publish_state(ins_can);
    }
}