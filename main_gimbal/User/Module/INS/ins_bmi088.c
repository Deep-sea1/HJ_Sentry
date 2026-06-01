#include "ins_bmi088.h"
#include "main.h"
#include "cmsis_os.h"
#include "bsp_imu_pwm.h"
#include "bsp_spi.h"
#include "pid.h"
#include "calibrate_task.h"
#include "ins.h"

/* ================================ 宏定义 ================================ */
#define IMU_temp_PWM(pwm)  imu_pwm_set(pwm)

/* ================================ 内部全貌声明 ============================ */
static void ins_temp_control(fp32 temp);
static void ins_cmd_spi_dma(void);
void ins_bmi088_init_sensor(void);
void ins_bmi088_read_once(void);
void ins_bmi088_start_dma(void);
void ins_bmi088_wait_update(void);
void ins_bmi088_handle_dma_result(void);
const bmi088_real_data_t *ins_bmi088_get_data(void);
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
void DMA2_Stream2_IRQHandler(void);

/* ================================ 外部依赖 =============================== */
extern SPI_HandleTypeDef hspi1;

/* ================================ DMA 缓冲区 ============================= */
uint8_t gyro_dma_rx_buf[SPI_DMA_GYRO_LENGHT];
uint8_t gyro_dma_tx_buf[SPI_DMA_GYRO_LENGHT] = {0x82, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_dma_rx_buf[SPI_DMA_ACCEL_LENGHT];
uint8_t accel_dma_tx_buf[SPI_DMA_ACCEL_LENGHT] = {0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_temp_dma_rx_buf[SPI_DMA_ACCEL_TEMP_LENGHT];
uint8_t accel_temp_dma_tx_buf[SPI_DMA_ACCEL_TEMP_LENGHT] = {0xA2, 0xFF, 0xFF, 0xFF};

/* ================================ 采样状态 =============================== */
static TaskHandle_t ins_task_handle;                           // INS 任务句柄，用于 DMA 完成后通知
volatile uint8_t gyro_update_flag       = 0;                   // 陀螺仪数据就绪、SPI 传输和任务通知状态位
volatile uint8_t accel_update_flag      = 0;                   // 加速度计数据就绪和 SPI 传输状态位
volatile uint8_t accel_temp_update_flag = 0;                   // 温度数据就绪和 SPI 传输状态位
volatile uint8_t mag_update_flag        = 0;                   // 预留磁力计状态位，当前未启用
volatile uint8_t imu_start_dma_flag     = 0;                   // DMA 初始化完成后允许外部中断启动 SPI 读数

bmi088_real_data_t bmi088_real_data;                           // BMI088 原始采样缓存
static uint8_t first_temperate = 0;                            // 温控是否进入闭环
static pid_t imu_temp_pid;                                     // BMI088 恒温 PID

/* ================================ 初始化流程 ============================= */
/** @brief 阻塞初始化 BMI088，直到传感器返回成功 */
void ins_bmi088_init_sensor(void)
{
    while (BMI088_init())
    {
        osDelay(100); // 反复重试直到传感器稳定上线，避免上电瞬间误判。
    }
}

/** @brief 读取一帧 BMI088 原始数据，用于初始化 AHRS 输入 */
void ins_bmi088_read_once(void)
{
    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
}

/**
 * @brief  初始化 BMI088 温控 PID、SPI 速率和 DMA 首帧配置
 * @note   这里记录当前任务句柄，后续 DMA 完成后通过软件中断唤醒 INS 任务。
 */
void ins_bmi088_start_dma(void)
{
    pid_init(
        &imu_temp_pid,
        TEMPERATURE_PID_MAX_OUT,
        TEMPERATURE_PID_MAX_IOUT,
        TEMPERATURE_PID_KP,
        TEMPERATURE_PID_KI,
        TEMPERATURE_PID_KD);

    ins_task_handle = xTaskGetHandle(pcTaskGetName(NULL));

    /* BMI088 采样链路启动后切到更高 SPI 速率，DMA 仅做搬运，不参与数据处理。 */
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }

    SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
    imu_start_dma_flag = 1;
}

/** @brief 等待 DMA 完成后由软件中断发出的任务通知 */
void ins_bmi088_wait_update(void)
{
    while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
    {
        /* FreeRTOS 任务通知没拿到时继续阻塞，直到软件中断把采样结果送回来。 */
    }
}

/* ================================ 恒温控制 =============================== */
/**
 * @brief  BMI088 恒温控制
 * @note   上电预热阶段全功率加热，温度稳定后切换到 PID 闭环。
 */
static void ins_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;

    if (first_temperate)
    {
        /* 闭环后只允许正向加热，避免 PID 输出负值直接驱动成异常占空比。 */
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
        /* 未进入闭环前先把温度拉到目标附近，再等待足够长时间确认已经稳定。 */
        if (temp > get_control_temperature())
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                first_temperate = 1;
                imu_temp_pid.iout = MPU6500_TEMP_PWM_MAX / 2.0f; // 预充积分项，缩短恒温收敛时间。
            }
        }

        IMU_temp_PWM(MPU6500_TEMP_PWM_MAX - 1);
    }
}

/* ================================ 数据解析 =============================== */
/**
 * @brief  解析 BMI088 DMA 返回数据
 * @note   陀螺仪数据到达后唤醒 INS 解算；加速度和温度在同一轮中顺带刷新。
 */
void ins_bmi088_handle_dma_result(void)
{
    if (gyro_update_flag & (1 << IMU_NOTIFY_SHFITS))
    {
        gyro_update_flag &= ~(1 << IMU_NOTIFY_SHFITS);
        BMI088_gyro_read_over(gyro_dma_rx_buf + BMI088_GYRO_RX_BUF_DATA_OFFSET, bmi088_real_data.gyro);
    }

    if (accel_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_accel_read_over(
            accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET,
            bmi088_real_data.accel,
            &bmi088_real_data.time);
    }

    if (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_temperature_read_over(
            accel_temp_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET,
            &bmi088_real_data.temp);
        ins_temp_control(bmi088_real_data.temp);
    }
}

/** @brief 获取当前 BMI088 原始数据缓存 */
const bmi088_real_data_t *ins_bmi088_get_data(void)
{
    return &bmi088_real_data;
}

/* ================================ SPI 调度 =============================== */
/**
 * @brief  按状态位调度 BMI088 SPI DMA 读数
 * @note   同一时刻只允许一笔 SPI DMA 传输，顺序为陀螺仪、加速度计、温度。
 */
static void ins_cmd_spi_dma(void)
{
    UBaseType_t uxSavedInterruptStatus;
    uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();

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

/* ================================ 中断入口 =============================== */
/**
 * @brief  BMI088 外部中断回调
 * @note   硬件数据就绪中断只置位采样请求；GPIO_PIN_0 软件中断负责唤醒 INS 任务。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == INT1_ACCEL_Pin)
    {
        accel_update_flag |= 1 << IMU_DR_SHFITS;
        accel_temp_update_flag |= 1 << IMU_DR_SHFITS;
        if (imu_start_dma_flag)
        {
            ins_cmd_spi_dma();
        }
    }
    else if (GPIO_Pin == INT1_GYRO_Pin)
    {
        gyro_update_flag |= 1 << IMU_DR_SHFITS;
        if (imu_start_dma_flag)
        {
            ins_cmd_spi_dma();
        }
    }
    else if (GPIO_Pin == GPIO_PIN_0)
    {
        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        {
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(ins_task_handle, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

/**
 * @brief  SPI DMA 接收完成中断
 * @note   关闭片选、推进采样状态机，并在陀螺仪数据完成后触发软件中断唤醒任务。
 */
void DMA2_Stream2_IRQHandler(void)
{
    if (__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
        }

        if (accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }

        if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);
            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }

        ins_cmd_spi_dma();

        if (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            gyro_update_flag |= (1 << IMU_NOTIFY_SHFITS);
            __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
        }
    }
}
