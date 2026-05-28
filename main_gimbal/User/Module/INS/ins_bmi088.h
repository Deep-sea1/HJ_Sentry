#ifndef INS_BMI088_H
#define INS_BMI088_H

#include "bmi088_driver.h"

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

/* ================================ 温控与调度 ============================== */
/** @brief BMI088 恒温控制 */
void ins_temp_control(fp32 temp);

/** @brief 按状态位调度 BMI088 SPI DMA 读数 */
void ins_cmd_spi_dma(void);

/* ================================ 中断入口 ================================ */
/** @brief BMI088 外部中断回调 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

/** @brief SPI DMA 接收完成中断 */
void DMA2_Stream2_IRQHandler(void);

#endif
