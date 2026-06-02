#include "fault_monitor.h"
#include "can.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "chassis_task.h"              // 获取 CHASSIS_BUFFER_SIZE 宏 (移植时替换)

/* ============================== 全局变量 ================================ */

System_Fault_Record_t g_fault_record = {0};     // 故障记录实例, CubeMonitor 监控此变量

/* ============================== 错误回调 ================================ */

/** @brief CAN 错误回调, Bus-Off / Error Passive 等错误时由 HAL 自动触发 */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    g_fault_record.can_error_count++;
    g_fault_record.last_can_error_code = hcan->ErrorCode;

    /* 分别记录 CAN1 / CAN2 的 ESR 寄存器快照, 区分哪条总线出问题 */
    if (hcan == &hcan1) {
        g_fault_record.can1_esr_snapshot = hcan->Instance->ESR;
    } else if (hcan == &hcan2) {
        g_fault_record.can2_esr_snapshot = hcan->Instance->ESR;
    }
}

/**
 * @brief UART 错误回调, ORE / FE / NE 等错误时由 HAL 自动触发
 * @note  包含 USART1 DMA 恢复逻辑 (底盘板专用, 移植时按 .h 中说明修改)
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    g_fault_record.uart_error_count++;
    g_fault_record.last_uart_error_code = huart->ErrorCode;

    /* 清除 ORE 标志: F4 必须依次读 SR 和 DR 才能清掉溢出标志 */
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET)
    {
        volatile uint32_t tmpreg;
        tmpreg = huart->Instance->SR;
        tmpreg = huart->Instance->DR;
        (void)tmpreg;
    }

    /* USART1 DMA 接收恢复: 错误后重新拉起接收链, 避免静默失联 */
    if (huart == &huart1 && huart->hdmarx != NULL)
    {
        __HAL_DMA_DISABLE(huart->hdmarx);               // 关闭 DMA
        while (huart->hdmarx->Instance->CR & DMA_SxCR_EN)
        {
            __HAL_DMA_DISABLE(huart->hdmarx);            // 等待 DMA 真正停止
        }
        __HAL_DMA_CLEAR_FLAG(huart->hdmarx, DMA_HISR_TCIF5);  // 清传输完成标志
        __HAL_DMA_SET_COUNTER(huart->hdmarx, CHASSIS_BUFFER_SIZE); // 重置计数
        __HAL_DMA_ENABLE(huart->hdmarx);                 // 重新使能 DMA
        SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);   // 重新使能 UART DMA 请求
        __HAL_UART_ENABLE_IT(huart, UART_IT_ERR);        // 补回错误中断使能 (HAL 会清 EIE)
    }
}

/* ============================== 崩溃钩子 ================================ */

/** @brief FreeRTOS 栈溢出钩子, 某个任务栈空间不足时触发 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    g_fault_record.is_hardfaulted = 2;      // 2 = 栈溢出, 区别于 HardFault 的 1
    while (1);                              // 卡死, 用 CubeMonitor 读 g_fault_record
}