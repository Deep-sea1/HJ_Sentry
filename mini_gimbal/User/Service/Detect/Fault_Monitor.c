#include "Fault_Monitor.h"
#include "can.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "remote.h"
#include "bsp_rc.h"
#include "mini_gimbal_task.h"
#include "referee_task.h"

System_Fault_Record_t g_fault_record = {0};

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    g_fault_record.can_error_count++;
    g_fault_record.last_can_error_code = hcan->ErrorCode;

    if (hcan == &hcan1) {
        g_fault_record.can1_esr_snapshot = hcan->Instance->ESR;
    } else if (hcan == &hcan2) {
        g_fault_record.can2_esr_snapshot = hcan->Instance->ESR;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    g_fault_record.uart_error_count++;
    g_fault_record.last_uart_error_code = huart->ErrorCode;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_ORE) != RESET) {
        volatile uint32_t tmpreg;
        tmpreg = huart->Instance->SR;
        tmpreg = huart->Instance->DR;
        (void)tmpreg;
    }

    if (huart == &huart1 && huart->hdmarx != NULL) {
        __HAL_DMA_DISABLE(huart->hdmarx);
        while ((huart->hdmarx->Instance->CR & DMA_SxCR_EN) != 0U) {
            __HAL_DMA_DISABLE(huart->hdmarx);
        }
        __HAL_DMA_CLEAR_FLAG(huart->hdmarx, DMA_HISR_TCIF5);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, CHASSIS_DEBUG_BUFFER_SIZE);
        __HAL_DMA_ENABLE(huart->hdmarx);
        SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
        __HAL_UART_ENABLE_IT(huart, UART_IT_ERR);
    } else if (huart == &huart3 && huart->hdmarx != NULL) {
        RC_restart(SBUS_RX_BUF_NUM);
        __HAL_UART_ENABLE_IT(huart, UART_IT_ERR);
    } else if (huart == &huart6 && huart->hdmarx != NULL) {
        __HAL_DMA_DISABLE(huart->hdmarx);
        while ((huart->hdmarx->Instance->CR & DMA_SxCR_EN) != 0U) {
            __HAL_DMA_DISABLE(huart->hdmarx);
        }
        __HAL_DMA_CLEAR_FLAG(huart->hdmarx, DMA_LISR_TCIF1);
        __HAL_DMA_SET_COUNTER(huart->hdmarx, REFEREE_BUFFER_SIZE);
        __HAL_DMA_ENABLE(huart->hdmarx);
        SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
        __HAL_UART_ENABLE_IT(huart, UART_IT_ERR);
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    g_fault_record.is_hardfaulted = 2;
    while (1) {
    }
}
