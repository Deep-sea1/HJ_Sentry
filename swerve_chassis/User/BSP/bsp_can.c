#include "bsp_can.h"
#include "FreeRTOS.h"
#include "detect_task.h"
#include "filter.h"



/**
 * @brief CAN标准数据发送函数
 * @details 通过指定的CAN总线发送标准格式的数据帧
 * @param hcan CAN总线句柄指针
 * @param ID CAN消息的标准ID
 * @param pData 要发送的数据缓冲区指针
 * @param Len 数据长度（字节数）
 */
uint8_t CANx_SendStdData(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *pData,uint16_t Len)
{
    static CAN_TxHeaderTypeDef   Tx_Header;  // CAN发送消息头结构体（静态变量，保持配置）

    // 配置CAN消息头参数
    Tx_Header.StdId=ID;  // 设置标准ID
    Tx_Header.ExtId=0;  // 扩展ID设为0（不使用扩展帧）
    Tx_Header.IDE=0;  // 使用标准帧格式（非扩展帧）
    Tx_Header.RTR=0;  // 设置为数据帧（非远程帧）
    Tx_Header.DLC=Len;  // 设置数据长度

    /*找到空的发送邮箱，把数据发送出去*/
    // 尝试使用邮箱0发送数据
    if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX0) != HAL_OK) //
    {
        // 如果邮箱0繁忙，尝试使用邮箱1发送
        if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX1) != HAL_OK)
        {
            // 如果邮箱1也繁忙，使用邮箱2发送（最后一个邮箱）
            HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX2);
        }
    }
}