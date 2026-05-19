/*******************************************************************************
 *  @file    can_common.h
 *  @brief   CAN通用通信协议头文件
 ******************************************************************************/

#ifndef REMOTE_CUBE_SENTRY_CAN_COMMON_H
#define REMOTE_CUBE_SENTRY_CAN_COMMON_H

/*============================ 头文件包含 ============================*/
#include "can.h"
#include "bsp_dwt.h"

/*============================ 宏定义 ============================*/
#define CAN_COMM_MAX_BUFFSIZE   128         // 最大发送/接收字节数
#define CAN_COMM_HEADER         's'         // 帧头
#define CAN_COMM_TAIL           'e'         // 帧尾
#define CAN_COMM_OFFSET_BYTES   4           // 偏移字节(帧头+数据长度+帧尾+CRC8)

/*============================ 结构体定义 ============================*/
#pragma pack(1)
/* CAN通信实例 */
typedef struct {
    CAN_HandleTypeDef *can_handle;          // CAN句柄
    CAN_TxHeaderTypeDef txconf;             // CAN发送配置
    uint32_t tx_id;                         // 发送ID
    uint32_t tx_mailbox;                    // 发送邮箱号
    uint8_t tx_buff[8];                     // 发送缓冲(最大8字节)
    uint8_t rx_buff[8];                     // 接收缓冲(最大8字节)
    uint32_t rx_id;                         // 接收ID
    uint8_t rx_len;                         // 接收长度(0-8)

    /* 发送部分 */
    uint8_t send_data_len;                  // 发送数据长度
    uint8_t send_buf_len;                   // 发送缓冲区长度
    uint8_t raw_sendbuf[CAN_COMM_MAX_BUFFSIZE + CAN_COMM_OFFSET_BYTES];  // 原始发送缓冲

    /* 接收部分 */
    uint8_t recv_data_len;                  // 接收数据长度
    uint8_t recv_buf_len;                   // 接收缓冲区长度
    uint8_t raw_recvbuf[CAN_COMM_MAX_BUFFSIZE + CAN_COMM_OFFSET_BYTES];  // 原始接收缓冲
    uint8_t unpacked_recv_data[CAN_COMM_MAX_BUFFSIZE];  // 解包后数据

    /* 状态标志 */
    uint8_t recv_state;                     // 接收状态
    uint8_t cur_recv_len;                   // 当前已接收长度
    uint8_t update_flag;                    // 数据更新标志
}CANCommInstance;
#pragma pack()

/* CAN通信初始化配置 */
typedef struct {
    CAN_HandleTypeDef *can_handle;          // CAN句柄
    uint32_t tx_id;                         // 发送ID
    uint32_t rx_id;                         // 接收ID
    uint8_t send_data_len;                  // 发送数据长度
    uint8_t recv_data_len;                  // 接收数据长度
}CANComm_Init_Config_s;

/*============================ 函数声明 ============================*/
/*******************************************************************************
 *  @brief  初始化CANComm
 *  @param  config  初始化配置结构体
 *  @retval CANCommInstance指针
 ******************************************************************************/
CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config);

/*******************************************************************************
 *  @brief  CAN通信接收回调
 *  @param  _instance  CAN通信实例
 ******************************************************************************/
void CANCommRxCallback(CANCommInstance *_instance);

/*******************************************************************************
 *  @brief  通过CANComm发送数据
 *  @param  instance  CAN通信实例
 *  @param  data      数据指针(长度需与初始化时一致)
 ******************************************************************************/
void CANCommSend(CANCommInstance *instance, uint8_t *data);

/*******************************************************************************
 *  @brief  获取CANComm接收数据
 *  @param  instance  CAN通信实例
 *  @retval 数据指针
 ******************************************************************************/
void *CANCommGet(CANCommInstance *instance);

#endif //REMOTE_CUBE_SENTRY_CAN_COMMON_H
