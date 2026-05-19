/*******************************************************************************
 *  @file    can_common.c
 *  @brief   CAN通用通信协议源文件
 ******************************************************************************/

#include "can_common.h"
#include "memory.h"
#include "stdlib.h"
#include "CRC8_CRC16.h"
#include "can_hardwares.h"

/*******************************************************************************
 *  @brief  重置CAN通信接收状态和缓冲区
 *  @param  ins  需要重置的实例
 ******************************************************************************/
static void CANCommResetRx(CANCommInstance *ins)
{
    memset(ins->raw_recvbuf, 0, ins->cur_recv_len);
    ins->recv_state = 0;
    ins->cur_recv_len = 0;
}

/*******************************************************************************
 *  @brief  CAN通信接收回调函数
 *  @param  _instance  CAN通信实例
 ******************************************************************************/
void CANCommRxCallback(CANCommInstance *_instance)
{
    /* 当前接收状态判断 */
    if (_instance->rx_buff[0] == CAN_COMM_HEADER && _instance->recv_state == 0)
    {
        if (_instance->rx_buff[1] == _instance->recv_data_len)
        {
            _instance->recv_state = 1;
        }
        else
            return;
    }

    if (_instance->recv_state)
    {
        /* 检查数据长度是否超出缓冲区 */
        if (_instance->cur_recv_len + _instance->rx_len > _instance->recv_buf_len)
        {
            CANCommResetRx(_instance);
            return;
        }

        /* 拷贝数据到缓冲区 */
        memcpy(_instance->raw_recvbuf + _instance->cur_recv_len, _instance->rx_buff, _instance->rx_len);
        _instance->cur_recv_len += _instance->rx_len;

        /* 检查是否接收完成 */
        if (_instance->cur_recv_len == _instance->recv_buf_len)
        {
            if (_instance->raw_recvbuf[_instance->recv_buf_len - 1] == CAN_COMM_TAIL)
            {
                /* CRC8校验 */
                if (_instance->raw_recvbuf[_instance->recv_buf_len - 2] == 
                    get_CRC8_check_sum(_instance->raw_recvbuf + 2, _instance->recv_data_len, 0xff))
                {
                    memcpy(_instance->unpacked_recv_data, _instance->raw_recvbuf + 2, _instance->recv_data_len);
                    _instance->update_flag = 1;
                }
            }
            CANCommResetRx(_instance);
            return;
        }
    }
}

/*******************************************************************************
 *  @brief  CAN总线数据发送
 *  @param  _instance  CAN通信实例
 *  @param  timeout    超时时间(ms)
 *  @retval 1:成功 0:失败
 ******************************************************************************/
uint8_t CANTransmit(CANCommInstance *_instance, float timeout)
{
    float dwt_start = DWT_GetTimeline_ms();
    
    /* 等待发送邮箱空闲 */
    while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0)
    {
        if (DWT_GetTimeline_ms() - dwt_start > timeout)
        {
            return 0;
        }
    }
    
    /* 发送数据 */
    if (HAL_CAN_AddTxMessage(_instance->can_handle, &_instance->txconf, _instance->tx_buff, &_instance->tx_mailbox))
    {
        return 0;
    }
    return 1;
}

/*******************************************************************************
 *  @brief  设置CAN帧数据长度(DLC)
 *  @param  _instance  CAN通信实例
 *  @param  length     数据长度(1-8)
 ******************************************************************************/
void CANSetDLC(CANCommInstance *_instance, uint8_t length)
{
    if (length > 8 || length == 0)
        while (1);
    _instance->txconf.DLC = length;
}

/*******************************************************************************
 *  @brief  CAN通信数据发送(自动分包)
 *  @param  instance  CAN通信实例
 *  @param  data      待发送数据
 ******************************************************************************/
void CANCommSend(CANCommInstance *instance, uint8_t *data)
{
    uint8_t crc8;
    uint8_t send_len;

    /* 拷贝数据并计算CRC8 */
    memcpy(instance->raw_sendbuf + 2, data, instance->send_data_len);
    crc8 = get_CRC8_check_sum(data, instance->send_data_len, 0xff);
    instance->raw_sendbuf[2 + instance->send_data_len] = crc8;

    /* 分包发送 */
    for (size_t i = 0; i < instance->send_buf_len; i += 8)
    {
        send_len = instance->send_buf_len - i >= 8 ? 8 : instance->send_buf_len - i;
        CANSetDLC(instance, send_len);
        memcpy(instance->tx_buff, instance->raw_sendbuf + i, send_len);
        CANTransmit(instance, 1);
    }
}

/*******************************************************************************
 *  @brief  获取CAN通信接收数据
 *  @param  instance  CAN通信实例
 *  @retval 解包后的数据指针
 ******************************************************************************/
void *CANCommGet(CANCommInstance *instance)
{
    instance->update_flag = 0;
    return instance->unpacked_recv_data;
}

/*******************************************************************************
 *  @brief  初始化CAN通信实例
 *  @param  comm_config  初始化配置
 *  @retval CAN通信实例指针
 ******************************************************************************/
CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config)
{
    /* 分配并初始化内存 */
    CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance));
    memset(ins, 0, sizeof(CANCommInstance));

    /* 设置数据长度 */
    ins->recv_data_len = comm_config->recv_data_len;
    ins->recv_buf_len = comm_config->recv_data_len + CAN_COMM_OFFSET_BYTES;
    ins->send_data_len = comm_config->send_data_len;
    ins->send_buf_len = comm_config->send_data_len + CAN_COMM_OFFSET_BYTES;

    /* 初始化发送缓冲区 */
    ins->raw_sendbuf[0] = CAN_COMM_HEADER;
    ins->raw_sendbuf[1] = comm_config->send_data_len;
    ins->raw_sendbuf[comm_config->send_data_len + CAN_COMM_OFFSET_BYTES - 1] = CAN_COMM_TAIL;

    /* 配置CAN发送参数 */
    ins->txconf.StdId = comm_config->tx_id;
    ins->txconf.IDE = CAN_ID_STD;
    ins->txconf.RTR = CAN_RTR_DATA;
    ins->txconf.DLC = 0x08;

    /* 设置句柄和ID */
    ins->can_handle = comm_config->can_handle;
    ins->tx_id = comm_config->tx_id;
    ins->rx_id = comm_config->rx_id;

    /* 注册实例 */
    register_can_comm_instance(ins);

    return ins;
}