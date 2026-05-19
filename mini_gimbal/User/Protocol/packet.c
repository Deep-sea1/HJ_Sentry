/*******************************************************************************
 *  @file    packet.c
 *  @brief   数据包处理源文件 - RM协议序列化与USB通信
 ******************************************************************************/

#include "Decode_Task.h"
#include "string.h"
#include "stdio.h"
#include "CRC8_CRC16.h"
#include "Protocol_Sentry.h"
#include "fifo.h"
#include "cmsis_os.h"
#include "packet.h"
#include "usbd_def.h"

/*============================ 外部函数声明 ============================*/
extern void append_CRC16_check_sum(uint8_t *pchMessage, uint32_t dwLength);
extern void append_CRC8_check_sum(unsigned char *pchMessage, unsigned int dwLength);
extern uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);

/*============================ 变量定义 ============================*/
chassis_odom_info_t chassis_odom;           // 底盘里程计信息
vision_t vision_data;                       // 视觉数据
extern QueueHandle_t CDC_send_queue;
msg_end_info msg_end;                     // 消息结尾标识

/*============================ 内部函数声明 ============================*/
void encode_send_data(uint16_t cmd_id, void* buf, uint16_t len);

/*******************************************************************************
 *  @brief  将ID和消息内容放入发送队列
 *  @param  cmd_id  命令ID
 *  @param  buf     数据指针
 *  @param  len     数据长度
 ******************************************************************************/
void rm_queue_data(uint16_t cmd_id, void* buf, uint16_t len)
{
    uint16_t index = 0;
    uint8_t queue_data[128] = {0};
    
    /* 防止越界：2字节cmd_id + payload 必须 <= 128 */
    if (len > (uint16_t)(sizeof(queue_data) - sizeof(uint16_t)))
    {
        return;
    }

    /* 复制ID到缓冲区头部 */
    memcpy(queue_data, (void*)&cmd_id, sizeof(uint16_t));
    index += sizeof(uint16_t);
    
    /* 复制数据到缓冲区 */
    memcpy(queue_data + index, (void*)buf, len);
    index += len;
    
    /* 不阻塞控制任务，队列满时直接丢弃本帧 */
    (void)xQueueSend(CDC_send_queue, queue_data, 50);
}

/*******************************************************************************
 *  @brief  从队列取出数据并发送
 *  @param  buf  数据缓冲区
 *  @param  len  数据长度
 ******************************************************************************/
void rm_dequeue_send_data(void* buf, uint16_t len)
{
    uint16_t cmd_id;
    memcpy(&cmd_id, buf, sizeof(uint16_t));
    
    switch(cmd_id)
    {
        case VISION_ID:
            encode_send_data(VISION_ID, ((uint8_t*)buf + 2), sizeof(vision_t));
            break;
        case RECEIVE_COMPETITION_INFO_CMD_ID:
            encode_send_data(RECEIVE_COMPETITION_INFO_CMD_ID, ((uint8_t*)buf + 2), sizeof(receive_competition_info));
            break;
    }
}

/*******************************************************************************
 *  @brief  RM协议数据序列化并发送
 *  @param  cmd_id  命令ID
 *  @param  buf     数据指针
 *  @param  len     数据长度
 ******************************************************************************/
void encode_send_data(uint16_t cmd_id, void* buf, uint16_t len)
{
    msg_end.end1 = END1_SOF;
    msg_end.end2 = END2_SOF;
    
    static uint8_t send_buf[128];
    static uint8_t seq = 0; // 帧序列号，发送时递增
    uint16_t index = 0;
    frame_header_struct_t referee_send_header;
    
    /* 初始化帧头 */
    referee_send_header.SOF = HEADER_SOF;
    referee_send_header.data_length = len;
    referee_send_header.seq = seq++;
    
    /* 添加CRC8校验 */
    append_CRC8_check_sum((uint8_t*)&referee_send_header, sizeof(frame_header_struct_t));
    memcpy(send_buf, (uint8_t*)&referee_send_header, sizeof(frame_header_struct_t));
    index += sizeof(frame_header_struct_t);
    
    /* 填充命令ID */
    memcpy(send_buf + index, (void*)&cmd_id, sizeof(uint16_t));
    index += sizeof(uint16_t);
    
    /* 填充数据 */
    memcpy(send_buf + index, (void*)buf, len);
    index += len;
    
    /* 添加CRC16校验 */
    append_CRC16_check_sum(send_buf, REF_HEADER_CRC_CMDID_LEN + len);
    index += sizeof(uint16_t);
    
    /* 添加结尾标识 */
    memcpy(send_buf + index, (void*)&msg_end, sizeof(msg_end_info));
    index += sizeof(msg_end_info);
    
    // /* USB发送：Busy时短暂重试，降低丢帧概率 */
    // tx_ret = CDC_Transmit_FS(send_buf, index);
    // if (tx_ret == USBD_BUSY)
    // {
    //     osDelay(1);
        (void)CDC_Transmit_FS(send_buf, index);
    // }
}