#include "decode.h"
#include "string.h"
#include "crc8_crc16.h"
#include "protocol_sentry.h"
#include "can_common.h"
#include "fifo.h"
#include "cmsis_os.h"
#include "detect.h"
#include "usart.h"
#include "user_lib.h"
#include <stdlib.h>
#include <math.h>

#define BOARD_CAN2_TX_PERIOD_MS 20U

/* ================================ 函数前置声明 ================================ */
static void usb_fifo_init(void);
static void decode_unpack_fifo_data(void);
static uint16_t decode_data_solve(uint8_t *frame);
void encode_send_data(uint16_t cmd_id, void *buf, uint16_t len);

/* ================================ 外部变量 ================================ */
extern gimbal_ctrl_info_t gimbal_ctrl;
extern uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
extern CANCommInstance *target_info_send;
extern CAN_HandleTypeDef hcan2;

/* ================================ CAN 转发实例 ================================ */
static CANCommInstance *nav_posture_cmd_can;

/* ================================ 协议解析相关变量 ================================ */
fifo_s_t usb_fifo;
uint8_t usb_fifo_buf[512];
unpack_data_t decode_unpack_obj;
frame_header_struct_t decode_receive_header;
target_info_t target_info;
main_yaw_ctrl_t new_val;
static uint32_t last_target_info_tx_tick = 0;
static uint32_t last_posture_cmd_tx_tick = 0;

/* 串口发送接口：按模块协议封装并发送数据 */
void uart_send_data(uint8_t *buf, uint16_t len, uint8_t id)
{
    uint8_t *send_buf = (uint8_t *)malloc(len + 5);

    /* 封装帧头、长度和载荷数据 */
    send_buf[0] = 'h';
    send_buf[1] = id;
    send_buf[2] = len;
    memcpy(send_buf + 3, buf, len);

    /* 追加 CRC 与帧尾 */
    send_buf[len + 3] = get_CRC8_check_sum(buf, len, 0xff);
    send_buf[len + 4] = 'j';

    /* 通过串口 DMA 发送，并释放临时缓冲区 */
    HAL_UART_Transmit_DMA(&huart1, send_buf, len + 5);
    free(send_buf);
}

/* 协议解析任务：轮询 FIFO 并解析自瞄上位机数据帧 */
void decode_init(void)
{
    CANComm_Init_Config_s posture_cmd_config = {
        .can_handle = &hcan2,
        .tx_id = 0x016,
        .rx_id = 0,
        .send_data_len = sizeof(sentry_posture_cmd_t),
        .recv_data_len = 0
    };

    usb_fifo_init();
    nav_posture_cmd_can = CANCommInit(&posture_cmd_config);
}

void decode_update(void)
{
    portENTER_CRITICAL();
    decode_unpack_fifo_data();
    portEXIT_CRITICAL();
}

/* USB FIFO 初始化：创建用于协议解包的环形缓冲区 */
static void usb_fifo_init(void)
{
    fifo_s_init(&usb_fifo, usb_fifo_buf, 512);
}

/* USB 接收回调：将接收到的字节流写入解析 FIFO */
void usb_receiver(uint8_t *buf, uint32_t len)
{
    fifo_s_puts(&usb_fifo, (char *)buf, len);
}

/* FIFO 解包流程：按状态机逐字节恢复完整协议帧 */
static void decode_unpack_fifo_data(void)
{
    uint8_t byte = 0;
    uint8_t sof = HEADER_SOF;
    unpack_data_t *p_obj = &decode_unpack_obj;

    while (fifo_s_used(&usb_fifo))
    {
        byte = fifo_s_get(&usb_fifo);

        /* 根据当前解包阶段处理本字节 */
        switch (p_obj->unpack_step)
        {
            /* 等待帧头 */
            case STEP_HEADER_SOF:
            {
                if (byte == sof)
                {
                    p_obj->unpack_step = STEP_LENGTH_LOW;
                    p_obj->protocol_packet[p_obj->index++] = byte;
                }
                else
                {
                    p_obj->index = 0;
                }
            }
                break;

            /* 读取数据段长度低字节 */
            case STEP_LENGTH_LOW:
            {
                p_obj->data_len = byte;
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_LENGTH_HIGH;
            }
                break;

            /* 读取数据段长度高字节，并检查长度是否合法 */
            case STEP_LENGTH_HIGH:
            {
                p_obj->data_len |= (byte << 8);
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
                {
                    p_obj->unpack_step = STEP_FRAME_SEQ;
                }
                else
                {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index = 0;
                }
            }
                break;

            /* 读取帧序号 */
            case STEP_FRAME_SEQ:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_HEADER_CRC8;
            }
                break;

            /* 校验帧头 CRC8 */
            case STEP_HEADER_CRC8:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
                {
                    if (verify_CRC8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE))
                    {
                        p_obj->unpack_step = STEP_DATA_CRC16;
                    }
                    else
                    {
                        p_obj->unpack_step = STEP_HEADER_SOF;
                        p_obj->index = 0;
                    }
                }
            }
                break;

            /* 读取数据段与帧尾 CRC16 */
            case STEP_DATA_CRC16:
            {
                if (p_obj->index < (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
                {
                    p_obj->protocol_packet[p_obj->index++] = byte;
                }

                if (p_obj->index >= (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
                {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index = 0;

                    if (verify_CRC16_check_sum(
                            p_obj->protocol_packet,
                            REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
                    {
                        decode_data_solve(p_obj->protocol_packet);
                    }
                }
            }
                break;

            /* 任何异常状态都回到重新找帧头 */
            default:
            {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index = 0;
            }
                break;
        }
    }
}

/* 协议解析：处理自瞄视觉控制命令和大 Yaw 定点控制命令 */
static uint16_t decode_data_solve(uint8_t *frame)
{
    uint8_t index = 0;
    uint16_t cmd_id = 0;

    /* 解析帧头和命令 ID */
    memcpy(&decode_receive_header, frame, sizeof(frame_header_struct_t));
    index += sizeof(frame_header_struct_t);
    memcpy(&cmd_id, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    /* 根据命令类型更新对应的数据结构 */
    switch (cmd_id)
    {
        /* 视觉控制指令 —— 自瞄PC直连 */
        case VISION_CTRL_CMD_ID:
        {
            if (decode_receive_header.data_length == GIMBAL_CTRL_BASE_DATA_LEN)
            {
                memcpy(&gimbal_ctrl, frame + index, GIMBAL_CTRL_BASE_DATA_LEN);
                gimbal_ctrl.yaw_vel = 0.0f;
                gimbal_ctrl.yaw_acc = 0.0f;
                detect_handle(DETECT_AUTO_AIM);
            }
            else if (decode_receive_header.data_length == GIMBAL_CTRL_MPC_DATA_LEN)
            {
                gimbal_ctrl_info_t new_gimbal_ctrl;
                memcpy(&new_gimbal_ctrl, frame + index, sizeof(new_gimbal_ctrl));
                if (isfinite(new_gimbal_ctrl.yaw_vel) &&
                    isfinite(new_gimbal_ctrl.yaw_acc))
                {
                    memcpy(&gimbal_ctrl, &new_gimbal_ctrl, sizeof(gimbal_ctrl));
                    detect_handle(DETECT_AUTO_AIM);
                }
            }
            break;
        }

        /* 大 Yaw 定点控制指令 —— 直接写入 main_yaw_ctrl 并置 pending */
        case MAIN_YAW_CTRL_CMD_ID:
        {
            if (decode_receive_header.data_length == sizeof(main_yaw_ctrl_t))
            {
                memcpy(&new_val, frame + index, sizeof(new_val));
                main_yaw_ctrl.main_yaw = theta_format(new_val.main_yaw);
                main_yaw_ctrl_pending = 1;
                main_yaw_ctrl_last_rx_tick = HAL_GetTick();
                detect_handle(DETECT_YAW_CTRL);
            }
            break;
        }

        /* 目标信息指令 —— 转发给大云台板 */
        case TARGET_INFO_CMD_ID:
        {
            memcpy(&target_info, frame + index, sizeof(target_info_t));
            if (HAL_GetTick() - last_target_info_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
            {
                CANCommSend(target_info_send, (uint8_t *)&target_info);
                last_target_info_tx_tick = HAL_GetTick();
            }
            break;
        }

        case SENTRY_POSTURE_CMD_ID:
        {
            sentry_posture_cmd_t new_val;
            memcpy(&new_val, frame + index, sizeof(sentry_posture_cmd_t));
            if (HAL_GetTick() - last_posture_cmd_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
            {
                CANCommSend(nav_posture_cmd_can, (uint8_t *)&new_val);
                last_posture_cmd_tx_tick = HAL_GetTick();
            }
            break;
        }

        default:
        {
            break;
        }
    }

    /* 喂入 USB 在线检测，并返回整帧长度 */
    detect_handle(DETECT_USB);
    index += decode_receive_header.data_length + 2;
    return index;
}
