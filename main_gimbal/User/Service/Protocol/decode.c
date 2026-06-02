#include "decode.h"
#include "main.h"
#include "string.h"
#include "crc8_crc16.h"
#include "fifo.h"
#include "cmsis_os.h"
#include "can_common.h"
#include "detect.h"
#include "host_protocol.h"

/* ================================ 内部全貌声明 ============================ */
static void usb_fifo_init(void);
static void nav_can_init(void);
static void nav_can_periodic_forward(void);
static void decode_unpack_fifo_data(void);
static uint16_t decode_data_solve(uint8_t *frame);
void decode_init(void);
void decode_update(void);
void usb_receiver(uint8_t *buf, uint32_t len);

/* ================================ 外部依赖 =============================== */
extern CAN_HandleTypeDef hcan2;

/* ================================ CAN 转发实例 ============================ */
static can_comm_instance_t *nav_chassis_ctrl_can;
static can_comm_instance_t *nav_mode_ctrl_can;
static can_comm_instance_t *nav_posture_cmd_can;
static can_comm_instance_t *nav_posture_cmd_rx;
static can_comm_instance_t *nav_target_info_rx;
static can_comm_instance_t *nav_competition_info_rx;

/* ================================ 协议解析状态 ============================ */
static fifo_s_t usb_fifo;
static uint8_t usb_fifo_buf[512];
static unpack_data_t decode_unpack_obj;
static frame_header_struct_t decode_receive_header;
static target_info_t new_target_info;
static receive_competition_info new_competition_info;

/* ================================ CAN 转发状态 ============================ */
static auto_chassis_ctrl_t last_auto_chassis_ctrl;
static mode_control_t last_mode_ctrl;
static sentry_posture_cmd_t last_posture_cmd;

static uint8_t nav_forward_inited = 0;
static uint8_t mode_ctrl_valid = 0;
static uint8_t posture_cmd_valid = 0;
static uint32_t last_mode_ctrl_tx_tick = 0;
static uint32_t last_posture_cmd_tx_tick = 0;

/** @brief 初始化 USB FIFO */
static void usb_fifo_init(void)
{
    fifo_s_init(&usb_fifo, usb_fifo_buf, sizeof(usb_fifo_buf));
}

/** @brief 初始化导航 CAN 转发收发实例 */
static void nav_can_init(void)
{
    can_init_config_t chassis_ctrl_config = {
        .can_handle = &hcan2, .tx_id = CAN_NAV_CHASSIS_CTRL,
        .rx_id = 0, .send_data_len = sizeof(auto_chassis_ctrl_t), .recv_data_len = 0
    };
    can_init_config_t mode_ctrl_config = {
        .can_handle = &hcan2, .tx_id = CAN_NAV_MODE_CTRL,
        .rx_id = 0, .send_data_len = sizeof(mode_control_t), .recv_data_len = 0
    };
    can_init_config_t posture_cmd_config = {
        .can_handle = &hcan2, .tx_id = CAN_NAV_POSTURE_CMD,
        .rx_id = 0, .send_data_len = sizeof(sentry_posture_cmd_t), .recv_data_len = 0
    };
    can_init_config_t posture_cmd_rx_config = {
        .can_handle = &hcan2, .rx_id = CAN_NAV_POSTURE_CMD,
        .tx_id = 0, .recv_data_len = sizeof(sentry_posture_cmd_t), .send_data_len = 0
    };
    can_init_config_t target_info_rx_config = {
        .can_handle = &hcan2, .rx_id = CAN_NAV_TARGET_INFO,
        .tx_id = 0, .recv_data_len = sizeof(target_info_t), .send_data_len = 0
    };
    can_init_config_t competition_info_rx_config = {
        .can_handle = &hcan2, .rx_id = CAN_NAV_COMPETITION_INFO,
        .tx_id = 0, .recv_data_len = sizeof(receive_competition_info), .send_data_len = 0
    };

    nav_chassis_ctrl_can    = can_comm_init(&chassis_ctrl_config);
    nav_mode_ctrl_can       = can_comm_init(&mode_ctrl_config);
    nav_posture_cmd_can     = can_comm_init(&posture_cmd_config);
    nav_posture_cmd_rx      = can_comm_init(&posture_cmd_rx_config);
    nav_target_info_rx      = can_comm_init(&target_info_rx_config);
    nav_competition_info_rx = can_comm_init(&competition_info_rx_config);
}

/** @brief 周期补发需要可靠转发的导航控制量 */
static void nav_can_periodic_forward(void)
{
    uint32_t now = HAL_GetTick();

    if (mode_ctrl_valid && (now - last_mode_ctrl_tx_tick >= NAV_RELIABLE_FORWARD_PERIOD_MS))
    {
        CANCommSend(nav_mode_ctrl_can, (uint8_t *)&last_mode_ctrl);
        last_mode_ctrl_tx_tick = now;
    }

    if (posture_cmd_valid && (now - last_posture_cmd_tx_tick >= NAV_RELIABLE_FORWARD_PERIOD_MS))
    {
        CANCommSend(nav_posture_cmd_can, (uint8_t *)&last_posture_cmd);
        last_posture_cmd_tx_tick = now;
    }
}

/** @brief 从 USB FIFO 中按协议帧格式解包数据 */
static void decode_unpack_fifo_data(void)
{
    uint8_t byte = 0;
    uint8_t sof = HEADER_SOF;
    unpack_data_t *p_obj = &decode_unpack_obj;

    while (fifo_s_used(&usb_fifo))
    {
        byte = fifo_s_get(&usb_fifo);

        switch (p_obj->unpack_step)
        {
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

            case STEP_LENGTH_LOW:
            {
                p_obj->data_len = byte;
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_LENGTH_HIGH;
            }
                break;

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

            case STEP_FRAME_SEQ:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;
                p_obj->unpack_step = STEP_HEADER_CRC8;
            }
                break;

            case STEP_HEADER_CRC8:
            {
                p_obj->protocol_packet[p_obj->index++] = byte;

                if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
                {
                    if (verify_crc8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE))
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

                    if (verify_crc16_check_sum(
                            p_obj->protocol_packet,
                            REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
                    {
                        decode_data_solve(p_obj->protocol_packet);
                    }
                }
            }
                break;

            default:
            {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index = 0;
            }
                break;
        }
    }
}

/* 变化才转发的辅助宏 */
#define FORWARD_IF_CHANGED(can_inst, new_val, last_val, type) \
    do { \
        if (nav_forward_inited == 0 || memcmp(&(new_val), &(last_val), sizeof(type)) != 0) \
        { \
            CANCommSend((can_inst), (uint8_t *)&(new_val)); \
            (last_val) = (new_val); \
        } \
    } while (0)

/** @brief 解析一帧上位机命令并转发到 CAN */
static uint16_t decode_data_solve(uint8_t *frame)
{
    uint8_t index = 0;
    uint16_t cmd_id = 0;

    memcpy(&decode_receive_header, frame, sizeof(frame_header_struct_t));
    index += sizeof(frame_header_struct_t);
    memcpy(&cmd_id, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    switch (cmd_id)
    {
        case CHASSIS_CTRL_CMD_ID:
        {
            auto_chassis_ctrl_t new_val;
            memcpy(&new_val, frame + index, sizeof(new_val));
            FORWARD_IF_CHANGED(nav_chassis_ctrl_can, new_val, last_auto_chassis_ctrl, auto_chassis_ctrl_t);
            detect_handle(DETECT_HOST_RX);
            break;
        }

        case ROBOT_MODE_ID:
        {
            mode_control_t new_val;
            memcpy(&new_val, frame + index, sizeof(new_val));
            last_mode_ctrl = new_val;
            mode_ctrl_valid = 1;
            if (HAL_GetTick() - last_mode_ctrl_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
            {
                CANCommSend(nav_mode_ctrl_can, (uint8_t *)&new_val);
                last_mode_ctrl_tx_tick = HAL_GetTick();
            }
            detect_handle(DETECT_HOST_RX);
            break;
        }

        case SENTRY_POSTURE_CMD_ID:
        {
            sentry_posture_cmd_t new_val;
            memcpy(&new_val, frame + index, sizeof(new_val));
            last_posture_cmd = new_val;
            posture_cmd_valid = 1;
            if (HAL_GetTick() - last_posture_cmd_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
            {
                CANCommSend(nav_posture_cmd_can, (uint8_t *)&new_val);
                last_posture_cmd_tx_tick = HAL_GetTick();
            }
            detect_handle(DETECT_HOST_RX);
            break;
        }

        default:
        {
            break;
        }
    }

    nav_forward_inited = 1;
    index += decode_receive_header.data_length + 2;
    return index;
}

/** @brief 初始化 USB 解包缓存和导航 CAN 转发实例 */
void decode_init(void)
{
    usb_fifo_init();
    nav_can_init();
    memset(&last_auto_chassis_ctrl, 0, sizeof(last_auto_chassis_ctrl));
    memset(&last_mode_ctrl, 0, sizeof(last_mode_ctrl));
    memset(&last_posture_cmd, 0, sizeof(last_posture_cmd));
}

/** @brief 从 USB FIFO 解包上位机数据并处理 CAN/USB 转发 */
void decode_update(void)
{
    portENTER_CRITICAL();
    decode_unpack_fifo_data();
    portEXIT_CRITICAL();

    if (nav_target_info_rx->update_flag)
    {
        memcpy(&new_target_info, CANCommGet(nav_target_info_rx), sizeof(target_info_t));
        encode_send_data(TARGET_INFO_CMD_ID, &new_target_info, sizeof(target_info_t));
        detect_handle(DETECT_MINI_GIMBAL_RX);
    }

    if (nav_competition_info_rx->update_flag)
    {
        memcpy(&new_competition_info, CANCommGet(nav_competition_info_rx), sizeof(receive_competition_info));
        encode_send_data(RECEIVE_COMPETITION_INFO_CMD_ID, &new_competition_info, sizeof(receive_competition_info));
        detect_handle(DETECT_MINI_GIMBAL_RX);
    }

    nav_can_periodic_forward();
}

/** @brief 写入 USB CDC 接收到的原始数据 */
void usb_receiver(uint8_t *buf, uint32_t len)
{
    fifo_s_puts(&usb_fifo, (char *)buf, len);
}