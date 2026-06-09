#include "host_protocol.h"
#include "string.h"
#include "crc8_crc16.h"
#include "protocol_sentry.h"
#include "cmsis_os.h"
#include "usbd_def.h"

extern void append_crc16_check_sum(uint8_t *pchMessage, uint32_t dwLength);
extern void append_crc8_check_sum(unsigned char *pchMessage, unsigned int dwLength);
extern uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);
extern QueueHandle_t CDC_send_queue;

msg_end_info_t msg_end;

void encode_send_data(uint16_t cmd_id, void *buf, uint16_t len)
{
    msg_end.end1 = END1_SOF;
    msg_end.end2 = END2_SOF;

    static uint8_t send_buf[256];
    static uint8_t seq = 0;
    uint16_t index = 0;
    frame_header_struct_t send_header;

    send_header.SOF = HEADER_SOF;
    send_header.data_length = len;
    send_header.seq = seq++;

    append_crc8_check_sum((uint8_t *)&send_header, sizeof(frame_header_struct_t));
    memcpy(send_buf, (uint8_t *)&send_header, sizeof(frame_header_struct_t));
    index += sizeof(frame_header_struct_t);

    memcpy(send_buf + index, (void *)&cmd_id, sizeof(uint16_t));
    index += sizeof(uint16_t);

    memcpy(send_buf + index, (void *)buf, len);
    index += len;

    append_crc16_check_sum(send_buf, REF_HEADER_CRC_CMDID_LEN + len);
    index += sizeof(uint16_t);

    memcpy(send_buf + index, (void *)&msg_end, sizeof(msg_end_info_t));
    index += sizeof(msg_end_info_t);

    (void)CDC_Transmit_FS(send_buf, index);
}

void rm_queue_data(uint16_t cmd_id, void *buf, uint16_t len)
{
    uint16_t index = 0;
    uint8_t queue_data[128] = {0};

    if (len > (uint16_t)(sizeof(queue_data) - sizeof(uint16_t)))
    {
        return;
    }

    memcpy(queue_data, (void *)&cmd_id, sizeof(uint16_t));
    index += sizeof(uint16_t);
    memcpy(queue_data + index, (void *)buf, len);
    index += len;

    (void)xQueueSend(CDC_send_queue, queue_data, 50);
}

void rm_dequeue_send_data(void *buf, uint16_t len)
{
    uint16_t cmd_id;
    memcpy(&cmd_id, buf, sizeof(uint16_t));

    switch (cmd_id)
    {
        case TARGET_INFO_CMD_ID:
        {
            encode_send_data(TARGET_INFO_CMD_ID, (uint8_t *)buf + sizeof(uint16_t), sizeof(target_info_t));
            break;
        }

        case RECEIVE_COMPETITION_INFO_CMD_ID:
        {
            encode_send_data(
                RECEIVE_COMPETITION_INFO_CMD_ID,
                (uint8_t *)buf + sizeof(uint16_t),
                sizeof(receive_competition_info));
            break;
        }

        default:
        {
            break;
        }
    }
}
