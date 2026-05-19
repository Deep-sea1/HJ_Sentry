#ifndef MAIN_GIMBAL_PACKET_H
#define MAIN_GIMBAL_PACKET_H

#include "stdint.h"

extern void rm_queue_data(uint16_t cmd_id, void *buf, uint16_t len);
extern void rm_dequeue_send_data(void *buf, uint16_t len);
extern void encode_send_data(uint16_t cmd_id, void *buf, uint16_t len);

#endif
