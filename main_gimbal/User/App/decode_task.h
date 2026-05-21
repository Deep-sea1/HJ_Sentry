#ifndef MAIN_GIMBAL_DECODE_TASK_H
#define MAIN_GIMBAL_DECODE_TASK_H

#include "protocol_sentry.h"

extern void Decode_Task(void const *arg);
extern void usb_receiver(uint8_t *buf, uint32_t len);
extern volatile sentry_posture_cmd_t current_sentry_posture_cmd;
extern volatile uint8_t sentry_posture_cmd_updated;

#endif
