//
// Created by xhuanc on 2022/3/10.
//

#ifndef _DETECTION_H_
#define _DETECTION_H_
#include "../Common/struct_typedef.h"
#include <stdbool.h>

#define ONLINE 1
#define OFFLINE 0

typedef struct {
    uint32_t last_online_time;
    uint8_t status;
    uint32_t offline_threshold;
    uint8_t warning_level;
}__packed detect_device_t;

typedef enum {
    DETECT_IMU = 0,
    DETECT_DEVICE_LIST_LEN,
}detect_device_e;

typedef enum
{
    White  = 0xFFFFFFFF,
    Blue   = 0xFF0000FF,
    Green  = 0xFF00FF00,
    Yellow = 0xFFFFFF00,
    Pink   = 0xFFFF00FF,
    Purple = 0xFF8000FF,
    Orange = 0xFFFF8000,
    Red    = 0xFFFF0000
}led_color_e;

extern detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];
extern void Detect_Task(void const*pvParameters);
extern void detect_handle(uint8_t index);

#endif
