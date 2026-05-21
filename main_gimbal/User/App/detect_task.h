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
//    uint8_t enable;
    uint32_t last_online_time;
//    uint32_t current_time;
    uint8_t status;
    uint32_t offline_threshold;
    uint8_t warning_level;
//    void (*offline_handle)(void*);
}__packed detect_device_t;

typedef enum {
    DETECT_IMU = 0,
    DETECT_DEVICE_LIST_LEN,
}Detect_Device_e;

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
}LED_Color_e;

extern detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];
extern void Detect_Task(void const*pvParameters);
extern void Detect_Handle(uint8_t index);

#endif
