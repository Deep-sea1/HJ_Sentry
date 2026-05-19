//
// Created by xhuanc on 2022/3/10.
//

#ifndef _DETECTION_H_
#define _DETECTION_H_
#include "Struct_Typedef.h"
#include <stdbool.h>

#define ONLINE 1
#define OFFLINE 0

typedef struct {
    uint32_t  last_online_time;
    uint8_t   status;
    uint32_t  offline_threshold;
    uint8_t   warning_level;
}__packed detect_device_t;

typedef enum {
    // 左前
    DETECT_CHASSIS_3508_LF = 0,
    DETECT_CHASSIS_6020_LF = 1,
    // 左后
    DETECT_CHASSIS_3508_LB = 2,
    DETECT_CHASSIS_6020_LB = 3,
    // 右前
    DETECT_CHASSIS_3508_RF = 4,
    DETECT_CHASSIS_6020_RF = 5,
    // 右后
    DETECT_CHASSIS_3508_RB = 6,
    DETECT_CHASSIS_6020_RB = 7,
    // 大Yaw
    DETECT_YAW             = 8,
    // 板件通讯
    DETECT_UART            = 9,
    // 超级电容
    DETECT_CAP             = 10,
    DETECT_IMU             = 11, // 底盘 BMI088/AHRS 在线状态，供自动模式锁角判断
    // 设备总数
    DETECT_DEVICE_LIST_LEN = 12,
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
