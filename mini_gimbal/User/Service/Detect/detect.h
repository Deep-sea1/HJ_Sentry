#ifndef _DETECTION_H_
#define _DETECTION_H_

/* ================================ 头文件 =============================== */
#include "Struct_Typedef.h"
#include <stdbool.h>

/* ================================ 宏定义 ================================ */
#define ONLINE   1                                                   // 在线状态
#define OFFLINE  0                                                   // 离线状态
#define DETECT_TASK_INIT_TIME    (8000)                              // 任务初始化延时 (ms)
#define DETECT_TASK_PERIOD_TIME  (40)                                // 任务周期 (ms)

/* ============================== 结构体定义 ============================== */
typedef struct {
    uint32_t last_online_time;                                      // 最后在线时间戳
    uint8_t  status;                                                // 设备状态
    uint32_t offline_threshold;                                     // 离线判断阈值
    uint8_t  warning_level;                                         // 警告等级
}__packed detect_device_t;

/* ============================== 枚举定义 ============================== */
typedef enum {
    DETECT_MINI_GIMBAL_PITCH = 0,                                   // Pitch电机
    DETECT_MINI_GIMBAL_YAW,                                         // Yaw电机

    DETECT_LAUNCHER_3508_FIRE_L,                                    // 左摩擦轮
    DETECT_LAUNCHER_3508_FIRE_R,                                    // 右摩擦轮
    DETECT_LAUNCHER_2006_TRIGGER,                                   // 拨盘电机

    DETECT_REMOTE,                                                  // 遥控器

    DETECT_AUTO_AIM,                                                // 自瞄
    DETECT_AUTO_CHASSIS_CTRL,                                       // 上位机底盘控制
    DETECT_YAW_CTRL,                                                // 上位机大Yaw指令

    DETECT_REFEREE,                                                 // 裁判系统

    DETECT_USB,                                                     // USB通讯

    DETECT_DEVICE_LIST_LEN,                                         // 设备总数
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

/* ============================== 外部变量 ============================== */
extern detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];         // 设备检测列表

/* =============================== 函数声明 =============================== */
void detect_init(void);                                           // 初始化设备离线检测
void detect_update(void);                                         // 更新设备离线状态
void Detect_Handle(uint8_t index);                                  // 更新设备在线时间戳
uint8_t Get_Detect_Status(uint8_t index);                           // 获取设备在线状态

#endif
