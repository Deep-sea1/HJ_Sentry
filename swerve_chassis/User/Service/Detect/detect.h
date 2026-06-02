#ifndef DETECT_H
#define DETECT_H

#include "struct_typedef.h"

/* ================================ 宏定义 ================================ */
#define ONLINE  1
#define OFFLINE 0

/* ================================ 类型定义 ================================ */
typedef struct
{
    uint32_t last_online_time;   // 最近一次喂狗时间，单位 ms
    uint8_t  status;             // 当前在线状态
    uint32_t offline_threshold;  // 判定离线的超时时间，单位 ms
    uint8_t  warning_level;      // 离线后参与汇总的告警等级
} __packed detect_device_t;

typedef struct
{
    uint32_t offline_threshold;  // 判定离线的超时时间，单位 ms
    uint8_t  warning_level;      // 离线告警等级
} detect_device_config_t;

/* ================================ 设备枚举 =============================== */
typedef enum
{
    DETECT_CHASSIS_3508_LF = 0,  // 左前 3508
    DETECT_CHASSIS_6020_LF = 1,  // 左前 6020
    DETECT_CHASSIS_3508_LB = 2,  // 左后 3508
    DETECT_CHASSIS_6020_LB = 3,  // 左后 6020
    DETECT_CHASSIS_3508_RF = 4,  // 右前 3508
    DETECT_CHASSIS_6020_RF = 5,  // 右前 6020
    DETECT_CHASSIS_3508_RB = 6,  // 右后 3508
    DETECT_CHASSIS_6020_RB = 7,  // 右后 6020
    DETECT_YAW             = 8,  // 大 Yaw
    DETECT_UART            = 9,  // 板间通信
    DETECT_CAP             = 10, // 超级电容
    DETECT_IMU             = 11, // 底盘 BMI088/AHRS 在线状态，供自动模式锁角判断
    DETECT_DEVICE_LIST_LEN = 12,
} detect_device_e;

typedef enum
{
    White  = 0xFFFFFFFF,
    Blue   = 0xFF0000FF,
    Green  = 0xFF00FF00,
    Yellow = 0xFFFFFF00,
    Pink   = 0xFFFF00FF,
    Purple = 0xFF8000FF,
    Orange = 0xFFFF8000,
    Red    = 0xFFFF0000,
} led_color_e;

/* ================================ 初始化与调度 ============================ */
/** @brief 初始化所有受监控设备的离线检测状态 */
extern void detect_init(void);

/** @brief 按设备表扫描离线状态并汇总最高告警等级 */
extern void detect_update(void);

/** @brief 根据当前告警等级刷新指示灯 */
extern void detect_warn(void);

/* ================================ 喂狗与查询 ============================== */
/** @brief 记录指定设备最近一次在线时间 */
extern void detect_handle(uint8_t index);

/** @brief 获取指定设备当前在线状态 */
extern uint8_t get_detect_status(uint8_t index);

/** @brief 获取当前汇总告警等级 */
extern uint8_t get_detect_warning_level(void);

#endif
