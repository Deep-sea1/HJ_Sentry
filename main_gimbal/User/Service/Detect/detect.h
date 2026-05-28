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
    uint32_t offline_threshold;  // 判定离线的超时时间，单位 ms
    uint8_t  status;             // 当前在线状态
    uint8_t  warning_level;      // 离线后参与汇总的告警等级
} __packed detect_device_t;

/* ================================ 设备配置 =============================== */
typedef struct
{
    uint32_t offline_threshold;  // 判定离线的超时时间，单位 ms
    uint8_t  warning_level;      // 离线告警等级
} detect_device_config_t;

typedef enum
{
    DETECT_IMU = 0,
    DETECT_DEVICE_LIST_LEN,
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

/* ================================ 内部流程接口 ============================ */
/** @brief 初始化单个受监控设备的离线参数 */
extern void detect_device_init(uint8_t index, uint32_t threshold_time, uint8_t level);

/** @brief 将告警等级转换为灯效颜色并输出 */
extern void offline_warning(uint8_t level);

#endif
