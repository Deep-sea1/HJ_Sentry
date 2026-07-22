#include "detect.h"
#include "cmsis_os.h"
#include "bsp_led.h"

/* ============================== 内部函数声明 ============================== */
static void detect_device_init(uint8_t index, uint32_t threshold_time, uint8_t warning_level);
static void offline_warning(uint8_t warning_level);

/* ============================== 设备配置 ============================== */
static const detect_device_config_t detect_device_config[DETECT_DEVICE_LIST_LEN] = {
    [DETECT_AUTO_AIM]                = {.offline_threshold = 200, .warning_level = 1}, // 自瞄、导航
    [DETECT_AUTO_CHASSIS_CTRL]       = {.offline_threshold = 200, .warning_level = 1},
    [DETECT_YAW_CTRL]                = {.offline_threshold = 200, .warning_level = 1},
    [DETECT_EXTERNAL_IMU]            = {.offline_threshold = 100, .warning_level = 4},
    [DETECT_REFEREE]                 = {.offline_threshold = 200, .warning_level = 2}, // 裁判系统
    [DETECT_USB]                     = {.offline_threshold = 200, .warning_level = 3}, // USB通讯
    [DETECT_MINI_GIMBAL_PITCH]       = {.offline_threshold = 200, .warning_level = 4}, // 云台电机
    [DETECT_MINI_GIMBAL_YAW]         = {.offline_threshold = 200, .warning_level = 4},
    [DETECT_LAUNCHER_3508_FIRE_L]    = {.offline_threshold = 200, .warning_level = 5}, // 发射机构
    [DETECT_LAUNCHER_3508_FIRE_R]    = {.offline_threshold = 200, .warning_level = 5},
    [DETECT_LAUNCHER_2006_TRIGGER]   = {.offline_threshold = 200, .warning_level = 5},
    [DETECT_REMOTE]                  = {.offline_threshold = 100, .warning_level = 6}, // 遥控器
};

/* ============================== 主数据结构 ============================== */
static detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];          // 设备检测列表
static uint32_t detect_led_rgb = Green;                              // LED颜色
static uint8_t detect_warning_level = 0;                             // 当前最高警告等级

/* =============================== 函数定义 =============================== */

/** @brief 初始化设备检测参数 */
static void detect_device_init(uint8_t index, uint32_t threshold_time, uint8_t warning_level)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return;
    }

    detect_list[index].status = OFFLINE;
    detect_list[index].last_online_time = HAL_GetTick();
    detect_list[index].offline_threshold = threshold_time;
    detect_list[index].warning_level = warning_level;
}

/** @brief 更新设备在线时间戳 */
void detect_handle(uint8_t index)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return;
    }

    detect_list[index].last_online_time = HAL_GetTick();
}

/** @brief 获取设备在线状态 */
uint8_t get_detect_status(uint8_t index)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return OFFLINE;
    }

    return detect_list[index].status;
}

/** @brief 获取当前最高告警等级 */
uint8_t get_detect_warning_level(void)
{
    return detect_warning_level;
}

/** @brief 离线设备LED提示 */
static void offline_warning(uint8_t warning_level)
{
    switch (warning_level) {
        case 0: {detect_led_rgb = Green;  }break; // 全在线
        case 1: {detect_led_rgb = Yellow; }break; // 自瞄、导航
        case 2: {detect_led_rgb = Pink;   }break; // 裁判系统
        case 3: {detect_led_rgb = Orange; }break; // USB通讯
        case 4: {detect_led_rgb = Blue;   }break; // 云台电机
        case 5: {detect_led_rgb = Purple; }break; // 发射机构
        case 6: {detect_led_rgb = Red;    }break; // 遥控器
        default:{detect_led_rgb = White;  }break;
    }
    aRGB_led_show(detect_led_rgb);
}

/** @brief 初始化设备离线检测 */
void detect_init(void)
{
    for (uint8_t i = 0; i < DETECT_DEVICE_LIST_LEN; i++)
    {
        detect_device_init(
            i,
            detect_device_config[i].offline_threshold,
            detect_device_config[i].warning_level);
    }
}

/** @brief 更新设备离线状态 */
void detect_update(void)
{
    uint32_t now = HAL_GetTick();

    detect_warning_level = 0;
    for(uint8_t i = 0; i < DETECT_DEVICE_LIST_LEN; i++)
    {
        if((now - detect_list[i].last_online_time) > detect_list[i].offline_threshold)
        {
            detect_list[i].status = OFFLINE;
            detect_warning_level = detect_list[i].warning_level >= detect_warning_level ?
                        detect_list[i].warning_level : detect_warning_level;
        }
        else {detect_list[i].status = ONLINE;}
    }
}

/** @brief 刷新离线告警灯效 */
void detect_warn(void)
{
    offline_warning(detect_warning_level);
}

