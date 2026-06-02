#include "detect.h"
#include "main.h"
#include "bsp_led.h"

/* ================================ 内部函数声明 ============================ */
static void detect_device_init(uint8_t index, uint32_t threshold_time, uint8_t level);
static void offline_warning(uint8_t level);

/* ================================ 设备配置 =============================== */
static const detect_device_config_t detect_device_config[DETECT_DEVICE_LIST_LEN] = {
    [DETECT_CAP]             = {.offline_threshold = 1000, .warning_level = 1}, //超级电容：蓝色
    [DETECT_CHASSIS_3508_LF] = {.offline_threshold = 200,  .warning_level = 2}, //底盘左侧电机：黄色
    [DETECT_CHASSIS_6020_LF] = {.offline_threshold = 200,  .warning_level = 2},
    [DETECT_CHASSIS_3508_LB] = {.offline_threshold = 200,  .warning_level = 2},
    [DETECT_CHASSIS_6020_LB] = {.offline_threshold = 200,  .warning_level = 2},
    [DETECT_CHASSIS_3508_RF] = {.offline_threshold = 200,  .warning_level = 3}, //底盘右侧电机：粉色
    [DETECT_CHASSIS_6020_RF] = {.offline_threshold = 200,  .warning_level = 3},
    [DETECT_CHASSIS_3508_RB] = {.offline_threshold = 200,  .warning_level = 3},
    [DETECT_CHASSIS_6020_RB] = {.offline_threshold = 200,  .warning_level = 3},
    [DETECT_YAW]             = {.offline_threshold = 200,  .warning_level = 4}, //Yaw电机、IMU：紫色
    [DETECT_IMU]             = {.offline_threshold = 200,  .warning_level = 4},
    [DETECT_UART]            = {.offline_threshold = 100,  .warning_level = 5}, //板件通讯：红色
};

/* ================================ 检测状态 =============================== */
static detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];
static uint8_t detect_warning_level = 0;  // 当前所有离线设备中的最高告警等级
static uint32_t detect_led_rgb = Green;   // 当前告警灯颜色

/** @brief 初始化单个受监控设备的离线参数 */
static void detect_device_init(uint8_t index, uint32_t threshold_time, uint8_t level)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return;
    }

    detect_list[index].status = OFFLINE;
    detect_list[index].last_online_time = HAL_GetTick();
    detect_list[index].offline_threshold = threshold_time;
    detect_list[index].warning_level = level;
}

/** @brief 初始化所有受监控设备的离线检测状态 */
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

/** @brief 记录指定设备最近一次在线时间 */
void detect_handle(uint8_t index)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return;
    }

    detect_list[index].last_online_time = HAL_GetTick();
}

/** @brief 获取指定设备当前在线状态 */
uint8_t get_detect_status(uint8_t index)
{
    if (index >= DETECT_DEVICE_LIST_LEN)
    {
        return OFFLINE;
    }

    return detect_list[index].status;
}

/** @brief 获取当前汇总告警等级 */
uint8_t get_detect_warning_level(void)
{
    return detect_warning_level;
}

/** @brief 按设备表扫描离线状态并汇总最高告警等级 */
void detect_update(void)
{
    uint32_t now = HAL_GetTick();

    detect_warning_level = 0;
    for (uint8_t i = 0; i < DETECT_DEVICE_LIST_LEN; i++)
    {
        if ((now - detect_list[i].last_online_time) > detect_list[i].offline_threshold)
        {
            detect_list[i].status = OFFLINE;
            if (detect_list[i].warning_level > detect_warning_level)
            {
                detect_warning_level = detect_list[i].warning_level;
            }
        }
        else
        {
            detect_list[i].status = ONLINE;
        }
    }
}

/** @brief 将告警等级转换为灯效颜色并输出 */
static void offline_warning(uint8_t level)
{
    switch (level)
    {
        case 0:
            detect_led_rgb = Green;
            break;
        case 1:
            detect_led_rgb = Blue;
            break;
        case 2:
            detect_led_rgb = Yellow;
            break;
        case 3:
            detect_led_rgb = Pink;
            break;
        case 4:
            detect_led_rgb = Purple;
            break;
        case 5:
            detect_led_rgb = Red;
            break;
        default:
            detect_led_rgb = White;
            break;
    }

    aRGB_led_show(detect_led_rgb);
}

/** @brief 根据当前告警等级刷新指示灯 */
void detect_warn(void)
{
    offline_warning(detect_warning_level);
}
