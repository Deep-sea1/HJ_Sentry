#include "Detect_Task.h"
#include "cmsis_os.h"
#include "bsp_buzzer.h"
#include "bsp_led.h"
#include "FreeRTOS.h"
/* ================================ 宏定义 =============================== */
#define DETECT_TASK_INIT_TIME  (8000)                         // 任务初始化延时 (ms)

/* ============================== 主数据结构 ============================== */
detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];          // 设备检测列表
uint32_t RGB = Green;                                         // LED颜色
uint32_t warning_level  = 0;                                  // 0表示最低警告等级 也就是不警告

/* =============================== 函数定义 =============================== */

/** @brief 初始化设备检测参数 */
static void Detect_Init(uint16_t index, uint32_t threshold_time, uint8_t warning_level){
    detect_list[index].status                = OFFLINE;        // 初始状态为离线
    detect_list[index].last_online_time      = HAL_GetTick();  // 初始化时间戳
    detect_list[index].offline_threshold     = threshold_time; // 离线判断阈值
    detect_list[index].warning_level         = warning_level;  // 警告等级
}

/** @brief 更新设备在线时间戳 */
void Detect_Handle(uint8_t index){
    detect_list[index].last_online_time = HAL_GetTick();       // 更新最后在线时间
}

/** @brief 获取设备在线状态 */
uint8_t Get_Detect_Status(uint8_t index){
    return detect_list[index].status;                          // 返回设备状态
}

/**
 * @brief 离线设备LED提示
 * @note  根据离线数量和警告等级控制RGB灯颜色
 */
void Offline_Warning(uint8_t warning_level)
{
    switch (warning_level) {
        case 0: {RGB = Green  ;}break; // 全在线
        case 1: {RGB = Blue   ;}break; // 超级电容
        case 2: {RGB = Yellow ;}break; // 底盘左侧电机
        case 3: {RGB = Pink   ;}break; // 底盘右侧电机
        case 4: {RGB = Purple ;}break; // 大Yaw电机
        case 5: {RGB = Red    ;}break; // 板件通讯
        default:{RGB = White  ;}break;
    }
    aRGB_led_show(RGB);  // 点灯
}

/**
 * @brief 离线设备LED提示
 * @note  根据离线数量和警告等级控制RGB灯颜色
 */
void Detect_Task(void const*pvParameters){
    vTaskDelay(DETECT_TASK_INIT_TIME);                                        // 任务初始化延时

    Detect_Init(DETECT_CAP, 1000, 1);             // 超级电容 - 警告等级1
    for(uint8_t i = DETECT_CHASSIS_3508_LF; i <= DETECT_CHASSIS_6020_LB; i++) // 底盘左侧电机 - 警告等级2
    {Detect_Init(i, 200, 2);}
    for(uint8_t i = DETECT_CHASSIS_3508_RF; i <= DETECT_CHASSIS_6020_RB; i++) // 底盘右侧电机 - 警告等级3
    {Detect_Init(i, 200, 3);}
    Detect_Init(DETECT_YAW, 200, 4);              // 大Yaw电机 - 警告等级4
    Detect_Init(DETECT_UART, 100, 5);             // 板件通讯 - 警告等级5

    Detect_Init(DETECT_IMU, 200, 4);                    // 底盘 IMU，掉线后自动模式回退到旧 yaw 参考

    while(1){
        warning_level = 0 ;                                                     // 重置计数器、警告等级

        for(uint8_t i = 0; i < DETECT_DEVICE_LIST_LEN; i++)                     // 遍历检测所有设备
        {
            if((HAL_GetTick() - detect_list[i].last_online_time)
                > detect_list[i].offline_threshold)
            {
                detect_list[i].status = OFFLINE;                                // 标记为离线
                warning_level = detect_list[i].warning_level >= warning_level ? // 更新最高警告等级 （取最大值）
                            detect_list[i].warning_level : warning_level;
            }
            else {detect_list[i].status = ONLINE;}                              // 标记为在线
        }
        Offline_Warning(warning_level);                                         // LED提示
        vTaskDelay(40);                                                         // 任务周期40ms
    }
}
