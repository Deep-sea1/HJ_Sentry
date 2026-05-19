#include "Detect_Task.h"
#include "cmsis_os.h"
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
        case 0: {RGB = Green;  }break; // 全在线
        case 1: {RGB = Yellow; }break; // 自瞄、导航
        case 2: {RGB = Pink;   }break; // 裁判系统
        case 3: {RGB = Orange; }break; // USB通讯
        case 4: {RGB = Blue;   }break; // 云台电机
        case 5: {RGB = Purple; }break; // 发射机构
        case 6: {RGB = Red;    }break; // 遥控器
        default:{RGB = White;  }break;
    }
    aRGB_led_show(RGB);  // 点灯
}


/**
 * @brief 设备离线检测任务
 * @note   循环检测各设备在线状态并更新LED指示
 */
_Noreturn void Detect_Task(void const*pvParameters){
    vTaskDelay(DETECT_TASK_INIT_TIME);                               // 任务初始化延时

    Detect_Init(DETECT_AUTO_AIM, 200, 1);             // 自瞄 - 警告等级1
    Detect_Init(DETECT_AUTO_CHASSIS_CTRL, 200, 1);    // 上位机底盘控制 - 警告等级1
    Detect_Init(DETECT_YAW_CTRL, 200, 1);             // 上位机大Yaw指令 - 警告等级1

    Detect_Init(DETECT_REFEREE, 200, 2);              // 裁判系统 - 警告等级2
    Detect_Init(DETECT_USB, 200, 3);                  // USB通讯 - 警告等级3

    Detect_Init(DETECT_MINI_GIMBAL_PITCH, 200, 4);    // 云台电机 - 警告等级4
    Detect_Init(DETECT_MINI_GIMBAL_YAW, 200, 4);

    Detect_Init(DETECT_LAUNCHER_3508_FIRE_L, 200, 5); // 发射机构 - 警告等级5
    Detect_Init(DETECT_LAUNCHER_3508_FIRE_R, 200, 5);
    Detect_Init(DETECT_LAUNCHER_2006_TRIGGER, 200,5);

    Detect_Init(DETECT_REMOTE, 100, 6);               // 遥控器 - 警告等级6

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