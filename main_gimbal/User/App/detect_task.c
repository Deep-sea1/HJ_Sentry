#include "detect_task.h"
#include "cmsis_os.h"
#include "bsp_buzzer.h"
#include "bsp_led.h"
#include "FreeRTOS.h"

#define DETECT_TASK_INIT_TIME  (8000)

detect_device_t detect_list[DETECT_DEVICE_LIST_LEN];
uint32_t RGB = Green;
uint32_t warning_level = 0;

static void Detect_Init(uint16_t index, uint32_t threshold_time, uint8_t level)
{
    detect_list[index].status = OFFLINE;
    detect_list[index].last_online_time = HAL_GetTick();
    detect_list[index].offline_threshold = threshold_time;
    detect_list[index].warning_level = level;
}

void Detect_Handle(uint8_t index)
{
    detect_list[index].last_online_time = HAL_GetTick();
}

uint8_t Get_Detect_Status(uint8_t index)
{
    return detect_list[index].status;
}

void Offline_Warning(uint8_t level)
{
    switch (level) {
        case 0: {RGB = Green; } break;
        case 1: {RGB = Red;   } break;
        default:{RGB = White; } break;
    }
    aRGB_led_show(RGB);
}

void Detect_Task(void const *pvParameters)
{
    vTaskDelay(DETECT_TASK_INIT_TIME);

    Detect_Init(DETECT_IMU, 200, 1);

    while (1) {
        warning_level = 0;

        for (uint8_t i = 0; i < DETECT_DEVICE_LIST_LEN; i++) {
            if ((HAL_GetTick() - detect_list[i].last_online_time) > detect_list[i].offline_threshold) {
                detect_list[i].status = OFFLINE;
                warning_level = detect_list[i].warning_level >= warning_level ?
                                detect_list[i].warning_level : warning_level;
            } else {
                detect_list[i].status = ONLINE;
            }
        }

        Offline_Warning(warning_level);
        vTaskDelay(40);
    }
}
