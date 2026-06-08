#include "detect_task.h"
#include "detect.h"
#include "cmsis_os.h"

/* 设备离线检测任务入口：任务层只保留启动延时、检测更新、告警刷新和周期延时。 */
_Noreturn void Detect_Task(void const *pvParameters)
{
    vTaskDelay(DETECT_TASK_INIT_TIME);
    detect_init();

    while (1)
    {
        detect_update();
        detect_warn();
        vTaskDelay(DETECT_TASK_PERIOD_TIME);
    }
}
