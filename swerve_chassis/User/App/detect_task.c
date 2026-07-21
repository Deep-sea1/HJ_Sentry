#include "detect_task.h"
#include "detect.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void Detect_Task(void const *pvParameters);

/**
 * @brief  离线检测任务入口
 * @note   任务层只负责编排调度；设备表、超时判断和告警输出由 Detect 服务完成。
 */
void Detect_Task(void const *pvParameters)
{
    osDelay(DETECT_TASK_INIT_TIME);
    detect_init();

    while (1)
    {
        detect_update();
        detect_warn();
        osDelay(DETECT_TASK_PERIOD_TIME);
    }
}
