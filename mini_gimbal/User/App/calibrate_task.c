#include "calibrate_task.h"
#include "calibrate.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void Calibrate_Task(void const *pvParameters);

/* 校准任务入口：任务层只负责周期调度，校准流程由 Calibrate 服务完成。 */
void Calibrate_Task(void const *pvParameters)
{
    calibrate_init();

    while (1)
    {
        calibrate_update();
        osDelay(CALIBRATE_CONTROL_TIME);
    }
}
