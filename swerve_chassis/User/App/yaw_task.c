#include "yaw_task.h"
#include "yaw.h"
#include "cmsis_os.h"

/**
 * @brief  大Yaw任务入口
 * @note   任务层只负责编排调度；目标角生成、模式切换和电机输出由 Yaw 模块完成。
 */
_Noreturn void Yaw_Task(void const *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(GIMBAL_TASK_INIT_TIME);
    yaw_init();

    while(1) {
        yaw_update();
        vTaskDelay(1);
    }
}
