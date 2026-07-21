#include "mini_gimbal_task.h"
#include "mini_gimbal.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
_Noreturn void Mini_Gimbal_Task(void const *pvParameters);

/**
 * @brief  小云台控制任务入口
 * @note   任务层只负责编排调度；模式状态机、闭环控制和板间通信由 MiniGimbal 模块完成。
 */
_Noreturn void Mini_Gimbal_Task(void const *pvParameters)
{
    mini_gimbal_init();
    osDelay(MINI_GIMBAL_TASK_INIT_TIME);

    while (1)
    {
        mini_gimbal_info_update();

        vTaskSuspendAll();
        mini_gimbal_control_update();
        xTaskResumeAll();

        osDelay(1);
    }
}
