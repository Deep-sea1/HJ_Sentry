#include "chassis_task.h"
#include "chassis.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
_Noreturn void Chassis_Task(void const *argument);

/**
 * @brief  底盘控制任务入口
 * @note   任务层只负责编排调度；模式状态机、舵轮解算、功率限制和安全回退由 Chassis 模块完成。
 */
_Noreturn void Chassis_Task(void const *argument)
{
    osDelay(CHASSIS_TASK_INIT_TIME);
    chassis_init();

    while(1) {
        chassis_update();
        osDelay(1);
    }
}
