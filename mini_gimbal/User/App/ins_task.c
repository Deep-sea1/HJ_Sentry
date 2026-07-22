#include "ins_task.h"
#include "ins.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void INS_Task(void const *pvParameters);

/* INS/IMU 任务入口：保持原启动延时，姿态初始化和更新由 INS 模块完成。 */
void INS_Task(void const *pvParameters)
{
    osDelay(INS_TASK_INIT_TIME);
    ins_init();

    while (1)
    {
        ins_update();
        osDelay(1);
    }
}
