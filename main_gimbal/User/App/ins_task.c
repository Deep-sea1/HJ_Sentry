#include "ins_task.h"
#include "ins.h"
#include "cmsis_os.h"

/* IMU 主任务：完成传感器初始化、姿态解算与在线更新 */
void INS_Task(void const *pvParameters)
{
    osDelay(INS_TASK_INIT_TIME);
    ins_init();

    while (1)
    {
        ins_wait_update();
        ins_update();
        ins_publish();
    }
}