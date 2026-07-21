#include "ins_task.h"
#include "ins.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void INS_Task(void const *pvParameters);

/**
 * @brief  IMU 主任务入口
 * @note   任务层只负责编排调度；BMI088 采样、AHRS 解算和在线检测由 INS 模块完成。
 */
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
