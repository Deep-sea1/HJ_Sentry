#include "ins_task.h"
#include "ins.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void INS_Task(void const *pvParameters);

/**
 * @brief  INS 主任务入口
 * @note   任务层只负责编排调度；BMI088 采样、AHRS 解算和 CAN 发布由 INS 模块完成。
 */
void INS_Task(void const *pvParameters)
{
    /* 等待其他板级外设完成上电初始化，避免 BMI088 和 CAN 初始化抢占启动窗口。 */
    osDelay(INS_TASK_INIT_TIME);
    ins_init();

    while (1)
    {
        /* INS 的任务周期由 BMI088 数据就绪中断驱动，不额外用固定延时造周期。 */
        ins_wait_update();
        ins_update();
        ins_publish();
    }
}
