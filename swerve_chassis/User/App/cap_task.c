#include "cap_task.h"
#include "cap.h"
#include "cmsis_os.h"

/**
 * @brief  超级电容任务入口
 * @note   任务层只负责编排调度；控制帧发送、反馈解析和功率计算由 Cap 模块完成。
 */
void Cap_Task(void const *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(CAP_TASK_INIT_TIME);
    cap_init();

    while(1) {
        cap_update();
        osDelay(1000);
    }
}
