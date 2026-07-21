#include "decode_task.h"
#include "decode.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void Decode_Task(void const *pvParameters);

/**
 * @brief  上位机协议解析任务入口
 * @note   任务层只负责编排调度；USB 解包、CAN 转发和上报由 Decode 服务完成。
 */
void Decode_Task(void const *pvParameters)
{
    decode_init();

    while (1)
    {
        decode_update();
        osDelay(DECODE_TASK_PERIOD_TIME);
    }
}
