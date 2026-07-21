#include "decode_task.h"
#include "decode.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void Decode_Task(void const *arg);

/* 协议解析任务入口：任务层只负责初始化、解包轮询和周期延时。 */
void Decode_Task(void const *arg)
{
    decode_init();

    while (1)
    {
        decode_update();
        osDelay(DECODE_TASK_PERIOD_TIME);
    }
}
