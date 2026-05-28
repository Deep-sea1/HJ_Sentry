#ifndef INS_TASK_H
#define INS_TASK_H

/** @brief INS 主任务入口，由 FreeRTOS 创建并周期调度 */
extern void INS_Task(void const *pvParameters);

#endif
