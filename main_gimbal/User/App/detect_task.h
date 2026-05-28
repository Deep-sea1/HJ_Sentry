#ifndef DETECT_TASK_H
#define DETECT_TASK_H

/* ================================ 宏定义 ================================ */
/* 等待系统其余任务和外设完成启动，单位 ms */
#define DETECT_TASK_INIT_TIME   8000

/* 离线检测扫描周期，单位 ms */
#define DETECT_TASK_PERIOD_TIME 40

/** @brief 离线检测任务入口，由 FreeRTOS 创建并周期调度 */
extern void Detect_Task(void const *pvParameters);

#endif
