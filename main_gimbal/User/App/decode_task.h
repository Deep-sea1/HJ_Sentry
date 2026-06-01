#ifndef MAIN_GIMBAL_DECODE_TASK_H
#define MAIN_GIMBAL_DECODE_TASK_H

/* ================================ 宏定义 ================================ */
/* 上位机协议解析任务轮询周期，单位 ms */
#define DECODE_TASK_PERIOD_TIME 1

/** @brief 上位机协议解析任务入口，由 FreeRTOS 创建并周期调度 */
extern void Decode_Task(void const *pvParameters);

#endif
