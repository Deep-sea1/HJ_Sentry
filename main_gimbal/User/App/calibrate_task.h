#ifndef MAIN_GIMBAL_CALIBRATE_TASK_H
#define MAIN_GIMBAL_CALIBRATE_TASK_H

/** @brief 校准任务入口，由 FreeRTOS 创建并周期调度 */
extern void Calibrate_Task(void const *pvParameters);

#endif
