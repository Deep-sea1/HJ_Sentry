#ifndef SENTRY_CHASSIS_CALIBRATE_TASK_H
#define SENTRY_CHASSIS_CALIBRATE_TASK_H

#include "calibrate.h"

/** @brief 校准任务入口，由 FreeRTOS 创建并周期调度 */
extern void Calibrate_Task(void const *pvParameters);

#endif
