#ifndef SENTRY_CHASSIS_INS_TASK_H
#define SENTRY_CHASSIS_INS_TASK_H

#include "ins.h"

/** @brief IMU 主任务入口，由 FreeRTOS 创建并周期调度 */
extern void INS_Task(void const *pvParameters);

#endif
