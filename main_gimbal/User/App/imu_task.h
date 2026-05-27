#ifndef _ATTI_H_
#define _ATTI_H_

/* IMU 主任务：完成 BMI088 初始化、姿态解算与数据更新 */
extern void IMU_Task(void const *pvParameters);

#endif
