#include "calibrate_task.h"
#include "calibrate.h"
#include "cmsis_os.h"

/* ================================ 函数声明 ================================ */
void Calibrate_Task(void const *pvParameters);

/* 遥控器校准流程：
 * 两个开关都打到下，摇杆保持 \../ 两秒进入标定窗口；
 * 再用 ./\.、\/'、/''\ 分别触发陀螺仪、云台、底盘校准。
 */

/** @brief 校准任务入口 */
void Calibrate_Task(void const *pvParameters)
{
    calibrate_init();

    while (1)
    {
        calibrate_update();
        osDelay(CALIBRATE_CONTROL_TIME);
    }
}
