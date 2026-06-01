#include "calibrate_task.h"
#include "calibrate.h"
#include "cmsis_os.h"

/*
*       使用遥控器(适配DJI的白色遥控器)进行校准：
*       第一步:遥控器的两个开关都打到下
*       第二步:两个摇杆打成\../,保存两秒.\.代表左摇杆向右下打.
*       第三步:摇杆打成./\. 开始陀螺仪校准
*              或者摇杆打成'\/' 开始云台校准
*              或者摇杆打成/''\ 开始底盘校准
*/

/** @brief 校准任务入口 */
void Calibrate_Task(void const *pvParameters)
{
    (void)pvParameters;

    calibrate_init();

    while (1)
    {
        calibrate_update();
        osDelay(CALIBRATE_CONTROL_TIME);
    }
}
