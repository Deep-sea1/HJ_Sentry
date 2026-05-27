#include "imu_task.h"
#include "ins.h"

/* IMU 主任务：完成传感器初始化、姿态解算与在线更新 */
void IMU_Task(void const *pvParameters)
{
    osDelay(INS_TASK_INIT_TIME);
    imu_init_sensor();
    can_comm_instance_t *ins_can = imu_init_runtime();

    while (1)
    {
        imu_wait_for_update();
        imu_handle_dma_result();
        imu_update_attitude();
        imu_publish_state(ins_can);
    }
}