#include "calibrate.h"
#include "string.h"
#include "cmsis_os.h"

#include "bsp_adc.h"
#include "bsp_buzzer.h"
#include "bsp_flash.h"
#include "bsp_rc.h"
#include "remote.h"
#include "ins.h"

/* ================================ 宏定义 ================================ */
#define FLASH_WRITE_BUF_LENGHT  (sizeof(head_cali_t) + sizeof(gimbal_cali_t) + sizeof(imu_cali_t) * 3  + CALI_LIST_LENGHT * 4)

/* ================================ 函数声明 =============================== */
static void RC_cmd_to_calibrate(void);
static void cali_data_read(void);
static void cali_data_write(void);
static bool_t cali_head_hook(uint32_t *cali, bool_t cmd);
static bool_t cali_gyro_hook(uint32_t *cali, bool_t cmd);
static bool_t cali_gimbal_hook(uint32_t *cali, bool_t cmd);
void calibrate_init(void);
void calibrate_update(void);
void cali_param_init(void);
int8_t get_control_temperature(void);
void get_flash_latitude(float *latitude);

/* ================================ 运行状态 =============================== */
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t calibrate_task_stack;
#endif

extern rc_ctrl_t rc_ctrl;
static const rc_ctrl_t *calibrate_RC;
static uint16_t buzzer_time;
static uint16_t rc_cmd_time;
static uint8_t rc_action_flag;

head_cali_t     head_cali;
gimbal_cali_t   gimbal_cali;
imu_cali_t      accel_cali;
imu_cali_t      gyro_cali;

static uint8_t flash_write_buf[FLASH_WRITE_BUF_LENGHT];

static cali_sensor_t cali_sensor[CALI_LIST_LENGHT];

static const uint8_t cali_name[CALI_LIST_LENGHT][3] = {"HD", "GM", "GYR", "ACC"};

static uint32_t *cali_sensor_buf[CALI_LIST_LENGHT] = {
        (uint32_t *)&head_cali, (uint32_t *)&gimbal_cali,
        (uint32_t *)&gyro_cali, (uint32_t *)&accel_cali,
};

static uint8_t cali_sensor_size[CALI_LIST_LENGHT] =
        {
                sizeof(head_cali_t) / 4, sizeof(gimbal_cali_t) / 4,
                sizeof(imu_cali_t) / 4, sizeof(imu_cali_t) / 4
        };

static void *cali_hook_fun[CALI_LIST_LENGHT] = {cali_head_hook, cali_gimbal_hook, cali_gyro_hook, NULL};

static uint32_t calibrate_systemTick;

/**
 * @brief  遥控器组合键标定状态机
 * @note   先进入标定窗口，再按摇杆组合选择云台、陀螺仪或底盘标定。
 */
static void RC_cmd_to_calibrate(void)
{
    static const uint8_t BEGIN_FLAG   = 1;
    static const uint8_t GIMBAL_FLAG  = 2;
    static const uint8_t GYRO_FLAG    = 3;
    static const uint8_t CHASSIS_FLAG = 4;

    static uint8_t  i;
    static uint32_t rc_cmd_systemTick = 0;

    if (calibrate_RC == NULL)
    {
        return;
    }

    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        if (cali_sensor[i].cali_cmd)
        {
            buzzer_time = 0;
            rc_cmd_time = 0;
            rc_action_flag = 0;
            return;
        }
    }

    if (rc_action_flag == 0 && rc_cmd_time > RC_CMD_LONG_TIME)
    {
        rc_cmd_systemTick = xTaskGetTickCount();
        rc_action_flag = BEGIN_FLAG;
        rc_cmd_time = 0;
    }
    else if (rc_action_flag == GIMBAL_FLAG && rc_cmd_time > RC_CMD_LONG_TIME)
    {
        rc_action_flag = 0;
        rc_cmd_time = 0;
        cali_sensor[CALI_GIMBAL].cali_cmd = 1;
        cali_buzzer_off();
    }
    else if (rc_action_flag == GYRO_FLAG && rc_cmd_time > RC_CMD_LONG_TIME)
    {
        rc_action_flag = 0;
        rc_cmd_time = 0;
        cali_sensor[CALI_GYRO].cali_cmd = 1;
        head_cali.temperature = (int8_t)(cali_get_mcu_temperature()) + 10;
        if (head_cali.temperature > (int8_t)(GYRO_CONST_MAX_TEMP))
        {
            head_cali.temperature = (int8_t)(GYRO_CONST_MAX_TEMP);
        }
        cali_buzzer_off();
    }
    else if (rc_action_flag == CHASSIS_FLAG && rc_cmd_time > RC_CMD_LONG_TIME)
    {
        rc_action_flag = 0;
        rc_cmd_time = 0;
        cali_buzzer_off();
    }

    if (calibrate_RC->rc.ch[0] < -RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[1] < -RC_CALI_VALUE_HOLE &&
        calibrate_RC->rc.ch[2] > RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[3] < -RC_CALI_VALUE_HOLE &&
        switch_is_down(calibrate_RC->rc.s[0]) && switch_is_down(calibrate_RC->rc.s[1]) && rc_action_flag == 0)
    {
        rc_cmd_time++;
    }
    else if (calibrate_RC->rc.ch[0] > RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[1] > RC_CALI_VALUE_HOLE &&
             calibrate_RC->rc.ch[2] < -RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[3] > RC_CALI_VALUE_HOLE &&
             switch_is_down(calibrate_RC->rc.s[0]) && switch_is_down(calibrate_RC->rc.s[1]) && rc_action_flag != 0)
    {
        rc_cmd_time++;
        rc_action_flag = GIMBAL_FLAG;
    }
    else if (calibrate_RC->rc.ch[0] > RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[1] < -RC_CALI_VALUE_HOLE &&
             calibrate_RC->rc.ch[2] < -RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[3] < -RC_CALI_VALUE_HOLE &&
             switch_is_down(calibrate_RC->rc.s[0]) && switch_is_down(calibrate_RC->rc.s[1]) && rc_action_flag != 0)
    {
        rc_cmd_time++;
        rc_action_flag = GYRO_FLAG;
    }
    else if (calibrate_RC->rc.ch[0] < -RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[1] > RC_CALI_VALUE_HOLE &&
             calibrate_RC->rc.ch[2] > RC_CALI_VALUE_HOLE && calibrate_RC->rc.ch[3] > RC_CALI_VALUE_HOLE &&
             switch_is_down(calibrate_RC->rc.s[0]) && switch_is_down(calibrate_RC->rc.s[1]) && rc_action_flag != 0)
    {
        rc_cmd_time++;
        rc_action_flag = CHASSIS_FLAG;
    }
    else
    {
        rc_cmd_time = 0;
    }

    calibrate_systemTick = xTaskGetTickCount();

    if (calibrate_systemTick - rc_cmd_systemTick > CALIBRATE_END_TIME)
    {
        rc_action_flag = 0;
        return;
    }
    else if (calibrate_systemTick - rc_cmd_systemTick > RC_CALI_BUZZER_MIDDLE_TIME &&
             rc_cmd_systemTick != 0 && rc_action_flag != 0)
    {
        rc_cali_buzzer_middle_on();
    }
    else if (calibrate_systemTick - rc_cmd_systemTick > 0 &&
             rc_cmd_systemTick != 0 && rc_action_flag != 0)
    {
        rc_cali_buzzer_start_on();
    }

    if (rc_action_flag != 0)
    {
        buzzer_time++;
    }

    if (buzzer_time > RCCALI_BUZZER_CYCLE_TIME && rc_action_flag != 0)
    {
        buzzer_time = 0;
    }
    if (buzzer_time > RC_CALI_BUZZER_PAUSE_TIME && rc_action_flag != 0)
    {
        cali_buzzer_off();
    }
}

/** @brief 从 Flash 读取全部标定数据 */
static void cali_data_read(void)
{
    uint8_t flash_read_buf[CALI_SENSOR_HEAD_LEGHT * 4];
    uint8_t i = 0;
    uint16_t offset = 0;
    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        cali_flash_read(FLASH_USER_ADDR + offset, cali_sensor[i].flash_buf, cali_sensor[i].flash_len);

        offset += cali_sensor[i].flash_len * 4;

        cali_flash_read(FLASH_USER_ADDR + offset, (uint32_t *)flash_read_buf, CALI_SENSOR_HEAD_LEGHT);

        cali_sensor[i].name[0] = flash_read_buf[0];
        cali_sensor[i].name[1] = flash_read_buf[1];
        cali_sensor[i].name[2] = flash_read_buf[2];
        cali_sensor[i].cali_done = flash_read_buf[3];

        offset += CALI_SENSOR_HEAD_LEGHT * 4;

        if (cali_sensor[i].cali_done != CALIED_FLAG && cali_sensor[i].cali_hook != NULL)
        {
            cali_sensor[i].cali_cmd = 1;
        }
    }
}

/** @brief 将全部标定数据写入 Flash */
static void cali_data_write(void)
{
    uint8_t i = 0;
    uint16_t offset = 0;

    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        memcpy((void *)(flash_write_buf + offset), (void *)cali_sensor[i].flash_buf, cali_sensor[i].flash_len * 4);
        offset += cali_sensor[i].flash_len * 4;

        memcpy((void *)(flash_write_buf + offset), (void *)cali_sensor[i].name, CALI_SENSOR_HEAD_LEGHT * 4);
        offset += CALI_SENSOR_HEAD_LEGHT * 4;
    }

    cali_flash_erase(FLASH_USER_ADDR,1);
    cali_flash_write(FLASH_USER_ADDR, (uint32_t *)flash_write_buf, (FLASH_WRITE_BUF_LENGHT + 3) / 4);
}

/** @brief 生成头部标定信息 */
static bool_t cali_head_hook(uint32_t *cali, bool_t cmd)
{
    head_cali_t *local_cali_t = (head_cali_t *)cali;
    if (cmd == CALI_FUNC_CMD_INIT)
    {
//        memcpy(&head_cali, local_cali_t, sizeof(head_cali_t));

        return 1;
    }

    local_cali_t->self_id = SELF_ID;
    local_cali_t->temperature = (int8_t)(cali_get_mcu_temperature()) + 10;
    if (local_cali_t->temperature > (int8_t)(GYRO_CONST_MAX_TEMP))
    {
        local_cali_t->temperature = (int8_t)(GYRO_CONST_MAX_TEMP);
    }

    local_cali_t->firmware_version = FIRMWARE_VERSION;
    local_cali_t->latitude = 22.0f;

    return 1;
}

/**
 * @brief  陀螺仪标定钩子
 * @note   标定期间失能遥控，完成后恢复遥控并保存零漂。
 */
static bool_t cali_gyro_hook(uint32_t *cali, bool_t cmd)
{
    imu_cali_t *local_cali_t = (imu_cali_t *)cali;
    if (cmd == CALI_FUNC_CMD_INIT)
    {
        gyro_set_cali(local_cali_t->scale, local_cali_t->offset);

        return 0;
    }
    else if (cmd == CALI_FUNC_CMD_ON)
    {
        static uint16_t count_time = 0;
        gyro_cali_fun(local_cali_t->scale, local_cali_t->offset, &count_time);
        if (count_time > GYRO_CALIBRATE_TIME)
        {
            count_time = 0;
            cali_buzzer_off();
            gyro_cali_enable_control();
            return 1;
        }
        else
        {
            gyro_cali_disable_control();
            imu_start_buzzer();

            return 0;
        }
    }

    return 0;
}

/** @brief 云台标定钩子 */
static bool_t cali_gimbal_hook(uint32_t *cali, bool_t cmd)
{

    gimbal_cali_t *local_cali_t = (gimbal_cali_t *)cali;
    if (cmd == CALI_FUNC_CMD_INIT)
    {
//        set_cali_gimbal_hook(local_cali_t->yaw_offset, local_cali_t->pitch_offset,
//                             local_cali_t->yaw_max_angle, local_cali_t->yaw_min_angle,
//                             local_cali_t->pitch_max_angle, local_cali_t->pitch_min_angle);

        return 0;
    }
    else if (cmd == CALI_FUNC_CMD_ON)
    {
//        if (cmd_cali_gimbal_hook(&local_cali_t->yaw_offset, &local_cali_t->pitch_offset,
//                                 &local_cali_t->yaw_max_angle, &local_cali_t->yaw_min_angle,
//                                 &local_cali_t->pitch_max_angle, &local_cali_t->pitch_min_angle))
//        {
            cali_buzzer_off();

            return 1;
//        }
//        else
        {
            gimbal_start_buzzer();

            return 0;
        }
    }

    return 0;
}

/** @brief 初始化校准服务运行期依赖 */
void calibrate_init(void)
{
    calibrate_RC = &rc_ctrl;
}

/** @brief 处理一轮遥控触发、标定执行和 Flash 写入 */
void calibrate_update(void)
{
    static uint8_t i = 0;

    RC_cmd_to_calibrate();
    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        if (cali_sensor[i].cali_cmd)
        {
            if (cali_sensor[i].cali_hook != NULL)
            {
                if (cali_sensor[i].cali_hook(cali_sensor_buf[i], CALI_FUNC_CMD_ON))
                {
                    cali_sensor[i].name[0] = cali_name[i][0];
                    cali_sensor[i].name[1] = cali_name[i][1];
                    cali_sensor[i].name[2] = cali_name[i][2];

                    cali_sensor[i].cali_done = CALIED_FLAG;
                    cali_sensor[i].cali_cmd = 0;

                    cali_data_write();
                }
            }
        }
    }

#if INCLUDE_uxTaskGetStackHighWaterMark
    calibrate_task_stack = uxTaskGetStackHighWaterMark(NULL);
#endif
}

/** @brief 从 Flash 读取校准参数并初始化已完成标定的设备 */
void cali_param_init(void)
{
    uint8_t i = 0;

    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        cali_sensor[i].flash_len = cali_sensor_size[i];
        cali_sensor[i].flash_buf = cali_sensor_buf[i];
        cali_sensor[i].cali_hook = (bool_t(*)(uint32_t *, bool_t))cali_hook_fun[i];
    }

    cali_data_read();

    for (i = 0; i < CALI_LIST_LENGHT; i++)
    {
        if (cali_sensor[i].cali_done == CALIED_FLAG)
        {
            if (cali_sensor[i].cali_hook != NULL)
            {
                cali_sensor[i].cali_hook(cali_sensor_buf[i], CALI_FUNC_CMD_INIT);
            }
        }
    }
}

/** @brief 获取 IMU 恒温目标温度 */
int8_t get_control_temperature(void)
{

    return head_cali.temperature;
}

/** @brief 获取 Flash 中保存的纬度，未标定时返回默认纬度 */
void get_flash_latitude(float *latitude)
{

    if (latitude == NULL)
    {

        return;
    }
    if (cali_sensor[CALI_HEAD].cali_done == CALIED_FLAG)
    {
        *latitude = head_cali.latitude;
    }
    else
    {
        *latitude = 22.0f;
    }
}
