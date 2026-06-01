#ifndef CALIBRATE_H
#define CALIBRATE_H

#include "struct_typedef.h"

/* ================================ 宏定义 ================================ */
#define imu_start_buzzer()          buzzer_on(95, 10000)
#define gimbal_start_buzzer()       buzzer_on(31, 19999)
#define cali_buzzer_off()           buzzer_off()

#define cali_get_mcu_temperature()  get_temprate()

#define cali_flash_read(address, buf, len)  flash_read((address), (buf), (len))
#define cali_flash_write(address, buf, len) flash_write_single_address((address), (buf), (len))
#define cali_flash_erase(address, page_num) flash_erase_address((address), (page_num))

#define get_remote_ctrl_point_cali()        get_remote_control_point()
#define CALI_SBUS_RX_BUF_NUM                18
#define gyro_cali_disable_control()         RC_unable()
#define gyro_cali_enable_control()          RC_restart(CALI_SBUS_RX_BUF_NUM)

#define gyro_cali_fun(cali_scale, cali_offset, time_count)  ins_cali_gyro((cali_scale), (cali_offset), (time_count))
#define gyro_set_cali(cali_scale, cali_offset)              ins_set_cali_gyro((cali_scale), (cali_offset))

#define FLASH_USER_ADDR         ADDR_FLASH_SECTOR_9
#define GYRO_CONST_MAX_TEMP     45.0f

#define CALI_FUNC_CMD_ON        1
#define CALI_FUNC_CMD_INIT      0

#define CALIBRATE_CONTROL_TIME  1
#define CALI_SENSOR_HEAD_LEGHT  1

#define SELF_ID                 0
#define FIRMWARE_VERSION        12345
#define CALIED_FLAG             0x55

#define CALIBRATE_END_TIME          20000
#define RC_CALI_BUZZER_MIDDLE_TIME  10000
#define RC_CALI_BUZZER_START_TIME   0
#define rc_cali_buzzer_middle_on()  gimbal_start_buzzer()
#define rc_cali_buzzer_start_on()   imu_start_buzzer()
#define RC_CMD_LONG_TIME            2000
#define RCCALI_BUZZER_CYCLE_TIME    400
#define RC_CALI_BUZZER_PAUSE_TIME   200
#define RC_CALI_VALUE_HOLE          600
#define GYRO_CALIBRATE_TIME         20000

/* ================================ 类型定义 =============================== */
typedef enum {
    CALI_HEAD = 0,
    CALI_GIMBAL = 1,
    CALI_GYRO = 2,
    CALI_ACC = 3,
    CALI_LIST_LENGHT,
} cali_id_e;

typedef struct {
    uint8_t name[3];
    uint8_t cali_done;
    uint8_t flash_len: 7;
    uint8_t cali_cmd: 1;
    uint32_t *flash_buf;
    bool_t (*cali_hook)(uint32_t *point, bool_t cmd);
} cali_sensor_t;

typedef struct {
    uint8_t self_id;
    uint16_t firmware_version;
    int8_t temperature;
    fp32 latitude;
} head_cali_t;

typedef struct {
    uint16_t yaw_offset;
    uint16_t pitch_offset;
    fp32 yaw_max_angle;
    fp32 yaw_min_angle;
    fp32 pitch_max_angle;
    fp32 pitch_min_angle;
} gimbal_cali_t;

typedef struct {
    fp32 offset[3];
    fp32 scale[3];
} imu_cali_t;

/* ================================ 对外接口 =============================== */
/** @brief 初始化校准服务运行期依赖 */
extern void calibrate_init(void);

/** @brief 处理一轮遥控触发、标定执行和 Flash 写入 */
extern void calibrate_update(void);

/** @brief 从 Flash 读取校准参数并初始化已完成标定的设备 */
extern void cali_param_init(void);

/** @brief 获取 IMU 恒温目标温度 */
extern int8_t get_control_temperature(void);

/** @brief 获取 Flash 中保存的纬度，未标定时返回默认纬度 */
extern void get_flash_latitude(float *latitude);

#endif
