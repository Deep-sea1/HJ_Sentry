#include "yaw.h"
#include "dm_motor.h"

/* ================================ 内部全貌声明 ============================ */
static void yaw_reset_ctrl_state(void);
static void yaw_set_mode(void);
static void yaw_mode_control(void);
static void yaw_update_target_angle(void);
static void yaw_relax_output(void);
void yaw_init(void);
void yaw_update(void);
void Yaw_Offline_Handle(void);
fp32 Get_Yaw_Ecd(void);
fp32 Get_Yaw_Ecd_Raw(void);

/* ================================ 变量定义 ================================ */
Yaw_t yaw = {
    .mode = YAW_INIT,
    .last_mode = YAW_INIT
};

first_order_filter_type_t yaw_ctrl_filter;   // 自动模式目标偏航角一阶滤波器
first_order_filter_type_t yaw_pos_filter;
static Chassis_Mode_e yaw_last_chassis_mode = CHASSIS_INIT;

/** @brief 复位大Yaw角度环、速度补偿环与输出缓存 */
static void yaw_reset_ctrl_state(void)
{
    pid_reset(&(yaw.angle_p), YAW_ANGLE_PID_KP, YAW_ANGLE_PID_KI, YAW_ANGLE_PID_KD);

    yaw.angle_p.err[NOW] = 0.0f;
    yaw.angle_p.err[LAST] = 0.0f;
    yaw.angle_p.set[NOW] = 0.0f;
    yaw.angle_p.set[LAST] = 0.0f;
    yaw.angle_p.get = 0.0f;

    yaw.absolute_angle_set = yaw.absolute_angle_get;
    yaw.absolute_angle_set_pre = yaw.absolute_angle_set;
    yaw.target_speed = 0.0f;
}

/** @brief 根据底盘模式切换大Yaw工作模式 */
static void yaw_set_mode(void)
{
    Yaw_Mode_e last_mode = yaw.mode;

    switch(chassis.mode[NOW]) {
        case CHASSIS_INIT:
        case CHASSIS_RELAX:
        default:
            yaw.mode = YAW_RELAX;
            break;

        case CHASSIS_GIMBAL_LINK:
        case CHASSIS_RC_MOVE:
        case CHASSIS_RC_SPIN:
            yaw.mode = YAW_RC;
            break;
        case CHASSIS_AUTO:
            yaw.mode = YAW_AUTO;
            break;
    }

    /* 位置控制模式或底盘模式切换时，丢弃上一模式的旧目标。 */
    if(yaw.mode == YAW_AUTO &&
       (last_mode != YAW_AUTO || chassis.mode[NOW] != yaw_last_chassis_mode)) {
        yaw_ctrl_filter.out = yaw.absolute_angle_get;
        yaw_reset_ctrl_state();
    }

    yaw_last_chassis_mode = chassis.mode[NOW];
}

/** @brief 依据当前模式生成本周期目标角 */
static void yaw_update_target_angle(void)
{
    switch(yaw.mode) {
        case YAW_RELAX:
        default:
            break;

        case YAW_AUTO:
            if(chassis.mode[NOW] != CHASSIS_RELAX) {
                yaw.absolute_angle_set = yaw_ctrl_filter.out;
            }
            yaw.absolute_angle_set = angle_normalization(yaw.absolute_angle_set);
            break;

        case YAW_RC:
            if(chassis.mode[NOW] != CHASSIS_RELAX) {
                yaw.absolute_angle_set = chassis.cmd_data.yaw_angle;
            }
            yaw.absolute_angle_set = angle_normalization(yaw.absolute_angle_set);
            break;
    }
}

/** @brief 大Yaw失能输出 */
static void yaw_relax_output(void)
{
    yaw.mode = YAW_RELAX;
    DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0, 0, 0, 0, 0);
}

/** @brief 依据当前模式输出大Yaw控制指令 */
static void yaw_mode_control(void)
{
    switch(yaw.mode) {
        case YAW_AUTO:
        case YAW_RC:
            if((yaw.mode == YAW_AUTO && yaw.last_mode != YAW_AUTO) ||
               (yaw.mode == YAW_RC && yaw.last_mode == YAW_RELAX)) {
                yaw_reset_ctrl_state();
            }

            yaw.target_speed = pid_loop_calc(&(yaw.angle_p),
                                             yaw.absolute_angle_get,
                                             yaw.absolute_angle_set,
                                             YAW_ANGLE_MAX_OUT,
                                             -YAW_ANGLE_MAX_OUT);

            DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0,
                              -yaw.target_speed,
                              YAW_MIT_KP,
                              YAW_MIT_KD,
                              0);
            break;

        case YAW_RELAX:
        default:
            if(yaw.last_mode != YAW_RELAX) {
                yaw_reset_ctrl_state();
            }
            DM_MIT_Ctrl_Motor(&hcan2, DM_YAW_MOTOR_CAN_ID, 0, 0, 0, 0, 0);
            break;
    }

    yaw.last_mode = yaw.mode;
}

/** @brief 初始化大偏航控制器与滤波状态 */
void yaw_init(void)
{
    pid_init(&(yaw.angle_p), YAW_ANGLE_MAX_OUT, YAW_ANGLE_MAX_IOUT,
             YAW_ANGLE_PID_KP, YAW_ANGLE_PID_KI, YAW_ANGLE_PID_KD);

    first_order_filter_init(&yaw_ctrl_filter, 0.01, 9.0);
    first_order_filter_init(&yaw_pos_filter, 0.01, 0.15);

    yaw_ctrl_filter.out = 0.0f;
    yaw.absolute_angle_get = 0.0f;
    yaw_reset_ctrl_state();
}

/** @brief 大Yaw单周期更新 */
void yaw_update(void)
{
    if(!isfinite(yaw.absolute_angle_get) || !isfinite(chassis.cmd_data.yaw_feedback)) {
        yaw_relax_output();
        return;
    }

    /* 底盘侧沿用 yaw_feedback 字段名，这里承载的是 mini 侧上报的大Yaw绝对反馈。 */
    yaw.absolute_angle_get = -chassis.cmd_data.yaw_feedback;

    yaw_set_mode();
    yaw_update_target_angle();
    yaw_mode_control();
}

/** @brief 获取当前大Yaw位置反馈 */
fp32 Get_Yaw_Ecd(void)
{
    return ecd_normalization(yaw_pos_filter.out);
}

/** @brief 获取当前大Yaw的原始编码反馈，优先用于高精度闭环 */
fp32 Get_Yaw_Ecd_Raw(void)
{
    if(isfinite(yaw.position)) {
        return ecd_normalization(yaw.position);
    }

    return Get_Yaw_Ecd();
}

/** @brief 大Yaw离线时强制回退到失能模式 */
void Yaw_Offline_Handle(void)
{
    if(yaw.mode != YAW_RELAX) {
        if(get_detect_status(DETECT_UART) == OFFLINE ||
           get_detect_status(DETECT_YAW) == OFFLINE) {
            yaw.mode = YAW_RELAX;
        }
    }
}
