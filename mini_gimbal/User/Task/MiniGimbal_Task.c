#include "MiniGimbal_Task.h"
#include <math.h>
#include "filter.h"
#include "can_common.h"
#include "Decode_Task.h"
#include "Patrol_Config.h"
#include "Detect_Task.h"
#include "bsp_buzzer.h"
#include "packet.h"
#include "bsp_usart.h"
#include "CRC8_CRC16.h"
#include "Protocol_Sentry.h"

#define BOARD_CAN2_TX_PERIOD_MS 4U

/* ================================ CAN 通信配置 ================================ */
CANComm_Init_Config_s yaw_receive_config = {
    .can_handle = &hcan2,
    .rx_id = 0x001,
    .recv_data_len = sizeof(float),
};
CANComm_Init_Config_s nav_chassis_ctrl_rx_config = {
    .can_handle = &hcan2,
    .rx_id = CAN_NAV_CHASSIS_CTRL,
    .recv_data_len = sizeof(auto_chassis_ctrl_t),
};
// attack_base, nav_info, robot_pose 暂不使用，已移除
CANComm_Init_Config_s nav_mode_ctrl_rx_config = {
    .can_handle = &hcan2,
    .rx_id = CAN_NAV_MODE_CTRL,
    .recv_data_len = sizeof(ModeControl_t),
};
CANComm_Init_Config_s nav_posture_cmd_rx_config = {
    .can_handle = &hcan2,
    .rx_id = CAN_NAV_POSTURE_CMD,
    .recv_data_len = sizeof(sentry_posture_cmd_t),
};

CANComm_Init_Config_s target_info_send_config = {
    .can_handle = &hcan2,
    .tx_id = CAN_NAV_TARGET_INFO,
    .send_data_len = sizeof(target_info_t),
};
CANComm_Init_Config_s competition_info_send_config = {
    .can_handle = &hcan2,
    .tx_id = CAN_NAV_COMPETITION_INFO,
    .send_data_len = sizeof(receive_competition_info),
};

/* ================================ 主控制结�?================================ */
Mini_Gimbal_t minigimbal;

/* ================================ 外部变量 ================================ */
extern RC_ctrl_t rc_ctrl;
extern launcher_t launcher;
extern fp32 INS_angle[3];
extern fp32 INS_gyro[3];
extern fp32 INS_quat[4];
extern uint8_t imu_done_flag;
extern vision_t vision_data;
extern Referee_info_t Referee;
extern receive_competition_info competition;
main_yaw_ctrl_t main_yaw_ctrl;
volatile uint8_t main_yaw_ctrl_pending = 0;
auto_chassis_ctrl_t auto_chassis_ctrl;
sentry_posture_cmd_t sentry_posture_cmd;

/* ================================ 控制�?================================ */
volatile gimbal_ctrl_info_t gimbal_ctrl;
Chassis_Ctrl_Info_t chassis_ctrl;
volatile Chassis_Debug_Info_t chassis_debug;
uint8_t chassis_debug_rx_buf[CHASSIS_DEBUG_BUFFER_SIZE] = {0};
ModeControl_t modecontrol = {
    .chassis_Gyro = 0,
    .patrol_Mode = PATROL_NORMAL,
    .power_Mode = 0
};

/* ================================ 滤波与巡逻状�?================================ */
Mini_Gimbal_Filters_t minigimbal_filter;

Gimbal_Patrol_State_t patrol_state = {
    .pitch = 0,
    .detect_flag = 0
};

/* ================================ IMU 与辅助标�?================================ */

/* ================================ 其他变量 ================================ */
static float main_yaw_data_rad = 0;
static float main_yaw_data = 0;
static fp32 main_yaw_dir = 0;
static fp32 main_yaw_target_angle = 0.0f;
static uint8_t main_yaw_target_active = 0;
static uint8_t main_yaw_lock_last = 0;
static uint32_t main_yaw_target_start_tick = 0;
static uint32_t last_competition_info_tx_tick = 0;
uint8_t auto_main_yaw_locked = 0;

/* ================================ CAN 实例 ================================ */
CANCommInstance *shoot_data_send;
CANCommInstance *shoot_heat_data_send;
CANCommInstance *attack_base_send;
CANCommInstance *target_info_send;
CANCommInstance *competition_info_send;

/* 导航数据 CAN 接收实例 */
CANCommInstance *nav_chassis_ctrl_rx;
CANCommInstance *nav_mode_ctrl_rx;
CANCommInstance *nav_posture_cmd_rx;

void Chassis_Debug_Update(uint8_t *uart_buffer)
{
    uint8_t length = uart_buffer[2];

    if(length > (CHASSIS_DEBUG_BUFFER_SIZE - 5U)) {
        return;
    }

    if(length != sizeof(Chassis_Debug_Info_t)) {
        return;
    }

    if(uart_buffer[0] != 'h' ||
       uart_buffer[1] != CHASSIS_DEBUG ||
       uart_buffer[length + 4] != 'j') {
        return;
    }

    if(uart_buffer[length + 3] != get_CRC8_check_sum(uart_buffer + 3, length, 0xff)) {
        return;
    }

    memcpy((void *)&chassis_debug, uart_buffer + 3, sizeof(Chassis_Debug_Info_t));
}

/* 底盘模式设置：根据左拨杆切换遥控、陀螺和自动模式 */
static void Chassis_Mode_Set(void)
{
    /* 仅在小云台处于遥控模式时允许切换底盘模式 */
    if (minigimbal.mode == MINI_GIMBAL_RC)
    {
        /* 左拨杆下：底盘遥控平移模�?*/
        if (rc_ctrl.rc.s[RC_s_L] == RC_SW_DOWN)
        {
            chassis_ctrl.mode = CHASSIS_RC_MOVE;
        }
        /* 左拨杆中：底盘遥控陀螺模�?*/
        else if (rc_ctrl.rc.s[RC_s_L] == RC_SW_MID)
        {
            chassis_ctrl.mode = CHASSIS_RC_SPIN;
        }
        /* 左拨杆上：底盘自动模�?*/
        else if (rc_ctrl.rc.s[RC_s_L] == RC_SW_UP)
        {
            chassis_ctrl.mode = CHASSIS_AUTO;
        }
    }
}

/* 底盘控制量更新：按当前模式计算平移、旋转和陀螺补�?*/
static void Chassis_Handle(void)
{
    /* 离开自动模式时清除大 Yaw 锁定标志 */
    if (chassis_ctrl.mode != CHASSIS_AUTO)
    {
        auto_main_yaw_locked = 0;
        main_yaw_target_active = 0;
        main_yaw_ctrl_pending = 0;
        main_yaw_lock_last = 0;
        main_yaw_target_start_tick = 0;
    }

    /* 遥控平移模式 */
    if (chassis_ctrl.mode == CHASSIS_RC_MOVE)
    {
        chassis_ctrl.vx = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VX_CHANNEL] * 11.0f);
        chassis_ctrl.vy = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VY_CHANNEL] * 11.0f);
        chassis_ctrl.vw = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VW_CHANNEL] * 11.0f);
        chassis_ctrl.gyro_vw = 0;
    }
    /* 遥控陀螺模�?*/
    else if (chassis_ctrl.mode == CHASSIS_RC_SPIN)
    {
        chassis_ctrl.vx = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VX_CHANNEL] * 11.0f);
        chassis_ctrl.vy = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VY_CHANNEL] * 11.0f);
        chassis_ctrl.vw = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VW_CHANNEL] * 11.0f);

        if (chassis_ctrl.vx != 0 || chassis_ctrl.vy != 0)
        {
            chassis_ctrl.gyro_vw = -258;
        }
        else
        {
            chassis_ctrl.gyro_vw = -338;
        }
    }
    /* 自动模式 */
    else if (chassis_ctrl.mode == CHASSIS_AUTO)
    {
        /* 自动模式首次进入时锁定当前大 Yaw 作为巡逻起�?*/
        if (auto_main_yaw_locked == 0)
        {
            main_yaw_dir = main_yaw_data;
            auto_main_yaw_locked = 1;
        }
        chassis_ctrl.yaw_angle = main_yaw_dir;

        /* 下发自动底盘速度，并禁用普通旋�?*/
        chassis_ctrl.vx = (int16_t)((float32_t)(auto_chassis_ctrl.vx * 4000));
        chassis_ctrl.vy = (int16_t)((float32_t)(auto_chassis_ctrl.vy * 4000));
        // chassis_ctrl.vx = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VX_CHANNEL] * 11.0f);
        // chassis_ctrl.vy = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VY_CHANNEL] * 11.0f);
        chassis_ctrl.vw = 0;
        // chassis_ctrl.gyro_vw = -288;

        /* 根据模式控制陀螺补偿速度 */
        if (modecontrol.chassis_Gyro == 0)
        {
            chassis_ctrl.gyro_vw = 0;
        }
        else if (modecontrol.chassis_Gyro == 1)
        {
            if (chassis_ctrl.vx != 0 || chassis_ctrl.vy != 0)
            {
                chassis_ctrl.gyro_vw = -288;
            }
            else
            {
                chassis_ctrl.gyro_vw = -388;
            }
        }
        else if (modecontrol.chassis_Gyro == 2)
        {
            if (chassis_ctrl.vx != 0 || chassis_ctrl.vy != 0)
            {
                chassis_ctrl.gyro_vw = -338;
            }
            else
            {
                chassis_ctrl.gyro_vw = -388;
            }
        }
    }
    /* 云台联动模式 */
    else if (chassis_ctrl.mode == CHASSIS_GIMBAL_LINK)
    {
        chassis_ctrl.vx = 0;
        chassis_ctrl.vy = 0;
        chassis_ctrl.vw = (int16_t)((float32_t)rc_ctrl.rc.ch[CHASSIS_VW_CHANNEL] * 0.1f * 90);
        chassis_ctrl.gyro_vw = 0;
    }
}

/* �?Yaw 自动控制：在自动巡逻时本地生成�?Yaw 目标 */
static void Main_Yaw_Auto_Ctrl(void)
{
    fp32 main_yaw_patrol_speed = PATROL_MAIN_YAW_SPEED_NORMAL;
    fp32 yaw_error = 0.0f;
    uint32_t now = HAL_GetTick();

    /* 只有自动模式才更新大 Yaw 巡逻目�?*/
    if (chassis_ctrl.mode != CHASSIS_AUTO)
    {
        return;
    }

    /* 停止巡逻时直接锁定在当前实际角�?*/
    if (modecontrol.patrol_Mode == PATROL_RELAX)
    {
        main_yaw_dir = main_yaw_data;
        main_yaw_target_active = 0;
        main_yaw_ctrl_pending = 0;
        main_yaw_lock_last = 0;
        main_yaw_target_start_tick = 0;
        return;
    }

    /* 自瞄锁定时立即冻结大Yaw�?
       只在锁定瞬间丢弃锁定前的旧定点，不吞掉锁定期间新收到的pending命令 */
    if (gimbal_ctrl.target_lock == 0x31)
    {
        if (main_yaw_lock_last == 0)
        {
            main_yaw_target_active = 0;
            main_yaw_target_start_tick = 0;
        }
        main_yaw_lock_last = 1;
        main_yaw_dir = main_yaw_data;
        return;
    }
    main_yaw_lock_last = 0;

    if (main_yaw_ctrl_pending != 0)
    {
        main_yaw_target_angle = theta_format(main_yaw_ctrl.main_yaw);
        main_yaw_target_active = 1;
        main_yaw_ctrl_pending = 0;
        main_yaw_target_start_tick = now;
    }

    if (main_yaw_target_active != 0)
    {
        main_yaw_dir = main_yaw_target_angle;
        yaw_error = fabsf(theta_format(main_yaw_target_angle - main_yaw_data));

        if (yaw_error <= MAIN_YAW_ARRIVE_DEADBAND)
        {
            main_yaw_target_active = 0;
            main_yaw_target_start_tick = 0;
        }
        else if ((now - main_yaw_target_start_tick) > MAIN_YAW_TARGET_TIMEOUT_MS)
        {
            main_yaw_target_active = 0;
            main_yaw_target_start_tick = 0;
        }
        else
        {
            return;
        }
    }

    /* 底盘平移时适当降低�?Yaw 巡逻速度 */
    // if (fabsf(auto_chassis_ctrl.vx) > 0.001f || fabsf(auto_chassis_ctrl.vy) > 0.001f)
    // {
    //     main_yaw_patrol_speed *= PATROL_MAIN_YAW_MOVE_RATIO;
    // }
    // if (fabsf(rc_ctrl.rc.ch[CHASSIS_VX_CHANNEL] * 0.3f) > 0.001f || fabsf(rc_ctrl.rc.ch[CHASSIS_VY_CHANNEL] * 0.3f) > 0.001f)
    // {
    //     main_yaw_patrol_speed *= PATROL_MAIN_YAW_MOVE_RATIO;
    // }

    /* 按设定速度累加巡逻目标角�?*/
    main_yaw_dir = theta_format(main_yaw_dir - main_yaw_patrol_speed);
}

/* 小云台初始化：完�?PID、滤波器和回中状态配�?*/
static void Mini_Gimbal_Init(void)
{
    /* 初始化工作模�?*/
    minigimbal.mode = minigimbal.last_mode = MINI_GIMBAL_RELAX;

    /* 初始�?Yaw 双环 PID */
    pid_init(
        &minigimbal.yaw.angle_p,
        MINI_GIMBAL_YAW_ANGLE_MAX_OUT,
        MINI_GIMBAL_YAW_ANGLE_MAX_IOUT,
        MINI_GIMBAL_YAW_ANGLE_PID_KP,
        MINI_GIMBAL_YAW_ANGLE_PID_KI,
        MINI_GIMBAL_YAW_ANGLE_PID_KD);
    pid_init(
        &minigimbal.yaw.auto_angle_p,
        MINI_GIMBAL_YAW_AUTO_ANGLE_MAX_OUT,
        MINI_GIMBAL_YAW_AUTO_ANGLE_MAX_IOUT,
        MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KP,
        MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KI,
        MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KD);
    pid_init(
        &minigimbal.yaw.speed_p,
        MINI_GIMBAL_YAW_SPEED_MAX_OUT,
        MINI_GIMBAL_YAW_SPEED_MAX_IOUT,
        MINI_GIMBAL_YAW_SPEED_PID_KP,
        MINI_GIMBAL_YAW_SPEED_PID_KI,
        MINI_GIMBAL_YAW_SPEED_PID_KD);
    pid_init(
        &minigimbal.yaw.auto_speed_p,
        MINI_GIMBAL_YAW_AUTO_SPEED_MAX_OUT,
        MINI_GIMBAL_YAW_AUTO_SPEED_MAX_IOUT,
        MINI_GIMBAL_YAW_AUTO_SPEED_PID_KP,
        MINI_GIMBAL_YAW_AUTO_SPEED_PID_KI,
        MINI_GIMBAL_YAW_AUTO_SPEED_PID_KD);

    /* 初始�?Pitch 双环 PID */
    pid_init(
        &minigimbal.pitch.angle_p,
        MINI_GIMBAL_PITCH_ANGLE_MAX_OUT,
        MINI_GIMBAL_PITCH_ANGLE_MAX_IOUT,
        MINI_GIMBAL_PITCH_ANGLE_PID_KP,
        MINI_GIMBAL_PITCH_ANGLE_PID_KI,
        MINI_GIMBAL_PITCH_ANGLE_PID_KD);
    pid_init(
        &minigimbal.pitch.auto_angle_p,
        MINI_GIMBAL_PITCH_AUTO_ANGLE_MAX_OUT,
        MINI_GIMBAL_PITCH_AUTO_ANGLE_MAX_IOUT,
        MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KP,
        MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KI,
        MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KD);

    /* 初始化一阶滤波器 */
    first_order_filter_init(&minigimbal_filter.yaw_speed_get, 0.01f, 0.02f);
    first_order_filter_init(&minigimbal_filter.yaw_speed_set, 0.01f, 0.8f);
    first_order_filter_init(&minigimbal_filter.auto_yaw_angle_set, 0.01f, 0.08f);
    first_order_filter_init(&minigimbal_filter.auto_pitch_angle_set, 0.01f, 0.12f);

    /* 初始化回中状�?*/
    minigimbal.mini_yaw_is_back = 0;
    minigimbal.mini_pitch_is_back = 0;
    minigimbal.last_mode = MINI_GIMBAL_RELAX;

    /* 设置编码器零位偏�?*/
    minigimbal.yaw.motor_info.offset_ecd = 2954;
    minigimbal.pitch.motor_info.offset_ecd = 4955;
}

/* 小云台模式设置：根据右拨杆切换失能、遥控和全云台模�?*/
static void Mini_Gimbal_Mode_Set(void)
{
    switch (rc_ctrl.rc.s[RC_s_R])
    {
        /* 右拨杆下：整机失�?*/
        case RC_SW_DOWN:
        {
            minigimbal.mode = MINI_GIMBAL_RELAX;
            minigimbal.last_mode = MINI_GIMBAL_RELAX;
            chassis_ctrl.mode = CHASSIS_RELAX;
            launcher.trigger_cmd = SHOOT_CLOSE;
            break;
        }

        /* 右拨杆中：全云台联动 */
        case RC_SW_MID:
        {
            chassis_ctrl.mode = CHASSIS_GIMBAL_LINK;

            if (minigimbal.last_mode == MINI_GIMBAL_RELAX)
            {
                minigimbal.mini_yaw_is_back = 0;
                minigimbal.mini_pitch_is_back = 0;
            }

            if (minigimbal.mini_yaw_is_back == 0 ||
                imu_done_flag == 0 ||
                minigimbal.mini_pitch_is_back == 0)
            {
                minigimbal.mode = MINI_GIMBAL_INIT;
            }
            else
            {
                minigimbal.mode = MINI_GIMBAL_FULL;
            }
            minigimbal.last_mode = minigimbal.mode;
            break;
        }

        /* 右拨杆上：小云台遥控 */
        case RC_SW_UP:
        {
            minigimbal.mode = MINI_GIMBAL_RC;
            minigimbal.last_mode = minigimbal.mode;
            break;
        }

        default:
        {
            break;
        }
    }
}

/* CAN 发送：下发 Yaw、Pitch 和发射机构控制量 */
static void Mini_Gimbal_Can_Send(void)
{
    /* 发�?Yaw 电机控制�?*/
    Can_Send_Dji_Motor(CAN_1, CAN_DJI_MOTOR_0x2FF_ID, minigimbal.yaw.give_current, 0, 0, 0);

    /* 计算 Pitch 重力补偿并发�?DM 电机控制�?*/
    if (patrol_state.detect_flag == 1) {
        minigimbal.pitch_torque =
            PITCH_GRAVITY_RATIO * cosf(minigimbal.pitch.relative_angle_get * 0.0174533f);
        DM_MIT_Ctrl_Motor(
        CAN_1,
        &minigimbal.motor_pitch,
        DM_MINI_PITCH_CAN_ID,
        0.0f,
        minigimbal.pitch.target_speed,
        0.0f,
        DM_KD_AUTO,
        minigimbal.pitch_torque);
    } else {
        DM_MIT_Ctrl_Motor(
            CAN_1,
            &minigimbal.motor_pitch,
            DM_MINI_PITCH_CAN_ID,
            0.0f,
            minigimbal.pitch.target_speed,
            0.0f,
            DM_KD,
            0);
    }

    /* 降低发送频�?*/
    static uint8_t fire_can_tx_phase = 0;
    if (fire_can_tx_phase == 0U) {
        Can_Send_Dji_Motor(
            CAN_1,
            CAN_DJI_MOTOR_0x200_ID,
            0,
            0,
            launcher.motor_launcher[TRIGGER].give_current,
            0);

        Can_Send_Dji_Motor(
            CAN_2,
            CAN_DJI_MOTOR_0x200_ID,
            launcher.motor_launcher[FIRE_RIGHT].give_current,
            launcher.motor_launcher[FIRE_LEFT].give_current,
            0,
            0);
    }
    fire_can_tx_phase ^= 1U;
}


/* Yaw 回中处理：未到位时持续拉回零�?*/
static void Mini_Yaw_Back_Handle(void)
{
    /* 回中到位后置位标�?*/
    if (minigimbal.yaw.relative_angle_get >= (YAW_BACK_ANGLE - 0.5f) &&
        minigimbal.yaw.relative_angle_get <= (YAW_BACK_ANGLE + 0.5f))
    {
        minigimbal.mini_yaw_is_back = 1;
    }
    else
    {
        /* 未回中时继续给零位目�?*/
        minigimbal.yaw.relative_angle_set = YAW_BACK_ANGLE;
    }
}

/* Pitch 回中处理：未到位时持续拉回零�?*/
static void Mini_Pitch_Back_Handle(void)
{
    /* 回中到位后置位标�?*/
    if (minigimbal.pitch.relative_angle_get >= (PITCH_BACK_ANGLE - 5.5f) &&
        minigimbal.pitch.relative_angle_get <= (PITCH_BACK_ANGLE + 5.5f))
    {
        minigimbal.mini_pitch_is_back = 1;
    }
    else
    {
        /* 未回中时继续给零位目�?*/
        minigimbal.pitch.relative_angle_set = PITCH_BACK_ANGLE;
    }
}

/* 手动控制处理：根据遥控量更新 Yaw �?Pitch 目标�?*/
static void Mini_Gimbal_Active_Handle(void)
{
    /* 根据遥控输入累加角度目标 */
    minigimbal.yaw.relative_angle_set +=
        (float32_t)rc_ctrl.rc.ch[MINI_YAW_CHANNEL] * RC_TO_YAW * MINI_GIMBAL_RC_MOVE_RATIO_YAW;
    minigimbal.pitch.relative_angle_set +=
        (float32_t)rc_ctrl.rc.ch[MINI_PITCH_CHANNEL] * RC_TO_PITCH * MINI_GIMBAL_RC_MOVE_RATIO_PIT;

    /* 对目标角度进行机械限位保�?*/
    minigimbal.yaw.relative_angle_set =
        fp32_constrain(minigimbal.yaw.relative_angle_set, MINI_YAW_MIN_ANGLE, MINI_YAW_MAX_ANGLE);
    minigimbal.pitch.relative_angle_set =
        fp32_constrain(minigimbal.pitch.relative_angle_set, MINI_PITCH_MIN_ANGLE, MINI_PITCH_MAX_ANGLE);
}

/* 巡逻处理：更新小云台和�?Yaw 的巡逻目�?*/
static void Mini_Gimbal_Patrol_Handle(void)
{
    fp32 pitchMin = 0.0f;
    fp32 pitchMax = 0.0f;
    fp32 pitchPatrolSpeed = 0.0f;

    /* 根据巡逻模式加载对应的巡逻参�?*/
    switch (modecontrol.patrol_Mode)
    {
        case PATROL_NORMAL:
        {
            pitchMin = PATROL_PITCH_MIN_ANGLE_NORMAL;
            pitchMax = PATROL_PITCH_MAX_ANGLE_NORMAL;
            pitchPatrolSpeed = PATROL_PITCH_SPEED_NORMAL;
            break;
        }

        case PATROL_RELAX:
        {
            pitchPatrolSpeed = 0.0f;
            break;
        }

        default:
        {
            pitchMin = PATROL_PITCH_MIN_ANGLE_NORMAL;
            pitchMax = PATROL_PITCH_MAX_ANGLE_NORMAL;
            pitchPatrolSpeed = PATROL_PITCH_SPEED_NORMAL;
            break;
        }
    }

    /* 停止巡逻时让小云台回中 */
    if (modecontrol.patrol_Mode == PATROL_RELAX)
    {
        minigimbal.yaw.relative_angle_set = 0;
        minigimbal.pitch.relative_angle_set = 0;
        return;
    }

    /* 更新 Pitch 轴巡逻目�?*/
    switch (patrol_state.pitch)
    {
        case GIMBAL_UP:
        {
            minigimbal.pitch.relative_angle_set += pitchPatrolSpeed;
            if (minigimbal.pitch.relative_angle_set >= pitchMax)
            {
                patrol_state.pitch = GIMBAL_DOWN;
            }
            break;
        }

        case GIMBAL_DOWN:
        {
            minigimbal.pitch.relative_angle_set -= pitchPatrolSpeed;
            if (minigimbal.pitch.relative_angle_set <= pitchMin)
            {
                patrol_state.pitch = GIMBAL_UP;
            }
            break;
        }
    }
}

/* 自动射击处理：有目标时跟踪，无目标时退回巡�?*/
static void Mini_Gimbal_Auto_Shoot_Handle(void)
{
    Main_Yaw_Auto_Ctrl();

    /* 有目标锁定时进入自动跟踪，自瞄优先级高于大Yaw定点 */
    if (gimbal_ctrl.target_lock == 0x31)
    {
        patrol_state.last_mode = 1;

        /* Yaw 超出机械限位时退出自动跟�?*/
        if (minigimbal.yaw.relative_angle_get   >= MINI_YAW_MAX_ANGLE   ||
            minigimbal.yaw.relative_angle_get   <= MINI_YAW_MIN_ANGLE   ||
            minigimbal.pitch.relative_angle_get >= MINI_PITCH_MAX_ANGLE ||
            minigimbal.pitch.relative_angle_get <= MINI_PITCH_MIN_ANGLE)
        {
            patrol_state.detect_flag = 0;
            minigimbal.yaw.relative_angle_set = YAW_BACK_ANGLE;
            if (minigimbal.mode == MINI_GIMBAL_RC)
            {
                Mini_Gimbal_Patrol_Handle();
            }
        }
        else
        {
            minigimbal.yaw.absolute_angle_set = gimbal_ctrl.yaw;
            minigimbal.pitch.absolute_angle_set = gimbal_ctrl.pitch;
        }

        patrol_state.last_detect_time = HAL_GetTick();
        patrol_state.detect_flag = 1;
    }
    /* 丢失目标时等待超时，再切回巡�?*/
    else
    {
        if (patrol_state.last_mode == 1)
        {
            minigimbal.yaw.relative_angle_set = YAW_BACK_ANGLE;
        }
        patrol_state.last_mode = 0;

        if (HAL_GetTick() - patrol_state.last_detect_time > 500)
        {
            patrol_state.detect_flag = 0;
            if (minigimbal.mode == MINI_GIMBAL_RC)
            {
                Mini_Gimbal_Patrol_Handle();
            }
        }
    }
}

/* 失能处理：清空控制量并关闭发射机构输�?*/
static void Mini_Gimbal_Relax_Handle(void)
{
    /* 清零云台与视觉控制量 */
    minigimbal.yaw.give_current = 0;
    minigimbal.pitch.target_speed = 0;
    minigimbal.pitch.gravity_torque = 0;
    // gimbal_ctrl.pitch = 0;
    // gimbal_ctrl.yaw = 0;
    // gimbal_ctrl.main_yaw = 0;
    gimbal_ctrl.fire_command = 0;
    gimbal_ctrl.fire_mode = Fire_OFF;
    gimbal_ctrl.target_lock = 0;

    /* 清零底盘与模式控制量 */
    // auto_chassis_ctrl.vx = 0;
    // auto_chassis_ctrl.vy = 0;
    // modecontrol.chassis_Gyro = 0;
    modecontrol.patrol_Mode = PATROL_NORMAL;
    chassis_ctrl.vx = 0;
    chassis_ctrl.vy = 0;
    chassis_ctrl.vw = 0;
    chassis_ctrl.gyro_vw = 0;
    chassis_ctrl.mode = CHASSIS_RELAX;
    auto_main_yaw_locked = 0;
    main_yaw_target_active = 0;
    main_yaw_ctrl_pending = 0;
    main_yaw_lock_last = 0;
    main_yaw_target_start_tick = 0;

    /* 发射机构同步失能 */
    Launcher_Relax_Handle();
}

/* 闭环控制计算：根据控制方式计�?Yaw 电流�?Pitch 目标速度 */
static void Mini_Gimbal_Ctrl_Loop_Cal(int mode)
{
    /* 手动绝对角模�?*/
    if (mode == MINI_ABSOLUTE_CTRL)
    {
        if (minigimbal.mode == MINI_GIMBAL_RC) Launcher_Relax_Handle();

        /* Yaw 角度环与速度�?*/
        minigimbal.yaw.speed_set = -pid_loop_calc(
            &minigimbal.yaw.angle_p,
            minigimbal.yaw.relative_angle_get,
            minigimbal.yaw.relative_angle_set,
            180,
            -180);
        first_order_filter_cali(&minigimbal_filter.yaw_speed_get, minigimbal.yaw.motor_info.speed_rpm);
        first_order_filter_cali(&minigimbal_filter.yaw_speed_set, minigimbal.yaw.speed_set);
        minigimbal.yaw.give_current = (int16_t)pid_calc(
            &minigimbal.yaw.speed_p,
            minigimbal_filter.yaw_speed_get.out,
            minigimbal_filter.yaw_speed_set.out);

        /* Pitch 角度�?*/
        minigimbal.pitch.target_speed = pid_calc(
            &minigimbal.pitch.angle_p,
            minigimbal.pitch.relative_angle_get,
            minigimbal.pitch.relative_angle_set);
    }
    /* �?Yaw 回中模式 */
    else if (mode == MINI_ONLY_YAW)
    {
        /* Yaw 角度环与速度�?*/
        minigimbal.yaw.speed_set = -pid_loop_calc(
            &minigimbal.yaw.angle_p,
            minigimbal.yaw.relative_angle_get,
            0,
            180,
            -180);
        first_order_filter_cali(&minigimbal_filter.yaw_speed_get, minigimbal.yaw.motor_info.speed_rpm);
        first_order_filter_cali(&minigimbal_filter.yaw_speed_set, minigimbal.yaw.speed_set);
        minigimbal.yaw.give_current = (int16_t)pid_calc(
            &minigimbal.yaw.speed_p,
            minigimbal_filter.yaw_speed_get.out,
            minigimbal_filter.yaw_speed_set.out);
    }
    /* 自动瞄准模式 */
    else if (mode == MINI_AUTO_CTRL)
    {
        /* 自动模式下的 Yaw 双环控制 */
        first_order_filter_cali(&minigimbal_filter.auto_yaw_angle_set, minigimbal.yaw.absolute_angle_set);
        minigimbal.yaw.speed_set = pid_loop_calc(
            &minigimbal.yaw.auto_angle_p,
            minigimbal.yaw.absolute_angle_get,
            minigimbal_filter.auto_yaw_angle_set.out,
            180,
            -180);
        first_order_filter_cali(&minigimbal_filter.yaw_speed_get, minigimbal.yaw.motor_info.speed_rpm);
        minigimbal.yaw.give_current = (int16_t)pid_calc(
            &minigimbal.yaw.auto_speed_p,
            minigimbal.yaw.motor_info.speed_rpm,
            minigimbal.yaw.speed_set);

        /* 自动模式下的 Pitch 角度�?*/
        first_order_filter_cali(&minigimbal_filter.auto_pitch_angle_set, minigimbal.pitch.absolute_angle_set);
        minigimbal.pitch.target_speed = pid_calc(
            &minigimbal.pitch.auto_angle_p,
            minigimbal.pitch.absolute_angle_get,
            minigimbal_filter.auto_pitch_angle_set.out);
    }
}

/* 信息更新：同�?IMU、编码器和视觉上报数�?*/
static void Mini_Gimbal_Info_Update(void)
{
    /* 更新 Pitch 绝对角与相对�?*/
    minigimbal.pitch.absolute_angle_get = (fp32)INS_angle[1] * MOTOR_RAD_TO_ANGLE;
    minigimbal.pitch.relative_angle_get = Motor_Ecd_to_Angle_Change(
        (uint16_t)minigimbal.motor_pitch.position,
        minigimbal.pitch.motor_info.offset_ecd);

    /* 更新 Yaw 绝对角与相对�?*/
    minigimbal.yaw.absolute_angle_get = (fp32)INS_angle[0] * MOTOR_RAD_TO_ANGLE;
    minigimbal.yaw.relative_angle_get = -Motor_Ecd_to_Angle_Change(
        minigimbal.yaw.motor_info.ecd,
        minigimbal.yaw.motor_info.offset_ecd);

    /* 更新绝对角速度 */
    minigimbal.absolute_ecd_yaw = (fp32)INS_gyro[0];
    minigimbal.absolute_ecd_pitch = (fp32)INS_gyro[1];

    /* 填充视觉发送数�?*/
    vision_data.yaw = minigimbal.yaw.absolute_angle_get;
    vision_data.pitch = minigimbal.pitch.absolute_angle_get;
    vision_data.roll = (fp32)INS_angle[2] * MOTOR_RAD_TO_ANGLE;
    vision_data.main_yaw = main_yaw_data;
    for (int i = 0; i < 4; ++i)
    {
        vision_data.quaternion[i] = INS_quat[i];
    }
    vision_data.id = Referee.GameRobotStat.robot_id;
    vision_data.shoot_speed = Referee.ShootData.initial_speed;
    vision_data.shoot_sta = (competition.enemy_outpost_hp <= 0) ? 1 : 0;
    vision_data.mini2main_diff = minigimbal.yaw.relative_angle_get;

    /* 上报视觉与比赛信�?*/
    rm_queue_data(VISION_ID, &vision_data, sizeof(vision_t));
    update_competition_info();
    if (HAL_GetTick() - last_competition_info_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
    {
        CANCommSend(competition_info_send, (uint8_t *)&competition);
        last_competition_info_tx_tick = HAL_GetTick();
    }
}

/* 掉线处理：离线时回退到安全状�?*/
void Device_Offline_Handle(void)
{
    /* 遥控离线时直接失�?*/
    // if (Get_Detect_Status(DETECT_REMOTE) == OFFLINE)
    // {
    //     minigimbal.mode = MINI_GIMBAL_RELAX;
    // }

    /* 自瞄离线时清空视觉控制量 */
    if (Get_Detect_Status(DETECT_AUTO_AIM) == OFFLINE)
    {
        gimbal_ctrl.pitch = 0;
        gimbal_ctrl.yaw = 0;
        gimbal_ctrl.main_yaw = 0;
        gimbal_ctrl.fire_command = 0;
        gimbal_ctrl.fire_mode = Fire_OFF;
        gimbal_ctrl.target_lock = 0;
    }

    /* 自动底盘离线时清空自动速度目标 */
    if (Get_Detect_Status(DETECT_AUTO_CHASSIS_CTRL) == OFFLINE)
    {
        auto_chassis_ctrl.vx = 0;
        auto_chassis_ctrl.vy = 0;
    }

    /* 小云台电机离线时退回失能模�?*/
    if (Get_Detect_Status(DETECT_MINI_GIMBAL_PITCH) == OFFLINE ||
        Get_Detect_Status(DETECT_MINI_GIMBAL_YAW) == OFFLINE)
    {
        minigimbal.last_mode = MINI_GIMBAL_RELAX;
        minigimbal.mode = MINI_GIMBAL_RELAX;
    }
}

/* 导航转发数据接收：从大YawC�?CAN 接收导航命令并更新全局结构�?*/
static void Nav_Forward_Update(void)
{
    if (nav_chassis_ctrl_rx->update_flag)
    {
        memcpy(&auto_chassis_ctrl, CANCommGet(nav_chassis_ctrl_rx), sizeof(auto_chassis_ctrl_t));
        Detect_Handle(DETECT_AUTO_CHASSIS_CTRL);
    }

    if (nav_mode_ctrl_rx->update_flag)
    {
        memcpy(&modecontrol, CANCommGet(nav_mode_ctrl_rx), sizeof(ModeControl_t));
    }

    if (nav_posture_cmd_rx->update_flag)
    {
        memcpy(&sentry_posture_cmd, CANCommGet(nav_posture_cmd_rx), sizeof(sentry_posture_cmd_t));
    }
}

/* 小云台主任务：负责模式管理、闭环控制与底盘联动 */
_Noreturn void MiniGimbal_Task(void const *pvParameters)
{
    /* 初始化控制模�?*/
    Mini_Gimbal_Init();
    Launcher_Init();
    usart1_init(chassis_debug_rx_buf, CHASSIS_DEBUG_BUFFER_SIZE);

    /* 初始�?CAN 通信实例 —�?必须在delay前注册，否则启动窗口内的CAN帧会丢失 */
    CANCommInstance *yaw_receive = CANCommInit(&yaw_receive_config);
    target_info_send = CANCommInit(&target_info_send_config);
    competition_info_send = CANCommInit(&competition_info_send_config);

    /* 初始化导航数�?CAN 接收实例 */
    nav_chassis_ctrl_rx  = CANCommInit(&nav_chassis_ctrl_rx_config);
    nav_mode_ctrl_rx     = CANCommInit(&nav_mode_ctrl_rx_config);
    nav_posture_cmd_rx   = CANCommInit(&nav_posture_cmd_rx_config);

    /* 等待系统稳定后再启动小云台任�?*/
    vTaskDelay(MINI_GIMBAL_TASK_INIT_TIME);

    while (1)
    {
        /* 刷新当前姿态数据并锁住调度器进入本轮控�?*/
        Mini_Gimbal_Info_Update();
        vTaskSuspendAll();

        /* 更新模式选择与掉线状�?*/
        Mini_Gimbal_Mode_Set();
        Launcher_Mode_Set();
        Chassis_Mode_Set();
        Device_Offline_Handle();

        /* 读取来自大云台板的大 Yaw 数据 */
        memcpy(&main_yaw_data_rad, CANCommGet(yaw_receive), sizeof(float));
        main_yaw_data = main_yaw_data_rad * MOTOR_RAD_TO_ANGLE;

        /* 接收来自大YawC板转发的导航命令 */
        Nav_Forward_Update();

        /* 更新底盘在线状�?*/
        chassis_ctrl.chassis_online =
            (Referee.GameRobotStat.power_management_chassis_output == 0) ? 0 : 1;

        /* 根据模式执行本轮云台状态机 */
        switch (minigimbal.mode)
        {
            case MINI_GIMBAL_RELAX:
            {
                Mini_Gimbal_Relax_Handle();
                break;
            }

            case MINI_GIMBAL_INIT:
            {
                if (minigimbal.mini_yaw_is_back == 0)
                {
                    Mini_Yaw_Back_Handle();
                    Mini_Gimbal_Ctrl_Loop_Cal(MINI_ONLY_YAW);
                }
                else if (imu_done_flag == 0)
                {
                    Mini_Gimbal_Ctrl_Loop_Cal(MINI_ONLY_YAW);
                }
                else if (minigimbal.mini_pitch_is_back == 0)
                {
                    Mini_Pitch_Back_Handle();
                    Mini_Gimbal_Ctrl_Loop_Cal(MINI_ABSOLUTE_CTRL);
                }
                else
                {
                    minigimbal.mode = MINI_GIMBAL_FULL;
                    minigimbal.last_mode = minigimbal.mode;
                }
                break;
            }

            case MINI_GIMBAL_RC:
            {
                Chassis_Handle();
                if (minigimbal.mini_yaw_is_back == 1 &&
                    minigimbal.mini_pitch_is_back == 1 &&
                    imu_done_flag == 1)
                {
                    if (chassis_ctrl.mode == CHASSIS_AUTO)
                    {
                        Mini_Gimbal_Auto_Shoot_Handle();
                        Mini_Gimbal_Ctrl_Loop_Cal(
                        patrol_state.detect_flag == 1 ? MINI_AUTO_CTRL : MINI_ABSOLUTE_CTRL);
                    }
                    else
                    {
                        Mini_Gimbal_Ctrl_Loop_Cal(MINI_ABSOLUTE_CTRL);
                    }
                }
                else
                {
                    minigimbal.mode = MINI_GIMBAL_INIT;
                    minigimbal.last_mode = minigimbal.mode;
                }
                break;
            }

            case MINI_GIMBAL_FULL:
            {
                Chassis_Handle();
                if (minigimbal.mini_yaw_is_back == 1 &&
                    minigimbal.mini_pitch_is_back == 1 &&
                    imu_done_flag == 1)
                {
                    Mini_Gimbal_Auto_Shoot_Handle();
                    if (patrol_state.detect_flag == 1)
                    {
                        Mini_Gimbal_Ctrl_Loop_Cal(MINI_AUTO_CTRL);
                    }
                    else
                    {
                        Mini_Gimbal_Active_Handle();
                        Mini_Gimbal_Ctrl_Loop_Cal(MINI_ABSOLUTE_CTRL);
                    }
                }
                else
                {
                    minigimbal.mode = MINI_GIMBAL_INIT;
                    minigimbal.last_mode = minigimbal.mode;
                }
                break;
            }
        }

        /* 执行发射机构控制并下发电机控制量 */
        Launcher_Control();
        Mini_Gimbal_Can_Send();
        chassis_ctrl.yaw_angle = main_yaw_dir;
        chassis_ctrl.yaw_ref = main_yaw_data;

        /* 更新底盘功率管理信息 */
        chassis_ctrl.chassis_remain_energy = Referee.Buff.remaining_energy;
        chassis_ctrl.chassis_power_limit = Referee.GameRobotStat.chassis_power_limit;
        chassis_ctrl.chassis_power_buffer = Referee.PowerHeatData.buffer_energy;

        /* 下发底盘控制数据并结束本轮任�?*/
        uart_send_data((uint8_t *)&chassis_ctrl, sizeof(Chassis_Ctrl_Info_t), CHASSIS_CTRL);
        xTaskResumeAll();
        vTaskDelay(1);
    }
}
