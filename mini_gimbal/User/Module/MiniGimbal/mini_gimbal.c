#include "mini_gimbal.h"
#include <math.h>
#include <string.h>
#include "filter.h"
#include "can_common.h"
#include "decode.h"
#include "patrol_config.h"
#include "detect.h"
#include "bsp_buzzer.h"
#include "packet.h"
#include "bsp_usart.h"
#include "crc8_crc16.h"
#include "protocol_sentry.h"

#define BOARD_CAN2_TX_PERIOD_MS 4U

/* ================================ 函数声明 ================================ */
static void mini_gimbal_chassis_mode_set(void);
static void mini_gimbal_chassis_handle(void);
static void mini_gimbal_main_yaw_auto_ctrl(void);
static void mini_gimbal_main_yaw_manual_center_ctrl(void);
static void mini_gimbal_state_init(void);
static void mini_gimbal_mode_set(void);
static void mini_gimbal_can_send(void);
static void mini_gimbal_yaw_back_handle(void);
static void mini_gimbal_pitch_back_handle(void);
static void mini_gimbal_active_handle(void);
static void mini_gimbal_patrol_handle(void);
static void mini_gimbal_auto_shoot_handle(void);
static void mini_gimbal_relax_handle(void);
static void mini_gimbal_control_loop_calculate(int mode);
static void mini_gimbal_hj_mpc_control_loop_calculate(int mode);
static void mini_gimbal_control_loop_select(int mode);
static void mini_gimbal_mpc_reset(void);
static void mini_gimbal_device_offline_handle(void);
static void mini_gimbal_nav_forward_update(void);
void mini_gimbal_chassis_debug_update(uint8_t *uart_buffer);
void mini_gimbal_init(void);
void mini_gimbal_info_update(void);
void mini_gimbal_control_update(void);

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

/* ================================ 主控制结构 ================================ */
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
volatile uint32_t main_yaw_ctrl_last_rx_tick = 0;
auto_chassis_ctrl_t auto_chassis_ctrl;
sentry_posture_cmd_t sentry_posture_cmd;

/* ================================ 控制变量 ================================ */
volatile gimbal_ctrl_info_t gimbal_ctrl;
Chassis_Ctrl_Info_t chassis_ctrl;
volatile Chassis_Debug_Info_t chassis_debug;
uint8_t chassis_debug_rx_buf[CHASSIS_DEBUG_BUFFER_SIZE] = {0};
ModeControl_t modecontrol = {
    .chassis_Gyro = 0,
    .patrol_Mode = PATROL_NORMAL,
    .power_Mode = 0
};

/* ================================ 滤波与巡逻状态 ================================ */
Mini_Gimbal_Filters_t minigimbal_filter;

Gimbal_Patrol_State_t patrol_state = {
    .pitch = 0,
    .detect_flag = 0
};

/* ================================ IMU 与辅助标志 ================================ */

/* ================================ 其他变量 ================================ */
static float main_yaw_data_rad = 0;
static float main_yaw_data = 0;
static fp32 main_yaw_dir = 0;
static fp32 main_yaw_target_angle = 0.0f;
static uint8_t main_yaw_target_active = 0;
static uint8_t main_yaw_lock_last = 0;
static uint32_t main_yaw_target_start_tick = 0;
static fp32 main_yaw_request = 0;
static uint8_t main_yaw_manual_active = 0;
static uint8_t main_yaw_fast_mode = 0;
static Chassis_Mode_e main_yaw_manual_mode = CHASSIS_RELAX;
uint8_t auto_main_yaw_locked = 0;
static uint32_t last_competition_info_tx_tick = 0;

/* ================================ CAN 实例 ================================ */
CANCommInstance *shoot_data_send;
CANCommInstance *shoot_heat_data_send;
CANCommInstance *attack_base_send;
CANCommInstance *target_info_send;
CANCommInstance *competition_info_send;

/* 导航数据 CAN 接收实例 */
static CANCommInstance *yaw_receive;
CANCommInstance *nav_chassis_ctrl_rx;
CANCommInstance *nav_mode_ctrl_rx;
CANCommInstance *nav_posture_cmd_rx;

/* 底盘模式设置：根据左拨杆切换遥控、陀螺和自动模式 */
static void mini_gimbal_chassis_mode_set(void)
{
    /* 仅在小云台处于遥控模式时允许切换底盘模式 */
    if (minigimbal.mode == MINI_GIMBAL_RC)
    {
        /* 左拨杆下：底盘遥控平移模式 */
        if (rc_ctrl.rc.s[RC_s_L] == RC_SW_DOWN)
        {
            chassis_ctrl.mode = CHASSIS_RC_MOVE;
        }
        /* 左拨杆中：底盘遥控陀螺模式 */
        else if (rc_ctrl.rc.s[RC_s_L] == RC_SW_MID)
        {
            chassis_ctrl.mode = CHASSIS_RC_SPIN;
        }
        /* 左拨杆上：底盘自动模式 */
        else if (rc_ctrl.rc.s[RC_s_L] == RC_SW_UP)
        {
            chassis_ctrl.mode = CHASSIS_AUTO;
        }
    }
}

/* 底盘控制量更新：按当前模式计算平移、旋转和陀螺补偿 */
static void mini_gimbal_chassis_handle(void)
{
    /* 离开自动模式时清除自动巡逻和全向感知定点状态。 */
    if (chassis_ctrl.mode != CHASSIS_AUTO)
    {
        auto_main_yaw_locked = 0;
        main_yaw_target_active = 0;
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
    /* 遥控陀螺模式 */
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
        /* 自动模式首次进入时锁定当前大 Yaw 作为巡逻起点 */
        if (auto_main_yaw_locked == 0)
        {
            main_yaw_dir = main_yaw_data;
            auto_main_yaw_locked = 1;
        }
        chassis_ctrl.yaw_angle = main_yaw_dir;

        /* 下发自动底盘速度，并禁用普通旋转 */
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

/* 大 Yaw 自动控制：在自动巡逻时本地生成大 Yaw 目标 */
/**
 * @brief  自动模式大Yaw巡逻控制
 * @note   全向感知定点、自瞄锁定和巡逻均只在 `CHASSIS_AUTO` 中仲裁。
 */
static void mini_gimbal_main_yaw_auto_ctrl(void)
{
    fp32 main_yaw_patrol_speed = PATROL_MAIN_YAW_SPEED_NORMAL;
    fp32 yaw_error = 0.0f;
    uint32_t now = HAL_GetTick();

    /* 只有自动模式才更新大 Yaw 巡逻目标 */
    if (chassis_ctrl.mode != CHASSIS_AUTO)
    {
        return;
    }

    /* 停止巡逻时直接锁定在当前实际角度 */
    if (modecontrol.patrol_Mode == PATROL_RELAX)
    {
        main_yaw_dir = main_yaw_data;
        main_yaw_target_active = 0;
        main_yaw_ctrl_pending = 0;
        main_yaw_lock_last = 0;
        main_yaw_target_start_tick = 0;
        return;
    }

    /* 自瞄锁定时立即冻结大 Yaw 目标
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

    /* 底盘平移时适当降低大 Yaw 巡逻速度 */
    // if (fabsf(auto_chassis_ctrl.vx) > 0.001f || fabsf(auto_chassis_ctrl.vy) > 0.001f)
    // {
    //     main_yaw_patrol_speed *= PATROL_MAIN_YAW_MOVE_RATIO;
    // }
    // if (fabsf(rc_ctrl.rc.ch[CHASSIS_VX_CHANNEL] * 0.3f) > 0.001f || fabsf(rc_ctrl.rc.ch[CHASSIS_VY_CHANNEL] * 0.3f) > 0.001f)
    // {
    //     main_yaw_patrol_speed *= PATROL_MAIN_YAW_MOVE_RATIO;
    // }

    /* 按设定速度累加巡逻目标角度 */
    main_yaw_dir = theta_format(main_yaw_dir - main_yaw_patrol_speed);
}

/**
 * @brief  非自动模式大Yaw遥控与线束归中
 * @note   进入手动/联动模式时先锁定实际角度，防止继承自动巡逻的旧目标。
 */
static void mini_gimbal_main_yaw_manual_center_ctrl(void)
{
    fp32 request_delta;
    fp32 center_error;
    fp32 step_limit;
    uint32_t now = HAL_GetTick();

    if (minigimbal.mode == MINI_GIMBAL_RELAX ||
        minigimbal.mode == MINI_GIMBAL_INIT ||
        chassis_ctrl.mode == CHASSIS_RELAX ||
        chassis_ctrl.chassis_online == 0 ||
        chassis_ctrl.mode == CHASSIS_AUTO)
    {
        main_yaw_manual_active = 0;
        main_yaw_fast_mode = 0;
        return;
    }

    if (main_yaw_manual_active == 0 || main_yaw_manual_mode != chassis_ctrl.mode)
    {
        main_yaw_dir = main_yaw_data;
        main_yaw_request = main_yaw_data;
        main_yaw_manual_mode = chassis_ctrl.mode;
        main_yaw_manual_active = 1;
        main_yaw_fast_mode = 0;
    }

    if (main_yaw_ctrl_pending != 0)
    {
        main_yaw_request = theta_format(main_yaw_ctrl.main_yaw);
        main_yaw_dir = main_yaw_request;
        main_yaw_ctrl_pending = 0;
        main_yaw_fast_mode = 0;
        return;
    }

    if ((now - main_yaw_ctrl_last_rx_tick) <= MAIN_YAW_FAST_CTRL_HOLD_MS)
    {
        return;
    }

    if (chassis_ctrl.mode == CHASSIS_RC_MOVE ||
        chassis_ctrl.mode == CHASSIS_RC_SPIN ||
        chassis_ctrl.mode == CHASSIS_GIMBAL_LINK)
    {
        main_yaw_request = theta_format(
            main_yaw_request +
            (fp32)rc_ctrl.rc.ch[CHASSIS_VW_CHANNEL] * MAIN_YAW_RC_STEP_PER_CHANNEL);
    }

    center_error = minigimbal.yaw.relative_angle_get - MAIN_YAW_CENTER_ANGLE;
    if (isfinite(center_error) && fabsf(center_error) > MAIN_YAW_CENTER_DEADBAND)
    {
        main_yaw_request = theta_format(
            main_yaw_request +
            ((center_error > 0.0f) ? -MAIN_YAW_CENTER_SIGN : MAIN_YAW_CENTER_SIGN) *
            MAIN_YAW_SLOW_STEP_PER_LOOP);
    }

    request_delta = theta_format(main_yaw_request - main_yaw_dir);
    if (main_yaw_fast_mode == 0 && fabsf(request_delta) > MAIN_YAW_FAST_JUMP_ANGLE)
    {
        main_yaw_fast_mode = 1;
    }
    else if (main_yaw_fast_mode != 0 && fabsf(request_delta) <= MAIN_YAW_FAST_FINISH_ANGLE)
    {
        main_yaw_fast_mode = 0;
    }

    step_limit = (main_yaw_fast_mode != 0) ?
        MAIN_YAW_FAST_STEP_PER_LOOP : MAIN_YAW_SLOW_STEP_PER_LOOP;
    main_yaw_dir = theta_format(
        main_yaw_dir + fp32_constrain(request_delta, -step_limit, step_limit));
}

/* 小云台初始化：完成 PID、滤波器和回中状态配置 */
static void mini_gimbal_state_init(void)
{
    /* 初始化工作模式 */
    minigimbal.mode = minigimbal.last_mode = MINI_GIMBAL_RELAX;

    /* 初始化 Yaw 双环 PID */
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

    /* 初始化 Pitch 双环 PID */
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

    /* 初始化 HJ_MPC 状态与回中状态 */
    mini_gimbal_mpc_reset();
    minigimbal.mini_yaw_is_back = 0;
    minigimbal.mini_pitch_is_back = 0;
    minigimbal.last_mode = MINI_GIMBAL_RELAX;

    minigimbal.yaw_mpc.ffp  = MPC_YAW_FFP;
    minigimbal.yaw_mpc.pidp = MPC_YAW_PIDP;

    /* 设置编码器零位偏置 */
    minigimbal.yaw.motor_info.offset_ecd = 7050;
    minigimbal.pitch.motor_info.offset_ecd = 4955;
}

/* 小云台模式设置：根据右拨杆切换失能、遥控和全云台模式 */
static void mini_gimbal_mode_set(void)
{
    switch (rc_ctrl.rc.s[RC_s_R])
    {
        /* 右拨杆下：整机失能 */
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
static void mini_gimbal_can_send(void)
{
    /* 发送 Yaw 电机控制量 */
    Can_Send_Dji_Motor(
        CAN_1,
        CAN_DJI_MOTOR_0x2FE_ID,
        minigimbal.yaw.give_current,
        0,
        0,
        0);

    /* 计算 Pitch 重力补偿并发送 DM 电机控制量 */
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

    /* 降低发送频率 */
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


/* Yaw 回中处理：未到位时持续拉回零位 */
static void mini_gimbal_yaw_back_handle(void)
{
    /* 回中到位后置位标志 */
    if (minigimbal.yaw.relative_angle_get >= (YAW_BACK_ANGLE - 0.5f) &&
        minigimbal.yaw.relative_angle_get <= (YAW_BACK_ANGLE + 0.5f))
    {
        minigimbal.mini_yaw_is_back = 1;
    }
    else
    {
        /* 未回中时继续给零位目标 */
        minigimbal.yaw.relative_angle_set = YAW_BACK_ANGLE;
    }
}

/* Pitch 回中处理：未到位时持续拉回零位 */
static void mini_gimbal_pitch_back_handle(void)
{
    /* 回中到位后置位标志 */
    if (minigimbal.pitch.relative_angle_get >= (PITCH_BACK_ANGLE - 5.5f) &&
        minigimbal.pitch.relative_angle_get <= (PITCH_BACK_ANGLE + 5.5f))
    {
        minigimbal.mini_pitch_is_back = 1;
    }
    else
    {
        /* 未回中时继续给零位目标 */
        minigimbal.pitch.relative_angle_set = PITCH_BACK_ANGLE;
    }
}

/* 手动控制处理：根据遥控量更新 Yaw 和 Pitch 目标角 */
static void mini_gimbal_active_handle(void)
{
    /* 根据遥控输入累加角度目标 */
    minigimbal.yaw.relative_angle_set +=
        (float32_t)rc_ctrl.rc.ch[MINI_YAW_CHANNEL] * RC_TO_YAW * MINI_GIMBAL_RC_MOVE_RATIO_YAW;
    minigimbal.pitch.relative_angle_set +=
        (float32_t)rc_ctrl.rc.ch[MINI_PITCH_CHANNEL] * RC_TO_PITCH * MINI_GIMBAL_RC_MOVE_RATIO_PIT;

    /* 对目标角度进行机械限位保护 */
    minigimbal.yaw.relative_angle_set =
        fp32_constrain(minigimbal.yaw.relative_angle_set, MINI_YAW_MIN_ANGLE, MINI_YAW_MAX_ANGLE);
    minigimbal.pitch.relative_angle_set =
        fp32_constrain(minigimbal.pitch.relative_angle_set, MINI_PITCH_MIN_ANGLE, MINI_PITCH_MAX_ANGLE);
}

/* 巡逻处理：更新小云台和大 Yaw 的巡逻目标 */
static void mini_gimbal_patrol_handle(void)
{
    fp32 pitchMin = 0.0f;
    fp32 pitchMax = 0.0f;
    fp32 pitchPatrolSpeed = 0.0f;

    /* 根据巡逻模式加载对应的巡逻参数 */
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

    /* 更新 Pitch 轴巡逻目标 */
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

/* 自动射击处理：有目标时跟踪，无目标时退回巡逻 */
static void mini_gimbal_auto_shoot_handle(void)
{
    mini_gimbal_main_yaw_auto_ctrl();

    /* 有目标锁定时进入自动跟踪，自瞄优先级高于大Yaw定点 */
    if (gimbal_ctrl.target_lock == 0x31)
    {
        patrol_state.last_mode = 1;

        /* Yaw 超出机械限位时退出自动跟踪 */
        if (minigimbal.yaw.relative_angle_get   >= MINI_YAW_MAX_ANGLE   ||
            minigimbal.yaw.relative_angle_get   <= MINI_YAW_MIN_ANGLE   ||
            minigimbal.pitch.relative_angle_get >= MINI_PITCH_MAX_ANGLE ||
            minigimbal.pitch.relative_angle_get <= MINI_PITCH_MIN_ANGLE)
        {
            patrol_state.detect_flag = 0;
            minigimbal.yaw.relative_angle_set = YAW_BACK_ANGLE;
            if (minigimbal.mode == MINI_GIMBAL_RC)
            {
                mini_gimbal_patrol_handle();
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
    /* 丢失目标时等待超时，再切回巡逻 */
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
                mini_gimbal_patrol_handle();
            }
        }
    }
}

/* 失能处理：清空控制量并关闭发射机构输出 */
static void mini_gimbal_relax_handle(void)
{
    /* 清零云台与视觉控制量 */
    minigimbal.yaw.give_current = 0;
    minigimbal.pitch.target_speed = 0;
    minigimbal.pitch.gravity_torque = 0;
    gimbal_ctrl.fire_command = 0;
    gimbal_ctrl.fire_mode = Fire_OFF;
    gimbal_ctrl.target_lock = 0;
    // gimbal_ctrl.yaw = 0;
    // gimbal_ctrl.yaw_vel = 0.0f;
    // gimbal_ctrl.yaw_acc = 0.0f;
    // gimbal_ctrl.pitch = 0;
    // gimbal_ctrl.pitch_vel = 0.0f;
    // gimbal_ctrl.pitch_acc = 0.0f;
    // gimbal_ctrl.main_yaw = 0;

    mini_gimbal_mpc_reset();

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
    main_yaw_manual_active = 0;
    main_yaw_fast_mode = 0;

    /* 发射机构同步失能 */
    Launcher_Relax_Handle();
}

static void mini_gimbal_mpc_reset(void)
{
    memset(&minigimbal.yaw_mpc, 0, sizeof(minigimbal.yaw_mpc));
}

/* HJ_MPC 控制：覆盖原 PID 的绝对角、仅 Yaw 回中和自动瞄准三种模式。 */
static void mini_gimbal_hj_mpc_control_loop_calculate(int mode)
{
    PID_t *yaw_angle_pid;
    PID_t *yaw_speed_pid;
    fp32 yaw_angle_get;
    fp32 yaw_angle_set;
    fp32 yaw_speed_set;
    fp32 yaw_speed_max;
    fp32 yaw_speed_sign;

    switch (mode)
    {
        case MINI_ABSOLUTE_CTRL:
            if (minigimbal.mode == MINI_GIMBAL_RC) Launcher_Relax_Handle();
            yaw_angle_pid = &minigimbal.yaw.angle_p;
            yaw_speed_pid = &minigimbal.yaw.speed_p;
            yaw_angle_get = minigimbal.yaw.relative_angle_get;
            yaw_angle_set = minigimbal.yaw.relative_angle_set;
            yaw_speed_sign = -1.0f;
            yaw_speed_max = MINI_GIMBAL_YAW_SPEED_MAX_OUT;
            minigimbal.yaw_mpc.vel_set = 0.0f;
            minigimbal.yaw_mpc.acc_set = 0.0f;
            minigimbal.pitch.target_speed = pid_calc(
                &minigimbal.pitch.angle_p,
                minigimbal.pitch.relative_angle_get,
                minigimbal.pitch.relative_angle_set);
            break;

        case MINI_ONLY_YAW:
            yaw_angle_pid = &minigimbal.yaw.angle_p;
            yaw_speed_pid = &minigimbal.yaw.speed_p;
            yaw_angle_get = minigimbal.yaw.relative_angle_get;
            yaw_angle_set = 0.0f;
            yaw_speed_sign = -1.0f;
            yaw_speed_max = MINI_GIMBAL_YAW_SPEED_MAX_OUT;
            minigimbal.yaw_mpc.vel_set = 0.0f;
            minigimbal.yaw_mpc.acc_set = 0.0f;
            minigimbal.pitch.target_speed = 0.0f;
            break;

        case MINI_AUTO_CTRL:
            first_order_filter_cali(&minigimbal_filter.auto_yaw_angle_set, minigimbal.yaw.absolute_angle_set);
            yaw_angle_pid = &minigimbal.yaw.auto_angle_p;
            yaw_speed_pid = &minigimbal.yaw.auto_speed_p;
            yaw_angle_get = minigimbal.yaw.absolute_angle_get;
            yaw_angle_set = minigimbal_filter.auto_yaw_angle_set.out;
            yaw_speed_sign = 1.0f;
            yaw_speed_max = MINI_GIMBAL_YAW_AUTO_SPEED_MAX_OUT;
            minigimbal.yaw_mpc.vel_set = gimbal_ctrl.yaw_vel;
            minigimbal.yaw_mpc.acc_set = gimbal_ctrl.yaw_acc;
            first_order_filter_cali(&minigimbal_filter.auto_pitch_angle_set, minigimbal.pitch.absolute_angle_set);
            minigimbal.pitch.target_speed = pid_calc(
                &minigimbal.pitch.auto_angle_p,
                minigimbal.pitch.absolute_angle_get,
                minigimbal_filter.auto_pitch_angle_set.out);
            break;

        default:
            return;
    }

    yaw_speed_set = yaw_speed_sign * pid_loop_calc(
        yaw_angle_pid,
        yaw_angle_get,
        yaw_angle_set,
        180,
        -180);

    minigimbal.yaw_mpc.vel_set = gimbal_ctrl.yaw_vel;
    minigimbal.yaw_mpc.acc_set = gimbal_ctrl.yaw_acc;

    minigimbal.yaw.speed_set = yaw_speed_set + minigimbal.yaw_mpc.vel_set;
    minigimbal.yaw.speed_set = fp32_constrain(
        minigimbal.yaw.speed_set,
        -yaw_speed_max,
        yaw_speed_max);

    minigimbal.yaw_mpc.pid_current = -pid_calc(
        yaw_speed_pid,
        INS_gyro[0] * MOTOR_RAD_TO_ANGLE,
        minigimbal.yaw.speed_set);
    minigimbal.yaw_mpc.ff_current = -(
        MPC_YAW_JE * minigimbal.yaw_mpc.acc_set +
        MPC_YAW_BE * minigimbal.yaw_mpc.vel_set);
    minigimbal.yaw_mpc.ff_current = minigimbal.yaw_mpc.ff_current;
    minigimbal.yaw_mpc.final_current = minigimbal.yaw_mpc.pid_current * minigimbal.yaw_mpc.pidp
                                     + minigimbal.yaw_mpc.ff_current * minigimbal.yaw_mpc.ffp;
    minigimbal.yaw_mpc.final_current = fp32_constrain(
        minigimbal.yaw_mpc.final_current,
        -yaw_speed_max,
        yaw_speed_max);
    minigimbal.yaw.give_current = (int16_t)minigimbal.yaw_mpc.final_current;

    first_order_filter_cali(&minigimbal_filter.auto_pitch_angle_set, minigimbal.pitch.absolute_angle_set);
    minigimbal.pitch.target_speed = pid_calc(
        &minigimbal.pitch.auto_angle_p,
        minigimbal.pitch.absolute_angle_get,
        minigimbal_filter.auto_pitch_angle_set.out);
}

/* 控制算法选择：只在此处切换原 PID 与 HJ_MPC。 */
static void mini_gimbal_control_loop_select(int mode)
{
    mini_gimbal_control_loop_calculate(mode);
    // mini_gimbal_hj_mpc_control_loop_calculate(mode);
}

/* 闭环控制计算：根据控制方式计算 Yaw 电流和 Pitch 目标速度 */
static void mini_gimbal_control_loop_calculate(int mode)
{
    /* 手动绝对角模式 */
    if (mode == MINI_ABSOLUTE_CTRL)
    {
        if (minigimbal.mode == MINI_GIMBAL_RC) Launcher_Relax_Handle();

        /* Yaw 角度环与速度环 */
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

        /* Pitch 角度环 */
        minigimbal.pitch.target_speed = pid_calc(
            &minigimbal.pitch.angle_p,
            minigimbal.pitch.relative_angle_get,
            minigimbal.pitch.relative_angle_set);
    }
    /* 仅 Yaw 回中模式 */
    else if (mode == MINI_ONLY_YAW)
    {
        /* Yaw 角度环与速度环 */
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

        /* 自动模式下的 Pitch 角度环 */
        first_order_filter_cali(&minigimbal_filter.auto_pitch_angle_set, minigimbal.pitch.absolute_angle_set);
        minigimbal.pitch.target_speed = pid_calc(
            &minigimbal.pitch.auto_angle_p,
            minigimbal.pitch.absolute_angle_get,
            minigimbal_filter.auto_pitch_angle_set.out);
    }
}

/** @brief 更新姿态、视觉及比赛上报信息 */
void mini_gimbal_info_update(void)
{
    /* 更新 Pitch 绝对角与相对角 */
    minigimbal.pitch.absolute_angle_get = (fp32)INS_angle[2] * MOTOR_RAD_TO_ANGLE;
    minigimbal.pitch.relative_angle_get = Motor_Ecd_to_Angle_Change(
        (uint16_t)minigimbal.motor_pitch.position,
        minigimbal.pitch.motor_info.offset_ecd);

    /* 更新 Yaw 绝对角与相对角 */
    minigimbal.yaw.absolute_angle_get = (fp32)INS_angle[0] * MOTOR_RAD_TO_ANGLE;
    minigimbal.yaw.relative_angle_get = -Motor_Ecd_to_Angle_Change(
        minigimbal.yaw.motor_info.ecd,
        minigimbal.yaw.motor_info.offset_ecd);

    /* 更新绝对角速度 */
    minigimbal.raw_yaw_vel = (fp32)INS_gyro[2];
    minigimbal.raw_pitch_vel = (fp32)INS_gyro[0];

    /* 填充视觉发送数据 */
    vision_data.yaw = minigimbal.yaw.absolute_angle_get;
    vision_data.yaw_vel = minigimbal.raw_yaw_vel;
    vision_data.pitch = minigimbal.pitch.absolute_angle_get;
    vision_data.pitch_vel = minigimbal.raw_pitch_vel;
    vision_data.roll = (fp32)INS_angle[2] * MOTOR_RAD_TO_ANGLE;
    vision_data.main_yaw = main_yaw_data;
    for (int i = 0; i < 4; ++i)
    {
        vision_data.quaternion[i] = INS_quat[i];
    }
    vision_data.id = Referee.GameRobotStat.robot_id;
    vision_data.shoot_speed = Referee.ShootData.initial_speed;

    /* 上报视觉与比赛信息 */
    rm_queue_data(VISION_ID, &vision_data, sizeof(vision_t));
    update_competition_info();
    if (HAL_GetTick() - last_competition_info_tx_tick >= BOARD_CAN2_TX_PERIOD_MS)
    {
        CANCommSend(competition_info_send, (uint8_t *)&competition);
        last_competition_info_tx_tick = HAL_GetTick();
    }
}

/* 掉线处理：离线时回退到安全状态 */
static void mini_gimbal_device_offline_handle(void)
{
    /* 遥控离线时直接失能 */
    if (get_detect_status(DETECT_REMOTE) == OFFLINE)
    {
        minigimbal.mode = MINI_GIMBAL_RELAX;
    }

    /* 自瞄离线时清空视觉控制量 */
    if (get_detect_status(DETECT_AUTO_AIM) == OFFLINE)
    {
        gimbal_ctrl.pitch = 0;
        gimbal_ctrl.yaw = 0;
        gimbal_ctrl.main_yaw = 0;
        gimbal_ctrl.fire_command = 0;
        gimbal_ctrl.fire_mode = Fire_OFF;
        gimbal_ctrl.target_lock = 0;
        gimbal_ctrl.yaw_vel = 0.0f;
        gimbal_ctrl.yaw_acc = 0.0f;
        mini_gimbal_mpc_reset();
    }

    /* 外置 IMU 离线时停止 HJ_MPC 前馈并等待姿态重新就绪 */
    if (get_detect_status(DETECT_EXTERNAL_IMU) == OFFLINE || imu_done_flag == 0)
    {
        gimbal_ctrl.yaw_vel = 0.0f;
        gimbal_ctrl.yaw_acc = 0.0f;
        mini_gimbal_mpc_reset();
    }

    /* 自动底盘离线时清空自动速度目标 */
    if (get_detect_status(DETECT_AUTO_CHASSIS_CTRL) == OFFLINE)
    {
        auto_chassis_ctrl.vx = 0;
        auto_chassis_ctrl.vy = 0;
    }

    /* 小云台电机离线时退回失能模式 */
    if (get_detect_status(DETECT_MINI_GIMBAL_PITCH) == OFFLINE ||
        get_detect_status(DETECT_MINI_GIMBAL_YAW) == OFFLINE)
    {
        minigimbal.last_mode = MINI_GIMBAL_RELAX;
        minigimbal.mode = MINI_GIMBAL_RELAX;
    }
}

/* 导航转发数据接收：从大 Yaw CAN 接收导航命令并更新全局结构体 */
static void mini_gimbal_nav_forward_update(void)
{
    if (nav_chassis_ctrl_rx->update_flag)
    {
        memcpy(&auto_chassis_ctrl, CANCommGet(nav_chassis_ctrl_rx), sizeof(auto_chassis_ctrl_t));
        detect_handle(DETECT_AUTO_CHASSIS_CTRL);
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

/* ================================ 对外接口 ================================ */
void mini_gimbal_chassis_debug_update(uint8_t *uart_buffer)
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

/** @brief 初始化小云台控制模块及通信实例 */
void mini_gimbal_init(void)
{
    mini_gimbal_state_init();
    Launcher_Init();
    usart1_init(chassis_debug_rx_buf, CHASSIS_DEBUG_BUFFER_SIZE);

    /* CAN 实例必须在任务启动延时前注册，避免丢失启动阶段数据。 */
    yaw_receive = CANCommInit(&yaw_receive_config);
    target_info_send = CANCommInit(&target_info_send_config);
    competition_info_send = CANCommInit(&competition_info_send_config);
    nav_chassis_ctrl_rx = CANCommInit(&nav_chassis_ctrl_rx_config);
    nav_mode_ctrl_rx = CANCommInit(&nav_mode_ctrl_rx_config);
    nav_posture_cmd_rx = CANCommInit(&nav_posture_cmd_rx_config);
}


/** @brief 执行一轮小云台、发射机构和底盘联动控制 */
void mini_gimbal_control_update(void)
{
    mini_gimbal_mode_set();
    Launcher_Mode_Set();
    mini_gimbal_chassis_mode_set();
    mini_gimbal_device_offline_handle();

    memcpy(&main_yaw_data_rad, CANCommGet(yaw_receive), sizeof(float));
    main_yaw_data = main_yaw_data_rad * MOTOR_RAD_TO_ANGLE;
    mini_gimbal_nav_forward_update();

    chassis_ctrl.chassis_online =
        (Referee.GameRobotStat.power_management_chassis_output == 0) ? 0 : 1;

    switch (minigimbal.mode)
    {
        case MINI_GIMBAL_RELAX:
        {
            mini_gimbal_relax_handle();
            break;
        }

        case MINI_GIMBAL_INIT:
        {
            if (minigimbal.mini_yaw_is_back == 0)
            {
                mini_gimbal_yaw_back_handle();
                mini_gimbal_control_loop_select(MINI_ONLY_YAW);
            }
            else if (imu_done_flag == 0)
            {
                mini_gimbal_control_loop_select(MINI_ONLY_YAW);
            }
            else if (minigimbal.mini_pitch_is_back == 0)
            {
                mini_gimbal_pitch_back_handle();
                mini_gimbal_control_loop_select(MINI_ABSOLUTE_CTRL);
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
            mini_gimbal_chassis_handle();
            if (minigimbal.mini_yaw_is_back == 1 &&
                minigimbal.mini_pitch_is_back == 1 &&
                imu_done_flag == 1)
            {
                if (chassis_ctrl.mode == CHASSIS_AUTO)
                {
                    mini_gimbal_auto_shoot_handle();
                    if (patrol_state.detect_flag == 1)
                    {
                        mini_gimbal_control_loop_select(MINI_AUTO_CTRL);
                    }
                    else
                    {
                        mini_gimbal_control_loop_select(MINI_ABSOLUTE_CTRL);
                    }
                }
                else
                {
                    mini_gimbal_control_loop_select(MINI_ABSOLUTE_CTRL);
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
            mini_gimbal_chassis_handle();
            if (minigimbal.mini_yaw_is_back == 1 &&
                minigimbal.mini_pitch_is_back == 1 &&
                imu_done_flag == 1)
            {
                mini_gimbal_auto_shoot_handle();
                if (patrol_state.detect_flag == 1)
                {
                    mini_gimbal_control_loop_select(MINI_AUTO_CTRL);
                }
                else
                {
                    mini_gimbal_active_handle();
                    mini_gimbal_control_loop_select(MINI_ABSOLUTE_CTRL);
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

    mini_gimbal_main_yaw_manual_center_ctrl();

    Launcher_Control();
    mini_gimbal_can_send();
    chassis_ctrl.vw = 0;
    chassis_ctrl.yaw_angle = main_yaw_dir;
    chassis_ctrl.yaw_ref = main_yaw_data;
    chassis_ctrl.chassis_remain_energy = Referee.Buff.remaining_energy;
    chassis_ctrl.chassis_power_limit = Referee.GameRobotStat.chassis_power_limit;
    chassis_ctrl.chassis_power_buffer = Referee.PowerHeatData.buffer_energy;
    uart_send_data((uint8_t *)&chassis_ctrl, sizeof(Chassis_Ctrl_Info_t), CHASSIS_CTRL);
}
