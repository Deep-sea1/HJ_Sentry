/* ================================ 头文件包含 ================================ */
#include "chassis.h"
#include "yaw.h"
#include "math.h"
#include "bsp_usart.h"
#include "usart.h"
#include "crc8_crc16.h"
#include "power_limiter.h"
#include "cap.h"
#include "power_meter.h"
#include "ins.h"

/* ================================ 变量定义 ================================ */
extern first_order_filter_type_t yaw_ctrl_filter;

Chassis_t          chassis = {.mode[NOW] = CHASSIS_INIT};   // 底盘主状态与数据
static Limiter_Handle str_list[4] = {                       // 舵向电机功率限制器句柄
    &chassis.motor_limiter.Str_LF_Limiter, &chassis.motor_limiter.Str_RF_Limiter,
    &chassis.motor_limiter.Str_RB_Limiter, &chassis.motor_limiter.Str_LB_Limiter
};
static Limiter_Handle tra_list[4] = {                       // 行进电机功率限制器句柄
    &chassis.motor_limiter.Tra_RF_Limiter, &chassis.motor_limiter.Tra_LF_Limiter,
    &chassis.motor_limiter.Tra_LB_Limiter, &chassis.motor_limiter.Tra_RB_Limiter
};
static LimiterScheduler_t str_scheduler;                    // 舵向功率调度器
static LimiterScheduler_t tra_scheduler;                    // 行进功率调度器

static fp32        speed_XYZ[WHEEL_CNT] = {0.0f};           // 四轮合成速度缓存
static uint8_t     usart1_buff[CHASSIS_BUFFER_SIZE] = {0};  // 串口 DMA 接收缓冲区

static Pid_t       chassis_follow_p;                        // 遥控跟随闭环控制器
static Pid_t       auto_chassis_follow_p;                   // 自动模式锁世界角闭环控制器
static fp32        auto_move_imu_yaw_deg = 0.0f;            // 自动模式入口锁定的底盘 IMU yaw，用作世界角主反馈
static bool_t      auto_move_imu_locked = 0;                // 底盘 IMU 参考是否有效，失效时回退到旧大 yaw 反推链路
static fp32        auto_move_frame_yaw_deg = 0.0f;          // 自动模式锁定的底盘世界前方角 (deg)
static bool_t      auto_move_frame_locked = 0;              // 自动模式参考系是否已锁定
static fp32        front = 0.0f;                            // 舵轮解算使用的当前前方补偿角
static fp32        power_limit = 0.0f;                      // 功率限制缓存
static uint8_t     chassis_can_tx_phase = 0;                // 底盘 DJI 控制帧分相发送阶段

static uint8_t     length;                                  // 串口帧负载长度
static chassis_cmd_cp temp;                                 // 串口协议临时缓存

/* ============================== 内部函数声明 ============================== */
static void chassis_init_handler(void);
static void str_offset_init_handler(void);
static void chassis_set_mode_handler(void);
static void chassis_relax_handler(void);
static void chassis_motor_mapping_handler(void);
static void chassis_power_ctrl_handler(int16_t str[4], int16_t tra[4]);
static void chassis_gyro_direction_check(void);
static void steering_wheel_kinematics_calc(void);
static bool_t chassis_check_just_gyro(void);
static void chassis_watching_dog_handler(void);
static void chassis_cmd_update(uint8_t *uart_buffer);
static fp32 get_chassis_abs_yaw_deg(void);
static void chassis_clear_drive_state(void);
static void chassis_reset_follow_state(void);
static void chassis_reset_track_control_state(void);
static void chassis_reset_auto_move_frame(void);
static void chassis_lock_auto_move_frame(void);
static bool_t chassis_is_yaw_frame_valid(void);
static bool_t chassis_is_imu_frame_valid(void);
static fp32 chassis_get_imu_yaw_deg(void);
static bool_t chassis_get_auto_frame_delta_ecd(fp32 *delta_ecd, bool_t *using_imu);
static void chassis_send_dji_frames(const int16_t str_out[WHEEL_CNT], const int16_t tra_out[WHEEL_CNT]);
static void chassis_handle_mode_transition(Chassis_Mode_e old_mode, Chassis_Mode_e new_mode);
static void chassis_debug_send_handler(void);
static void chassis_follow_front(void);
void USART1_IRQHandler(void);

/**
 * @brief  底盘初始化处理
 * @note   初始化电机对象、功率限制器和任务启动时需要的状态量
 */
static void chassis_init_handler()
{
    /* 初始化四个舵向电机和行进电机对象 */
    for(int i = 0; i < WHEEL_CNT; ++i) {
        STR_Motor_Init(&chassis.steer[i]);
        TRA_Motor_Init(&chassis.track[i]);
    }

    /* 设置上电默认模式，并在进入运行前完成零点标定 */
    chassis.mode[LAST] = chassis.mode[NOW];
    chassis.mode[NOW] = CHASSIS_RELAX;      // 上电默认失能，防止电机突转
    str_offset_init_handler();              // 先完成零点标定，再进入后续解算
    chassis_set_mode_handler();

    /* 初始化各电机功率限制器参数 */
    powerInitialiseLimiter(&chassis.motor_limiter.Str_LF_Limiter, MODEL_6020);
    powerInitialiseLimiter(&chassis.motor_limiter.Tra_LF_Limiter, MODEL_3508);
    powerInitialiseLimiter(&chassis.motor_limiter.Str_RF_Limiter, MODEL_6020);
    powerInitialiseLimiter(&chassis.motor_limiter.Tra_RF_Limiter, MODEL_3508);
    powerInitialiseLimiter(&chassis.motor_limiter.Str_RB_Limiter, MODEL_6020);
    powerInitialiseLimiter(&chassis.motor_limiter.Tra_RB_Limiter, MODEL_3508);
    powerInitialiseLimiter(&chassis.motor_limiter.Str_LB_Limiter, MODEL_6020);
    powerInitialiseLimiter(&chassis.motor_limiter.Tra_LB_Limiter, MODEL_3508);

    /* 初始化舵向和行进功率调度器 */
    powerInitialiseLimiterScheduler(&str_scheduler, 4, str_list, 400.0f, 50.0f);
    powerInitialiseLimiterScheduler(&tra_scheduler, 4, tra_list, 120.0f, 20.0f);

    /* 初始化底盘跟随控制器 */
    pid_init(&chassis_follow_p, (uint32_t)FOLLOW_MAX_VZ, 0,
             FOLLOW_KP, FOLLOW_KI, FOLLOW_KD);
    pid_init(&auto_chassis_follow_p, (uint32_t)FOLLOW_MAX_VZ, 0,
         AUTO_FOLLOW_KP, AUTO_FOLLOW_KI, AUTO_FOLLOW_KD);
}

/** @brief 清空底盘速度矢量及驱动侧缓存状态 */
static void chassis_clear_drive_state(void)
{
    chassis.vector.speed.vx = 0.0f;
    chassis.vector.speed.vy = 0.0f;
    chassis.vector.speed.vz = 0.0f;
    chassis.vector.speed.fusion_vector[XY].value = 0.0f;
    chassis.vector.speed.fusion_vector[XY].direction = 0.0f;
    chassis.vector.speed.fusion_vector[XYZ].value = 0.0f;
    chassis.vector.speed.fusion_vector[XYZ].direction = 0.0f;

    for(int i = 0; i < WHEEL_CNT; ++i) {
        speed_XYZ[i] = 0.0f;
        chassis.track[i].velocity = 0.0f;
        chassis.track[i].target_velocity = 0.0f;
        chassis.track[i].speed_loop.set[NOW] = 0.0f;
        chassis.track[i].speed_loop.set[LAST] = 0.0f;
    }
}

/** @brief 重置底盘跟随环状态，避免模式切换后沿用旧误差 */
static void chassis_reset_follow_state(void)
{
    /* 避免上一模式误差残留 */
    pid_reset(&chassis_follow_p, FOLLOW_KP, FOLLOW_KI, FOLLOW_KD);
    chassis_follow_p.err[NOW] = 0.0f;
    chassis_follow_p.err[LAST] = 0.0f;
    chassis_follow_p.set[NOW] = 0.0f;
    chassis_follow_p.set[LAST] = 0.0f;
    chassis_follow_p.get = 0.0f;
    pid_reset(&auto_chassis_follow_p, AUTO_FOLLOW_KP, AUTO_FOLLOW_KI, AUTO_FOLLOW_KD);
    auto_chassis_follow_p.err[NOW] = 0.0f;
    auto_chassis_follow_p.err[LAST] = 0.0f;
    auto_chassis_follow_p.set[NOW] = 0.0f;
    auto_chassis_follow_p.set[LAST] = 0.0f;
    auto_chassis_follow_p.get = 0.0f;
    chassis.vector.speed.vz = 0.0f;
}

/** @brief 重置3508速度环内部状态，避免模式切换时残留积分造成误转 */
static void chassis_reset_track_control_state(void)
{
    for(int i = 0; i < WHEEL_CNT; ++i) {
        pid_reset(&chassis.track[i].speed_loop,
                  TRA_MOTOR_SPEED_KP,
                  TRA_MOTOR_SPEED_KI,
                  TRA_MOTOR_SPEED_KD);
        chassis.track[i].speed_loop.err[NOW] = 0.0f;
        chassis.track[i].speed_loop.err[LAST] = 0.0f;
        chassis.track[i].speed_loop.set[NOW] = 0.0f;
        chassis.track[i].speed_loop.set[LAST] = 0.0f;
        chassis.track[i].speed_loop.get = 0.0f;
        chassis.track[i].velocity = 0.0f;
        chassis.track[i].target_velocity = 0.0f;
    }
}

/** @brief 清空自动模式参考系锁定状态 */
static void chassis_reset_auto_move_frame(void)
{
    /* 解除自动模式参考系锁定，等待下次进入自动时重新取基准 */
    auto_move_frame_yaw_deg = 0.0f;
    auto_move_frame_locked = 0;
    auto_move_imu_yaw_deg = 0.0f;
    auto_move_imu_locked = 0;
}

/** @brief 按固定周期回传底盘调试信息 */
static void chassis_debug_send_handler(void)
{
    static uint8_t debug_send_count = 0;
    Chassis_Debug_Info_t debug_info;

    if(++debug_send_count < CHASSIS_DEBUG_SEND_PERIOD) {
        return;
    }
    debug_send_count = 0;

    debug_info.power = powerData.power;
    for(int i = 0; i < WHEEL_CNT; ++i) {
        debug_info.steer_speed_rpm[i] = chassis.steer[i].motor.speed_rpm;
        debug_info.track_speed_rpm[i] = chassis.track[i].motor.speed_rpm;
        debug_info.steer_given_current[i] = chassis.steer[i].motor.given_current;
        debug_info.track_given_current[i] = chassis.track[i].motor.given_current;
    }

    uart_send_data((uint8_t *)&debug_info, sizeof(debug_info), CHASSIS_DEBUG);
}

/**
 * @brief  按当前相位只发送一组 DJI 控制帧
 * @note   phase=0 发送两条 0x1FF 舵向帧，phase=1 发送两条 0x200 行走帧
 */
static void chassis_send_dji_frames(const int16_t str_out[WHEEL_CNT], const int16_t tra_out[WHEEL_CNT])
{
    if(chassis_can_tx_phase == 0U) {
        DJI_Send_Motor_Mapping(CAN_1, CAN_DJI_MOTOR_0x1FF_ID, str_out[0], 0, 0, str_out[3]);
        DJI_Send_Motor_Mapping(CAN_2, CAN_DJI_MOTOR_0x1FF_ID, 0, str_out[1], str_out[2], 0);
    } else {
        DJI_Send_Motor_Mapping(CAN_1, CAN_DJI_MOTOR_0x200_ID, 0, tra_out[1], tra_out[2], 0);
        DJI_Send_Motor_Mapping(CAN_2, CAN_DJI_MOTOR_0x200_ID, tra_out[0], 0, 0, tra_out[3]);
    }

    chassis_can_tx_phase ^= 1U;
}

/** @brief 判断大 yaw 反推参考是否可用于自动模式锁角 */
static bool_t chassis_is_yaw_frame_valid(void)
{
    if(get_detect_status(DETECT_UART) == OFFLINE ||
       get_detect_status(DETECT_YAW) == OFFLINE) {
        return 0;
    }

    if(!isfinite(chassis.cmd_data.yaw_feedback) || !isfinite(Get_Yaw_Ecd_Raw())) {
        return 0;
    }

    return 1;
}

/** @brief 判断底盘 IMU 参考是否可用于自动模式锁角 */
static bool_t chassis_is_imu_frame_valid(void)
{
    const fp32 *ins_angle = get_INS_angle_point();
    const fp32 *ins_gyro = get_gyro_data_point();

    /* IMU 必须完成首帧解算且在线，避免预热/掉线时污染自动模式锁角 */
    if(imu_done_flag == 0 || get_detect_status(DETECT_IMU) == OFFLINE) {
        return 0;
    }

    if(ins_angle == NULL || ins_gyro == NULL) {
        return 0;
    }

    if(!isfinite(ins_angle[0]) || !isfinite(ins_gyro[2])) {
        return 0;
    }

    return 1;
}

/** @brief 获取底盘 IMU yaw 角，单位为 deg */
static fp32 chassis_get_imu_yaw_deg(void)
{
    const fp32 *ins_angle = get_INS_angle_point();

    if(ins_angle == NULL) {
        return 0.0f;
    }

    /* AHRS 输出单位为 rad，底盘跟随闭环统一使用 deg/ECD 体系 */
    return angle_normalization(ins_angle[0] * RAD2DEG);
}

/** @brief 获取底盘在世界坐标系下的绝对朝向 */
static fp32 get_chassis_abs_yaw_deg(void)
{
    fp32 main_yaw_abs_deg = -chassis.cmd_data.yaw_feedback;
    fp32 main_yaw_relative_deg = get_error_angle_XYZ(YAW_CHASSIS_FRONT_ECD, Get_Yaw_Ecd_Raw()) * ECD2DEG;

    return angle_normalization(main_yaw_abs_deg - main_yaw_relative_deg);
}

/**
 * @brief  获取自动模式当前偏离入口锁定世界角的角度差
 * @note   优先使用底盘 IMU；IMU 无效时回退到大 yaw 绝对角与相对编码反推链路
 */
static bool_t chassis_get_auto_frame_delta_ecd(fp32 *delta_ecd, bool_t *using_imu)
{
    if(delta_ecd == NULL) {
        return 0;
    }
    if(using_imu != NULL) {
        *using_imu = 0;
    }

    if(auto_move_imu_locked && chassis_is_imu_frame_valid()) {
        fp32 delta_deg = angle_normalization(chassis_get_imu_yaw_deg() - auto_move_imu_yaw_deg);
        *delta_ecd = delta_deg * DEG2ECD;
        if(using_imu != NULL) {
            *using_imu = 1;
        }
        return 1;
    }

    if(auto_move_frame_locked && chassis_is_yaw_frame_valid()) {
        fp32 delta_deg = angle_normalization(get_chassis_abs_yaw_deg() - auto_move_frame_yaw_deg);
        *delta_ecd = delta_deg * DEG2ECD;
        return 1;
    }

    return 0;
}

/**
 * @brief  锁定自动模式入口处的世界角参考
 * @note   同时记录 IMU 参考和大 yaw 反推参考，便于运行中自动回退
 */
static void chassis_lock_auto_move_frame(void)
{
    /* 优先锁定底盘本体 IMU yaw，跨地形时不依赖轮子接地状态和大 yaw 关节反推 */
    if(chassis_is_imu_frame_valid()) {
        auto_move_imu_yaw_deg = chassis_get_imu_yaw_deg();
        auto_move_imu_locked = 1;
    } else {
        auto_move_imu_yaw_deg = 0.0f;
        auto_move_imu_locked = 0;
    }

    /* 保留大 yaw 反推参考，供 IMU 失效时继续自动模式的最小可用回退 */
    if(chassis_is_yaw_frame_valid()) {
        auto_move_frame_yaw_deg = get_chassis_abs_yaw_deg();
        auto_move_frame_locked = 1;
    } else {
        auto_move_frame_yaw_deg = 0.0f;
        auto_move_frame_locked = 0;
    }
}

/**
 * @brief  处理底盘模式切换时的状态重置
 * @note   重点清掉模式残留速度、自动模式参考系和跟随环内部状态
 */
static void chassis_handle_mode_transition(Chassis_Mode_e old_mode, Chassis_Mode_e new_mode)
{
    if(old_mode == new_mode) {
        return;
    }

    /* 清掉上一模式残留的底盘速度 */
    chassis_clear_drive_state();

    if(old_mode == CHASSIS_RC_MOVE || new_mode == CHASSIS_RC_MOVE ||
       old_mode == CHASSIS_AUTO || new_mode == CHASSIS_AUTO) {
        chassis_reset_follow_state();
    }

    /* 自动模式切入时重置指令并锁定参考系，其它模式则释放锁定 */
    if(new_mode == CHASSIS_AUTO) {
        chassis.cmd_data.vx = 0.0f;
        chassis.cmd_data.vy = 0.0f;
        chassis.cmd_data.vw = 0.0f;
        chassis.cmd_data.gyro_vw = 0.0f;
        if(chassis_is_imu_frame_valid() || chassis_is_yaw_frame_valid()) {
            chassis_lock_auto_move_frame();
        } else {
            chassis_reset_auto_move_frame();
        }
    } else {
        chassis_reset_auto_move_frame();
    }

    if(new_mode == CHASSIS_GIMBAL_LINK) {
        chassis_reset_track_control_state();
    }
}

/**
 * @brief  舵向电机零点偏移初始化
 * @note   设置四个舵轮相对底盘坐标系的机械安装偏移
 */
static void str_offset_init_handler()
{
    /* 按机械安装角配置四个舵轮的零点偏移（减逆加顺） */
    STR_Motor_Offset_Init(&chassis.steer[STR_MOTOR_LF], STR_LF_OFFSET, STR_LF_OFFSET - ECD45 * 5 - ECD30 - ECD15 * 1.7);
    STR_Motor_Offset_Init(&chassis.steer[STR_MOTOR_RF], STR_RF_OFFSET, STR_RF_OFFSET - ECD45 * 3 - ECD30 - ECD15 * 1.5);
    STR_Motor_Offset_Init(&chassis.steer[STR_MOTOR_RB], STR_RB_OFFSET, STR_RB_OFFSET - ECD45 * 1 - ECD30 - ECD15 * 1.7);
    STR_Motor_Offset_Init(&chassis.steer[STR_MOTOR_LB], STR_LB_OFFSET, STR_LB_OFFSET - ECD45 * 7 - ECD30 - ECD15 * 1.5);
}

/**
 * @brief  底盘模式设置状态机
 * @note   将小云台下发的 `cmd_data.mode` 映射为当前底盘工作模式
 */
static void chassis_set_mode_handler()
{
    switch(chassis.cmd_data.mode) {
        case CHASSIS_RC_MOVE:
        case CHASSIS_RC_SPIN:
        case CHASSIS_AUTO:
        case CHASSIS_GIMBAL_LINK:
        case CHASSIS_RELAX:
            chassis.mode[NOW] = chassis.cmd_data.mode;
            break;

        case CHASSIS_INIT:
        default:
            chassis.mode[NOW] = CHASSIS_RELAX;
            break;
    }
}

/**
 * @brief  底盘失能安全处理
 * @note   失能时持续更新反馈并下发零电流，避免重连后状态突跳
 */
static void chassis_relax_handler()
{
    /* 失能时仍需刷新反馈，避免重新使能后突跳 */
    static const int16_t zero_out[WHEEL_CNT] = {0};

    STR_Motor_Info_Update(&chassis.steer[STR_MOTOR_LF]);
    TRA_Motor_Info_Update(&chassis.track[TRA_MOTOR_LF]);
    STR_Motor_Info_Update(&chassis.steer[STR_MOTOR_RF]);
    TRA_Motor_Info_Update(&chassis.track[TRA_MOTOR_RF]);
    STR_Motor_Info_Update(&chassis.steer[STR_MOTOR_RB]);
    TRA_Motor_Info_Update(&chassis.track[TRA_MOTOR_RB]);
    STR_Motor_Info_Update(&chassis.steer[STR_MOTOR_LB]);
    TRA_Motor_Info_Update(&chassis.track[TRA_MOTOR_LB]);

    chassis_clear_drive_state();
    chassis_reset_follow_state();
    chassis_reset_auto_move_frame();

    chassis_send_dji_frames(zero_out, zero_out);
}

/**
 * @brief  检查小陀螺旋转方向
 * @note   先根据死区判定当前旋转趋势，再更新四个舵轮的自旋方向规划
 */
static void chassis_gyro_direction_check()
{
    fp32 dead_area = GYRO_SPEED_DEAD_AREA;

    /* 根据平移速度决定当前自旋方向检测是否保留死区 */
    if(chassis.vector.speed.fusion_vector[XY].value >= GYRO_XY_SPEED_DEAD_AREA) {
        dead_area = 0.0f;   // 平移量足够大时不再压死区，避免旋转方向判断滞后
    }

    /* 先为四个舵轮更新本轮自旋方向规划 */
    Get_STR_Motor_Spin_Direction(&chassis.steer[STR_MOTOR_LF],
                                 chassis.vector.speed.vz,
                                 dead_area);
    Get_STR_Motor_Spin_Direction(&chassis.steer[STR_MOTOR_RF],
                                 chassis.vector.speed.vz,
                                 dead_area);
    Get_STR_Motor_Spin_Direction(&chassis.steer[STR_MOTOR_RB],
                                 chassis.vector.speed.vz,
                                 dead_area);
    Get_STR_Motor_Spin_Direction(&chassis.steer[STR_MOTOR_LB],
                                 chassis.vector.speed.vz,
                                 dead_area);

    if(chassis.vector.speed.vz > dead_area) {
        chassis.vector.gyro_direction = CLOCKWISE;
    } else if(chassis.vector.speed.vz < -dead_area) {
        chassis.vector.gyro_direction = ANTICLOCKWISE;
    }
}

/** @brief 判断当前是否处于纯自旋状态 */
static bool_t chassis_check_just_gyro()
{
    bool_t res1 = STR_Motor_Just_Gyro(&chassis.steer[STR_MOTOR_LF]);
    bool_t res2 = STR_Motor_Just_Gyro(&chassis.steer[STR_MOTOR_RF]);
    bool_t res3 = STR_Motor_Just_Gyro(&chassis.steer[STR_MOTOR_RB]);
    bool_t res4 = STR_Motor_Just_Gyro(&chassis.steer[STR_MOTOR_LB]);

    return (res1 && res2 && res3 && res4) ? 1 : 0;
}

/**
 * @brief  底盘跟随云台处理逻辑
 * @note   遥控平移模式跟随当前大Yaw相对底盘正前；自动模式跟随进入自动时锁定的
 *         底盘世界前方，避免大Yaw巡逻时把底盘拖着来回摆动。
 */
static void chassis_follow_front(void)
{
    if(chassis.mode[NOW] == CHASSIS_RC_MOVE) {
        fp32 yaw_ecd = Get_Yaw_Ecd_Raw();
        fp32 follow_delta = get_error_angle_XYZ(yaw_ecd, (fp32)YAW_CHASSIS_FRONT_ECD);

        if(fabsf(follow_delta) < FOLLOW_RC_DEAD_AREA) {
            chassis_reset_follow_state();
        } else {
            /* 跟随环直接对最短角差闭环，避免跨 0/8192 时被放大成长弧误差 */
            chassis.vector.speed.vz = pid_calc(&chassis_follow_p, 0.0f, follow_delta);
            fabs_limit(&chassis.vector.speed.vz, FOLLOW_MAX_VZ);
        }
    } else if(chassis.mode[NOW] == CHASSIS_AUTO) {
        fp32 follow_delta = 0.0f;
        bool_t using_imu = 0;

        /* 自动模式优先按底盘 IMU 锁世界角，IMU 不可用时回退到大 yaw 反推链路 */
        if(!chassis_get_auto_frame_delta_ecd(&follow_delta, &using_imu)) {
            chassis_reset_follow_state();
            return;
        }

        if(fabsf(follow_delta) < FOLLOW_AUTO_DEAD_AREA) {
            chassis_reset_follow_state();
        } else {
            /* IMU 与大 yaw 反馈符号相反，按原闭环方向分别计算 */
            chassis.vector.speed.vz = using_imu ?
                pid_calc(&auto_chassis_follow_p, follow_delta, 0.0f) :
                pid_calc(&auto_chassis_follow_p, 0.0f, follow_delta);
            fabs_limit(&chassis.vector.speed.vz, FOLLOW_MAX_VZ);
        }
    }
}

/**
 * @brief  舵轮全向运动学解算
 * @note   根据平移和自旋指令求出四个舵轮的朝向与合成速度
 */
static void steering_wheel_kinematics_calc()
{
    fp32 vx_body = 0.0f;
    fp32 vy_body = 0.0f;

    /* 云台联动模式下底盘不参与运动，直接清状态返回 */
    if(chassis.mode[NOW] == CHASSIS_GIMBAL_LINK) {
        front = 0.0f;
        chassis_clear_drive_state();
        return;
    }

    /* 读取当前大偏航角，用于后续舵轮朝向解算 */
    front = Get_Yaw_Ecd();

    ramp_up_with_limitation(&chassis.vector.speed.vx, -chassis.cmd_data.vx * 5.0f, 0.4f, 660.0f, 3);
    ramp_up_with_limitation(&chassis.vector.speed.vy, -chassis.cmd_data.vy * 5.0f, 0.4f, 660.0f, 3);
    chassis.vector.speed.vz = chassis.cmd_data.gyro_vw;

    /* 自旋时跳过锁角闭环，避免覆盖 gyro_vw；平移参考系仍在下方按锁定世界角补偿 */
    if(chassis.mode[NOW] == CHASSIS_AUTO &&
       fabsf(chassis.cmd_data.gyro_vw) > GYRO_SPEED_DEAD_AREA) {
        chassis_reset_follow_state();
        chassis.vector.speed.vz = chassis.cmd_data.gyro_vw;
    } else {
        chassis_follow_front();
    }

    /* 自动模式按入口锁定世界角补偿平移参考系，小陀螺时也保持世界方向不漂移 */
    if(chassis.mode[NOW] == CHASSIS_AUTO) {
        fp32 frame_delta_ecd = 0.0f;

        /* 若切入 AUTO 时参考链路尚未完成首帧，这里允许恢复后补锁一次 */
        if(!auto_move_frame_locked && !auto_move_imu_locked &&
           (chassis_is_imu_frame_valid() || chassis_is_yaw_frame_valid())) {
            chassis_lock_auto_move_frame();
        }

        if(chassis_get_auto_frame_delta_ecd(&frame_delta_ecd, NULL)) {
            front = ecd_normalization((fp32)YAW_CHASSIS_FRONT_ECD + frame_delta_ecd);
        }
    }

    /* vx/vy 保持底盘本体系指令，front 负责补偿世界角参考 */
    vx_body = chassis.vector.speed.vx;
    vy_body = chassis.vector.speed.vy;

    chassis.vector.speed.fusion_vector[XY].value = get_fusion_XY_speed(vx_body, vy_body);

    /* 小陀螺模式下额外判断是否已经进入纯自旋状态 */
    bool_t flag = 0;
    if(chassis.mode[NOW] == CHASSIS_RC_SPIN) {
        flag = chassis_check_just_gyro();
    }

    Get_Motor2Front_Direction(&chassis.steer[STR_MOTOR_LF],
                              chassis.steer[STR_MOTOR_LF].speed_ecd + front);
    Get_Motor2Front_Direction(&chassis.steer[STR_MOTOR_RF],
                              chassis.steer[STR_MOTOR_RF].speed_ecd + front);
    Get_Motor2Front_Direction(&chassis.steer[STR_MOTOR_RB],
                              chassis.steer[STR_MOTOR_RB].speed_ecd + front);
    Get_Motor2Front_Direction(&chassis.steer[STR_MOTOR_LB],
                              chassis.steer[STR_MOTOR_LB].speed_ecd + front);

    /* 更新本轮整体旋转方向判定 */
    chassis_gyro_direction_check();

    /* 计算四个舵轮在自旋时所需的切向方向分量 */
    Get_STR_Z_Direction(&chassis.steer[STR_MOTOR_LF], chassis.steer[STR_MOTOR_LF].gyro_ecd);
    Get_STR_Z_Direction(&chassis.steer[STR_MOTOR_RF], chassis.steer[STR_MOTOR_RF].gyro_ecd);
    Get_STR_Z_Direction(&chassis.steer[STR_MOTOR_RB], chassis.steer[STR_MOTOR_RB].gyro_ecd);
    Get_STR_Z_Direction(&chassis.steer[STR_MOTOR_LB], chassis.steer[STR_MOTOR_LB].gyro_ecd);

    /* 融合平移和自旋矢量，得到四个舵轮的目标平面方向 */
    Get_STR_Fusion_Plane_Direction(&chassis.steer[STR_MOTOR_LF],
                                   chassis.vector.speed.vz,
                                   chassis.vector.speed.fusion_vector[XY].value,
                                   flag);
    Get_STR_Fusion_Plane_Direction(&chassis.steer[STR_MOTOR_RF],
                                   chassis.vector.speed.vz,
                                   chassis.vector.speed.fusion_vector[XY].value,
                                   flag);
    Get_STR_Fusion_Plane_Direction(&chassis.steer[STR_MOTOR_RB],
                                   chassis.vector.speed.vz,
                                   chassis.vector.speed.fusion_vector[XY].value,
                                   flag);
    Get_STR_Fusion_Plane_Direction(&chassis.steer[STR_MOTOR_LB],
                                   chassis.vector.speed.vz,
                                   chassis.vector.speed.fusion_vector[XY].value,
                                   flag);

    /* 就近选择舵向角；若目标角跨过 90 度，交给反舵逻辑统一处理 */
    Get_STR_Real_Direction(&chassis.steer[STR_MOTOR_LF],
                           chassis.vector.speed.vz,
                           vx_body,
                           vy_body,
                           chassis.vector.speed.fusion_vector[XY].value,
                           flag);
    Get_STR_Real_Direction(&chassis.steer[STR_MOTOR_RF],
                           chassis.vector.speed.vz,
                           vx_body,
                           vy_body,
                           chassis.vector.speed.fusion_vector[XY].value,
                           flag);
    Get_STR_Real_Direction(&chassis.steer[STR_MOTOR_RB],
                           chassis.vector.speed.vz,
                           vx_body,
                           vy_body,
                           chassis.vector.speed.fusion_vector[XY].value,
                           flag);
    Get_STR_Real_Direction(&chassis.steer[STR_MOTOR_LB],
                           chassis.vector.speed.vz,
                           vx_body,
                           vy_body,
                           chassis.vector.speed.fusion_vector[XY].value,
                           flag);

    STR_Motor_Reverse(&chassis.steer[STR_MOTOR_LF]);
    STR_Motor_Reverse(&chassis.steer[STR_MOTOR_RF]);
    STR_Motor_Reverse(&chassis.steer[STR_MOTOR_RB]);
    STR_Motor_Reverse(&chassis.steer[STR_MOTOR_LB]);

    speed_XYZ[TRA_MOTOR_LF] = chassis.steer[STR_MOTOR_LF].vector.speed[XYZ].value;
    speed_XYZ[TRA_MOTOR_RF] = chassis.steer[STR_MOTOR_RF].vector.speed[XYZ].value;
    speed_XYZ[TRA_MOTOR_RB] = chassis.steer[STR_MOTOR_RB].vector.speed[XYZ].value;
    speed_XYZ[TRA_MOTOR_LB] = chassis.steer[STR_MOTOR_LB].vector.speed[XYZ].value;
}

/**
 * @brief  底盘电机映射与驱动处理
 * @note   将解算得到的线速度映射为电机目标，再统一计算控制电流
 */
static void chassis_motor_mapping_handler()
{
    int16_t str_out[WHEEL_CNT];
    int16_t tra_out[WHEEL_CNT];

    if(chassis.mode[NOW] == CHASSIS_GIMBAL_LINK) {
        chassis_clear_drive_state();
    } else {
        fp32 speed_target[WHEEL_CNT];
        fp32 max_abs_speed_target = 0.0f;
        bool_t hold_auto_tracks = 0;

        speed_target[TRA_MOTOR_RF] = -13.2f * speed_XYZ[TRA_MOTOR_RF];
        speed_target[TRA_MOTOR_LF] = 13.2f * speed_XYZ[TRA_MOTOR_LF];
        speed_target[TRA_MOTOR_LB] = 13.2f * speed_XYZ[TRA_MOTOR_LB];
        speed_target[TRA_MOTOR_RB] = -13.2f * speed_XYZ[TRA_MOTOR_RB];

        for(int i = 0; i < WHEEL_CNT; ++i) {
            fp32 abs_speed_target = fabsf(speed_target[i]);
            if(abs_speed_target > max_abs_speed_target) {
                max_abs_speed_target = abs_speed_target;
            }
        }

        if(hold_auto_tracks) {
            chassis_reset_track_control_state();
        } else {
            /* 双斜坡处理放在目标值进入速度环之前，减小驱动轮响应突变 */
            ramp_up_with_two_gain(&chassis.track[TRA_MOTOR_RF].target_velocity, speed_target[0], 3);
            ramp_up_with_two_gain(&chassis.track[TRA_MOTOR_LF].target_velocity, speed_target[1], 3);
            ramp_up_with_two_gain(&chassis.track[TRA_MOTOR_LB].target_velocity, speed_target[2], 3);
            ramp_up_with_two_gain(&chassis.track[TRA_MOTOR_RB].target_velocity, speed_target[3], 3);

            ramp_up(&chassis.track[TRA_MOTOR_RF].speed_loop.set[NOW],
                    chassis.track[TRA_MOTOR_RF].target_velocity,
                    100,
                    6);
            ramp_up(&chassis.track[TRA_MOTOR_LF].speed_loop.set[NOW],
                    chassis.track[TRA_MOTOR_LF].target_velocity,
                    100,
                    6);
            ramp_up(&chassis.track[TRA_MOTOR_LB].speed_loop.set[NOW],
                    chassis.track[TRA_MOTOR_LB].target_velocity,
                    100,
                    6);
            ramp_up(&chassis.track[TRA_MOTOR_RB].speed_loop.set[NOW],
                    chassis.track[TRA_MOTOR_RB].target_velocity,
                    100,
                    6);
        }
    }

    str_out[STR_MOTOR_LF] = (int16_t)STR_Calc_Current(&chassis.steer[STR_MOTOR_LF]);
    str_out[STR_MOTOR_RF] = (int16_t)STR_Calc_Current(&chassis.steer[STR_MOTOR_RF]);
    str_out[STR_MOTOR_RB] = (int16_t)STR_Calc_Current(&chassis.steer[STR_MOTOR_RB]);
    str_out[STR_MOTOR_LB] = (int16_t)STR_Calc_Current(&chassis.steer[STR_MOTOR_LB]);
    tra_out[TRA_MOTOR_RF] = (int16_t)TRA_Calc_Current(&chassis.track[TRA_MOTOR_RF]);
    tra_out[TRA_MOTOR_LF] = (int16_t)TRA_Calc_Current(&chassis.track[TRA_MOTOR_LF]);
    tra_out[TRA_MOTOR_LB] = (int16_t)TRA_Calc_Current(&chassis.track[TRA_MOTOR_LB]);
    tra_out[TRA_MOTOR_RB] = (int16_t)TRA_Calc_Current(&chassis.track[TRA_MOTOR_RB]);

    chassis_power_ctrl_handler(str_out, tra_out);
    power_limit = chassis.cmd_data.chassis_power_limit;
    if (get_detect_status(DETECT_CAP) == ONLINE) {
        power_limit += cap_Get_Boosting_Power(25.0f, 10.0f, 5.0f);
    }


    powerSchedulerUpdate(&str_scheduler, (int16_t)power_limit);
    powerSchedulerUpdate(&tra_scheduler, (int16_t)(power_limit - str_scheduler.totalPredictPower));

    tra_out[TRA_MOTOR_RF] = powerGetLimiterUpdate(&chassis.motor_limiter.Tra_RF_Limiter, tra_out[TRA_MOTOR_RF]);
    tra_out[TRA_MOTOR_LF] = powerGetLimiterUpdate(&chassis.motor_limiter.Tra_LF_Limiter, tra_out[TRA_MOTOR_LF]);
    tra_out[TRA_MOTOR_LB] = powerGetLimiterUpdate(&chassis.motor_limiter.Tra_LB_Limiter, tra_out[TRA_MOTOR_LB]);
    tra_out[TRA_MOTOR_RB] = powerGetLimiterUpdate(&chassis.motor_limiter.Tra_RB_Limiter, tra_out[TRA_MOTOR_RB]);

    chassis_send_dji_frames(str_out, tra_out);
}

/**
 * @brief  底盘安全看门狗
 * @note   任一关键执行器或板间链路离线时都强制回退到失能模式
 */
static void chassis_watching_dog_handler()
{
    if(chassis.mode[NOW] != CHASSIS_RELAX) {
        /* 检查四个行进电机在线状态 */
        if(get_detect_status(DETECT_CHASSIS_3508_RF) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_3508_LF) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_3508_LB) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_3508_RB) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;

        /* 检查四个舵向电机在线状态 */
        if(get_detect_status(DETECT_CHASSIS_6020_RF) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_6020_RB) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_6020_LF) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(get_detect_status(DETECT_CHASSIS_6020_LB) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;

        /* 检查板间串口通信和上位机心跳 */
        if(get_detect_status(DETECT_UART) == OFFLINE) chassis.mode[NOW] = CHASSIS_RELAX;
        if(chassis.cmd_data.chassis_online == 0) chassis.mode[NOW] = CHASSIS_RELAX;
    }
}

/**
 * @brief  解析底盘串口控制命令
 * @note   负责校验帧头帧尾、CRC 和指令类型，并完成单位换算与滤波输入更新
 */
static void chassis_cmd_update(uint8_t *uart_buffer)
{
    uint8_t frame_head = 'h';
    uint8_t frame_tail = 'j';

    /* 先读取当前帧声明的负载长度 */
    length = uart_buffer[2];

    if(uart_buffer[0] == frame_head && uart_buffer[length + 4] == frame_tail) {
        if(uart_buffer[length + 3] == get_CRC8_check_sum(uart_buffer + 3, length, 0xff)) {
            if(uart_buffer[1] == CHASSIS_CTRL) {
                memcpy(&temp, uart_buffer + 3, sizeof(temp));

                chassis.cmd_data.mode = temp.mode;
                chassis.cmd_data.vx = (fp32)temp.vx / 100;
                chassis.cmd_data.vy = (fp32)temp.vy / 100;
                chassis.cmd_data.vw = (fp32)temp.vw / 100;
                chassis.cmd_data.gyro_vw = temp.gyro_vw;

                chassis.cmd_data.yaw_angle = -temp.yaw_angle;   // 取反后与当前底盘坐标约定保持一致
                chassis.cmd_data.yaw_feedback = temp.yaw_feedback; // 底盘侧沿用 legacy 字段名，这里承载的是大Yaw绝对反馈

                chassis.cmd_data.chassis_power_limit = temp.chassis_power_limit;
                chassis.cmd_data.chassis_remain_energy = temp.chassis_remain_energy;
                chassis.cmd_data.chassis_power_buffer = temp.chassis_power_buffer;

                /* 先做一次跨零去跳变，再送入一阶滤波，避免目标角在 -180/180 处走长路径 */
                fp32 yaw_filter_input = chassis.cmd_data.yaw_angle;
                fp32 yaw_filter_delta = yaw_filter_input - yaw_ctrl_filter.out;

                if(yaw_filter_delta > 180.0f) {
                    yaw_filter_input -= 360.0f;
                } else if(yaw_filter_delta < -180.0f) {
                    yaw_filter_input += 360.0f;
                }

                first_order_filter_cali(&yaw_ctrl_filter, yaw_filter_input);
                yaw_ctrl_filter.out = angle_normalization(yaw_ctrl_filter.out);

                chassis.cmd_data.chassis_online = temp.chassis_online;
            }
        }
    }
}

/**
 * @brief  串口 1 中断处理
 * @note   维持现有 IDLE + DMA 收包流程，并在解析成功后喂串口看门狗
 */
void USART1_IRQHandler(void)
{
    /* 先单独记录本次是否触发了 IDLE 中断 */
    uint8_t idle_pending = ((USART1->SR & UART_FLAG_IDLE) != 0U);

    HAL_UART_IRQHandler(&huart1);   // 先交给 HAL 更新错误状态，保留其异常处理路径

    if(idle_pending) {
        __HAL_UART_CLEAR_PEFLAG(&huart1);           // F4 上通过该宏一并清理 IDLE 标志
        __HAL_DMA_DISABLE(huart1.hdmarx);
        chassis_cmd_update(&usart1_buff[0]);
        detect_handle(DETECT_UART);
        __HAL_DMA_CLEAR_FLAG(huart1.hdmarx, DMA_HISR_TCIF5);
        __HAL_DMA_SET_COUNTER(huart1.hdmarx, CHASSIS_BUFFER_SIZE);
        __HAL_DMA_ENABLE(huart1.hdmarx);
    }
}

/**
 * @brief  更新底盘功率限制器观测量
 * @note   这里只负责把电机当前状态喂给限制器，不直接做分配决策
 */
static void chassis_power_ctrl_handler(int16_t str[4], int16_t tra[4])
{
    powerLimiterUpdate(&chassis.motor_limiter.Str_LF_Limiter,
                       chassis.steer[STR_MOTOR_LF].motor.speed_rpm,
                       str[STR_MOTOR_LF],
                       chassis.steer[STR_MOTOR_LF].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Str_RF_Limiter,
                       chassis.steer[STR_MOTOR_RF].motor.speed_rpm,
                       str[STR_MOTOR_RF],
                       chassis.steer[STR_MOTOR_RF].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Str_RB_Limiter,
                       chassis.steer[STR_MOTOR_RB].motor.speed_rpm,
                       str[STR_MOTOR_RB],
                       chassis.steer[STR_MOTOR_RB].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Str_LB_Limiter,
                       chassis.steer[STR_MOTOR_LB].motor.speed_rpm,
                       str[STR_MOTOR_LB],
                       chassis.steer[STR_MOTOR_LB].speed_loop.err[0]);

    powerLimiterUpdate(&chassis.motor_limiter.Tra_RF_Limiter,
                       chassis.track[TRA_MOTOR_RF].motor.speed_rpm,
                       tra[TRA_MOTOR_RF],
                       chassis.track[TRA_MOTOR_RF].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Tra_LF_Limiter,
                       chassis.track[TRA_MOTOR_LF].motor.speed_rpm,
                       tra[TRA_MOTOR_LF],
                       chassis.track[TRA_MOTOR_LF].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Tra_LB_Limiter,
                       chassis.track[TRA_MOTOR_LB].motor.speed_rpm,
                       tra[TRA_MOTOR_LB],
                       chassis.track[TRA_MOTOR_LB].speed_loop.err[0]);
    powerLimiterUpdate(&chassis.motor_limiter.Tra_RB_Limiter,
                       chassis.track[TRA_MOTOR_RB].motor.speed_rpm,
                       tra[TRA_MOTOR_RB],
                       chassis.track[TRA_MOTOR_RB].speed_loop.err[0]);
}

/** @brief 初始化底盘任务依赖的串口 DMA 和底盘模块状态 */
void chassis_init(void)
{
    usart1_init(&usart1_buff[0], CHASSIS_BUFFER_SIZE);
    chassis_init_handler();
}

/** @brief 底盘控制单周期更新 */
void chassis_update(void)
{
    vTaskSuspendAll();
    Chassis_Mode_e old_mode = chassis.mode[LAST];

    chassis_set_mode_handler();

    if(old_mode != chassis.mode[NOW]) {
        chassis_can_tx_phase = 0;
        chassis_handle_mode_transition(old_mode, chassis.mode[NOW]);
        chassis.mode[LAST] = chassis.mode[NOW];
    }

    /* 看门狗逻辑当前保留，可按调试需要重新打开 */
    // chassis_watching_dog_handler();

    /* 自动模式至少需要 IMU 或旧 yaw 参考其中一路有效，否则立即回退失能 */
    if(chassis.mode[NOW] == CHASSIS_AUTO &&
       !chassis_is_imu_frame_valid() && !chassis_is_yaw_frame_valid()) {
        chassis_reset_auto_move_frame();
        chassis.mode[NOW] = CHASSIS_RELAX;
        chassis.mode[LAST] = CHASSIS_RELAX;
    }

    /* 在线且非失能时正常解算输出，否则统一走失能回退 */
    if(chassis.mode[NOW] != CHASSIS_RELAX && chassis.cmd_data.chassis_online != 0) {
        steering_wheel_kinematics_calc();
        chassis_motor_mapping_handler();
    } else {
        chassis_relax_handler();
    }

    xTaskResumeAll();
    chassis_debug_send_handler();
}
