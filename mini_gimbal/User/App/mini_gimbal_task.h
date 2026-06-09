#ifndef REMOTE_CUBE_SENTRY_MINIGIMBAL_H
#define REMOTE_CUBE_SENTRY_MINIGIMBAL_H

#include "pid.h"
#include "remote.h"
#include "launcher.h"
#include "filter.h"
#include "bsp_can.h"
#include "dm_motor.h"

/* ================================ 宏定义 ================================ */
/* 遥控通道到云台目标角的换算系数 */
#define RC_TO_YAW                       0.0005f
#define RC_TO_PITCH                     0.0003f

/* 底盘与云台遥控通道映射 */
#define CHASSIS_VX_CHANNEL              1
#define CHASSIS_VY_CHANNEL              0
#define CHASSIS_VW_CHANNEL              2
#define MINI_YAW_CHANNEL                0
#define MINI_PITCH_CHANNEL              1

/* 云台回中角度与任务初始化延时 */
#define YAW_BACK_ANGLE                  0.0f
#define PITCH_BACK_ANGLE                0.0f
#define MINI_GIMBAL_TASK_INIT_TIME      3000
#define CHASSIS_DEBUG_BUFFER_SIZE       80
#define CHASSIS_DEBUG_WHEEL_CNT         4

/* Yaw 轴角度范围 */
#define MINI_YAW_MAX_ANGLE              (65)
#define MINI_YAW_MIN_ANGLE              (-65)

/* 大 Yaw 到位判断死区 */
#define MAIN_YAW_ARRIVE_DEADBAND        (1.0f)
#define MAIN_YAW_TARGET_TIMEOUT_MS      (2500U)

/* Pitch 轴角度范围与回中步长（-30~44度） */
#define MINI_PITCH_MAX_ANGLE            (35)
#define MINI_PITCH_MIN_ANGLE            (-22)

/* 遥控控制灵敏度 */
#define MINI_GIMBAL_RC_MOVE_RATIO_PIT   0.88f
#define MINI_GIMBAL_RC_MOVE_RATIO_YAW   0.88f

/* Yaw 轴手动角度环 PID */
#define MINI_GIMBAL_YAW_ANGLE_PID_KP    10.0f
#define MINI_GIMBAL_YAW_ANGLE_PID_KI    0.0f
#define MINI_GIMBAL_YAW_ANGLE_PID_KD    100.0f
#define MINI_GIMBAL_YAW_ANGLE_MAX_OUT   12000
#define MINI_GIMBAL_YAW_ANGLE_MAX_IOUT  10.0f

/* Yaw 轴手动速度环 PID */
#define MINI_GIMBAL_YAW_SPEED_PID_KP    450.0f
#define MINI_GIMBAL_YAW_SPEED_PID_KI    0.0f
#define MINI_GIMBAL_YAW_SPEED_PID_KD    1000.0f
#define MINI_GIMBAL_YAW_SPEED_MAX_OUT   11000.f
#define MINI_GIMBAL_YAW_SPEED_MAX_IOUT  50.f

/* Yaw 轴自动角度环 PID */
#define MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KP   12.0f
#define MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KI   0.01f
#define MINI_GIMBAL_YAW_AUTO_ANGLE_PID_KD   160.0f
#define MINI_GIMBAL_YAW_AUTO_ANGLE_MAX_OUT  12000
#define MINI_GIMBAL_YAW_AUTO_ANGLE_MAX_IOUT 10.0f

/* Yaw 轴自动速度环 PID */
#define MINI_GIMBAL_YAW_AUTO_SPEED_PID_KP   100.0f
#define MINI_GIMBAL_YAW_AUTO_SPEED_PID_KI   0.0f
#define MINI_GIMBAL_YAW_AUTO_SPEED_PID_KD   100.0f
#define MINI_GIMBAL_YAW_AUTO_SPEED_MAX_OUT  11000.f
#define MINI_GIMBAL_YAW_AUTO_SPEED_MAX_IOUT 50.f

/* Pitch 轴手动角度环 PID */
#define MINI_GIMBAL_PITCH_ANGLE_PID_KP      0.3f
#define MINI_GIMBAL_PITCH_ANGLE_PID_KI      0.0005f
#define MINI_GIMBAL_PITCH_ANGLE_PID_KD      0.1f
#define MINI_GIMBAL_PITCH_ANGLE_MAX_OUT     5.0f
#define MINI_GIMBAL_PITCH_ANGLE_MAX_IOUT    180.0f

/* Pitch 轴自动角度环 PID */
#define MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KP   0.40f
#define MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KI   0.0017f
#define MINI_GIMBAL_PITCH_AUTO_ANGLE_PID_KD   2.0f
#define MINI_GIMBAL_PITCH_AUTO_ANGLE_MAX_OUT  5.0f
#define MINI_GIMBAL_PITCH_AUTO_ANGLE_MAX_IOUT 180.0f

/* Pitch DM 电机参数 */
#define DM_KD                               0.1f
#define DM_KD_AUTO                          0.1f

/* Pitch 轴重力补偿系数 */
#define PITCH_GRAVITY_RATIO                 0.8f
/* ================================ 枚举定义 ================================ */
/* 底盘工作模式 */
typedef enum
{
    CHASSIS_INIT = 0,
    CHASSIS_RELAX,
    CHASSIS_RC_MOVE,
    CHASSIS_RC_SPIN,
    CHASSIS_AUTO,
    CHASSIS_GIMBAL_LINK
} Chassis_Mode_e;

/* 小云台电机索引 */
typedef enum
{
    MINI_YAW = 0,
    MINI_PITCH = 1,
} Mini_Gimbal_Motor_Index_e;

/* Pitch 巡逻方向 */
typedef enum
{
    GIMBAL_UP = 0,
    GIMBAL_DOWN = 1,
} Pitch_Patrol_State_e;

/* 小云台控制方式 */
typedef enum
{
    MINI_ABSOLUTE_CTRL = 0,
    MINI_AUTO_CTRL,
    MINI_ONLY_YAW,
} Mini_Gimbal_Ctrl_Manner_e;

/* 小云台工作模式 */
typedef enum
{
    MINI_GIMBAL_RELAX = 0,
    MINI_GIMBAL_INIT,
    MINI_GIMBAL_RC,
    MINI_GIMBAL_FULL
} Mini_Gimbal_Mode_e;

/* ================================ 结构体定义 ================================ */
/* 小云台主控制结构 */
typedef struct
{
    Mini_Gimbal_Mode_e mode;
    Mini_Gimbal_Mode_e last_mode;

    Mini_Gimbal_Motor_t yaw;
    Mini_Gimbal_Motor_t pitch;

    DM_Motor_t motor_pitch;
    PID_t pitch_angle_pid;
    PID_t pitch_speed_pid;
    fp32 pitch_torque;

    fp32 absolute_ecd_yaw;
    fp32 absolute_ecd_pitch;
    fp32 absolute_yaw_set;
    bool_t mini_yaw_is_back;
    bool_t mini_pitch_is_back;
} Mini_Gimbal_t;

/* 巡逻状态记录结构 */
typedef struct
{
    uint8_t pitch;
    uint32_t last_detect_time;
    uint8_t detect_flag;
    uint8_t last_mode;
} Gimbal_Patrol_State_t;

#pragma pack(1)

/* 底盘控制信息结构 */
typedef struct
{
    uint8_t mode;
    uint8_t chassis_online;
    int16_t vx;
    int16_t vy;
    int16_t vw;
    int16_t gyro_vw;
    fp32 yaw_angle; // 下发给底盘的大Yaw绝对目标角
    fp32 yaw_ref;   // 当前大Yaw绝对反馈，底盘侧 legacy 字段名对应 yaw_feedback
    fp32 chassis_power_limit;
    fp32 chassis_remain_energy;
    fp32 chassis_power_buffer;
} Chassis_Ctrl_Info_t;

typedef struct
{
    fp32 power;
    int16_t steer_speed_rpm[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t track_speed_rpm[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t steer_given_current[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t track_given_current[CHASSIS_DEBUG_WHEEL_CNT];
} Chassis_Debug_Info_t;

/* 小云台滤波器集合 */
typedef struct
{
    first_order_filter_type_t yaw_speed_get;
    first_order_filter_type_t yaw_speed_set;
    first_order_filter_type_t auto_yaw_angle_set;
    first_order_filter_type_t auto_pitch_angle_set;
} Mini_Gimbal_Filters_t;

/* 视觉控制辅助结构 */
typedef struct
{
    float last_time;
    uint8_t active_flag;
    uint8_t follow_fix_flag;
} Vision_Solution_t;

#pragma pack()

/* ================================ 外部变量 ================================ */
extern Mini_Gimbal_t minigimbal;
extern volatile Chassis_Debug_Info_t chassis_debug;
extern uint8_t chassis_debug_rx_buf[CHASSIS_DEBUG_BUFFER_SIZE];

/* ================================ 函数声明 ================================ */
/* 底盘模式设置 */
static void Chassis_Mode_Set(void);

/* 底盘控制量更新 */
static void Chassis_Handle(void);

/* 自动模式下的大 Yaw 目标生成 */
static void Main_Yaw_Auto_Ctrl(void);

/* 小云台控制器与滤波器初始化 */
static void Mini_Gimbal_Init(void);

/* 小云台工作模式设置 */
static void Mini_Gimbal_Mode_Set(void);

/* 云台与发射机构控制量发送 */
static void Mini_Gimbal_Can_Send(void);

/* 等待回中后启动 IMU 并更新 Yaw 偏移 */
static void Mini_Yaw_Offset_Update(void);

/* Yaw 轴回中处理 */
static void Mini_Yaw_Back_Handle(void);

/* Pitch 轴回中处理 */
static void Mini_Pitch_Back_Handle(void);

/* 手动控制下的小云台目标更新 */
static void Mini_Gimbal_Active_Handle(void);

/* 巡逻模式下的小云台目标更新 */
static void Mini_Gimbal_Patrol_Handle(void);

/* 自动瞄准与巡逻切换处理 */
static void Mini_Gimbal_Auto_Shoot_Handle(void);

/* 失能模式下的控制量清零处理 */
static void Mini_Gimbal_Relax_Handle(void);

/* 小云台闭环控制计算 */
static void Mini_Gimbal_Ctrl_Loop_Cal(int mode);

/* 云台角度与视觉数据更新 */
static void Mini_Gimbal_Info_Update(void);

/* 小云台主任务 */
_Noreturn extern void Mini_Gimbal_Task(void const *pvParameters);
void Chassis_Debug_Update(uint8_t *uart_buffer);

#endif
