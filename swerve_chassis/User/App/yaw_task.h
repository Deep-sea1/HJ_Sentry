#ifndef _GIMBAL_H_
#define _GIMBAL_H_

/* ================================ 头文件包含 ================================ */
#include "pid.h"
#include "remote.h"
#include "ahrs.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "protocol_sentry.h"
#include "filter.h"
#include "detect_task.h"
#include "bsp_can.h"
#include "chassis_task.h"

/* ================================= 宏定义 ================================= */
#define GIMBAL_TASK_INIT_TIME  3000         // 大偏航任务启动延时

/* ------------------------------- 大 Yaw MIT 参数 ------------------------------- */
#define YAW_MIT_KP             0.0f         // MIT 控制比例系数
#define YAW_MIT_KD             0.1f        // MIT 速度阻尼系数

/* ------------------------------ 大 Yaw 角度环参数 ----------------------------- */
#define YAW_ANGLE_PID_KP       1.5f        // 角度环比例系数
#define YAW_ANGLE_PID_KI       0.0001f       // 角度环积分系数
#define YAW_ANGLE_PID_KD       80.0f        // 角度环微分系数
#define YAW_ANGLE_MAX_OUT      180.0f       // 角度环最大输出
#define YAW_ANGLE_MAX_IOUT     1.0f         // 角度环最大积分输出

/* ================================ 枚举定义 ================================ */
/** @brief 云台电机索引 */
typedef enum {
    YAW = 0,                                // Yaw 轴
    PITCH = 1                               // Pitch 轴
} gimbal_motor_index_e;

/** @brief 大偏航模式枚举 */
typedef enum {
    YAW_INIT = 0,                           // 初始化
    YAW_RELAX,                              // 失能
    YAW_AUTO,                               // 自动控制
    YAW_RC                                  // 遥控控制
} Yaw_Mode_e;

/* =============================== 结构体定义 =============================== */
/** @brief 大偏航控制与反馈数据 */
typedef struct {
    Yaw_Mode_e mode;                        // 当前模式
    Yaw_Mode_e last_mode;                   // 上一周期模式

    Pid_t      angle_p;                     // 角度环 PID

    fp32       absolute_angle_set;          // 当前目标绝对角
    fp32       absolute_angle_set_pre;      // 上一周期目标绝对角
    fp32       absolute_angle_get;          // 当前反馈绝对角
    fp32       ramp_angle_set;              // 斜坡处理后的目标角

    fp32       base_angle;                  // 偏航基准角
    fp32       target_torque;               // 目标扭矩

    fp32       test_speed;                  // 调试速度量
    fp32       current_speed;               // 当前速度
    fp32       target_speed;                // 目标速度

    /* ---------------------------- 原始整型反馈 ---------------------------- */
    int        p_int;                       // 原始位置整型值
    int        v_int;                       // 原始速度整型值
    int        t_int;                       // 原始扭矩整型值

    /* ---------------------------- 浮点反馈量 ----------------------------- */
    fp32       position;                    // 位置 (rad)
    fp32       velocity;                    // 速度 (rad/s)
    fp32       torque;                      // 扭矩 (N·m)

    /* --------------------------- CAN 通信缓存 --------------------------- */
    uint8_t    Tx_Data[8];                  // CAN 发送缓冲区
    uint8_t    RxData[8];                   // CAN 接收缓冲区
    CAN_RxHeaderTypeDef Rx_pHeader;         // CAN 接收帧头
} Yaw_t;

/* =============================== 外部变量声明 ============================== */
extern Chassis_t chassis;                   // 底盘控制状态与命令数据

/* ================================ 函数声明 ================================ */
void Yaw_Offline_Handle(void);                                  // 大偏航离线回退处理
static void Yaw_Mode_Control(void);                             // 大偏航模式输出控制
static void Yaw_Init(void);                                     // 大偏航控制器初始化
static void Yaw_Reset_Ctrl_State(void);                         // 大偏航控制状态复位
static void Yaw_Set_Mode(void);                                 // 大偏航模式状态机
fp32 Get_Yaw_Ecd(void);                                         // 获取当前大偏航位置反馈
fp32 Get_Yaw_Ecd_Raw(void);                                     // 获取当前大偏航原始编码反馈
_Noreturn extern void Yaw_Task(void const *pvParameters);       // 大偏航任务入口

#endif
