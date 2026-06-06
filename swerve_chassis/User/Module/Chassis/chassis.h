#ifndef SENTRY_CHASSIS_H
#define SENTRY_CHASSIS_H

/* ================================ 头文件包含 ================================ */
#include "steering_motor.h"
#include "travelling_motor.h"
#include "FreeRTOS.h"
#include "power_limiter.h"

#define CHASSIS_DEBUG_SEND_PERIOD 10
#define CHASSIS_DEBUG_WHEEL_CNT 4

#pragma pack(1)
typedef struct {
    fp32 power;
    int16_t steer_speed_rpm[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t track_speed_rpm[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t steer_given_current[CHASSIS_DEBUG_WHEEL_CNT];
    int16_t track_given_current[CHASSIS_DEBUG_WHEEL_CNT];
} Chassis_Debug_Info_t;
#pragma pack()

/* ================================= 宏定义 ================================= */
#define CHASSIS_TASK_INIT_TIME  157         // 底盘任务初始化等待时间 (ms)
#define CHASSIS_BUFFER_SIZE     200         // 串口 DMA 接收缓冲区大小 (Byte)
#define WHEEL_CNT               4           // 底盘舵轮总数

/* ------------------------------ 底盘跟随参数 ------------------------------ */
#define FOLLOW_KP               0.26f        // 底盘跟随比例系数
#define FOLLOW_KI               0.5f        // 底盘跟随积分系数
#define FOLLOW_KD               0.0f        // 底盘跟随微分系数
#define FOLLOW_RC_DEAD_AREA     55.5f       // 遥控跟随角度死区
#define FOLLOW_MAX_VZ           180.0f      // 底盘跟随最大角速度输出

#define AUTO_FOLLOW_KP          0.15f        // 底盘跟随比例系数
#define AUTO_FOLLOW_KI          0.5f        // 底盘跟随积分系数
#define AUTO_FOLLOW_KD          0.0f        // 底盘跟随微分系数
#define FOLLOW_AUTO_DEAD_AREA   22.2f       // 自动模式世界角锁定死区

/* ================================ 枚举定义 ================================ */
/** @brief 底盘控制模式枚举 */
typedef enum {
    CHASSIS_INIT = 0,                       // 初始化
    CHASSIS_RELAX,                          // 失能
    CHASSIS_RC_MOVE,                        // 遥控平移
    CHASSIS_RC_SPIN,                        // 遥控小陀螺
    CHASSIS_AUTO,                           // 自动控制
    CHASSIS_GIMBAL_LINK                     // 云台联动，底盘不动
} Chassis_Mode_e;

/* =============================== 结构体定义 =============================== */
/** @brief 底盘运动矢量数据 */
typedef struct {
    VECTOR         speed;                   // 底盘速度矢量 [vx, vy, vw]
    SPIN_DIRECTION gyro_direction;          // 小陀螺自旋方向
} Chassis_Vector_t;

/** @brief 底盘功率限制器集合 */
typedef struct {
    Limiter_t Str_LF_Limiter;               // 左前舵向电机功率限制器
    Limiter_t Tra_LF_Limiter;               // 左前驱动电机功率限制器
    Limiter_t Str_RF_Limiter;               // 右前舵向电机功率限制器
    Limiter_t Tra_RF_Limiter;               // 右前驱动电机功率限制器
    Limiter_t Str_RB_Limiter;               // 右后舵向电机功率限制器
    Limiter_t Tra_RB_Limiter;               // 右后驱动电机功率限制器
    Limiter_t Str_LB_Limiter;               // 左后舵向电机功率限制器
    Limiter_t Tra_LB_Limiter;               // 左后驱动电机功率限制器
} Chassis_Limiter_t;

/** @brief 底盘主状态与控制数据 */
typedef struct {
    Chassis_Mode_e     mode[2];             // 底盘模式状态机 [NOW / LAST]
    STR_Motor_t        steer[WHEEL_CNT];    // 四个舵向电机对象
    TRA_Motor_t        track[WHEEL_CNT];    // 四个驱动电机对象
    Chassis_Vector_t   vector;              // 底盘整体运动矢量
    Chassis_Limiter_t  motor_limiter;       // 各电机功率限制器实例
    chassis_cmd        cmd_data;            // 来自小云台的控制命令
} Chassis_t;

/* =============================== 外部变量声明 ============================== */
extern Chassis_t chassis;                   // 底盘主状态对象，供 CAN 解码和关联模块访问

/* ================================ 函数声明 ================================ */
void chassis_init(void);                    // 底盘模块初始化
void chassis_update(void);                  // 底盘模块单周期更新
void Chassis_Update(void);                  // 兼容旧接口：底盘单周期更新

#endif // SENTRY_CHASSIS_H
