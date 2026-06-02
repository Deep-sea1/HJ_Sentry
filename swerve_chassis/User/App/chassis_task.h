#ifndef DHSENTRY_CHASSIS_DH_CHASSIS_H
#define DHSENTRY_CHASSIS_DH_CHASSIS_H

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

/* =============================== 外部变量声明 ============================== */
extern uint8_t usart1_buff[CHASSIS_BUFFER_SIZE];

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

/* ================================ 函数声明 ================================ */
void Chassis_Update(void);                                             // 底盘任务总更新逻辑
void Chassis_Init_Handler(void);                                       // 底盘参数与硬件初始化
void STR_Offset_Init_Handler(void);                                    // 舵向电机零点偏移初始化
void Chassis_Set_Mode_Handler(void);                                   // 底盘模式状态机切换处理
void Chassis_Relax_Handler(void);                                      // 底盘失能与安全保护处理
void Chassis_Motor_Mapping_Handler(void);                              // 运动解算结果映射到电机输出
void Chassis_Power_Ctrl_Handler(int16_t str[4], int16_t tra[4]);       // 底盘功率限制器观测更新
void Chassis_Gyro_Direction_Check(void);                               // 小陀螺旋转方向判定
void Steering_Wheel_Kinematics_Calc(void);                             // 舵轮全向运动学解算
bool_t Chassis_Check_Just_Gyro(void);                                  // 判断是否处于纯自旋状态
void Chassis_Watching_Dog_Handler(void);                               // 底盘离线保护与看门狗检查

fp32 Get_Chassis_Abs_Yaw_Deg(void);                                    // 获取底盘世界绝对朝向 (deg)
#endif // DHSENTRY_CHASSIS_DH_CHASSIS_H
