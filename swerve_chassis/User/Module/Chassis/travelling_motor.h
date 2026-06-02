#ifndef DHSENTRY_CHASSIS_TRAVELLING_WHEEL_H
#define DHSENTRY_CHASSIS_TRAVELLING_WHEEL_H

/* ================================ 头文件包含 ================================ */
#include "dji_motor.h"
#include "pid.h"
#include "user_lib.h"

/* ================================ 枚举定义 ================================ */
/** @brief 驱动电机编号 */
typedef enum {
    TRA_MOTOR_RF = 0,                       // 右前驱动电机
    TRA_MOTOR_LF = 1,                       // 左前驱动电机
    TRA_MOTOR_LB = 2,                       // 左后驱动电机
    TRA_MOTOR_RB = 3,                       // 右后驱动电机
    TRA_MOTOR_COUNT                         // 驱动电机总数
} TRA_ID;

/* =============================== 结构体定义 =============================== */
/** @brief 驱动电机控制与反馈数据 */
typedef struct {
    Motor_Measure_t motor;                  // M3508 电机反馈
    Pid_t           speed_loop;             // 驱动电机速度环 PID
    fp32            velocity;               // 当前目标速度
    fp32            target_velocity;        // 斜坡处理中的目标速度
} TRA_Motor_t;

/* ================================ 函数声明 ================================ */
void TRA_Motor_Init(TRA_Motor_t *motor);                                                      // 驱动电机对象初始化
void TRA_Set_Velocity(TRA_Motor_t *motor, fp32 velocity, bool_t just_spin_flag, bool_t reverse); // 设置驱动电机目标速度
void TRA_Motor_Info_Update(TRA_Motor_t *motor);                                               // 刷新驱动电机反馈
fp32 TRA_Calc_Current(TRA_Motor_t *motor);                                                    // 计算驱动电机输出电流
extern void TRA_Motor_Can_Decode(TRA_Motor_t *motor, uint8_t can_type, uint32_t can_id, uint8_t *can_msg); // 驱动电机 CAN 解码

#endif // DHSENTRY_CHASSIS_TRAVELLING_WHEEL_H
