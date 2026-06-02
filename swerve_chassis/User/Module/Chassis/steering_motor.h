#ifndef DHSENTRY_CHASSIS_STEERING_MOTOR_H
#define DHSENTRY_CHASSIS_STEERING_MOTOR_H

/* ================================ 头文件包含 ================================ */
#include "dji_motor.h"
#include "pid.h"
#include "user_lib.h"

/* ================================ 枚举定义 ================================ */
/** @brief 自旋方向枚举 */
typedef enum {
    CLOCKWISE = 1,                          // 顺时针
    ANTICLOCKWISE = -1                      // 逆时针
} SPIN_DIRECTION;

/** @brief 舵向电机编号 */
typedef enum {
    STR_MOTOR_LF = 0,                       // 左前舵向电机
    STR_MOTOR_RF = 1,                       // 右前舵向电机
    STR_MOTOR_RB = 2,                       // 右后舵向电机
    STR_MOTOR_LB = 3,                       // 左后舵向电机
    STR_MOTOR_COUNT                         // 舵向电机总数
} STR_ID;

/* =============================== 结构体定义 =============================== */
/** @brief 舵向电机速度矢量与方向数据 */
typedef struct {
    Fusion_Vector_t speed[2];               // 平移与合成速度矢量
    fp32            real_direction[2];      // 当前真实目标朝向
    fp32            error_angle_XYZ[2];     // XY 与 XYZ 矢量夹角
    fp32            front_direction;        // 相对大偏航正向的目标编码值
} STR_Vector_t;

/** @brief 舵向电机控制与反馈数据 */
typedef struct {
    Motor_Measure_t motor;                  // GM6020 电机反馈

    Pid_t           angle_loop;             // 角度环 PID
    Pid_t           speed_loop;             // 速度环 PID

    STR_Vector_t    vector;                 // 速度矢量与朝向信息

    SPIN_DIRECTION  spin_direction;         // 当前小陀螺旋转方向
    fp32            speed_ecd;              // 速度模式目标编码值
    fp32            gyro_ecd;               // 小陀螺模式目标编码值
    fp32            gyro_std_direction;     // 小陀螺标准朝向

    fp32            pre_target_ecd;         // 反舵前目标编码值
    bool_t          reverse_steer;          // 反舵标志位
} STR_Motor_t;

/* ================================ 函数声明 ================================ */
void STR_Motor_Init(STR_Motor_t *motor);                                                         // 舵向电机对象初始化
void STR_Motor_Offset_Init(STR_Motor_t *motor, fp32 speed_ecd, fp32 gyro_ecd);                  // 配置舵向零点偏移
void Get_STR_Motor_Spin_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 dead_area);         // 更新小陀螺旋转方向
void Get_Motor2Front_Direction(STR_Motor_t *motor, fp32 front_direction);                        // 更新相对车头方向的参考角
bool_t STR_Motor_Just_Gyro(STR_Motor_t *motor);                                                  // 判断是否处于纯自旋朝向
void Get_STR_Z_Direction(STR_Motor_t *motor, fp32 ecd);                                          // 计算小陀螺模式切向方向
fp32 Get_STR_Fusion_Plane_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 vxy, bool_t just_spin_flag);  // 计算平移与自旋融合方向
void Get_STR_Real_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 vx, fp32 vy, fp32 vxy, bool_t just_spin_flag); // 更新真实目标朝向
void STR_Motor_Reverse(STR_Motor_t *motor);                                                      // 执行反舵逻辑
void STR_Motor_Info_Update(STR_Motor_t *motor);                                                  // 刷新舵向电机反馈
fp32 STR_Get_Set_Angle(fp32 set_angle, fp32 get_angle);                                          // 获取就近目标角
fp32 STR_Calc_Current(STR_Motor_t *motor);                                                       // 计算舵向电机输出电流
void STR_First_Angle_Handler(STR_Motor_t *motor);                                                // 上电初始化舵向朝向
extern void STR_Motor_Can_Decode(STR_Motor_t *motor, uint8_t can_type, uint32_t can_id, uint8_t *can_msg); // 舵向电机 CAN 解码

#endif // DHSENTRY_CHASSIS_STEERING_MOTOR_H
