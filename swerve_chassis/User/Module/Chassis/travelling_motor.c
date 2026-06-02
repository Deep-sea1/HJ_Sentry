#include "travelling_motor.h"
#include "detect_task.h"

/** @brief 初始化驱动电机对象 */
void TRA_Motor_Init(TRA_Motor_t *motor)
{
    /* 清空速度目标和斜坡过程量 */
    motor->velocity = 0;
    motor->target_velocity = 0;

    /* 初始化驱动电机速度环 PID */
    pid_init(&motor->speed_loop,
             TRA_MOTOR_SPEED_MAX_OUTPUT,
             TRA_MOTOR_SPEED_MAX_INTEGRAL,
             TRA_MOTOR_SPEED_KP,
             TRA_MOTOR_SPEED_KI,
             TRA_MOTOR_SPEED_KD);
}

/** @brief 设置驱动电机目标速度 */
void TRA_Set_Velocity(TRA_Motor_t *motor, fp32 velocity, bool_t just_spin_flag, bool_t reverse)
{
    fp32 v = velocity;

    /* 先根据反舵标志决定是否翻转速度方向 */
    if(reverse) {
        v = -v;
    }

    /* 非纯自旋状态下，对速度死区外的异常方向输入做抑制 */
    if(v > 0) {
        if(v > TRA_SPEED_DEAD_AREA && !just_spin_flag) {
            v = 0.0f;
        }
    } else if(v < 0) {
        if(v < -TRA_SPEED_DEAD_AREA && !just_spin_flag) {
            v = 0.0f;
        }
    }

    /* 回写最终速度目标 */
    motor->velocity = v;
}

/** @brief 刷新驱动电机反馈数据 */
void TRA_Motor_Info_Update(TRA_Motor_t *motor)
{
    /* 同步速度环当前反馈值 */
    motor->speed_loop.get = motor->motor.speed_rpm;
}

/** @brief 计算驱动电机输出电流 */
fp32 TRA_Calc_Current(TRA_Motor_t *motor)
{
    /* 先刷新反馈，再执行速度环 PID 计算 */
    TRA_Motor_Info_Update(motor);
    fp32 ret = pid_calc(&motor->speed_loop, motor->speed_loop.get, motor->speed_loop.set[NOW]);

    return ret;
}

/** @brief 驱动电机 CAN 解码与离线检测更新 */
void TRA_Motor_Can_Decode(TRA_Motor_t *motor, uint8_t can_type, uint32_t can_id, uint8_t *can_msg)
{
    /* CAN1 负责左前与左后驱动电机 */
    if(can_type == CAN_1) {
        switch(can_id) {
            case CAN_TRAVELLING_MOTOR_LF: {
                DJI_Motor_Decode(&(motor[TRA_MOTOR_LF].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_3508_LF);
            }
                break;

            case CAN_TRAVELLING_MOTOR_LB: {
                DJI_Motor_Decode(&(motor[TRA_MOTOR_LB].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_3508_LB);
            }
                break;

            default: {
                break;
            }
        }
    }
    /* CAN2 负责右前与右后驱动电机 */
    else if(can_type == CAN_2) {
        switch(can_id) {
            case CAN_TRAVELLING_MOTOR_RF: {
                DJI_Motor_Decode(&(motor[TRA_MOTOR_RF].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_3508_RF);
            }
                break;

            case CAN_TRAVELLING_MOTOR_RB: {
                DJI_Motor_Decode(&(motor[TRA_MOTOR_RB].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_3508_RB);
            }
                break;

            default: {
                break;
            }
        }
    }
}
