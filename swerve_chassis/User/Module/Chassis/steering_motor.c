#include "steering_motor.h"
#include "math.h"
#include "detect_task.h"

/* ================================ 静态变量定义 ================================ */
static fp32 adja;          // 融合方向解算中的平行分量中间量
static fp32 oppo;          // 融合方向解算中的垂直分量中间量

/** @brief 初始化舵向电机对象 */
void STR_Motor_Init(STR_Motor_t *motor)
{
    /* 初始化平移与合成速度矢量 */
    motor->vector.speed[XY].value = 0.0f;
    motor->vector.speed[XY].direction = 0.0f;
    motor->vector.speed[XYZ].value = 0.0f;
    motor->vector.speed[XYZ].direction = 0.0f;

    /* 初始化目标朝向、车头参考和夹角缓存 */
    motor->vector.real_direction[NOW] = 0;
    motor->vector.real_direction[LAST] = 0;
    motor->vector.front_direction = 0;
    motor->vector.error_angle_XYZ[NOW] = 0;
    motor->vector.error_angle_XYZ[LAST] = 0;

    /* 初始化舵向电机角度环和速度环 PID */
    pid_init(&motor->speed_loop,
             STR_MOTOR_SPEED_MAX_OUTPUT,
             STR_MOTOR_SPEED_MAX_INTEGRAL,
             STR_MOTOR_SPEED_KP,
             STR_MOTOR_SPEED_KI,
             STR_MOTOR_SPEED_KD);
    pid_init(&motor->angle_loop,
             STR_MOTOR_ANGLE_MAX_OUTPUT,
             STR_MOTOR_ANGLE_MAX_INTEGRAL,
             STR_MOTOR_ANGLE_KP,
             STR_MOTOR_ANGLE_KI,
             STR_MOTOR_ANGLE_KD);

    /* 清空舵向零点和反舵相关状态 */
    motor->speed_ecd = 0;
    motor->gyro_ecd = 0;
    motor->pre_target_ecd = 0;
    motor->reverse_steer = 0;
}

/** @brief 配置舵向电机零点偏移 */
void STR_Motor_Offset_Init(STR_Motor_t *motor, fp32 speed_ecd, fp32 gyro_ecd)
{
    /* 分别记录速度模式与小陀螺模式下的参考编码值 */
    motor->speed_ecd = speed_ecd;
    motor->gyro_ecd = DJI_Encoder_Limit(gyro_ecd);
}

/** @brief 更新舵向电机相对车头方向的参考角 */
void Get_Motor2Front_Direction(STR_Motor_t *motor, fp32 front_ecd)
{
    /* 将大偏航参考限制在编码器有效范围内 */
    motor->vector.front_direction = DJI_Encoder_Limit(front_ecd);
}

/** @brief 判断舵向电机当前是否处于纯自旋朝向 */
bool_t STR_Motor_Just_Gyro(STR_Motor_t *motor)
{
    /* 比较当前目标朝向与标准小陀螺朝向的偏差 */
    fp32 res = abs(motor->vector.real_direction[NOW] - motor->gyro_std_direction);

    return (res < GYRO_MOTOR_ECD_DEAD_AREA);
}

/** @brief 根据底盘自旋速度更新舵向旋转方向 */
void Get_STR_Motor_Spin_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 dead_area)
{
    /* 根据死区外的旋转速度方向确定当前自旋方向 */
    if(gyro_speed < -dead_area) {
        motor->spin_direction = ANTICLOCKWISE; // 逆时针转动
    } else if(gyro_speed > dead_area) {
        motor->spin_direction = CLOCKWISE;     // 顺时针转动
    }
}

/** @brief 计算小陀螺模式下的切向方向参考 */
void Get_STR_Z_Direction(STR_Motor_t *motor, fp32 ecd)
{
    /* 顺逆时针方向对应不同的切向基准 */
    if(motor->spin_direction == CLOCKWISE) {
        motor->gyro_std_direction = DJI_Encoder_Limit(ecd);
    } else if(motor->spin_direction == ANTICLOCKWISE) {
        motor->gyro_std_direction = DJI_Encoder_Limit(ecd + ECD180);
    }
}

/**
 * @brief  计算平移与自旋融合后的舵向目标方向
 * @note   先将自旋速度分解到平移矢量方向，再通过极坐标关系得到融合方向
 */
fp32 Get_STR_Fusion_Plane_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 vxy, bool_t just_spin_flag)
{
    fp32 result = 0.0f;

    /* 计算平移矢量方向与小陀螺标准方向之间的夹角 */
    fp32 error = get_error_angle_XYZ(motor->vector.speed[XY].direction, motor->gyro_std_direction);

    /* 将自旋速度分解为平行分量和垂直分量 */
    fp32 spin_front = fabsf(gyro_speed) * cosf(error * ECD2RAD);
    fp32 spin_vertical = fabsf(gyro_speed) * sinf(error * ECD2RAD);
    fp32 opposite = spin_vertical;

    /* 将平移速度叠加到平行分量后求融合方向 */
    fp32 adjacent = spin_front + vxy;
    result = atan2f(opposite, adjacent) * RAD2ECD;

    adja = adjacent;
    oppo = opposite;

    /* 有输入时记录当前夹角，无输入时沿用上一周期结果 */
    if(gyro_speed != 0.0f || vxy != 0.0f) {
        motor->vector.error_angle_XYZ[NOW] = result;
    }
    if(gyro_speed == 0.0f && vxy == 0.0f) {
        result = motor->vector.error_angle_XYZ[NOW];
    }

    /* 更新融合前的夹角缓存，并计算最终合成速度矢量 */
    motor->vector.speed[XY].direction = error;
    get_fusion_XYZ(&motor->vector.speed[XYZ], adjacent, opposite,
                   gyro_speed, just_spin_flag, motor->spin_direction);

    return result;
}

/** @brief 更新舵向电机真实目标朝向 */
void Get_STR_Real_Direction(STR_Motor_t *motor, fp32 gyro_speed, fp32 vx, fp32 vy, fp32 vxy, bool_t just_spin_flag)
{
    fp32 xy_direction = 0.0f;
    fp32 fusion_direction = 0.0f;

    /* 先更新平移速度模长与平移方向 */
    motor->vector.speed[XY].value = vxy;
    xy_direction = DJI_Encoder_Limit(motor->vector.front_direction +
            get_fusion_XY_direction(vx, vy, vxy, STR_XY_SPEED_MINIMUM_LIMIT));
    motor->vector.speed[XY].direction = xy_direction;

    /* 再叠加小陀螺方向分量，得到最终目标朝向 */
    fusion_direction = Get_STR_Fusion_Plane_Direction(motor, gyro_speed, vxy, just_spin_flag);
    motor->vector.speed[XY].direction = xy_direction;
    motor->vector.real_direction[NOW] = DJI_Encoder_Limit(xy_direction + fusion_direction);

    /* 将真实目标朝向写入角度环设定值 */
    motor->angle_loop.set[NOW] = motor->vector.real_direction[NOW];
    motor->vector.real_direction[LAST] = motor->vector.real_direction[NOW];
}

/** @brief 执行舵向电机反舵逻辑 */
void STR_Motor_Reverse(STR_Motor_t *motor)
{
    /* 先计算当前反馈角到目标角的最短角差 */
    fp32 target_delta = get_error_angle_XYZ((fp32)motor->motor.ecd, motor->angle_loop.set[NOW]);

    /* 角差超过 90 度时，标记本轮需要反舵 */
    if(fabsf(target_delta) > (ECD90)) {
        motor->reverse_steer = 1;
    }

    /* 执行反舵并同步更新速度方向 */
    if(motor->reverse_steer) {
        motor->angle_loop.set[NOW] = DJI_Encoder_Limit(motor->angle_loop.set[NOW] + ECD180);   // 目标朝向翻转 180 度
        motor->vector.real_direction[NOW] = motor->angle_loop.set[NOW];
        motor->vector.real_direction[LAST] = motor->vector.real_direction[NOW];

        // if(motor->vector.speed[XYZ].value > 10) {
        //     motor->vector.speed[XYZ].value -= 10;   // 先衰减一小段，避免反舵时功率尖峰
        // }
        motor->vector.speed[XYZ].value *= -1;

        motor->reverse_steer = 0;
    }
}

/** @brief 刷新舵向电机反馈数据 */
void STR_Motor_Info_Update(STR_Motor_t *motor)
{
    /* 同步速度环和角度环的当前反馈值 */
    motor->speed_loop.get = motor->motor.speed_rpm;
    motor->angle_loop.get = motor->motor.ecd;
}

/** @brief 获取就近目标角表示 */
fp32 STR_Get_Set_Angle(fp32 set_angle, fp32 get_angle)
{
    fp32 result = set_angle;

    /* 跨越编码器半圈边界时，将目标角换算到更近的等效表示 */
    if(set_angle - get_angle <= -ECD180 - 40) {
        result += ECD360;
    }
    if(set_angle - get_angle >= ECD180 - 40) {
        result -= ECD360;
    }

    return result;
}

/** @brief 计算舵向电机输出电流 */
fp32 STR_Calc_Current(STR_Motor_t *motor)
{
    fp32 result = 0.0f;
    fp32 get_angle = 0.0f;
    fp32 set_angle = 0.0f;

    /* 先刷新反馈，再把目标角换算到当前反馈附近 */
    STR_Motor_Info_Update(motor);
    get_angle = motor->angle_loop.get;
    set_angle = STR_Get_Set_Angle(motor->angle_loop.set[NOW], get_angle);

    /* 通过角度环 + 速度环级联 PID 计算最终输出 */
    result = pid_Cascade_Calc(&motor->angle_loop,
                              &motor->speed_loop,
                              get_angle,
                              set_angle,
                              motor->speed_loop.get);

    return result;
}

/** @brief 上电时将舵向初始目标对齐到机械零点 */
void STR_First_Angle_Handler(STR_Motor_t *motor)
{
    /* 上电归中时直接使用速度模式参考角作为初始目标 */
    motor->vector.real_direction[NOW] = motor->speed_ecd;
    motor->vector.real_direction[LAST] = motor->vector.real_direction[NOW];
}

/** @brief 舵向电机 CAN 解码与离线检测更新 */
void STR_Motor_Can_Decode(STR_Motor_t *motor, uint8_t can_type, uint32_t can_id, uint8_t *can_msg)
{
    /* CAN1 负责左前与左后舵向电机 */
    if(can_type == CAN_1) {
        switch(can_id) {
            case CAN_STEERING_MOTOR_LF: {
                DJI_Motor_Decode(&(motor[STR_MOTOR_LF].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_6020_LF);
            }
                break;

            case CAN_STEERING_MOTOR_LB: {
                DJI_Motor_Decode(&(motor[STR_MOTOR_LB].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_6020_LB);
            }
                break;

            default: {
                break;
            }
        }
    }
    /* CAN2 负责右前与右后舵向电机 */
    else if(can_type == CAN_2) {
        switch(can_id) {
            case CAN_STEERING_MOTOR_RF: {
                DJI_Motor_Decode(&(motor[STR_MOTOR_RF].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_6020_RF);
            }
                break;

            case CAN_STEERING_MOTOR_RB: {
                DJI_Motor_Decode(&(motor[STR_MOTOR_RB].motor), can_msg);
                Detect_Handle(DETECT_CHASSIS_6020_RB);
            }
                break;

            default: {
                break;
            }
        }
    }
}
