#ifndef DHSENTRY_CHASSIS_MOTOR_RELATED_PARAM_H
#define DHSENTRY_CHASSIS_MOTOR_RELATED_PARAM_H

/**
 * @brief 电机控制相关参数定义
 */

/* -----------------角度/编码值换算-------------------- */

// 弧度转角度
#define RAD2DEG 57.29577951308238f
// 角度转弧度
#define DEG2RAD 0.01745329251994329576923690768489f
// 编码值转角度
#define ECD2DEG 0.0439453125f
// 编码值转弧度
#define ECD2RAD 0.000766990394f
// 角度转编码值
#define DEG2ECD 22.755555555f
// 弧度转编码值
#define RAD2ECD 1303.797316049191101f

/* -----------------各种死区-------------------- */

#define GYRO_MOTOR_ECD_DEAD_AREA 5.0f
// 陀螺时速度死区
#define GYRO_SPEED_DEAD_AREA 22
// 陀螺 XY 速度死区
#define GYRO_XY_SPEED_DEAD_AREA 3
// XY 速度死区
#define STR_XY_SPEED_MINIMUM_LIMIT 2
// 驱动轮速度死区
#define TRA_SPEED_DEAD_AREA 16

/* -----------------编码值常量-------------------- */

#define ECD360 8192
#define ECD180 4096
#define ECD90 2048
#define ECD45 1024
#define ECD30 683
#define ECD15 341

/* -----------------大 YAW 相对底盘正前参考-------------------- */

// 这个值单独定义“大 YAW 相对于底盘的正前”。
// 标定方法：
// 1. 先把大 YAW 手动转到你认为的底盘正前方向
// 2. 读取当前 yaw.position 的值
// 3. 将读到的值填到下面这个宏里
#define YAW_CHASSIS_FRONT_ECD 2877

/* -----------------舵向电机 PID 参数-------------------- */

#define STR_MOTOR_SPEED_KP 100.0f
#define STR_MOTOR_SPEED_KI 0.0f
#define STR_MOTOR_SPEED_KD 100.0f
#define STR_MOTOR_SPEED_MAX_INTEGRAL 8000.0f
#define STR_MOTOR_SPEED_MAX_OUTPUT 28000.0f

#define STR_MOTOR_ANGLE_KP 1.5f
#define STR_MOTOR_ANGLE_KI 0.0f
#define STR_MOTOR_ANGLE_KD 2.2f
#define STR_MOTOR_ANGLE_MAX_INTEGRAL 30.0f
#define STR_MOTOR_ANGLE_MAX_OUTPUT 150.0f

/* -----------------驱动电机 PID 参数-------------------- */

#define TRA_MOTOR_SPEED_KP 20.0f
#define TRA_MOTOR_SPEED_KI 0.0f
#define TRA_MOTOR_SPEED_KD 0.0f
#define TRA_MOTOR_SPEED_MAX_INTEGRAL 5000.0f
#define TRA_MOTOR_SPEED_MAX_OUTPUT 16384.0f

// DM 电机指令长度
#define DM_CMD_LEN 8

/* -----------------舵向电机对齐参数-------------------- */

#define STR_LF_OFFSET (2966)
#define STR_RF_OFFSET (5018)
#define STR_RB_OFFSET (1585)
#define STR_LB_OFFSET (3549)

/* -----------------PID 前馈增益系数-------------------- */

#define PID_FORWARD_GAIN_1 0.1
#define PID_FORWARD_GAIN_2 0.1
#define PID_FORWARD_GAIN_3 0.1
#define PID_FORWARD_GAIN_4 0.1

#endif // DHSENTRY_CHASSIS_MOTOR_RELATED_PARAM_H
