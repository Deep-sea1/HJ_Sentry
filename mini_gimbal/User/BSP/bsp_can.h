#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "struct_typedef.h"
#include "can.h"
#include "pid.h"
#include "dm_motor.h"

/******************** define *******************/

#define MOTOR_RAD_TO_ANGLE 57.29577951308238f // 360*2PI
#define ANGLE_TO_RAD 0.01745329251994329576923690768489f



typedef enum{
    CAN_DJI_MOTOR_0x200_ID = 0x200, //C620/C610 id=1~4 (0x201~0x204)
    CAN_DJI_MOTOR_0x1FF_ID = 0x1FF, //C620/C610 id=5~8 (0x205~0x208); GM6020 id=1~4 (0x205~0x208)
    CAN_DJI_MOTOR_0x2FF_ID = 0x2FF, //GM6020 id=5~7 (0x209~0x20B)
    // 发电流ID
    CAN_DJI_MOTOR_0x1FE_ID = 0x1FE,
    CAN_DJI_MOTOR_0x2FE_ID = 0x2FE,
}DJI_Motor_Id_e;

typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    uint16_t last_ecd;

    int32_t total_ecd;   // 电机旋转的总编码器数值
    int32_t round_count; // 旋转的圈数
    uint16_t offset_ecd; // 电机的校准编码值

}Motor_Measure_t;

typedef struct
{
    Motor_Measure_t  motor_info;
    PID_t angle_p;
    PID_t relative_angle_p;
    PID_t speed_p;
    PID_t relative_speed_p;

    fp32 relative_angle_get;
    fp32 relative_angle_set;
    fp32 relative_gyro_set;

    fp32 gyro_set;
    int16_t give_current;
}Gimbal_Motor_t;

typedef struct
{
    Motor_Measure_t  motor_info;    // 电机信息
    PID_t angle_p;                  // 角度环PID
    PID_t speed_p;                  // 速度环PID
    PID_t auto_angle_p;
    PID_t auto_speed_p;

    fp32 relative_angle_get;        // 相对角度获取值
    fp32 relative_angle_set;        // 相对角度设定值
    fp32 last_relative_angle_set;   //上次相对角度设定值

    fp32 absolute_angle_set;        // 绝对角度设定值
    fp32 absolute_angle_get;        // 绝对角度反馈值
    fp32 last_absolute_angle_set;   // 上次角度设定值

    fp32 speed_set;                 // 设定速度
    int16_t give_current;           // 给定电流
    fp32 target_speed;
    fp32 gravity_torque;
}Mini_Gimbal_Motor_t;

typedef struct
{
    Motor_Measure_t motor_info; // 电机信息
    PID_t angle_p; // 角度环PID
    PID_t speed_p; // 速度环PID

    fp32 rpm_set; // 设定转速
    int16_t give_current; // 给定电流

    first_order_filter_type_t shoot_speed_filter;
}Launcher_Motor_t;

typedef struct
{
    float angle; //减去中值的角度 360
    float speed_rpm;//转速
    float angular_v;//角速度
    float temperate;
    float offset_angle;
    float real_angle;//原始角度
    float last_angle;
}Encoder_t;

extern uint8_t CANx_SendStdData(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *pData,uint16_t Len);
extern void Dji_Motor_Decode(Motor_Measure_t *motor,const uint8_t *data);
extern fp32 Motor_Ecd_to_Angle_Change(uint16_t ecd,uint16_t offset_ecd);
extern void gimbal_motor_decode(Gimbal_Motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void Mini_Gimbal_Motor_Decode(Mini_Gimbal_Motor_t *motor, DM_Motor_t *pitch, uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void Launcher_Motor_Decode(Launcher_Motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void Can_Send_Dji_Motor(CAN_TYPE can_type, DJI_Motor_Id_e CMD_ID, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void encoder_decode(Encoder_t *encoder,const uint8_t *data);
extern void yaw_encoder_decode(Encoder_t *encoder,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
#endif
