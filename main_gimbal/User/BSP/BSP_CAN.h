#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "../Common/Struct_Typedef.h"
#include "../Algorithm/PID/PID.h"




#define STEERING_WHEEL_STEER_ANGLE_KP 40
#define STEERING_WHEEL_STEER_ANGLE_KI 0.02
#define STEERING_WHEEL_STEER_ANGLE_KD 5.0
#define STEERING_WHEEL_STEER_ANGLE_OUT 150.0
#define STEERING_WHEEL_STEER_ANGLE_IOUT 30.0

#define STEERING_WHEEL_STEER_SPEED_KP 60.0
#define STEERING_WHEEL_STEER_SPEED_KI 0.1
#define STEERING_WHEEL_STEER_SPEED_KD 20.0
#define STEERING_WHEEL_STEER_SPEED_OUT 28000.0
#define STEERING_WHEEL_STEER_SPEED_IOUT 8000.0

/******************** define *******************/

#define MOTOR_RAD_TO_ANGLE 57.29577951308238f // 360*2PI
#define ANGLE_TO_RAD 0.01745329251994329576923690768489f




typedef enum {
    CAN_1,
    CAN_2,
}CAN_TYPE;

typedef enum{
    CAN_DJI_MOTOR_0x200_ID = 0x200,//C620/C610 id=1~4 (0x201~0x204)
    CAN_DJI_MOTOR_0x1FF_ID = 0x1FF,//C620/C610 id=5~8 (0x205~0x208);GM6020 id=1~4 (0x205~0x208)
    CAN_DJI_MOTOR_0x2FF_ID = 0x2FF,//GM6020 id=5~7 (0x209~0x20B)
}DJI_MOTOR_ID;

typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    uint16_t last_ecd;

    int32_t total_ecd;   //电机旋转的总编码器数值
    int32_t round_count;
    uint16_t offset_ecd;//电机的校准编码值

} motor_measure_t;


typedef struct
{
    motor_measure_t motor_info;
    pid_t speed_p;
    fp32 set_rpm;
    int16_t give_current;
}chassis_motor_t;

typedef struct
{
    motor_measure_t motor_info;
    pid_t speed_p;
    pid_t angle_p;
    fp32 set_speed;
    fp32 get_angle;
    fp32 set_angle;
    int16_t give_current;
}steering_motor_t;

typedef struct
{
    motor_measure_t  motor_info;
    pid_t angle_p;
    pid_t relative_angle_p;
    pid_t speed_p;
    pid_t relative_speed_p;

    fp32 relative_angle_get;
    fp32 relative_angle_set;
    fp32 relative_gyro_set;

    fp32 gyro_set;
    int16_t give_current;
}gimbal_motor_t;

typedef struct
{
    motor_measure_t  motor_info;
    pid_t angle_p;
    pid_t relative_angle_p;
    pid_t speed_p;
    pid_t relative_speed_p;

    pid_t auto_angle_p;
    pid_t auto_speed_p;

    fp32 relative_angle_get;
    fp32 relative_angle_set;
    fp32 relative_gyro_set;

    fp32 ecd_set;
    int16_t give_current;
}right_gimbal_motor_t;

typedef struct
{
    motor_measure_t  motor_info;
    pid_t angle_p;
    pid_t relative_angle_p;
    pid_t speed_p;
    pid_t relative_speed_p;

    pid_t auto_angle_p;
    pid_t auto_speed_p;

    fp32 relative_angle_get;
    fp32 relative_angle_set;
    fp32 relative_gyro_set;

    fp32 ecd_set;
    int16_t give_current;
}left_gimbal_motor_t;



typedef struct
{
    motor_measure_t motor_info;
    pid_t angle_p;
    pid_t speed_p;

    fp32 rpm_set;
    int16_t give_current;

}launcher_motor_t;

typedef struct
{
    uint32_t id:8;
    uint32_t data:16;
    uint32_t mode:5;
    uint32_t res:3;
}xiaomi_motor_t;

typedef struct
{
    float angle; //减去中值的角度 360
    float speed_rpm;//转速
    float angular_v;//角速度
    float temperate;
    float offset_angle;
    float real_angle;//原始角度
    float last_angle;
} encoder_t;

extern void dji_motor_decode(motor_measure_t *motor,const uint8_t *data);
extern fp32 motor_ecd_to_angle_change(uint16_t ecd,uint16_t offset_ecd);
extern void gimbal_motor_decode(gimbal_motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void left_gimbal_motor_decode(left_gimbal_motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void right_gimbal_motor_decode(right_gimbal_motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void launcher_motor_decode(launcher_motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
extern void can_send_dji_motor(CAN_TYPE can_type, DJI_MOTOR_ID CMD_ID, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void encoder_decode(encoder_t *encoder,const uint8_t *data);
extern void yaw_encoder_decode(encoder_t *encoder,uint8_t can_type,uint32_t can_id,uint8_t * can_msg);
#endif
