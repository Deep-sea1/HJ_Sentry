#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "Struct_Typedef.h"
#include "PID.h"
#include "can.h"


typedef enum {
    CAN_1,
    CAN_2,
}CAN_TYPE;

// 从主控发送到底盘的信息包
#pragma pack(1)
typedef struct
{
    uint8_t mode;               // 底盘模式
    uint8_t chassis_online;
    int16_t vx;
    int16_t vy;
    int16_t vw;//大yaw旋转速度
    int16_t gyro_vw;//陀螺速度
    fp32 yaw_angle;// 大Yaw绝对目标角
    fp32 yaw_feedback;// 底盘侧字段名，承载的是 mini 侧回传的大Yaw绝对反馈
    fp32 chassis_power_limit;   // 底盘功率限制
    fp32 chassis_remain_energy; // 底盘功率
    fp32 chassis_power_buffer;  // 底盘缓冲能量

} chassis_cmd_cp;
#pragma pack()

// 从主控信息包解包到底盘控制信息
typedef struct
{
    uint8_t mode;//底盘模式
    uint8_t chassis_online;//底盘是否在线
    fp32 vx;
    fp32 vy;
    fp32 vw;//大yaw旋转速度
    fp32 gyro_vw;//陀螺速度
    fp32 yaw_angle;// 大Yaw绝对目标角
    fp32 yaw_feedback;// 底盘侧字段名，承载的是 mini 侧回传的大Yaw绝对反馈
    fp32    chassis_power_limit;   // 底盘功率限制
    fp32    chassis_remain_energy; // 底盘功率
    fp32    chassis_power_buffer;  // 底盘缓冲能量

}chassis_cmd;


uint8_t CANx_SendStdData(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *pData,uint16_t Len);


#endif
