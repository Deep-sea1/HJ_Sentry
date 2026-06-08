/*******************************************************************************
 *  @file    dm_motor.h
 *  @brief   达妙电机驱动头文件
 *  @author  Pazfic
 *  @date    2024/10/26
 ******************************************************************************/

#ifndef DHSENTRY_CHASSIS_DM_MOTOR_H
#define DHSENTRY_CHASSIS_DM_MOTOR_H

/*============================ 头文件包含 ============================*/
#include "struct_typedef.h"

/*============================ 宏定义 ============================*/
#define DM_CMD_LEN                  8           // DM命令长度

/*============================ 枚举定义 ============================*/
/* DM电机ID */
typedef enum {
    DM_MINI_PITCH_CAN_ID     = 0x01,             // 小云台Pitch电机控制ID
    DM_MINI_PITCH_MASTER_ID  = 0x11,             // 小云台Pitch电机返回ID
}DM_Motor_ID_e;

/*============================ 结构体定义 ============================*/
/* DM电机数据结构 */
typedef struct {
    int p_int;                                  // 整型编码值
    int v_int;                                  // 整型速度值
    int t_int;                                  // 整型扭矩值
    fp32 position;                              // 位置值
    fp32 velocity;                              // 速度值
    uint8_t Tx_Data[8];                         // 发送数据缓存
    fp32 torque;                                // 扭矩值
    uint8_t RxData[8];                          // 接收数据缓存
    uint8_t isInit;                             // 初始化标志
    fp32 kp;                                    // 位置比例系数
    fp32 kd;                                    // 位置微分系数
}DM_Motor_t;

/*============================ 外部变量声明 ============================*/
extern uint8_t DM_Enable_CMD[DM_CMD_LEN];       // 使能命令
extern uint8_t DM_Disable_CMD[DM_CMD_LEN];      // 失能命令
extern uint8_t DM_Save_ZeroPoint_CMD[DM_CMD_LEN];   // 保存零点命令
extern uint8_t DM_Clear_Error_CMD[DM_CMD_LEN];  // 清错命令

/*============================ 函数声明 ============================*/
/*******************************************************************************
 *  @brief  发送DM电机控制命令
 *  @param  hcan      CAN通道
 *  @param  motor_id  电机ID
 *  @param  cmd       命令数据
 ******************************************************************************/
extern void DM_Send_CMD(CAN_TYPE hcan, DM_Motor_ID_e motor_id, uint8_t *cmd);

/*******************************************************************************
 *  @brief  MIT模式控制帧
 *  @param  hcan   CAN端口
 *  @param  motor  电机实例
 *  @param  id     电机ID
 *  @param  _pos   位置给定
 *  @param  _vel   速度给定
 *  @param  _KP    位置比例系数
 *  @param  _KD    位置微分系数
 *  @param  _torq  转矩给定
 ******************************************************************************/
extern void DM_MIT_Ctrl_Motor(CAN_TYPE hcan, DM_Motor_t *motor, uint16_t id, 
                              fp32 _pos, fp32 _vel, fp32 _KP, fp32 _KD, fp32 _troq);

/*******************************************************************************
 *  @brief  解码DM电机数据帧
 *  @param  motor   电机数据结构体
 *  @param  hcan    CAN通道
 *  @param  can_id  CAN数据帧ID
 *  @param  data    CAN数据帧数据
 ******************************************************************************/
extern void DM_Motor_Decode(DM_Motor_t *motor, CAN_TYPE hcan, uint32_t can_id, const uint8_t *data);

#endif //DHSENTRY_CHASSIS_DM_MOTOR_H
