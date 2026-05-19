/**
 ******************************************************************************
 * @file    DM_Motor.h
 * @brief   达妙(DM)电机驱动头文件
 * @details 本文件包含DM电机的MIT模式控制、数据结构定义及相关函数声明
 ******************************************************************************
 * @attention
 *   - 使用MIT模式进行电机控制
 *   - 支持位置、速度、扭矩混合控制
 *   - 通过CAN总线通信
 ******************************************************************************
 */

#ifndef DHSENTRY_CHASSIS_DM_MOTOR_H
#define DHSENTRY_CHASSIS_DM_MOTOR_H

/* ================================ 头文件包含 ================================ */
#include "Struct_Typedef.h"
#include "Motor_Related_Param.h"
#include "bsp_can.h"
#include "Yaw_Task.h"

/* ================================ 枚举类型定义 ================================ */

/**
 * @brief DM电机ID枚举
 * @note  根据实际电机配置设置ID
 */
typedef enum {
    DM_YAW_MOTOR_CAN_ID    = 0x01,  // Yaw电机控制ID
    DM_YAW_MOTOR_MASTER_ID = 0x11   // Yaw电机返回ID
} DM_Motor_ID_e;

/* ================================ 结构体类型定义 ================================ */

/**
 * @brief DM电机数据结构体
 * @note  存储DM电机的位置、速度、扭矩信息及CAN通信缓冲区
 */
typedef struct {
    /* -------------------- 原始整型数据 -------------------- */
    int p_int;                          /**< 位置原始整型值 */
    int v_int;                          /**< 速度原始整型值 */
    int t_int;                          /**< 扭矩原始整型值 */

    /* -------------------- 转换后浮点数据 -------------------- */
    fp32 position;                      /**< 位置 (rad) */
    fp32 velocity;                      /**< 速度 (rad/s) */
    fp32 torque;                        /**< 扭矩 (N·m) */

    /* -------------------- CAN通信缓冲区 -------------------- */
    uint8_t Tx_Data[8];                 /**< CAN发送数据缓冲区 */
    uint8_t RxData[8];                  /**< CAN接收数据缓冲区 */
    CAN_RxHeaderTypeDef Rx_pHeader;     /**< CAN接收帧头 */
} DM_Motor_t;

/* ================================ 外部变量声明 ================================ */

extern Yaw_t yaw;                           /**< Yaw轴电机实例 */
extern DM_Motor_t can_1;                               /**< CAN1通道电机实例 */

/* -------------------- DM电机控制指令 -------------------- */
extern uint8_t DM_Enable_CMD[DM_CMD_LEN];              /**< DM电机使能指令 */
extern uint8_t DM_Disable_CMD[DM_CMD_LEN];             /**< DM电机失能指令 */
extern uint8_t DM_Save_ZeroPoint_CMD[DM_CMD_LEN];      /**< DM电机保存零点指令 */
extern uint8_t DM_Clear_Error_CMD[DM_CMD_LEN];         /**< DM电机清除错误指令 */

/* ================================ 函数声明 ================================ */

/**
 * @brief  发送DM电机控制指令
 * @param  hcan:     CAN通道选择 (CAN_1/CAN_2)
 * @param  motor_id: DM电机ID
 * @param  cmd:      控制指令数组指针 (8字节)
 * @return None
 */
extern void DM_Send_CMD(CAN_TYPE hcan, DM_Motor_ID_e motor_id, uint8_t *cmd);

/**
 * @brief  DM电机MIT模式控制
 * @param  hcan:  CAN句柄指针
 * @param  id:    电机CAN ID
 * @param  _pos:  目标位置 (rad)
 * @param  _vel:  目标速度 (rad/s)
 * @param  _KP:   位置环比例系数 (0~500)
 * @param  _KD:   位置环微分系数 (0~5)
 * @param  _troq: 前馈扭矩 (N·m)
 * @return None
 */
extern void DM_MIT_Ctrl_Motor(CAN_HandleTypeDef *hcan, uint16_t id, fp32 _pos, fp32 _vel, fp32 _KP, fp32 _KD, fp32 _troq);

/**
 * @brief  解码DM电机CAN反馈数据
 * @param  motor:  DM电机数据结构体指针
 * @param  hcan:   CAN通道选择
 * @param  can_id: CAN帧ID
 * @param  data:   CAN接收数据缓冲区指针
 * @return None
 */
extern void DM_Motor_Decode(Yaw_t *motor, CAN_TYPE hcan, uint32_t can_id, uint8_t *data);
#endif //DHSENTRY_CHASSIS_DM_MOTOR_H
