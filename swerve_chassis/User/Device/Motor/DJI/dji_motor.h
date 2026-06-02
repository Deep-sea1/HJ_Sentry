/**
 ******************************************************************************
 * @file    DJI_Motor.h
 * @brief   DJI电机驱动头文件
 * @details 本文件包含DJI电机（C620/C610/GM6020）的数据结构定义、
 *          CAN通信ID定义以及相关函数声明
 ******************************************************************************
 * @attention
 *   - 支持C620/C610电调和GM6020电机
 *   - 使用CAN总线进行通信
 *   - 编码器分辨率: 8192 counts/rev
 ******************************************************************************
 */

#ifndef DHSENTRY_CHASSIS_DJI_MOTOR_H
#define DHSENTRY_CHASSIS_DJI_MOTOR_H

/* ================================ 头文件包含 ================================ */
#include "struct_typedef.h"
#include "motor_related_param.h"
#include "bsp_can.h"

/* ================================ 枚举类型定义 ================================ */

/**
 * @brief DJI电机控制帧CAN ID枚举
 * @note  根据电机ID范围选择不同的控制帧ID
 */
typedef enum {
    CAN_DJI_MOTOR_0x200_ID = 0x200,  /**< C620/C610 id=1~4 (0x201~0x204) 控制帧ID */
    CAN_DJI_MOTOR_0x1FF_ID = 0x1FF,  /**< C620/C610 id=5~8 (0x205~0x208); GM6020 id=1~4 (0x205~0x208) 控制帧ID */
    CAN_DJI_MOTOR_0x2FF_ID = 0x2FF,  /**< GM6020 id=5~7 (0x209~0x20B) 控制帧ID */
} DJI_MOTOR_ID_e;

/**
 * @brief 舵轮底盘DJI电机CAN ID分配枚举
 * @note  左侧电机使用CAN1, 右侧电机使用CAN2
 */
typedef enum {
    /* -------------------- CAN1: 左侧电机 -------------------- */
    CAN_TRAVELLING_MOTOR_LF = 0x202,  /**< 左前行走电机 CAN ID */
    CAN_TRAVELLING_MOTOR_LB = 0x203,  /**< 左后行走电机 CAN ID */
    CAN_STEERING_MOTOR_LF   = 0x205,  /**< 左前转向电机 CAN ID */
    CAN_STEERING_MOTOR_LB   = 0x208,  /**< 左后转向电机 CAN ID */

    /* -------------------- CAN2: 右侧电机 -------------------- */
    CAN_TRAVELLING_MOTOR_RF = 0x201,  /**< 右前行走电机 CAN ID */
    CAN_TRAVELLING_MOTOR_RB = 0x204,  /**< 右后行走电机 CAN ID */
    CAN_STEERING_MOTOR_RF   = 0x206,  /**< 右前转向电机 CAN ID */
    CAN_STEERING_MOTOR_RB   = 0x207,  /**< 右后转向电机 CAN ID */
} DJI_CAN_ID_e;

/* ================================ 结构体类型定义 ================================ */

/**
 * @brief DJI电机反馈数据结构体
 * @note  用于存储从CAN总线接收到的电机状态数据
 */
typedef struct {
    /* -------------------- 实时反馈数据 -------------------- */
    uint16_t ecd;             /**< 电机编码器当前值 (0~8191) */
    int16_t  speed_rpm;       /**< 电机转速 (rpm) */
    int16_t  given_current;   /**< 电机实际电流值 */
    uint8_t  temperate;       /**< 电机温度 (°C) */
    uint16_t last_ecd;        /**< 上一次编码器值，用于计算圈数 */

    /* -------------------- 累计计算数据 -------------------- */
    int32_t  total_ecd;       /**< 电机累计编码器值（考虑多圈）*/
    int32_t  round_count;     /**< 电机累计圈数 */
    uint16_t offset_ecd;      /**< 电机编码器零点偏移值 */
} Motor_Measure_t;

/* ================================ 函数声明 ================================ */

/**
 * @brief  解码DJI电机CAN反馈数据
 * @param  motor: 电机数据结构体指针
 * @param  data:  CAN接收数据缓冲区指针
 * @retval None
 */
void DJI_Motor_Decode(Motor_Measure_t *motor, const uint8_t *data);

/**
 * @brief  计算DJI电机累计圈数
 * @param  motor: 电机数据结构体指针
 * @retval None
 */
void DJI_Round_Count(Motor_Measure_t *motor);

/**
 * @brief  DJI电机编码器值限幅处理
 * @param  ecd: 输入编码器值
 * @retval 限幅后的编码器值 (0~8191)
 */
fp32 DJI_Encoder_Limit(int16_t ecd);

/**
 * @brief  通过CAN总线发送DJI电机控制电流
 * @param  hcan:   CAN通道选择 (CAN_1/CAN_2)
 * @param  can_id: 控制帧ID (0x200/0x1FF/0x2FF)
 * @param  motor1: 电机1控制电流
 * @param  motor2: 电机2控制电流
 * @param  motor3: 电机3控制电流
 * @param  motor4: 电机4控制电流
 * @retval None
 */
void DJI_Send_Motor_Mapping(CAN_TYPE hcan, DJI_MOTOR_ID_e can_id, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);


#endif //DHSENTRY_CHASSIS_DJI_MOTOR_H
