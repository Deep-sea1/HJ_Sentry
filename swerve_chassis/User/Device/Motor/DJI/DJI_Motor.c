/**
 ******************************************************************************
 * @file    DJI_Motor.c
 * @brief   DJI电机驱动源文件
 * @details 本文件实现DJI电机（C620/C610/GM6020）的数据解码、
 *          圈数计算、编码器限幅及CAN发送功能
 ******************************************************************************
 */

/* ================================ 头文件包含 ================================ */
#include "DJI_Motor.h"

/* ================================ 函数实现 ================================ */

/**
 * @brief  DJI电机CAN数据解码
 * @note   从8字节CAN数据中解析出电机状态信息
 * @param[in] motor  电机结构体指针
 * @param[in] data   接收到的数据的指针
 */
void DJI_Motor_Decode(Motor_Measure_t *motor, const uint8_t *data) {
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)(data[0]<<8 | data[1]);
    motor->speed_rpm = (int16_t)(data[2]<<8 | data[3]);
    motor->given_current = (int16_t)(data[4]<<8 | data[5]);
    motor->temperate = data[6];
}

/**
 * @brief  计算DJI电机累计圈数
 * @note   通过检测编码器值的突变来判断是否跨越了一圈
 *         阈值4192为半圈编码器值 (8192/2)
 * @param  motor: 电机数据结构体指针
 * @return None
 */
void DJI_Round_Count(Motor_Measure_t *motor) {
    if(motor->ecd - motor->last_ecd>4192){
        motor->round_count--;
    }
    else if(motor->ecd-motor->last_ecd< -4192)
    {
        motor->round_count++;
    }
    motor->total_ecd = motor->round_count*8192 + (motor->ecd - motor->offset_ecd);
}

/**
 * @brief  DJI电机编码器值限幅处理
 * @note   将编码器值限制在 0~ECD360 范围内
 *         通过循环加减实现跨界处理
 * @param  ecd: 输入编码器值
 * @return 限幅后的编码器值 (fp32类型)
 */
fp32 DJI_Encoder_Limit(int16_t ecd) {
    while(ecd < 0 || ecd > ECD360) {
        if(ecd < 0) {
            ecd += ECD360;
        } else if(ecd > ECD360) {
            ecd -= ECD360;
        }
    }
    return (fp32)ecd;
}

/**
 * @brief  通过CAN总线发送DJI电机控制电流
 * @note   每个CAN帧可同时控制4个电机
 *         数据格式: 每个电机占用2字节，高位在前
 * @param  can:    CAN通道选择 (CAN_1/CAN_2)
 * @param  can_id: 控制帧ID (0x200/0x1FF/0x2FF)
 * @param  motor1: 电机1控制电流 (-16384~16384)
 * @param  motor2: 电机2控制电流 (-16384~16384)
 * @param  motor3: 电机3控制电流 (-16384~16384)
 * @param  motor4: 电机4控制电流 (-16384~16384)
 * @return None
 */
void DJI_Send_Motor_Mapping(CAN_TYPE can, DJI_MOTOR_ID_e can_id, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4) {
    uint32_t send_mail_box;                 /* CAN发送邮箱 */
    CAN_TxHeaderTypeDef tx_message;         /* CAN发送帧头 */
    uint8_t can_send_data[8];               /* CAN发送数据缓冲区 */

    /* 配置CAN帧头 */
    tx_message.StdId = can_id;              /* 标准帧ID */
    tx_message.IDE = CAN_ID_STD;            /* 标准帧模式 */
    tx_message.RTR = CAN_RTR_DATA;          /* 数据帧 */
    tx_message.DLC = 0x08;                  /* 数据长度8字节 */

    /* 填充电机控制数据 (高位在前) */
    can_send_data[0] = motor1 >> 8;
    can_send_data[1] = motor1;
    can_send_data[2] = motor2 >> 8;
    can_send_data[3] = motor2;
    can_send_data[4] = motor3 >> 8;
    can_send_data[5] = motor3;
    can_send_data[6] = motor4 >> 8;
    can_send_data[7] = motor4;

    /* 根据CAN通道选择发送 */
    if(can == CAN_1) {
        HAL_CAN_AddTxMessage(&hcan1, &tx_message, can_send_data, &send_mail_box);
    } else if(can == CAN_2) {
        HAL_CAN_AddTxMessage(&hcan2, &tx_message, can_send_data, &send_mail_box);
    }
}


