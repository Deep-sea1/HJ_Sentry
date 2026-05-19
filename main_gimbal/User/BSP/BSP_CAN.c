#include "BSP_CAN.h"
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "Detect_Task.h"
#include "../Service/CAN/CAN_Dispatch.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/**
  * @brief          通过can1/can2，按id以0x201～0x204（CMD_ID=0x200）或0x205～0x208（CMD_ID=0x1FF）的 顺 序 发送电机控制数据
  * @param[in]      选择发送总线为CAN1/CAN2
  * @param[in]      选择所发送的标识符
  * @param[in]      给id为 0x201/0x205 的电机发送控制数据
  * @param[in]      给id为 0x202/0x206 的电机发送控制数据
  * @param[in]      给id为 0x203/0x207 的电机发送控制数据
  * @param[in]      给id为 0x204/0x208 的电机发送控制数据
  * @retval         返回空
  */
void can_send_dji_motor(CAN_TYPE can_type, DJI_MOTOR_ID CMD_ID, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    CAN_TxHeaderTypeDef tx_message;
    uint8_t can_send_data[8];
    tx_message.StdId = CMD_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    can_send_data[0] = motor1 >> 8;
    can_send_data[1] = motor1;
    can_send_data[2] = motor2 >> 8;
    can_send_data[3] = motor2;
    can_send_data[4] = motor3 >> 8;
    can_send_data[5] = motor3;
    can_send_data[6] = motor4 >> 8;
    can_send_data[7] = motor4;

    if (can_type == CAN_1) {
        HAL_CAN_AddTxMessage(&hcan1, &tx_message, can_send_data, &send_mail_box);
    } else if (can_type == CAN_2) {
        HAL_CAN_AddTxMessage(&hcan2, &tx_message, can_send_data, &send_mail_box);
    }
}

/*!
 *
 * @brief 大疆C610/C620/GM6020信息解码
 * @param motor 电机数据结构体
 * @param data  can消息报文
 * @retval none
 */

void dji_motor_decode(motor_measure_t *motor,const uint8_t *data)
{
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)(data[0]<<8 | data[1]);
    motor->speed_rpm = (int16_t)(data[2]<<8 | data[3]);
    motor->given_current = (int16_t)(data[4]<<8 | data[5]);
    motor->temperate = data[6];
}


void dji_motor_round_count(motor_measure_t *motor)
{

    if(motor->ecd - motor->last_ecd>4192){
        motor->round_count--;
    }
    else if(motor->ecd-motor->last_ecd< -4192)
    {
        motor->round_count++;
    }
    motor->total_ecd = motor->round_count*8192 + (motor->ecd - motor->offset_ecd);
}

fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd) {
    int32_t tmp = 0;
    if (offset_ecd >= 4096) {
        if (ecd > offset_ecd - 4096) {
            tmp = ecd - offset_ecd;
        } else {
            tmp = ecd + 8192 - offset_ecd;
        }
    } else {
        if (ecd > offset_ecd + 4096) {
            tmp = ecd - 8192 - offset_ecd;
        } else {
            tmp = ecd - offset_ecd;
        }
    }
    return (fp32) tmp / 8192.f * 360;
}
