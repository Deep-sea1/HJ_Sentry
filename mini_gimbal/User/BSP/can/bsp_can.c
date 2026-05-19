#include "bsp_can.h"
#include "FreeRTOS.h"
#include "Detect_Task.h"
#include "can_hardwares.h"
#include "../../Module/Launcher/launcher.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/** CAN标准数据发送函数 **/
uint8_t CANx_SendStdData(CAN_HandleTypeDef* hcan,uint16_t ID,uint8_t *pData,uint16_t Len)
{
    static CAN_TxHeaderTypeDef   Tx_Header;  // CAN发送消息头结构体（静态变量，保持配置）

    // 配置CAN消息头参数
    Tx_Header.StdId=ID;  // 设置标准ID
    Tx_Header.ExtId=0;  // 扩展ID设为0（不使用扩展帧）
    Tx_Header.IDE=0;  // 使用标准帧格式（非扩展帧）
    Tx_Header.RTR=0;  // 设置为数据帧（非远程帧）
    Tx_Header.DLC=Len;  // 设置数据长度

    /*找到空的发送邮箱，把数据发送出去*/
    // 尝试使用邮箱0发送数据
    if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX0) != HAL_OK) //
    {
        // 如果邮箱0繁忙，尝试使用邮箱1发送
        if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX1) != HAL_OK)
        {
            // 如果邮箱1也繁忙，使用邮箱2发送（最后一个邮箱）
            HAL_CAN_AddTxMessage(hcan, &Tx_Header, pData, (uint32_t*)CAN_TX_MAILBOX2);
        }
    }
}

/** 大疆电机控制数据发送函数 **/
//// 通过can1/can2，按id以0x201～0x204（CMD_ID=0x200）或0x205～0x208（CMD_ID=0x1FF）的顺序发送电机控制数据
void Can_Send_Dji_Motor(CAN_TYPE can_type, DJI_Motor_Id_e CMD_ID, int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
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

/** 大疆的电机电调信息解码 **/
void Dji_Motor_Decode(Motor_Measure_t *motor,const uint8_t *data)
{
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)(data[0]<<8 | data[1]);
    motor->speed_rpm = (int16_t)(data[2]<<8 | data[3]);
    motor->given_current = (int16_t)(data[4]<<8 | data[5]);
    motor->temperate = data[6];
}

/** 电机圈数计数函数 **/
void Dji_Motor_Round_Count(Motor_Measure_t *motor)
{
    // 检测编码器值是否发生负向溢出（从8191跳转到0）
    if(motor->ecd - motor->last_ecd > 4192){
        motor->round_count--;  // 圈数减1（反向转动一圈）
    }
        // 检测编码器值是否发生正向溢出（从0跳转到8191）
    else if(motor->ecd - motor->last_ecd < -4192)
    {
        motor->round_count++;  // 圈数加1（正向转动一圈）
    }

    // 计算总编码器值：圈数×每圈编码器数 + 当前圈内编码器偏移量
    motor->total_ecd = motor->round_count * 8192 + (motor->ecd - motor->offset_ecd);
}

/** 电机编码器值转换为角度变化量 **/
fp32 Motor_Ecd_to_Angle_Change(uint16_t ecd, uint16_t offset_ecd) {
    int32_t tmp = 0;  // 临时变量，存储编码器差值

    // 处理偏移量在编码器后半部分的情况（4096-8191）
    if (offset_ecd >= 4096) {
        // 检查是否发生正向溢出（从8191跳转到0）
        if (ecd > offset_ecd - 4096) {
            tmp = ecd - offset_ecd;  // 正常情况，直接计算差值
        } else {
            tmp = ecd + 8192 - offset_ecd;  // 发生正向溢出，加上一圈的编码器值
        }
    }
        // 处理偏移量在编码器前半部分的情况（0-4095）
    else {
        // 检查是否发生负向溢出（从0跳转到8191）
        if (ecd > offset_ecd + 4096) {
            tmp = ecd - 8192 - offset_ecd;  // 发生负向溢出，减去一圈的编码器值
        } else {
            tmp = ecd - offset_ecd;  // 正常情况，直接计算差值
        }
    }

    // 将编码器差值转换为角度：编码器范围0-8191对应0-360度
    return (fp32) tmp / 8192.f * 360;
}

/** 小云台电机信息解码函数 **/
void Mini_Gimbal_Motor_Decode(Mini_Gimbal_Motor_t *motor, DM_Motor_t *pitch, uint8_t can_type,uint32_t can_id,uint8_t * can_msg)
{
    // 检查CAN总线类型是否为CAN1
    if(can_type == CAN_1)
    {
        // 根据CAN ID进行不同的解码处理
        switch (can_id) {
            // 处理Yaw轴电机反馈信息（CAN ID: 0x209）
            case 0x209: {
                Dji_Motor_Decode(&motor->motor_info, can_msg); // 解码DJI电机反馈数据
                Detect_Handle(DETECT_MINI_GIMBAL_YAW); // 更新电机在线状态时间戳
            }
                break;
            // 处理Pitch轴电机反馈信息（使用宏定义ID）
            case DM_MINI_PITCH_MASTER_ID: {
                DM_Motor_Decode(pitch, CAN_1, can_id, can_msg); // 解码DM电机反馈数据
                Detect_Handle(DETECT_MINI_GIMBAL_PITCH); // 更新电机在线状态时间戳
            }
                break;
                // 默认情况：不处理其他CAN ID
            default: {
                break;
            }
        }
    }
}

/** 摩擦轮电机信息解码函数 **/
void Launcher_Motor_Decode(Launcher_Motor_t *motor,uint8_t can_type,uint32_t can_id,uint8_t * can_msg)
{
    // 拨盘电机（0x203）
    if(can_type == CAN_1)
    {
        switch (can_id) {
            case 0x203: {
                Dji_Motor_Decode(&motor[TRIGGER].motor_info, can_msg);
                Dji_Motor_Round_Count(&motor[TRIGGER].motor_info);
                Detect_Handle(DETECT_LAUNCHER_2006_TRIGGER);
            }
                break;
            default: {
                break;
            }
        }
    }

    // 摩擦轮电机（0x201, 0x202）
    if(can_type == CAN_2)
    {
        switch (can_id) {
            case 0x201: {
                Dji_Motor_Decode(&motor[FIRE_RIGHT].motor_info, can_msg);
                Detect_Handle(DETECT_LAUNCHER_3508_FIRE_R);
            }
                break;
            case 0x202: {
                Dji_Motor_Decode(&motor[FIRE_LEFT].motor_info, can_msg);
                Detect_Handle(DETECT_LAUNCHER_3508_FIRE_L);
            }
                break;
            default: {
                break;
            }
        }
    }
}
