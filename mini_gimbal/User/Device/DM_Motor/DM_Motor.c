#include "DM_Motor.h"
#include "user_lib.h"
#include "Detect_Task.h"
#include "bsp_can.h"
#include "MiniGimbal_Task.h"

/*============================ 宏定义 ============================*/
/* 小云台Pitch电机参数范围 */
#define MINI_P_MAX      (8192)
#define MINI_P_MIN      (0)
#define MINI_V_MAX      (30.0f)
#define MINI_V_MIN      (-30.0f)
#define MINI_T_MAX      (10.0f)
#define MINI_T_MIN      (-10.0f)
#define MINI_KP_MAX     (500.0f)
#define MINI_KP_MIN     (0.0f)
#define MINI_KD_MAX     (5.0f)
#define MINI_KD_MIN     (0.0f)

/*============================ 内部函数声明 ============================*/
static int fp32_to_uint(fp32 x, fp32 x_min, fp32 x_max, int bits);
static fp32 uint_to_fp32(int x_int, fp32 x_min, fp32 x_max, int bits);

/*============================ 变量定义 ============================*/
uint8_t DM_Enable_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
uint8_t DM_Disable_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
uint8_t DM_Save_ZeroPoint_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
uint8_t DM_Clear_Error_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

/*******************************************************************************
 *  @brief  发送DM电机控制命令
 *  @param  hcan      CAN通道
 *  @param  motor_id  电机ID
 *  @param  cmd       命令数据
 ******************************************************************************/
void DM_Send_CMD(CAN_TYPE hcan, DM_Motor_ID_e motor_id, uint8_t *cmd) {
    if(hcan == CAN_1) {
        CANx_SendStdData(&hcan1, motor_id, cmd, DM_CMD_LEN);
    } else if(hcan == CAN_2) {
        CANx_SendStdData(&hcan2, motor_id, cmd, DM_CMD_LEN);
    }
}

/*******************************************************************************
 *  @brief  浮点数转无符号整数
 *  @param  x       浮点数
 *  @param  x_min   最小值
 *  @param  x_max   最大值
 *  @param  bits    位宽
 *  @retval 转换后的整数
 ******************************************************************************/
int fp32_to_uint(fp32 x, fp32 x_min, fp32 x_max, int bits) {
    fp32 span = x_max - x_min;
    fp32 offset = x_min;
    return (int)((x - offset) * ((fp32)((1 << bits) - 1)) / span);
}

/*******************************************************************************
 *  @brief  无符号整数转浮点数
 *  @param  x_int   整数
 *  @param  x_min   最小值
 *  @param  x_max   最大值
 *  @param  bits    位宽
 *  @retval 转换后的浮点数
 ******************************************************************************/
fp32 uint_to_fp32(int x_int, fp32 x_min, fp32 x_max, int bits) {
    fp32 span = x_max - x_min;
    fp32 offset = x_min;
    return ((fp32)x_int) * span / ((fp32)((1 << bits) - 1)) + offset;
}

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
void DM_MIT_Ctrl_Motor(CAN_TYPE hcan, DM_Motor_t *motor, uint16_t id, fp32 _pos, fp32 _vel, fp32 _KP, fp32 _KD, fp32 _torq) {
    static CAN_TxHeaderTypeDef Tx_Header;
    uint16_t pos_tmp = 0, vel_tmp = 0, torq_tmp = 0, kp_tmp = 0, kd_tmp = 0;

    /* 参数转换 */
    if (DM_MINI_PITCH_CAN_ID == id) {
        pos_tmp = fp32_to_uint(_pos, MINI_P_MIN, MINI_P_MAX, 16);
        vel_tmp = fp32_to_uint(_vel, MINI_V_MIN, MINI_V_MAX, 12);
        torq_tmp = fp32_to_uint(_torq, MINI_T_MIN, MINI_T_MAX, 12);
        kp_tmp = fp32_to_uint(_KP, MINI_KP_MIN, MINI_KP_MAX, 16);
        kd_tmp = fp32_to_uint(_KD, MINI_KD_MIN, MINI_KD_MAX, 16);
    }

    /* 配置CAN帧头 */
    Tx_Header.StdId = id;
    Tx_Header.IDE = CAN_ID_STD;
    Tx_Header.RTR = CAN_RTR_DATA;
    Tx_Header.DLC = 0x08;

    /* 组装数据 */
    motor->Tx_Data[0] = (pos_tmp >> 8);
    motor->Tx_Data[1] = pos_tmp;
    motor->Tx_Data[2] = (vel_tmp >> 4);
    motor->Tx_Data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    motor->Tx_Data[4] = kp_tmp;
    motor->Tx_Data[5] = (kd_tmp >> 4);
    motor->Tx_Data[6] = ((kd_tmp & 0xF) << 4) | (torq_tmp >> 8);
    motor->Tx_Data[7] = torq_tmp;

    /* 发送数据 */
    if (hcan == CAN_1) {
        if (HAL_CAN_AddTxMessage(&hcan1, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) {
            if (HAL_CAN_AddTxMessage(&hcan1, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK) {
                HAL_CAN_AddTxMessage(&hcan1, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX2);
            }
        }
    } else if (hcan == CAN_2) {
        if (HAL_CAN_AddTxMessage(&hcan2, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) {
            if (HAL_CAN_AddTxMessage(&hcan2, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK) {
                HAL_CAN_AddTxMessage(&hcan2, &Tx_Header, motor->Tx_Data, (uint32_t *)CAN_TX_MAILBOX2);
            }
        }
    }
}

/*******************************************************************************
 *  @brief  解码DM电机数据帧
 *  @param  motor   电机数据结构体
 *  @param  hcan    CAN通道
 *  @param  can_id  CAN数据帧ID
 *  @param  data    CAN数据帧数据
 ******************************************************************************/
void DM_Motor_Decode(DM_Motor_t *motor, CAN_TYPE hcan, uint32_t can_id, const uint8_t *data) {
    if(hcan == CAN_1) {
        if(DM_MINI_PITCH_MASTER_ID == can_id) {
            motor->isInit = data[0] & 0xF0;

            /* 电机失能时重新使能 */
            if(motor->isInit == 0) {
                DM_Send_CMD(hcan, DM_MINI_PITCH_CAN_ID, DM_Clear_Error_CMD);
                DM_Send_CMD(hcan, DM_MINI_PITCH_CAN_ID, DM_Enable_CMD);
            }

            /* MIT控制帧解码 */
            motor->p_int = (data[1] << 8) | data[2];
            motor->v_int = (data[3] << 4) | (data[4] >> 4);
            motor->t_int = ((data[4] & 0xF) << 8) | data[5];

            motor->position = uint_to_fp32(motor->p_int, MINI_P_MIN, MINI_P_MAX, 16);
            motor->velocity = uint_to_fp32(motor->v_int, MINI_V_MIN, MINI_V_MAX, 12);
            motor->torque = uint_to_fp32(motor->t_int, MINI_T_MIN, MINI_T_MAX, 12);

            Detect_Handle(DETECT_MINI_GIMBAL_PITCH);
        }
    }
}