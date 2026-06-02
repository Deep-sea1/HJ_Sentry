/**
 ******************************************************************************
 * @file    DM_Motor.c
 * @brief   达妙(DM)电机驱动源文件
 * @details 本文件实现DM电机的MIT模式控制、数据解码及CAN通信功能
 ******************************************************************************
 */

/* ================================ 头文件包含 ================================ */
#include "dm_motor.h"
#include "user_lib.h"
#include "detect_task.h"
#include "yaw_task.h"

/* ================================ 宏定义 ================================ */

/**
 * @defgroup MIT_Control_Limits MIT控制模式参数范围
 * @brief    DM电机MIT模式下各参数的最小/最大值定义
 */
#define P_MIN     8192      /**< 位置最小值 (编码器单位) */
#define P_MAX     0         /**< 位置最大值 (编码器单位) */
#define V_MIN     -45       /**< 速度最小值 (rad/s) */
#define V_MAX     45        /**< 速度最大值 (rad/s) */
#define KP_MIN    0.0f      /**< 位置环Kp最小值 */
#define KP_MAX    500.0f    /**< 位置环Kp最大值 */
#define KD_MIN    0.0f      /**< 位置环Kd最小值 */
#define KD_MAX    5.0f      /**< 位置环Kd最大值 */
#define T_MIN     -18       /**< 扭矩最小值 (N·m) */
#define T_MAX     18        /**< 扭矩最大值 (N·m) */

/* ================================ 内部函数声明 ================================ */

static int  fp32_to_uint(fp32 x, fp32 x_min, fp32 x_max, int bits);
static fp32 uint_to_fp32(int x_int, fp32 x_min, fp32 x_max, int bits);

/* ================================ 全局变量定义 ================================ */

extern Yaw_t yaw;    /**< Yaw轴DM电机实例 */
extern first_order_filter_type_t yaw_pos_filter;
DM_Motor_t can_1;        /**< CAN1通道电机实例 */
static fp32 yaw_pos_unwrapped = 0.0f;
static fp32 yaw_pos_last_raw = 0.0f;
static uint8_t yaw_pos_unwrap_inited = 0;

/* -------------------- DM电机控制指令定义 -------------------- */

/** @brief DM电机使能指令 (最后一字节: 0xFC) */
uint8_t DM_Enable_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};

/** @brief DM电机失能指令 (最后一字节: 0xFD) */
uint8_t DM_Disable_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};

/** @brief DM电机保存零点指令 (最后一字节: 0xFE) */
uint8_t DM_Save_ZeroPoint_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};

/** @brief DM电机清除错误指令 (最后一字节: 0xFB) */
uint8_t DM_Clear_Error_CMD[DM_CMD_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};

/* ================================ 函数实现 ================================ */

/**
 * @brief  发送DM电机控制指令
 * @note   用于发送使能/失能/保存零点/清除错误等指令
 * @param  hcan:     CAN通道选择 (CAN_1/CAN_2)
 * @param  motor_id: DM电机ID
 * @param  cmd:      控制指令数组指针 (8字节)
 * @return None
 */
void DM_Send_CMD(CAN_TYPE hcan, DM_Motor_ID_e motor_id, uint8_t *cmd) {
    if(hcan == CAN_1) {
        CANx_SendStdData(&hcan1, motor_id, cmd, DM_CMD_LEN);
    } else if(hcan == CAN_2) {
        CANx_SendStdData(&hcan2, motor_id, cmd, DM_CMD_LEN);
    }
}

/**
 * @brief  将浮点数转换为无符号整数
 * @note   用于MIT模式下将物理量转换为CAN数据帧格式
 *         转换公式: result = (x - offset) * ((1 << bits) - 1) / span
 * @param  x:     要转换的浮点数
 * @param  x_min: 浮点数最小值
 * @param  x_max: 浮点数最大值
 * @param  bits:  目标无符号整数的位宽
 * @return 转换后的无符号整数
 */
int fp32_to_uint(fp32 x, fp32 x_min, fp32 x_max, int bits) {
    fp32 span = x_max - x_min;
    fp32 offset = x_min;
    return (int)((x - offset)*((fp32)((1 << bits) - 1)) / span);
}

/**
 * @brief  将无符号整数转换为浮点数
 * @note   用于MIT模式下将CAN数据帧转换为物理量
 *         转换公式: result = x_int * span / ((1 << bits) - 1) + offset
 * @param  x_int: 要转换的无符号整数
 * @param  x_min: 目标浮点数最小值
 * @param  x_max: 目标浮点数最大值
 * @param  bits:  输入无符号整数的位宽
 * @return 转换后的浮点数
 */
fp32 uint_to_fp32(int x_int, fp32 x_min, fp32 x_max, int bits) {
    fp32 span = x_max - x_min;
    fp32 offset = x_min;
    return ((fp32)x_int) * span / ((fp32)((1 << bits) - 1)) + offset;
}

/**
 * @brief  DM电机MIT模式控制
 * @note   MIT控制模式综合了位置、速度和扭矩控制
 *         控制公式: τ = Kp*(pos_des - pos) + Kd*(vel_des - vel) + τ_ff
 * @param  hcan:  CAN句柄指针
 * @param  id:    电机CAN ID
 * @param  _pos:  目标位置 (rad)
 * @param  _vel:  目标速度 (rad/s)
 * @param  _KP:   位置环比例系数 (0~500)
 * @param  _KD:   位置环微分系数 (0~5)
 * @param  _torq: 前馈扭矩 (N·m)
 * @return None
 */
void DM_MIT_Ctrl_Motor(CAN_HandleTypeDef *hcan, uint16_t id, fp32 _pos, fp32 _vel, fp32 _KP, fp32 _KD, fp32 _torq) {
    static CAN_TxHeaderTypeDef Tx_Header;   /* CAN发送帧头 */
    uint16_t pos_tmp, vel_tmp, torq_tmp, kp_tmp, kd_tmp;

    /* 将浮点参数转换为CAN数据帧格式 */
    pos_tmp  = fp32_to_uint(_pos,  P_MIN,  P_MAX,  16);
    vel_tmp  = fp32_to_uint(_vel,  V_MIN,  V_MAX,  12);
    torq_tmp = fp32_to_uint(_torq, T_MIN,  T_MAX,  12);
    kp_tmp   = fp32_to_uint(_KP,   KP_MIN, KP_MAX, 16);
    kd_tmp   = fp32_to_uint(_KD,   KD_MIN, KD_MAX, 16);

    /* 配置CAN帧头 */
    Tx_Header.StdId = id;                   /* 标准帧ID */
    Tx_Header.IDE   = CAN_ID_STD;           /* 标准帧模式 */
    Tx_Header.RTR   = CAN_RTR_DATA;         /* 数据帧 */
    Tx_Header.DLC   = 0x08;                 /* 数据长度8字节 */

    /* 按MIT协议格式填充数据帧 */
    can_1.Tx_Data[0] = (pos_tmp >> 8);                              /* 位置高位 */
    can_1.Tx_Data[1] = pos_tmp;                                     /* 位置低位 */
    can_1.Tx_Data[2] = (vel_tmp >> 4);                              /* 速度高位 */
    can_1.Tx_Data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);      /* 速度低4位 + Kp高4位 */
    can_1.Tx_Data[4] = kp_tmp;                                      /* Kp低位 */
    can_1.Tx_Data[5] = (kd_tmp >> 4);                               /* Kd高位 */
    can_1.Tx_Data[6] = ((kd_tmp & 0xF) << 4) | (torq_tmp >> 8);     /* Kd低4位 + 扭矩高4位 */
    can_1.Tx_Data[7] = torq_tmp;                                    /* 扭矩低位 */

    /* 尝试使用不同的邮箱发送数据 */
    if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, can_1.Tx_Data, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) {
        if(HAL_CAN_AddTxMessage(hcan, &Tx_Header, can_1.Tx_Data, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK) {
            HAL_CAN_AddTxMessage(hcan, &Tx_Header, can_1.Tx_Data, (uint32_t *)CAN_TX_MAILBOX2);
        }
    }
}

int status;  /**< DM电机状态标志 */

/**
 * @brief  解码DM电机CAN反馈数据
 * @note   从8字节CAN数据中解析出电机位置、速度、扭矩信息
 *         并对速度进行一阶滤波处理
 * @param  motor:  DM电机数据结构体指针
 * @param  hcan:   CAN通道选择
 * @param  can_id: CAN帧ID
 * @param  data:   CAN接收数据缓冲区指针 (8字节)
 * @return None
 */
void DM_Motor_Decode(Yaw_t *motor, CAN_TYPE hcan, uint32_t can_id, uint8_t *data) {
    if (hcan == CAN_1 || hcan == CAN_2) {
        if (DM_YAW_MOTOR_MASTER_ID == can_id) {
            /* 检查电机状态，若未使能则发送使能指令 */
            status = data[0] & 0xF0;
            if (status == 0) {
                DM_Send_CMD(hcan, DM_YAW_MOTOR_CAN_ID, DM_Enable_CMD);
            }

            /* 解析位置、速度、扭矩原始数据 */
            yaw.p_int = (data[1] << 8) | data[2];              /* 16位位置数据 */
            yaw.v_int = (data[3] << 4) | (data[4] >> 4);       /* 12位速度数据 */
            yaw.t_int = ((data[4] & 0xF) << 8) | data[5];      /* 12位扭矩数据 */

            /* 将原始数据转换为物理量 */
            yaw.position = uint_to_fp32(yaw.p_int, P_MIN, P_MAX, 16);
            yaw.velocity = uint_to_fp32(yaw.v_int, V_MIN, V_MAX, 12);
            yaw.torque   = uint_to_fp32(yaw.t_int, T_MIN, T_MAX, 12);

            if(!yaw_pos_unwrap_inited) {
                yaw_pos_unwrapped = yaw.position;
                yaw_pos_last_raw = yaw.position;
                yaw_pos_filter.out = yaw.position;
                yaw_pos_unwrap_inited = 1;
            } else {
                fp32 delta = yaw.position - yaw_pos_last_raw;

                if(delta > ECD180) {
                    delta -= ECD360;
                } else if(delta < -ECD180) {
                    delta += ECD360;
                }

                yaw_pos_unwrapped += delta;
                yaw_pos_last_raw = yaw.position;
            }

            first_order_filter_cali(&yaw_pos_filter, yaw_pos_unwrapped);

            /* 更新设备在线检测 */
            Detect_Handle(DETECT_YAW);
        }
    }
}
