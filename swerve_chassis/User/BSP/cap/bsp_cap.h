/*
//
// Created by Gularx on 26-2-26.
// Modified for DH Sentry chassis integration.
//

#ifndef BSP_CAP_H
#define BSP_CAP_H

/*============================ 头文件包含 ============================#1#
#include "bsp_can.h"

/*============================ 宏定义 ============================#1#
#define CAP_CONTROL_ID    0x01    // 控制帧 CAN ID (主控TX，超电RX)
#define CAP_FEEDBACK_ID   0x02    // 反馈帧 CAN ID (超电TX，主控RX)，100Hz

#define CAP_BOOST_EXTRA_W       40      // 超电有电时额外给电机的功率 (W)
#define CAP_VOLT_LOW            12.0f   // 放电截止电压 (V)，低于此值停止调度
#define CAP_VOLT_RECOVER        22.0f   // 恢复电压 (V)，高于此值重新允许调度

/*============================ 结构体定义 ============================#1#

/**
 * @brief 控制帧 (主控 → 超电)
 * @note  ID: 0x01，标准数据帧，DLC = 8
 #1#
typedef struct {
    union {
        uint8_t data[8];
        struct {
            uint8_t enable    : 8;   // 0x00 = 失能, 0x01 = 使能
            uint8_t power_set : 8;   // 功率设定值 (W)
        } bits;
    };
} Cap_ControlFrame_t;

/**
 * @brief 反馈帧 (超电 → 主控)
 * @note  ID: 0x02，标准数据帧，DLC = 6，发送频率 100Hz
 #1#
typedef struct {
    union {
        uint8_t data[6];
        struct {
            uint16_t power_set;      // 功率设定值 (×100)
            uint16_t current_power;  // 当前功率值 (×100)
            uint16_t voltage;        // 电容组电压值 (×100)
        } values;
    };
} Cap_FeedbackFrame_t;

/*============================ 外部变量声明 ============================#1#
extern Cap_FeedbackFrame_t cap_feedback;

/*============================ 函数声明 ============================#1#

/**
 * @brief  发送电容控制帧
 * @param  power_limit  功率限制值 (W)
 * @param  state        使能状态: 0x00 = 失能, 0x01 = 使能
 * @retval HAL_OK / HAL_ERROR / HAL_TIMEOUT
 #1#
extern HAL_StatusTypeDef Cap_Can_Control(fp32 power_limit, uint8_t state);

/**
 * @brief  电容 CAN 消息解码
 * @param  can   接收到消息的 CAN 接口
 * @param  ID    CAN 帧 ID
 * @param  data  CAN 帧数据指针
 #1#
extern void Cap_Message_Decode(CAN_TYPE can, uint16_t ID, uint8_t *data);

/**
 * @brief  查询超电是否允许提升功率 (滞回状态机)
 * @retval 1 = 允许, 0 = 禁止 (电压过低)
 * @note   电压低于 CAP_VOLT_LOW 禁止，回升到 CAP_VOLT_RECOVER 恢复
 #1#
extern uint8_t Cap_Is_Boost_Ready(void);

#endif //BSP_CAP_H
*/
