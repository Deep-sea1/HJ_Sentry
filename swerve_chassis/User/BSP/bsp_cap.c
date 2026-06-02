/*
//
// Created by Gularx on 26-2-26.
// Modified for DH Sentry chassis integration.
//

/*============================ 头文件包含 ============================#1#
#include "bsp_cap.h"
#include "bsp_can.h"
#include "detect_task.h"

/*============================ 变量定义 ============================#1#
Cap_FeedbackFrame_t cap_feedback;
static uint8_t cap_boost_ready = 1;    // 上电默认允许提升，后续由滞回状态机维护

/*============================ 函数实现 ============================#1#

/**
 * @brief  发送电容控制帧
 * @param  power_limit  功率限制值 (W)
 * @param  state        使能状态: 0x00 = 失能, 0x01 = 使能
 * @retval HAL_OK / HAL_ERROR / HAL_TIMEOUT
 #1#
HAL_StatusTypeDef Cap_Can_Control(fp32 power_limit, uint8_t state)
{
    Cap_ControlFrame_t control_frame;
    CAN_TxHeaderTypeDef tx_message;
    tx_message.StdId = CAP_CONTROL_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;

    control_frame.bits.enable = state;
    control_frame.bits.power_set = (uint8_t)power_limit;

    uint32_t tx_mailbox;
    uint32_t start_tick = HAL_GetTick();
    const uint32_t timeout_ms = 10;

    /* 等待空闲邮箱，超时返回 #1#
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        if ((HAL_GetTick() - start_tick) > timeout_ms) {
            return HAL_TIMEOUT;
        }
        osDelay(1);
    }

    return HAL_CAN_AddTxMessage(&hcan1, &tx_message, control_frame.data, &tx_mailbox);
}

/**
 * @brief  电容 CAN 消息解码
 * @param  can   接收到消息的 CAN 接口
 * @param  ID    CAN 帧 ID
 * @param  data  CAN 帧数据指针
 #1#
void Cap_Message_Decode(CAN_TYPE can, uint16_t ID, uint8_t *data)
{
    if (ID == CAP_FEEDBACK_ID) {
        for (int i = 0; i < 6; i++) {
            cap_feedback.data[i] = data[i];
        }
        Detect_Handle(DETECT_CAP);
    }
}

/**
 * @brief  查询超电是否允许提升功率 (滞回状态机)
 * @retval 1 = 允许, 0 = 禁止
 * @note   电压低于 CAP_VOLT_LOW 禁止，回升到 CAP_VOLT_RECOVER 恢复，避免震荡
 #1#
uint8_t Cap_Is_Boost_Ready(void)
{
    fp32 volt = (fp32)cap_feedback.values.voltage / 100.0f;

    if (cap_boost_ready && volt < CAP_VOLT_LOW) {
        cap_boost_ready = 0;
    } else if (!cap_boost_ready && volt > CAP_VOLT_RECOVER) {
        cap_boost_ready = 1;
    }
    return cap_boost_ready;
}
*/
