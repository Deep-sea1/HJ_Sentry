//
// Created by nobody_knows on 23-3-13.
//

#include "can_hardwares.h"
#include "main.h"
#include "FreeRTOS.h" //FreeRTOS.h must code before queue.h!!!!!!!!
#include "queue.h"
#include "bsp_can.h"
#include "string.h"
#include "yaw_task.h"
#include  "dm_motor.h"
#include "chassis_task.h"
#include "cap_task.h"
#include "can_common.h"
#include "walt_meter.h"
#include "power_meter.h"


extern Yaw_t yaw;
WaltMeter_t WaltMeter;
static uint8_t idx = 0;

CANCommInstance *register_can_comm[MAX_CAN_COMM_COUNT]={NULL};

void register_can_comm_instance(CANCommInstance *ins)
{
    for (int i = 0; i < MAX_CAN_COMM_COUNT; i++)
    {
        if (register_can_comm[i] == NULL)
        {
            register_can_comm[i] = ins;
            idx++;
            break;
        }
    }
}

void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);

    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING
    | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);

    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO1;
    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING
    | CAN_IT_ERROR | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);

    /* 使能 CAN SCE(状态变化错误) 中断，不加这个 NVIC 不会响应 CAN 错误 */
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    HAL_NVIC_SetPriority(CAN2_SCE_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_SCE_IRQn);
}

static CAN_MSG tmp_msg;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_MSG can_msg;
    HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&can_msg.rx_header,can_msg.rx_date);
    tmp_msg = can_msg;
    if(hcan == &hcan1)
    {
        STR_Motor_Can_Decode(chassis.steer,CAN_1,can_msg.rx_header.StdId,can_msg.rx_date);
        TRA_Motor_Can_Decode(chassis.track,CAN_1,can_msg.rx_header.StdId,can_msg.rx_date);
        Cap_Data_Get(can_msg.rx_header.StdId, can_msg.rx_date);
    }
}


void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t frame_budget = 2; // 每次中断最多处理2帧，避免ISR占用过长

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1) && frame_budget--)
    {
        CAN_MSG can_msg;
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &can_msg.rx_header, can_msg.rx_date);

        if (hcan == &hcan2)
        {
            DM_Motor_Decode(&yaw, CAN_2, can_msg.rx_header.StdId, can_msg.rx_date);
            STR_Motor_Can_Decode(chassis.steer, CAN_2, can_msg.rx_header.StdId, can_msg.rx_date);
            TRA_Motor_Can_Decode(chassis.track, CAN_2, can_msg.rx_header.StdId, can_msg.rx_date);

            for(size_t i = 0; i < idx; i++)
            {
                if(register_can_comm[i]->rx_id == can_msg.rx_header.StdId)
                {
                    register_can_comm[i]->rx_len = can_msg.rx_header.DLC;                        // 保存接收到的数据长度
                    memcpy(register_can_comm[i]->rx_buff,can_msg.rx_date,can_msg.rx_header.DLC); // 消息拷贝到对应实例的缓存中
                    CANCommRxCallback(register_can_comm[i]);                                     // 触发回调进行数据解析和处理
                }
            }
        }
    }
}
