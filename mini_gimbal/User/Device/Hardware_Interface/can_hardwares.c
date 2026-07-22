/*******************************************************************************
 *  @file    can_hardwares.c
 *  @brief   CAN纭欢鎺ュ彛婧愭枃浠?
 ******************************************************************************/

#include "can_hardwares.h"
#include "main.h"
#include "FreeRTOS.h"
#include "bsp_can.h"
#include "string.h"
#include "launcher.h"
#include "can_common.h"
#include "ins.h"
#include "mini_gimbal.h"
#include "external_imu.h"
#include "detect.h"

/*============================ 澶栭儴鍙橀噺 ============================*/
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern launcher_t launcher;

/*============================ 鍙橀噺瀹氫箟 ============================*/
CANCommInstance *register_can_comm[MAX_CAN_COMM_COUNT] = {NULL};
static uint8_t idx = 0;

/*******************************************************************************
 *  @brief  娉ㄥ唽CAN閫氫俊瀹炰緥
 *  @param  ins  CAN閫氫俊瀹炰緥鎸囬拡
 ******************************************************************************/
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

/*******************************************************************************
 *  @brief  CAN杩囨护鍣ㄥ垵濮嬪寲
 ******************************************************************************/
void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;

    /* CAN1杩囨护鍣ㄩ厤缃?*/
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
        | CAN_IT_ERROR | CAN_IT_BUSOFF
        | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);

    /* CAN2杩囨护鍣ㄩ厤缃?*/
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO1;
    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING
        | CAN_IT_ERROR | CAN_IT_BUSOFF
        | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);

    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    HAL_NVIC_SetPriority(CAN2_SCE_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_SCE_IRQn);
}

/*******************************************************************************
 *  @brief  CAN1 FIFO0鎺ユ敹鍥炶皟
 *  @param  hcan  CAN鍙ユ焺
 ******************************************************************************/
static CAN_MSG can_msg1;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &can_msg1.rx_header, can_msg1.rx_date);

    if(hcan == &hcan1)
    {
        /* 瑙ｇ爜灏忎簯鍙扮數鏈哄拰鍙戝皠鏈烘瀯鐢垫満鏁版嵁 */
        Mini_Gimbal_Motor_Decode(&minigimbal.yaw, &minigimbal.motor_pitch,
                                  CAN_1, can_msg1.rx_header.StdId, can_msg1.rx_date);
        Launcher_Motor_Decode(launcher.motor_launcher, CAN_1,
                              can_msg1.rx_header.StdId, can_msg1.rx_date);
    }
    else if(hcan == &hcan2)
    {
    }
}

/*******************************************************************************
 *  @brief  CAN2 FIFO1鎺ユ敹鍥炶皟
 *  @param  hcan  CAN鍙ユ焺
 ******************************************************************************/
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    /* 澶勭悊FIFO涓墍鏈夊緟澶勭悊娑堟伅 */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1))
    {
        CAN_MSG can_msg;
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &can_msg.rx_header, can_msg.rx_date);

        if (hcan == &hcan2)
        {
            /* 外置 IMU CAN 链路 */
            if (can_msg.rx_header.IDE == CAN_ID_STD &&
                can_msg.rx_header.RTR == CAN_RTR_DATA &&
                (can_msg.rx_header.StdId == IMU_CAN_ID ||
                 can_msg.rx_header.StdId == INS_Q_CAN_ID ||
                 can_msg.rx_header.StdId == INS_GYRO_CAN_ID))
            {
                External_IMU_ReceiveCanFrame(
                    can_msg.rx_header.StdId,
                    can_msg.rx_date,
                    can_msg.rx_header.DLC);
                if (External_IMU_IsReady())
                {
                    detect_handle(DETECT_EXTERNAL_IMU);
                }
                continue;
            }

            /* 瑙ｇ爜鎽╂摝杞數鏈哄弽棣堬紙0x201, 0x202锛?*/
            Launcher_Motor_Decode(launcher.motor_launcher, CAN_2,
                                  can_msg.rx_header.StdId, can_msg.rx_date);

            /* 閬嶅巻宸叉敞鍐岀殑CAN閫氫俊瀹炰緥 */
            for(size_t i = 0; i < idx; i++)
            {
                if(register_can_comm[i]->rx_id == can_msg.rx_header.StdId)
                {
                    register_can_comm[i]->rx_len = can_msg.rx_header.DLC;
                    memcpy(register_can_comm[i]->rx_buff, can_msg.rx_date, can_msg.rx_header.DLC);
                    CANCommRxCallback(register_can_comm[i]);
                }
            }
        }
    }
}