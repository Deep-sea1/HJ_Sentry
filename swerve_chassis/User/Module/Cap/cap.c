#include "cap.h"
#include "cmsis_os.h"
#include "detect.h"
#include "chassis_task.h"

/* ================================ 内部全貌声明 ============================ */
static HAL_StatusTypeDef cap_can_control(float power_limit, uint8_t state);
void cap_init(void);
void cap_update(void);
void Cap_Data_Get(uint32_t can_id, const uint8_t *rx_data);
fp32 cap_Get_Boosting_Power(fp32 _upper, fp32 _mid, fp32 _lower);

/* ================================ 变量定义 ================================ */
extern Chassis_t chassis;

Supercap_FeedbackFrame_t feedback_frame;
uint8_t cap_level = 0;
static uint32_t error_count = 0;
static HAL_StatusTypeDef ret;

/** @brief 发送电容控制帧 */
static HAL_StatusTypeDef cap_can_control(float power_limit, uint8_t state)
{
    Supercap_ControlFrame_t control_frame;
    CAN_TxHeaderTypeDef tx_message;
    uint32_t tx_mailbox;
    uint32_t start_tick;
    const uint32_t timeout_ms = 10;

    tx_message.StdId = CAP_CONTROL;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;

    control_frame.bits.enable = (state == ENABLE) ? 0x01 : 0x00;
    control_frame.bits.power_set = power_limit;

    start_tick = HAL_GetTick();
    while(HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        if((HAL_GetTick() - start_tick) > timeout_ms) {
            return HAL_TIMEOUT;
        }
        osDelay(1);
    }

    return HAL_CAN_AddTxMessage(&hcan1, &tx_message, control_frame.data, &tx_mailbox);
}

/** @brief 初始化超级电容反馈缓存 */
void cap_init(void)
{
    feedback_frame.power_set = 0;
    feedback_frame.current_power = 0;
    feedback_frame.voltage = 0;
}

/** @brief 超级电容单周期控制更新 */
void cap_update(void)
{
    ret = cap_can_control(chassis.cmd_data.chassis_power_limit - 5, ENABLE);

    if(ret != HAL_OK) {
        error_count++;
    }
}

/** @brief 解析超级电容反馈帧并喂狗 */
void Cap_Data_Get(uint32_t can_id, const uint8_t *rx_data)
{
    if(can_id == CAP_FEEDBACK) {
        feedback_frame.power_set = (rx_data[0] << 8) | rx_data[1];
        feedback_frame.current_power = (rx_data[2] << 8) | rx_data[3];
        feedback_frame.voltage = (rx_data[4] << 8) | rx_data[5];
        detect_handle(DETECT_CAP);
    }
}

/** @brief 根据电容电压计算可提升功率 */
fp32 cap_Get_Boosting_Power(fp32 _upper, fp32 _mid, fp32 _lower)
{
    fp32 boost_Power = 0.0f;
    fp32 Volt = (fp32)feedback_frame.voltage * 1.0f / 100.0f;

    (void)_upper;

    if(Volt >= _mid) {
        boost_Power = 10.0f * 3.0f;
        cap_level = HIGH;
    } else if(Volt < _mid && Volt >= _lower) {
        boost_Power = 5.0f;
        cap_level = MID;
    } else {
        boost_Power = 0;
    }

    return boost_Power;
}
