#include "power_meter.h"

#include <string.h>

#include "can.h"

Power_Data powerData = {0};
uint8_t usart1_Power[RX_BUFFER_SIZE] = {0};
rx_PowerLimit_t rx_PowerLimit = {0};
volatile bool_t rx_power_valid = 0;
volatile bool_t power_meter_rx_valid = 0;

static uint32_t power_meter_last_update_ms = 0;

void unpack_power_data(const uint8_t *power_data)
{
    if(power_data == NULL) {
        return;
    }

    powerData.voltage = (float)((power_data[0] << 8) | power_data[1]) / 100.0f;
    powerData.current = (float)((power_data[2] << 8) | power_data[3]) / 100.0f;
    powerData.power = (float)((power_data[4] << 8) | power_data[5]) / 10.0f;
    powerData.energy = (float)((power_data[6] << 8) | power_data[7]);
    powerData.update_time_ms = HAL_GetTick();

    power_meter_last_update_ms = powerData.update_time_ms;
    power_meter_rx_valid = 1;
}

void PowerMeter_CanDecode(CAN_TYPE can, uint32_t can_id, const uint8_t *power_data)
{
    if(can != CAN_1 || can_id != POWERMETER_RX_ID || power_data == NULL) {
        return;
    }

    unpack_power_data(power_data);
}

uint8_t PowerMeter_ResetEnergy(void)
{
    CAN_TxHeaderTypeDef tx_header;
    uint8_t tx_data[8] = {0};

    tx_header.StdId = POWERMETER_TX_ID;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 1;
    tx_data[0] = RESET_ENERGY_CMD;

    if(HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, (uint32_t *)CAN_TX_MAILBOX0) == HAL_OK) {
        return 0;
    }

    if(HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, (uint32_t *)CAN_TX_MAILBOX1) == HAL_OK) {
        return 0;
    }

    if(HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, (uint32_t *)CAN_TX_MAILBOX2) == HAL_OK) {
        return 0;
    }

    return 1;
}

uint8_t reset_energy(void)
{
    return PowerMeter_ResetEnergy();
}

bool_t PowerMeter_IsOnline(uint32_t timeout_ms)
{
    if(power_meter_rx_valid == 0U) {
        return 0;
    }

    if((HAL_GetTick() - power_meter_last_update_ms) > timeout_ms) {
        return 0;
    }

    return 1;
}

bool_t PowerLimit_read_data(uint8_t *buffer, uint16_t len)
{
    bool_t found = 0;
    uint16_t i = 0;

    if(buffer == NULL || len < RX_FRAME_TOTAL_SIZE) {
        return 0;
    }

    while(i <= (uint16_t)(len - RX_FRAME_TOTAL_SIZE)) {
        if(buffer[i] == RX_FRAME_START_BYTE &&
           buffer[i + RX_FRAME_TOTAL_SIZE - 1U] == RX_FRAME_END_BYTE) {
            memcpy(&rx_PowerLimit, &buffer[i], sizeof(rx_PowerLimit_t));
            rx_power_valid = 1;
            found = 1;
            i += RX_FRAME_TOTAL_SIZE;
        } else {
            i++;
        }
    }

    return found;
}
