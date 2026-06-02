#ifndef POWER_METER_H
#define POWER_METER_H

#include "struct_typedef.h"
#include "bsp_can.h"

/* 临时功率计 CAN1 开关，使用时取消下面这一行注释即可 */
// #define POWER_METER_CAN1_ENABLE

#define RESET_ENERGY_CMD       0x01U

#define RX_FRAME_START_BYTE    0xAAU
#define RX_FRAME_END_BYTE      0xFFU
#define RX_FRAME_TOTAL_SIZE    18U
#define RX_BUFFER_SIZE         64U

#pragma pack(push, 1)
typedef struct {
    uint8_t header;
    float voltage;
    float current;
    float power;
    float energy;
    uint8_t footer;
} rx_PowerLimit_t;
#pragma pack(pop)

typedef enum
{
    POWERMETER_RX_ID = 0x306U,
    POWERMETER_TX_ID = 0x307U,
} POWERMETER_CANID;

typedef struct
{
    float voltage;
    float current;
    float power;
    float energy;
    uint32_t update_time_ms;
} Power_Data;

extern Power_Data powerData;
extern rx_PowerLimit_t rx_PowerLimit;
extern uint8_t usart1_Power[RX_BUFFER_SIZE];
extern volatile bool_t rx_power_valid;
extern volatile bool_t power_meter_rx_valid;

void unpack_power_data(const uint8_t *power_data);
void PowerMeter_CanDecode(CAN_TYPE can, uint32_t can_id, const uint8_t *power_data);
uint8_t PowerMeter_ResetEnergy(void);
uint8_t reset_energy(void);
bool_t PowerMeter_IsOnline(uint32_t timeout_ms);
bool_t PowerLimit_read_data(uint8_t *buffer, uint16_t len);

#endif // POWER_METER_H
