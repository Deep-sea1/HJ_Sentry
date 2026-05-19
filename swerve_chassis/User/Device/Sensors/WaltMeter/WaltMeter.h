//
// Created by Pazfic on 2025/4/16.
//

#ifndef WALTMETER_H
#define WALTMETER_H

#include "Struct_Typedef.h"

typedef struct WaltMeterFbkDataDefinition {
    fp32 current;    // 电流
    fp32 volt;       // 电压
    fp32 power;      // 功率
    fp32 energy;     // 已消耗能量
}WaltMeter_t;

typedef struct WaltMeterFbkDataDefinition* WaltMeter_Handle;

/**
 * @brief 初始化功率计
 * @param _hWaltMeter
 */
void waltMeter_Initialise(WaltMeter_Handle _hWaltMeter);

/**
 * @brief 功率计反馈数据包解码
 * @param _hWaltMeter
 * @param _data
 */
void waltMeter_Decode(WaltMeter_Handle _hWaltMeter, const uint8_t* _data);


#endif
