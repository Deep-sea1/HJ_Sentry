//
// Created by Pazfic on 2025/4/16.
//

#include "walt_meter.h"

/**
 * @brief 初始化功率计
 * @param _hWaltMeter
 */
void waltMeter_Initialise(WaltMeter_Handle _hWaltMeter) {
    _hWaltMeter->energy = 0;
}

/**
 * @brief 功率计反馈数据包解码
 * @param _hWaltMeter
 * @param _data
 */
void waltMeter_Decode(WaltMeter_Handle _hWaltMeter, const uint8_t* _data) {
    uint16_t voltage_raw = (_data[1] << 8) | _data[0];
    _hWaltMeter->volt = (float)voltage_raw / 100.0f;

    int16_t current_raw = (int16_t)((_data[3] << 8) | _data[2]);
    _hWaltMeter->current = (float)current_raw / 100.0f;

    fp32 prevPower = _hWaltMeter->power;
    _hWaltMeter->power = _hWaltMeter->volt * _hWaltMeter->current;
    // 梯形积分，假设采样频率理想为1000Hz，实测梯积的积分速度慢于反馈的积分速度，但是是溪地嘛...我更相信梯积一些
    _hWaltMeter->energy += ((prevPower + _hWaltMeter->power) / 2.0f) * 0.001f;
}
