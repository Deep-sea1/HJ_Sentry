/**
 * @file Moving_Average_Filter.h
 * @note 参考RoboPilot的平滑滤波器实现
 */

#ifndef MOVING_AVERAGE_FILTER_H
#define MOVING_AVERAGE_FILTER_H

#include "struct_typedef.h"

#define MA_FILTER_MAX_WIDTH 100   // 滑动窗口最大宽度

// 滑动滤波结构定义，能够有效平滑输入数据
typedef struct moving_average_filter {

    fp32 buffer[MA_FILTER_MAX_WIDTH];       // 滑动滤波缓冲区
    uint8_t width;                          // 滑动窗口宽度
    uint8_t idx;                            // 当前缓冲区索引
    fp32 sum;                               // 缓冲区中数据和
    fp32 output;                            // 滑动滤波器输出

}MAFilter_t;

/**
 * @brief      初始化滑动滤波器
 * @param[in]  filter  滑动滤波器结构体
 * @param[in]  width   滑动窗口宽度[0~100]
 */
void MAFilter_Init(MAFilter_t *filter, uint8_t width);

/**
 * @brief      更新滑动滤波器输出
 * @param[in]  filter          滑动滤波器结构体
 * @param[in]  input           输入数据
 * @param[out] output          滑动滤波器输出
 * @retval     none
 */
void MAFilter_Update(MAFilter_t *filter, fp32 input);

/**
 * @brief      重置滑动滤波器
 * @param[in]  filter  滑动滤波器结构体
 * @retval     none
 */
void MAFilter_Reset(MAFilter_t *filter);

#endif //MOVING_AVERAGE_FILTER_H
