//
// Created by Pazfic on 2024/11/26.
//

#include "moving_average_filter.h"

void MAFilter_Init(MAFilter_t *filter, uint8_t width) {

    if(width > MA_FILTER_MAX_WIDTH)
        filter->width = MA_FILTER_MAX_WIDTH;
    else
        filter->width = width;

    filter->idx = 0;
    filter->sum = 0;
    filter->output = 0;
}

void MAFilter_Update(MAFilter_t *filter, fp32 input) {
    filter->sum -= filter->buffer[filter->idx];
    filter->sum += input;

    filter->buffer[filter->idx++] = input;

    filter->output = (filter->sum) / ((fp32)filter->width);

    if(filter->idx >= filter->width) filter->idx = 0;
}

void MAFilter_Reset(MAFilter_t *filter) {
    for(uint8_t i = 0; i < filter->width; ++i)
        filter->buffer[i] = 0.0f;
    filter->idx = 0;
    filter->sum = 0.0f;
    filter->output = 0.0f;
}
