//
// Created by Pazfic on 2024/11/22.
//

#include "low_pass_filter.h"

void LPFilter1_Init(LPFilter1_t *filter, fp32 frame_period, fp32 alpha) {
    filter->alpha = alpha;
    filter->frame_period = frame_period;
    filter->input = 0.0f;
    filter->output = 0.0f;
}

void LPFilter1_Update(LPFilter1_t *filter, fp32 input) {
    // 选择直接赋值以减少调用所需运算量
    fp32 a = filter->alpha;
    fp32 fp = filter->frame_period;
    fp32 x = input;
    fp32 y_n = filter->output;

    filter->output = (a / (a + fp)) * y_n + (fp / (a + fp)) * x;
}

void LPFilter1_Reset(LPFilter1_t *filter) {
    filter->input = 0.0f;
    filter->output = 0.0f;
}

#ifdef Classic_One_Order_LowPass_Filter

    void C_LPFilter1_Init(C_LPFilter1_t *filter, fp32 alpha) {
        filter->alpha = alpha;
    }

    void C_LPFilter1_Accurate_Init(C_LPFilter1_t *filter, fp32 fc, fp32 Ts) {
        filter->input = 0.0f;
        filter->output = 0.0f;
        filter->alpha = 2 * PI * fc * Ts / ( 2 * PI * fc * Ts + 1);
    }

    void C_LPFilter1_Update(C_LPFilter1_t *filter, fp32 input) {
        filter->input = input;
        fp32 a = filter->alpha;
        filter->output = a * filter->input + (1.0f - a) * filter->output;
    }

    void C_LPFilter1_Reset(C_LPFilter1_t *filter) {
        filter->input = 0.0f;
        filter->output = 0.0f;
    }

#endif

#ifdef Direct_Form_II_IIR_Filter

    void IIR_LPFilter2_Init(IIR_LPFilter2_t *filter, fp32 sfreq, fp32 cfreq) {
        fp32 fr = 0.0f, ohm = 0.0f, c = 0.0f;

        filter->input = 0.0f;
        filter->output = 0.0f;
        filter->delay_element[0] = 0.0f;
        filter->delay_element[1] = 0.0f;

        fr = sfreq / cfreq;
        ohm = tanf(PI / fr);
        c = 1.0f + 2.0f * cosf(PI / 4.0f) * ohm + ohm * ohm;

        filter->sample_frequency = sfreq;
        filter->cutoff_frequency = cfreq;

        if(filter->cutoff_frequency > 0.0f) {
            filter->beta[0] = ohm * ohm / c;
            filter->beta[1] = 2.0f * filter->beta[0];
            filter->beta[2] = filter->beta[0];
            filter->alpha[0] = 2.0f * (ohm * ohm - 1.0f) / c;
            filter->alpha[1] = (1.0f - 2.0f * cosf(PI / 4.0f) * ohm + ohm * ohm) / c;
        }
    }

    void IIR_LPFilter2_Update(IIR_LPFilter2_t *filter, fp32 input) {
        fp32 delay_element = 0.0f, output = 0.0f;
        filter->input = input;
        // 检查截止频率是否正确(频率设置为负值就相当过分了，建议打回去重修高中物理)
        if(filter->cutoff_frequency <= 0.0f) {
            filter->output = input;
        } else {
            // 更新延迟元素
            delay_element = input - filter->delay_element[0] * filter->alpha[0] - filter->delay_element[1] * filter->alpha[1];

            // 防止出现延迟元素出现无穷大或无效数值
            if(isnan(delay_element) || isinf(delay_element)) {
                delay_element = input;
            }

            // 计算滤波输出
            output = delay_element * filter->beta[0] +
                     filter->delay_element[0] * filter->beta[1] +
                     filter->delay_element[1] * filter->beta[2];

            // 迭代延迟元素
            filter->delay_element[1] = filter->delay_element[0];
            filter->delay_element[0] = delay_element;

            // 更新滤波输出
            filter->output = output;
        }
    }

    void IIR_LPFilter2_Reset(IIR_LPFilter2_t *filter) {
        filter->input = 0.0f;
        filter->output = 0.0f;
        filter->delay_element[0] = 0.0f;
        filter->delay_element[1] = 0.0f;
    }

#endif




