//
// Created by Pazfic on 2024/11/12.
//

#include "ols.h"
#include "string.h"
#include "math.h"

/**
  * @brief      最小二乘法初始化
  * @param[in]  OLS      最小二乘法结构体
  * @param[in]  n        样本个数
  */
void OLS_Init(OLS_t *OLS, uint16_t n) {
    OLS->Order = n;
    OLS->Count = 0;
    OLS->x = (fp32 *)pvPortMalloc(sizeof(fp32) * n);
    OLS->y = (fp32 *)pvPortMalloc(sizeof(fp32) * n);
    OLS->k = 0;
    OLS->b = 0;
    memset((void *)OLS->x, 0, sizeof(fp32) * n);
    memset((void *)OLS->y, 0, sizeof(fp32) * n);
    memset((void *)OLS->t, 0, sizeof(fp32) * 4);
}


/**
  * @brief      最小二乘法拟合
  * @param[in]  OLS      最小二乘法结构体
  * @param[in]  delta_x  信号新样本距上一个样本时间间隔
  * @param[in]  y        信号值
  */
void OLS_Update(OLS_t *OLS, fp32 delta_x, fp32 y) {
    static fp32 tmp = 0;
    tmp = OLS->x[1];
    for(uint16_t i = 0; i < OLS->Order; ++i) {
        OLS->x[i] = OLS->x[i + 1] - tmp;
        OLS->y[i] = OLS->y[i + 1];
    }
    OLS->x[OLS->Order - 1] = OLS->x[OLS->Order - 2] + delta_x;
    OLS->y[OLS->Order - 1] = y;

    if(OLS->Count < OLS->Order) {
        ++OLS->Count;
    }
    memset((void *)OLS->t, 0, sizeof(fp32) * 4);
    for(uint16_t i = OLS->Order - OLS->Count; i < OLS->Count; ++i) {
        OLS->t[0] += OLS->x[i] * OLS->x[i];
        OLS->t[1] += OLS->x[i];
        OLS->t[2] += OLS->x[i] * OLS->y[i];
        OLS->t[3] += OLS->y[i];
    }

    OLS->k = (OLS->t[2] * OLS->Order - OLS->t[1] * OLS->t[3]) / (OLS->t[0] * OLS->Order - OLS->t[1] * OLS->t[1]);
    OLS->b = (OLS->t[0] * OLS->t[3] - OLS->t[1] * OLS->t[2]) / (OLS->t[0] * OLS->t[0] - OLS->t[1] * OLS->t[1]);

    OLS->StdDeviation = 0;
    for(uint16_t i = OLS->Order - OLS->Count; i < OLS->Count; ++i) {
        OLS->StdDeviation += fabsf(OLS->k * OLS->x[i] + OLS->b - OLS->y[i]);
    }
    OLS->StdDeviation /= OLS->Order;
}

/**
  * @brief          最小二乘法提取信号微分
  * @param[in]      OLS      最小二乘法结构体
  * @param[in]      delta_x  信号新样本距上一个样本时间间隔
  * @param[in]      delta_y  信号值
  * @retval         返回斜率k
  */
float OLS_Derivative(OLS_t *OLS, fp32 delta_x, fp32 delta_y)
{
    static float temp = 0;
    temp = OLS->x[1];
    for (uint16_t i = 0; i < OLS->Order - 1; ++i)
    {
        OLS->x[i] = OLS->x[i + 1] - temp;
        OLS->y[i] = OLS->y[i + 1];
    }
    OLS->x[OLS->Order - 1] = OLS->x[OLS->Order - 2] + delta_x;
    OLS->y[OLS->Order - 1] = delta_y;

    if (OLS->Count < OLS->Order)
    {
        OLS->Count++;
    }

    memset((void *)OLS->t, 0, sizeof(float) * 4);
    for (uint16_t i = OLS->Order - OLS->Count; i < OLS->Order; ++i)
    {
        OLS->t[0] += OLS->x[i] * OLS->x[i];
        OLS->t[1] += OLS->x[i];
        OLS->t[2] += OLS->x[i] * OLS->y[i];
        OLS->t[3] += OLS->y[i];
    }

    OLS->k = (OLS->t[2] * OLS->Order - OLS->t[1] * OLS->t[3]) / (OLS->t[0] * OLS->Order - OLS->t[1] * OLS->t[1]);

    OLS->StdDeviation = 0;
    for (uint16_t i = OLS->Order - OLS->Count; i < OLS->Order; ++i)
    {
        OLS->StdDeviation += fabsf(OLS->k * OLS->x[i] + OLS->b - OLS->y[i]);
    }
    OLS->StdDeviation /= OLS->Order;

    return OLS->k;
}

