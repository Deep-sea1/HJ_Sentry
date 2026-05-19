//
// Created by Pazfic on 2024/11/12.
//

#ifndef DHSENTRY_CHASSIS_OLS_H
#define DHSENTRY_CHASSIS_OLS_H

#include "Struct_Typedef.h"
#include "cmsis_os.h"

typedef struct {
    uint16_t Order;
    uint32_t Count;

    fp32 *x;
    fp32 *y;

    fp32 k;
    fp32 b;

    fp32 StdDeviation;

    fp32 t[4];
}__packed OLS_t;

void OLS_Init(OLS_t *OLS, uint16_t Order);
void OLS_Update(OLS_t *OLS, fp32 delta_x, fp32 y);
fp32 OLS_Derivative(OLS_t *OLS, fp32 delta_x, fp32 delta_y);



#endif //DHSENTRY_CHASSIS_OLS_H
