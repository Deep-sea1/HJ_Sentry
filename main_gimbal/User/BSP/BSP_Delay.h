#ifndef BSP_DELAY_H
#define BSP_DELAY_H
#include "../Common/Struct_Typedef.h"

extern void delay_init(void);
extern void delay_us(uint16_t nus);
extern void delay_ms(uint16_t nms);
#endif

