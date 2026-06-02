#ifndef SENTRY_CAP_H
#define SENTRY_CAP_H

/* ================================ 头文件包含 ================================ */
#include <stdint.h>
#include "can.h"
#include "struct_typedef.h"

/* ================================= 宏定义 ================================= */
#define CAP_TASK_INIT_TIME 357

/* ================================ 枚举定义 ================================ */
typedef enum {
    CAP_CONTROL  = 0X301,      // 控制帧
    CAP_FEEDBACK = 0X302,      // 反馈帧
} CAP_SAFETY_ID_e;

typedef enum {
    HIGH = 1,
    MID  = 2,
    OFF  = 3,
} CAP_LEVEL;

/* =============================== 结构体定义 =============================== */
/** @brief 控制帧结构体 (超电 RX，主控 TX) */
typedef struct {
    union {
        uint8_t data[8];
        struct {
            uint8_t enable    : 8;  // 0x00=失能, 0x01=使能
            uint8_t power_set : 8;  // 功率限制值 (W)
        } bits;
        uint16_t value;
    };
} Supercap_ControlFrame_t;

/** @brief 反馈帧结构体 (超电 TX，主控 RX) */
typedef struct {
    uint16_t power_set;             // 功率设定值 (x100)
    uint16_t current_power;         // 当前功率值 (x100)
    uint16_t voltage;               // 电容组电压值 (x100)
} Supercap_FeedbackFrame_t;

/* =============================== 外部变量声明 ============================== */
extern Supercap_FeedbackFrame_t feedback_frame;
extern uint8_t cap_level;

/* ================================ 函数声明 ================================ */
void cap_init(void);
void cap_update(void);
void Cap_Data_Get(uint32_t can_id, const uint8_t *rx_data);
fp32 cap_Get_Boosting_Power(fp32 _upper, fp32 _mid, fp32 _lower);

#endif
