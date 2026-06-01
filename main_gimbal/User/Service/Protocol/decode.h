#ifndef DECODE_H
#define DECODE_H

#include "protocol_sentry.h"

/* ================================ 宏定义 ================================ */
#define BOARD_CAN2_TX_PERIOD_MS           20U
#define NAV_RELIABLE_FORWARD_PERIOD_MS    20U

/* ================================ 初始化与调度 ============================ */
/** @brief 初始化 USB 解包缓存和导航 CAN 转发实例 */
extern void decode_init(void);

/** @brief 从 USB FIFO 解包上位机数据并处理 CAN/USB 转发 */
extern void decode_update(void);

/* ================================ USB 接收入口 ============================ */
/** @brief 写入 USB CDC 接收到的原始数据 */
extern void usb_receiver(uint8_t *buf, uint32_t len);

#endif
