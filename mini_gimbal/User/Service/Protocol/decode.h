#ifndef OSX_PROJECT_DECODE_H
#define OSX_PROJECT_DECODE_H

#include "struct_typedef.h"

/* ================================ 接口声明 ================================ */
#define DECODE_TASK_PERIOD_TIME 1

/* 协议解析服务：初始化并轮询 FIFO 解析上位机数据帧 */
void decode_init(void);
void decode_update(void);

/* USB 接收回调：将接收到的字节流写入解析 FIFO */
extern void usb_receiver(uint8_t *buf, uint32_t len);

/* 裁判系统数据解析接口 */
extern uint16_t referee_data_solve(uint8_t *frame);

/* 串口发送接口：按模块协议封装并发送数据 */
extern void uart_send_data(uint8_t *buf, uint16_t len, uint8_t id);

/* 大 Yaw 定点控制数据与待处理标志（由 Decode_Task 写入，MiniGimbal_Task 消费） */
#include "protocol_sentry.h"
extern main_yaw_ctrl_t main_yaw_ctrl;
extern volatile uint8_t main_yaw_ctrl_pending;
extern volatile uint32_t main_yaw_ctrl_last_rx_tick;

#endif
