#ifndef REMOTE_CUBE_SENTRY_CAN_HARDWARES_H
#define REMOTE_CUBE_SENTRY_CAN_HARDWARES_H

/*============================ 头文件包含 ============================*/
#include "can_common.h"
#include "mini_gimbal_task.h"

/*============================ 外部变量声明 ============================*/
extern Mini_Gimbal_t minigimbal;

/*============================ 宏定义 ============================*/
#define MAX_CAN_COMM_COUNT          12      // 最大CAN通信实例数(注意总线负载均衡)

/*============================ 结构体定义 ============================*/
/* CAN消息结构 */
typedef struct {
    CAN_RxHeaderTypeDef rx_header;          // 接收帧头
    uint8_t rx_date[8];                     // 接收数据
}CAN_MSG;

/*============================ 函数声明 ============================*/
/*******************************************************************************
 *  @brief  CAN过滤器初始化
 ******************************************************************************/
extern void can_filter_init(void);

/*******************************************************************************
 *  @brief  注册CAN通信实例
 *  @param  ins  CAN通信实例指针
 ******************************************************************************/
void register_can_comm_instance(CANCommInstance *ins);

#endif //REMOTE_CUBE_SENTRY_CAN_HARDWARES_H
