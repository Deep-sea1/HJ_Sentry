#include "usb_task.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "stdio.h"

/* ================================ 函数声明 ================================ */
_Noreturn void USB_Task(void const *argument);

/* ================================ 局部变量 ================================ */
static uint8_t usb_buf[128];

/* ================================ 外部变量 ================================ */
extern QueueHandle_t CDC_send_queue;
extern void rm_dequeue_send_data(void *buf, uint16_t len);

/* USB 发送任务：从发送队列取数并转交协议层发送 */
_Noreturn void USB_Task(void const *argument)
{
    while (1)
    {
        /* 阻塞等待发送队列数据 */
        if (xQueueReceive(CDC_send_queue, usb_buf, portMAX_DELAY) == pdTRUE)
        {
            /* 将队列中的原始数据交给协议发送层处理 */
            rm_dequeue_send_data(usb_buf, sizeof(usb_buf));
        }
    }
}
