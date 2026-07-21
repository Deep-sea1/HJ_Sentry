#include "usb_task.h"
#include "cmsis_os.h"
#include "host_protocol.h"

/* ================================ 函数声明 ================================ */
_Noreturn void USB_Task(void const *argument);

static uint8_t usb_buf[128];

extern QueueHandle_t CDC_send_queue;

_Noreturn void USB_Task(void const *argument)
{
    while (1)
    {
        if (xQueueReceive(CDC_send_queue, usb_buf, portMAX_DELAY) == pdTRUE)
        {
            rm_dequeue_send_data(usb_buf, sizeof(usb_buf));
        }
    }
}
