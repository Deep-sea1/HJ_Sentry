#ifndef PROJECT_USB_TASK_H
#define PROJECT_USB_TASK_H

/* ================================ 接口声明 ================================ */
/* USB 发送任务：从发送队列取数并转交协议层发送 */
extern void USB_Task(void const *argument);

#endif
