#ifndef REMOTE_CUBE_SENTRY_FAULT_MONITOR_H
#define REMOTE_CUBE_SENTRY_FAULT_MONITOR_H

#include "stdint.h"

/*
 * ============================================================================
 *                  Fault_Monitor 使用教程 (适用于所有兵种)
 * ============================================================================
 *
 * [功能]
 *   自动记录 CAN 总线错误、UART 错误、HardFault、FreeRTOS 栈溢出，
 *   所有信息汇聚到全局变量 g_fault_record，用 CubeMonitor 实时读取即可。
 *
 * [移植步骤] (共 5 步)
 *
 *   1. 复制文件
 *      将 Fault_Monitor.h 和 Fault_Monitor.c 复制到你的工程中，
 *      例如 User/Module/Fault_Monitor/ 目录下。
 *      在 CMakeLists.txt 中添加 include 路径和源文件路径。
 *
 *   2. 修改 stm32f4xx_it.c (3 处)
 *      a) 在文件顶部 USER CODE BEGIN Includes 区域:
 *           #include "fault_monitor.h"
 *
 *      b) 替换 HardFault_Handler (共 3 步):
 *         改造目的: 把 naked 前向声明放到函数外部，确保编译器不生成入栈代码。
 *
 *         第 1 步 — 删掉 USER CODE BEGIN HardFault_IRQn 0 上方 CubeMX 生成的
 *         原始函数签名 (即 "void HardFault_Handler(void)" 和 "{"，共 2 行)。
 *         删掉后 USER CODE BEGIN HardFault_IRQn 0 变为函数外部区域。
 *
 *         第 2 步 — 在 USER CODE BEGIN HardFault_IRQn 0 区域内写入 naked 声明
 *         和 C 处理函数; 在 USER CODE END HardFault_IRQn 0 的下一行补回函数签名:
 *
 *           (USER CODE BEGIN HardFault_IRQn 0 区域内:)
 *           void HardFault_Handler(void) __attribute__((naked));
 *           void HardFault_C_Handler(uint32_t *hardfault_args)
 *           {
 *               g_fault_record.is_hardfaulted = 1;
 *               g_fault_record.crash_lr = hardfault_args[5];
 *               g_fault_record.crash_pc = hardfault_args[6];
 *               while (1);
 *           }
 *           (USER CODE END HardFault_IRQn 0 之后紧跟:)
 *           void HardFault_Handler(void)
 *           {
 *
 *         第 3 步 — 删掉函数体内的 while(1){...} 及其闭合 }，
 *         在 USER CODE BEGIN W1_HardFault_IRQn 0 区域写入汇编跳转:
 *
 *           __asm volatile (
 *               "TST lr, #4 \n"
 *               "ITE EQ \n"
 *               "MRSEQ r0, MSP \n"
 *               "MRSNE r0, PSP \n"
 *               "B HardFault_C_Handler \n"
 *           );
 *
 *         原理: naked 禁止编译器生成入栈代码，保证 MSP/PSP 读到原始异常栈帧;
 *         B (不是 BL) 纯跳转不修改 LR; hardfault_args 指向异常压栈的
 *         {R0,R1,R2,R3,R12,LR,PC,xPSR}，其中 [5]=LR, [6]=PC。
 *
 *         注意: 第 1 步删掉的函数签名行和第 3 步删掉的 while(1){} 都不在
 *         USER CODE 标签内，每次重新生成 CubeMX 后会恢复原样，需再次删除。
 *         标签内的代码 (naked 声明、C 处理函数、汇编跳转) 会被 CubeMX 保留。
 *         可直接参照 swerve_chassis/Core/Src/stm32f4xx_it.c 中的实际写法。
 *
 *      c) 在文件末尾 USER CODE BEGIN 1 区域添加 CAN SCE 中断入口:
 *
 *           void CAN1_SCE_IRQHandler(void)
 *           { HAL_CAN_IRQHandler(&hcan1); }
 *
 *           void CAN2_SCE_IRQHandler(void)
 *           { HAL_CAN_IRQHandler(&hcan2); }
 *
 *         (如果你只用了 CAN1，只写 CAN1 的即可)
 *
 *   3. 修改 CAN 初始化函数 (can_filter_init 或等效函数)
 *      a) 在每路 CAN 的 HAL_CAN_ActivateNotification 中追加错误中断标志:
 *           HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING
 *               | CAN_IT_ERROR | CAN_IT_BUSOFF
 *               | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);
 *           HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING
 *               | CAN_IT_ERROR | CAN_IT_BUSOFF
 *               | CAN_IT_ERROR_PASSIVE | CAN_IT_LAST_ERROR_CODE);
 *         其中 CAN_IT_RX_FIFOx_MSG_PENDING 取决于滤波器分配到哪个 FIFO，
 *         底盘板 CAN1 用 FIFO0、CAN2 用 FIFO1，其他兵种以实际配置为准。
 *      b) 使能 CAN SCE 的 NVIC (否则错误回调不会触发):
 *           HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 5, 0);
 *           HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
 *           HAL_NVIC_SetPriority(CAN2_SCE_IRQn, 5, 0);
 *           HAL_NVIC_EnableIRQ(CAN2_SCE_IRQn);
 *
 *   4. 修改 UART 初始化函数 (对使用 DMA 接收的串口)
 *      在初始化中添加一行，使能错误中断:
 *           __HAL_UART_ENABLE_IT(&huartX, UART_IT_ERR);
 *      不加这行，ORE/FE/NE 不会触发 HAL_UART_ErrorCallback。
 *
 *   5. 修改 FreeRTOSConfig.h
 *      在 USER CODE BEGIN Defines 区域添加:
 *           #define configCHECK_FOR_STACK_OVERFLOW  2
 *      开启后栈溢出会触发 vApplicationStackOverflowHook。
 *
 * [注意事项]
 *   - Fault_Monitor.c 中的 HAL_UART_ErrorCallback 包含 USART1 DMA 恢复逻辑，
 *     其中 DMA_HISR_TCIF5 和 CHASSIS_BUFFER_SIZE 是底盘板专用的。
 *     其他兵种需要根据自己的 UART DMA Stream 编号和接收缓冲区大小来修改:
 *       · USART1_RX = DMA2_Stream5 → DMA_HISR_TCIF5  (底盘板/小云台板)
 *       · USART2_RX = DMA1_Stream5 → DMA_HISR_TCIF5  (如果用了 USART2)
 *       · USART6_RX = DMA2_Stream1 → DMA_LISR_TCIF1  (如果用了 USART6)
 *     不确定的话查 STM32CubeMX 的 DMA 配置页面的 Stream 编号。
 *   - 如果不使用 DMA 串口接收，可以删掉恢复逻辑，只保留错误计数和 ORE 清除。
 *   - HAL_CAN_ErrorCallback 和 HAL_UART_ErrorCallback 是 __weak 函数，
 *     全局只能定义一次。确保你的工程中没有其他地方也定义了这两个回调。
 *   - vApplicationStackOverflowHook 同理，全局只能定义一次。
 *     如果你工程中已经有了，把 g_fault_record.is_hardfaulted = 2 合并进去即可。
 *   - 如果你的工程只用了一路 CAN (例如只用 CAN1):
 *     a) Fault_Monitor.c 里 HAL_CAN_ErrorCallback 中 hcan2 的分支可以删掉
 *     b) stm32f4xx_it.c 里只写 CAN1_SCE_IRQHandler 即可
 *     c) can_filter_init 里只对 hcan1 追加错误中断标志和 NVIC 使能
 *
 * [CubeMonitor 读取方法]
 *   连接目标板后，添加变量 g_fault_record，展开结构体成员即可实时监控。
 *   正常运行时所有值为 0。
 *
 * [字段解读速查]
 *   is_hardfaulted:
 *     0 = 正常
 *     1 = HardFault (用 crash_pc 定位: 复制十六进制值到反汇编窗口)
 *     2 = FreeRTOS 栈溢出 (加大对应任务的 StackDepth)
 *
 *   can_error_count:
 *     持续增长 = CAN 总线物理层有问题，检查终端电阻/接线/共地
 *
 *   last_can_error_code (HAL 位域, 多个位可同时置1):
 *     0x001 = EWG (错误警告)        0x002 = EPV (错误被动)
 *     0x004 = BOF (Bus-Off)        0x008 = STF (填充错误)
 *     0x010 = FOR (格式错误)        0x020 = ACK (应答错误)
 *     0x040 = BR  (隐性位错误)      0x080 = BD  (显性位错误)
 *     0x100 = CRC (CRC校验错误)
 *
 *   canX_esr_snapshot (STM32F4 CAN ESR 寄存器):
 *     [bits 31:24] = REC (接收错误计数)  [bits 23:16] = TEC (发送错误计数)
 *     TEC >= 128 或 REC >= 128 → Error Passive,  TEC 继续增长至 256 则 Bus-Off
 *     解码方法: TEC = (esr >> 16) & 0xFF,  REC = (esr >> 24) & 0xFF
 *     ESR 低位标志: bit 2=BOFF(Bus-Off)  bit 1=EPVF(被动)  bit 0=EWGF(警告)
 *     确认 Bus-Off 应看 BOFF 位，而非仅看 TEC 数值
 *
 *   uart_error_count:
 *     持续增长 = 串口线路噪声/波特率不匹配
 *
 *   last_uart_error_code (HAL 位域, 多个位可同时置1):
 *     0x01 = PE  (校验错误)     0x02 = NE  (噪声错误)
 *     0x04 = FE  (帧错误)      0x08 = ORE (溢出错误)
 *     0x10 = DMA (DMA传输错误)
 * ============================================================================
 */

/* ============================= 结构体定义 =============================== */

/** @brief 系统故障记录结构体, 用 CubeMonitor 实时读取 g_fault_record 定位问题 */
typedef struct {
    /* CAN 总线错误 */
    uint32_t can_error_count;           // CAN 错误累计次数
    uint32_t last_can_error_code;       // 最后一次 CAN 错误码 (HAL 定义, 见头文件速查表)
    uint32_t can1_esr_snapshot;         // CAN1 ESR 寄存器快照
    uint32_t can2_esr_snapshot;         // CAN2 ESR 寄存器快照

    /* 串口错误 */
    uint32_t uart_error_count;          // UART 错误累计次数
    uint32_t last_uart_error_code;      // 最后一次 UART 错误码 (HAL 定义, 见头文件速查表)

    /* 致命崩溃 */
    uint32_t is_hardfaulted;            // 0=正常, 1=HardFault, 2=栈溢出
    uint32_t crash_pc;                  // 崩溃时的程序计数器 (Program Counter)
    uint32_t crash_lr;                  // 崩溃时的链接寄存器 (Link Register)
} System_Fault_Record_t;

/* ============================== 外部声明 ================================ */

extern System_Fault_Record_t g_fault_record;

#endif //REMOTE_CUBE_SENTRY_FAULT_MONITOR_H