#ifndef REMOTE_CUBE_SENTRY_FAULT_MONITOR_H
#define REMOTE_CUBE_SENTRY_FAULT_MONITOR_H

#include "stdint.h"

typedef struct {
    uint32_t can_error_count;
    uint32_t last_can_error_code;
    uint32_t can1_esr_snapshot;
    uint32_t can2_esr_snapshot;

    uint32_t uart_error_count;
    uint32_t last_uart_error_code;

    uint32_t is_hardfaulted;
    uint32_t crash_pc;
    uint32_t crash_lr;
} System_Fault_Record_t;

extern System_Fault_Record_t g_fault_record;

#endif
