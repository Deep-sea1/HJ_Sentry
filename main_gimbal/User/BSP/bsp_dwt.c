//
// Created by Shockley on 2023/9/24.
//

#include "bsp_dwt.h"
static dwt_time_t sys_time;
static uint32_t cpu_freq_hz, cpu_freq_hz_ms, cpu_freq_hz_us;
static uint32_t cyccnt_round_cnt;
static uint32_t cyccnt_last;
static uint64_t cyccnt64;

static void dwt_cnt_update(void)
{
    static volatile uint8_t bit_locker = 0;
    if (!bit_locker)
    {
        bit_locker = 1;  //锁住
        volatile uint32_t cnt_now = DWT->CYCCNT;
        if (cnt_now < cyccnt_last)  //说明计数器溢出
            cyccnt_round_cnt++;   //周期++

        cyccnt_last = DWT->CYCCNT;
        bit_locker = 0;
    }
}

void dwt_init(uint32_t cpu_freq_mhz)
{
    /* 使能DWT外设 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* DWT CYCCNT寄存器计数清0 */
    DWT->CYCCNT = (uint32_t)0u;

    /* 使能Cortex-M DWT CYCCNT寄存器 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cpu_freq_hz = cpu_freq_mhz * 1000000;
    cpu_freq_hz_ms = cpu_freq_hz / 1000;
    cpu_freq_hz_us = cpu_freq_hz / 1000000;
    cyccnt_round_cnt = 0;

    dwt_cnt_update();
}

float dwt_get_delta_t(uint32_t *cnt_last)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(cpu_freq_hz));
    *cnt_last = cnt_now;

    dwt_cnt_update();

    return dt;
}

void dwt_sys_time_update(void)
{
    volatile uint32_t cnt_now = DWT->CYCCNT;
    static uint64_t cnt_temp1, cnt_temp2, cnt_temp3;

    dwt_cnt_update();

    cyccnt64 = (uint64_t)cyccnt_round_cnt * (uint64_t)UINT32_MAX + (uint64_t)cnt_now;
    cnt_temp1 = cyccnt64 / cpu_freq_hz;
    cnt_temp2 = cyccnt64 - cnt_temp1 * cpu_freq_hz;
    sys_time.s = cnt_temp1;
    sys_time.ms = cnt_temp2 / cpu_freq_hz_ms;
    cnt_temp3 = cnt_temp2 - sys_time.ms * cpu_freq_hz_ms;
    sys_time.us = cnt_temp3 / cpu_freq_hz_us;
}

float dwt_get_timeline_s(void)
{
    dwt_sys_time_update();

    float dwt_timeline_f32 = sys_time.s + sys_time.ms * 0.001f + sys_time.us * 0.000001f;

    return dwt_timeline_f32;
}

float dwt_get_timeline_ms(void)
{
    dwt_sys_time_update();

    float dwt_timeline_f32 = sys_time.s * 1000 + sys_time.ms + sys_time.us * 0.001f;

    return dwt_timeline_f32;
}

uint64_t dwt_get_timeline_us(void)
{
    dwt_sys_time_update();

    uint64_t dwt_timeline_f32 = sys_time.s * 1000000 + sys_time.ms * 1000 + sys_time.us;

    return dwt_timeline_f32;
}

void dwt_delay(float Delay)
{
    uint32_t tickstart = DWT->CYCCNT;
    float wait = Delay;

    while ((DWT->CYCCNT - tickstart) < wait * (float)cpu_freq_hz);
}
