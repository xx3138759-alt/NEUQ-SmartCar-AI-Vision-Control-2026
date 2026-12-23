#ifndef _APP_PROFILER_H_
#define _APP_PROFILER_H_

#include "zf_common_headfile.h"
#include <stdio.h>

// ===================================================================
// Cortex-M7 DWT (Data Watchpoint and Trace) 寄存器地址映射
// ===================================================================
#define DWT_CYCCNT      *(volatile uint32_t *)0xE0001004 // 周期计数器寄存器
#define DWT_CONTROL     *(volatile uint32_t *)0xE0001000 // DWT控制寄存器
#define SCB_DEMCR       *(volatile uint32_t *)0xE000EDFC // 调试异常和监视器控制寄存器

// ===================================================================
// DWT 初始化函数
// ===================================================================
static inline void DWT_Init(void) 
{
    SCB_DEMCR |= 0x01000000;  // 使能 TRCENA (Trace Enable)
    DWT_CYCCNT = 0;           // 清零 CYCCNT
    DWT_CONTROL |= 1;         // 使能 CYCCNT (CycntEna)
}

// ===================================================================
// 高精度耗时测量宏
// 说明：RT1064 主频为 600MHz，即 1us = 600 个 CPU 周期
// ===================================================================
#define CPU_FREQ_MHZ 600.0f

#define PROFILE_BEGIN() \
    uint32_t _start_cycles = DWT_CYCCNT

#define PROFILE_END(name) \
    do { \
        uint32_t _end_cycles = DWT_CYCCNT; \
        uint32_t _delta = _end_cycles - _start_cycles; \
        float _time_us = (float)_delta / CPU_FREQ_MHZ; \
        printf("[Profile] %s : %.2f us\r\n", name, _time_us); \
    } while(0)

#endif // _APP_PROFILER_H_