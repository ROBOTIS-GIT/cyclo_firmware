#ifndef REV07_CLOCK_FAKE_SYSTEM_H
#define REV07_CLOCK_FAKE_SYSTEM_H
#include "main.h"
static inline uint32_t stm32_system_pclk2_timer_clock_hz(void) { return fake_timer_hz; }
#endif
