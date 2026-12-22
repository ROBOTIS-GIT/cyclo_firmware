#ifndef CYCLO_STM32_TIMEBASE_H
#define CYCLO_STM32_TIMEBASE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void cyclo_stm32_timebase_init(void);
bool cyclo_stm32_timebase_has_cycle_counter(void);
bool cyclo_stm32_timebase_cycle_counter_running(void);

uint32_t cyclo_stm32_timebase_cycles_now(void);
/*
 * Captures CYCCNT only when the shared timebase has positively established
 * that the hardware counter is available. A captured value of zero is valid.
 */
bool cyclo_stm32_timebase_capture_cycles(uint32_t *captured_cycles);
uint32_t cyclo_stm32_timebase_cycles_per_us(void);
uint32_t cyclo_stm32_timebase_cycles_from_ms(uint32_t ms,
                                             uint32_t fallback_cycles_per_ms);
uint32_t cyclo_stm32_timebase_systick_elapsed_cycles(uint32_t *last_val);

uint32_t cyclo_stm32_timebase_micros(void);
bool cyclo_stm32_timebase_micros_at_cycles(uint32_t captured_cycles,
                                           uint32_t *captured_us);
uint32_t cyclo_stm32_timebase_elapsed_us(uint32_t start_us);
void cyclo_stm32_timebase_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif
