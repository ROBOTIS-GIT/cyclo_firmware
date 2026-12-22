#include "cyclo_stm32_timebase.h"

#include <stddef.h>

#if defined(STM32C532xx) || defined(STM32C542xx) || defined(STM32C5xx)
#include "stm32c5xx.h"
#elif defined(STM32H5xx) || defined(STM32H562xx)
#include "stm32h5xx.h"
#elif defined(STM32G491xx) || defined(STM32G4xx)
#include "stm32g4xx.h"
#elif defined(STM32G0B1xx) || defined(STM32G0xx)
#include "stm32g0xx.h"
#elif defined(STM32F7xx)
#include "stm32f7xx.h"
#elif defined(STM32H7xx)
#include "stm32h7xx.h"
#else
#error "cyclo_stm32_timebase requires an STM32 target macro"
#endif

extern uint32_t HAL_GetTick(void);

#if defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk) && defined(CoreDebug_DEMCR_TRCENA_Msk) && \
    defined(__CORTEX_M) && (__CORTEX_M >= 3)
#define CYCLO_STM32_TIMEBASE_HAS_DWT 1
#else
#define CYCLO_STM32_TIMEBASE_HAS_DWT 0
#endif

typedef struct {
    bool ready;
    bool cycle_counter_ready;
    uint32_t last_cycles;
    uint32_t remainder_cycles;
    uint32_t accum_us;
} cyclo_stm32_timebase_state_t;

static cyclo_stm32_timebase_state_t s_timebase;

static uint32_t timebase_lock(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void timebase_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static uint32_t fallback_micros(void)
{
    return HAL_GetTick() * 1000u;
}

#if CYCLO_STM32_TIMEBASE_HAS_DWT && defined(DWT_CTRL_NOCYCCNT_Msk)
static bool dwt_cycle_counter_available(void)
{
    return (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0u;
}
#elif CYCLO_STM32_TIMEBASE_HAS_DWT
static bool dwt_cycle_counter_available(void)
{
    return true;
}
#endif

static bool dwt_cycle_counter_enable_locked(void)
{
#if CYCLO_STM32_TIMEBASE_HAS_DWT
    if (!dwt_cycle_counter_available()) {
        return false;
    }
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u;
#else
    return false;
#endif
}

static void timebase_initialize_locked(void)
{
    if (s_timebase.ready) {
        if (!s_timebase.cycle_counter_ready) {
            s_timebase.cycle_counter_ready =
                dwt_cycle_counter_enable_locked();
            if (s_timebase.cycle_counter_ready) {
                /*
                 * Re-anchor to the fallback clock if DWT became available
                 * after startup. This avoids counting the unavailable
                 * interval from an obsolete cycle value.
                 */
                s_timebase.accum_us = fallback_micros();
                s_timebase.last_cycles =
                    cyclo_stm32_timebase_cycles_now();
                s_timebase.remainder_cycles = 0u;
            }
        }
        return;
    }

    s_timebase.ready = false;
    s_timebase.cycle_counter_ready = dwt_cycle_counter_enable_locked();
    s_timebase.last_cycles = cyclo_stm32_timebase_cycles_now();
    s_timebase.remainder_cycles = 0u;
    s_timebase.accum_us = fallback_micros();
    s_timebase.ready = true;
}

static uint32_t timebase_update_locked(uint32_t cycles,
                                       uint32_t cycles_per_us)
{
    uint32_t delta_cycles = cycles - s_timebase.last_cycles;
    uint32_t delta_us = delta_cycles / cycles_per_us;
    uint32_t remainder_cycles = delta_cycles % cycles_per_us;

    s_timebase.last_cycles = cycles;
    /*
     * Add the old fractional phase without overflowing a uint32_t and without
     * pulling a software 64-bit divide into this IRQ-masked path.  Both
     * remainders are strictly less than cycles_per_us.
     */
    if (remainder_cycles >=
        (cycles_per_us - s_timebase.remainder_cycles)) {
        delta_us++;
        remainder_cycles -=
            cycles_per_us - s_timebase.remainder_cycles;
    } else {
        remainder_cycles += s_timebase.remainder_cycles;
    }
    s_timebase.accum_us += delta_us;
    s_timebase.remainder_cycles = remainder_cycles;
    return s_timebase.accum_us;
}

void cyclo_stm32_timebase_init(void)
{
    uint32_t primask = timebase_lock();

    timebase_initialize_locked();
    timebase_unlock(primask);
}

bool cyclo_stm32_timebase_has_cycle_counter(void)
{
    bool ready;
    uint32_t primask = timebase_lock();

    timebase_initialize_locked();
    ready = s_timebase.cycle_counter_ready;
    timebase_unlock(primask);
    return ready;
}

bool cyclo_stm32_timebase_cycle_counter_running(void)
{
#if CYCLO_STM32_TIMEBASE_HAS_DWT
    uint32_t before;
    bool ready;

    ready = cyclo_stm32_timebase_has_cycle_counter();
    if (!ready) {
        return false;
    }

    before = DWT->CYCCNT;
    for (volatile uint32_t i = 0u; i < 256u; i++) {
        __NOP();
    }
    return DWT->CYCCNT != before;
#else
    return false;
#endif
}

uint32_t cyclo_stm32_timebase_cycles_now(void)
{
#if CYCLO_STM32_TIMEBASE_HAS_DWT
    return DWT->CYCCNT;
#else
    return 0u;
#endif
}

bool cyclo_stm32_timebase_capture_cycles(uint32_t *captured_cycles)
{
    bool valid;
    uint32_t primask;

    if (captured_cycles == NULL) {
        return false;
    }

    primask = timebase_lock();
    timebase_initialize_locked();
    valid = s_timebase.cycle_counter_ready;
    *captured_cycles =
        valid ? cyclo_stm32_timebase_cycles_now() : 0u;
    timebase_unlock(primask);
    return valid;
}

uint32_t cyclo_stm32_timebase_cycles_per_us(void)
{
    return SystemCoreClock / 1000000u;
}

uint32_t cyclo_stm32_timebase_cycles_from_ms(uint32_t ms, uint32_t fallback_cycles_per_ms)
{
    uint32_t cycles_per_ms = SystemCoreClock / 1000u;

    if (cycles_per_ms == 0u) {
        cycles_per_ms = fallback_cycles_per_ms;
    }
    return cycles_per_ms * ms;
}

uint32_t cyclo_stm32_timebase_systick_elapsed_cycles(uint32_t *last_val)
{
    uint32_t load;
    uint32_t now;
    uint32_t elapsed;

    if (last_val == NULL) {
        return 0u;
    }

    load = SysTick->LOAD + 1u;
    now = SysTick->VAL;
    elapsed = 0u;

    if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0u || load == 0u) {
        *last_val = now;
        return 0u;
    }

    if (*last_val >= now) {
        elapsed = *last_val - now;
    } else {
        elapsed = *last_val + load - now;
    }
    *last_val = now;
    return elapsed;
}

uint32_t cyclo_stm32_timebase_micros(void)
{
    uint32_t cycles;
    uint32_t result;
    uint32_t cycles_per_us = cyclo_stm32_timebase_cycles_per_us();
    uint32_t primask = timebase_lock();

    timebase_initialize_locked();
    if (!s_timebase.cycle_counter_ready || cycles_per_us == 0u) {
        result = fallback_micros();
        timebase_unlock(primask);
        return result;
    }

    cycles = cyclo_stm32_timebase_cycles_now();
    result = timebase_update_locked(cycles, cycles_per_us);
    timebase_unlock(primask);
    return result;
}

bool cyclo_stm32_timebase_micros_at_cycles(uint32_t captured_cycles,
                                           uint32_t *captured_us)
{
    uint32_t cycles;
    uint32_t elapsed_cycles;
    uint32_t rewind_cycles;
    uint32_t rewind_us;
    uint32_t now_us;
    uint32_t cycles_per_us = cyclo_stm32_timebase_cycles_per_us();
    uint32_t primask;

    if (captured_us == NULL) {
        return false;
    }

    primask = timebase_lock();
    timebase_initialize_locked();
    if (!s_timebase.cycle_counter_ready || cycles_per_us == 0u) {
        *captured_us = fallback_micros();
        timebase_unlock(primask);
        return false;
    }

    /*
     * Read CYCCNT exactly once, advance the shared epoch to that same cycle,
     * then rewind to the interrupt capture. The critical section makes the
     * accumulator safe when foreground and interrupt contexts both use it.
     */
    cycles = cyclo_stm32_timebase_cycles_now();
    now_us = timebase_update_locked(cycles, cycles_per_us);
    elapsed_cycles = cycles - captured_cycles;

    /*
     * A 32-bit cycle value identifies a unique past instant only within half
     * its modulo range. At 144 MHz this deliberately bounds reconstruction to
     * about 14.9 seconds, far beyond an interrupt service deadline.
     */
    if (elapsed_cycles > INT32_MAX) {
        *captured_us = now_us;
        timebase_unlock(primask);
        return false;
    }

    /*
     * s_timebase.remainder_cycles is the fractional phase of now_us. Rewind
     * with floor semantics so the result is the microsecond containing the
     * captured cycle, including across a CYCCNT wrap.
     */
    if (elapsed_cycles <= s_timebase.remainder_cycles) {
        rewind_us = 0u;
    } else {
        rewind_cycles = elapsed_cycles - s_timebase.remainder_cycles;
        rewind_us = rewind_cycles / cycles_per_us;
        if ((rewind_cycles % cycles_per_us) != 0u) {
            rewind_us++;
        }
    }
    *captured_us = now_us - rewind_us;
    timebase_unlock(primask);
    return true;
}

uint32_t cyclo_stm32_timebase_elapsed_us(uint32_t start_us)
{
    return cyclo_stm32_timebase_micros() - start_us;
}

void cyclo_stm32_timebase_delay_us(uint32_t us)
{
    uint32_t cycles_per_us;
    uint32_t start_cycles;
    uint32_t target_cycles;
    uint32_t start_us;

    cycles_per_us = cyclo_stm32_timebase_cycles_per_us();
    if (cyclo_stm32_timebase_has_cycle_counter() && cycles_per_us != 0u &&
        us <= (UINT32_MAX / cycles_per_us)) {
        start_cycles = cyclo_stm32_timebase_cycles_now();
        target_cycles = us * cycles_per_us;
        while ((uint32_t)(cyclo_stm32_timebase_cycles_now() - start_cycles) < target_cycles) {
        }
        (void)cyclo_stm32_timebase_micros();
        return;
    }

    start_us = cyclo_stm32_timebase_micros();
    while ((uint32_t)(cyclo_stm32_timebase_micros() - start_us) < us) {
    }
}
