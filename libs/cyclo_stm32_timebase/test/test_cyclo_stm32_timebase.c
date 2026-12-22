#include "cyclo_stm32_timebase.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stm32c5xx.h"

DWT_Type cyclo_test_dwt;
CoreDebug_Type cyclo_test_core_debug;
SysTick_Type cyclo_test_systick;
uint32_t SystemCoreClock;

static uint32_t test_hal_tick;
static uint32_t test_primask;
static uint32_t test_disable_count;
static uint32_t test_restore_count;
static bool test_nop_advances_cycles;

uint32_t HAL_GetTick(void)
{
    return test_hal_tick;
}

uint32_t cyclo_test_get_primask(void)
{
    return test_primask;
}

void cyclo_test_disable_irq(void)
{
    test_primask = 1u;
    test_disable_count++;
}

void cyclo_test_set_primask(uint32_t value)
{
    test_primask = value;
    test_restore_count++;
}

void cyclo_test_nop(void)
{
    if (test_nop_advances_cycles &&
        (cyclo_test_dwt.CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u) {
        cyclo_test_dwt.CYCCNT++;
    }
}

static void test_setup(uint32_t tick, uint32_t cycles)
{
    memset(&cyclo_test_dwt, 0, sizeof(cyclo_test_dwt));
    memset(&cyclo_test_core_debug, 0, sizeof(cyclo_test_core_debug));
    memset(&cyclo_test_systick, 0, sizeof(cyclo_test_systick));
    SystemCoreClock = 144000000u;
    test_hal_tick = tick;
    test_primask = 0u;
    test_disable_count = 0u;
    test_restore_count = 0u;
    test_nop_advances_cycles = false;
    cyclo_test_dwt.CYCCNT = cycles;
}

static void test_basic_accumulation(void)
{
    test_setup(123u, 1000u);

    cyclo_stm32_timebase_init();
    assert(cyclo_stm32_timebase_has_cycle_counter());
    assert(cyclo_stm32_timebase_cycles_per_us() == 144u);
    assert(cyclo_stm32_timebase_cycles_from_ms(2u, 0u) == 288000u);
    assert((cyclo_test_core_debug.DEMCR &
            CoreDebug_DEMCR_TRCENA_Msk) != 0u);
    assert((cyclo_test_dwt.CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u);

    cyclo_test_dwt.CYCCNT += 143u;
    assert(cyclo_stm32_timebase_micros() == 123000u);
    cyclo_test_dwt.CYCCNT++;
    assert(cyclo_stm32_timebase_micros() == 123001u);
    cyclo_test_dwt.CYCCNT += 288u;
    assert(cyclo_stm32_timebase_micros() == 123003u);

    assert(test_primask == 0u);
    assert(test_disable_count == test_restore_count);
}

static void test_cycle_wrap_and_capture(void)
{
    uint32_t captured_cycles = UINT32_MAX;
    uint32_t captured_us = 0u;
    const uint32_t start = UINT32_MAX - 127u;

    test_setup(7u, start);
    cyclo_stm32_timebase_init();
    assert(cyclo_stm32_timebase_capture_cycles(&captured_cycles));
    assert(captured_cycles == start);

    cyclo_test_dwt.CYCCNT = start + 288u;
    assert(cyclo_stm32_timebase_micros() == 7002u);

    assert(cyclo_stm32_timebase_micros_at_cycles(start + 72u,
                                                 &captured_us));
    assert(captured_us == 7000u);
    assert(cyclo_stm32_timebase_micros_at_cycles(
        cyclo_test_dwt.CYCCNT - 144u, &captured_us));
    assert(captured_us == 7001u);
}

static void test_capture_fraction_and_bound(void)
{
    uint32_t captured_us = 0u;
    uint32_t now;

    test_setup(10u, 1000u);
    cyclo_stm32_timebase_init();
    cyclo_test_dwt.CYCCNT += (10u * 144u) + 37u;
    now = cyclo_test_dwt.CYCCNT;

    assert(cyclo_stm32_timebase_micros_at_cycles(
        now - ((2u * 144u) + 20u), &captured_us));
    assert(captured_us == 10008u);
    assert(cyclo_stm32_timebase_micros_at_cycles(
        now - 37u, &captured_us));
    assert(captured_us == 10010u);
    assert(cyclo_stm32_timebase_micros_at_cycles(
        now - 38u, &captured_us));
    assert(captured_us == 10009u);

    assert(!cyclo_stm32_timebase_micros_at_cycles(
        now - ((uint32_t)INT32_MAX + 1u), &captured_us));
    assert(captured_us == 10010u);
    assert(!cyclo_stm32_timebase_micros_at_cycles(now, NULL));
}

static void test_large_delta_fraction_carry(void)
{
    test_setup(0u, 1000u);
    cyclo_stm32_timebase_init();

    cyclo_test_dwt.CYCCNT += 143u;
    assert(cyclo_stm32_timebase_micros() == 0u);

    /*
     * Exercise the largest possible modulo delta while a 143-cycle fraction
     * is pending.  UINT32_MAX + 143 cycles is 29,826,162 us plus 110 cycles.
     */
    cyclo_test_dwt.CYCCNT += UINT32_MAX;
    assert(cyclo_stm32_timebase_micros() == 29826162u);
    cyclo_test_dwt.CYCCNT += 34u;
    assert(cyclo_stm32_timebase_micros() == 29826163u);
}

static void test_micros_and_cycle_wrap_together(void)
{
    uint32_t captured_us = 0u;
    const uint32_t tick_for_us_max_minus_7 = 420906795u;
    const uint32_t start_cycles = UINT32_MAX - 99u;

    test_setup(tick_for_us_max_minus_7, start_cycles);
    cyclo_stm32_timebase_init();

    cyclo_test_dwt.CYCCNT += 10u * 144u;
    assert(cyclo_stm32_timebase_micros() == 2u);
    assert(cyclo_stm32_timebase_micros_at_cycles(
        cyclo_test_dwt.CYCCNT - (5u * 144u), &captured_us));
    assert(captured_us == UINT32_MAX - 2u);
}

static void test_primask_restoration(void)
{
    test_setup(1u, 100u);
    test_primask = 1u;
    cyclo_stm32_timebase_init();
    assert(test_primask == 1u);

    cyclo_test_dwt.CYCCNT += 144u;
    assert(cyclo_stm32_timebase_micros() == 1001u);
    assert(test_primask == 1u);

    test_primask = 0u;
    cyclo_test_dwt.CYCCNT += 144u;
    assert(cyclo_stm32_timebase_micros() == 1002u);
    assert(test_primask == 0u);
    assert(test_disable_count == test_restore_count);
}

static void test_unavailable_then_reanchor(void)
{
    uint32_t captured_cycles = UINT32_MAX;
    uint32_t captured_us = 0u;

    test_setup(42u, 200u);
    cyclo_test_dwt.CTRL = DWT_CTRL_NOCYCCNT_Msk;
    cyclo_stm32_timebase_init();
    assert(!cyclo_stm32_timebase_has_cycle_counter());
    assert(!cyclo_stm32_timebase_capture_cycles(&captured_cycles));
    assert(captured_cycles == 0u);
    assert(cyclo_stm32_timebase_micros() == 42000u);
    assert(!cyclo_stm32_timebase_micros_at_cycles(100u,
                                                  &captured_us));
    assert(captured_us == 42000u);

    test_hal_tick = 43u;
    cyclo_test_dwt.CTRL &= ~DWT_CTRL_NOCYCCNT_Msk;
    cyclo_test_dwt.CYCCNT = 500u;
    assert(cyclo_stm32_timebase_has_cycle_counter());
    cyclo_test_dwt.CYCCNT += 144u;
    assert(cyclo_stm32_timebase_micros() == 43001u);
}

static void test_running_probe(void)
{
    uint32_t captured_cycles = UINT32_MAX;

    test_setup(0u, 0u);
    cyclo_stm32_timebase_init();
    assert(cyclo_stm32_timebase_capture_cycles(&captured_cycles));
    assert(captured_cycles == 0u);
    assert(!cyclo_stm32_timebase_capture_cycles(NULL));
    test_nop_advances_cycles = true;
    assert(cyclo_stm32_timebase_cycle_counter_running());
}

int main(int argc, char **argv)
{
    assert(argc == 2);

    if (strcmp(argv[1], "basic") == 0) {
        test_basic_accumulation();
    } else if (strcmp(argv[1], "wrap") == 0) {
        test_cycle_wrap_and_capture();
    } else if (strcmp(argv[1], "capture") == 0) {
        test_capture_fraction_and_bound();
    } else if (strcmp(argv[1], "large") == 0) {
        test_large_delta_fraction_carry();
    } else if (strcmp(argv[1], "micros-wrap") == 0) {
        test_micros_and_cycle_wrap_together();
    } else if (strcmp(argv[1], "primask") == 0) {
        test_primask_restoration();
    } else if (strcmp(argv[1], "fallback") == 0) {
        test_unavailable_then_reanchor();
    } else if (strcmp(argv[1], "running") == 0) {
        test_running_probe();
    } else {
        assert(!"unknown test scenario");
    }

    puts("cyclo_stm32_timebase test passed");
    return 0;
}
