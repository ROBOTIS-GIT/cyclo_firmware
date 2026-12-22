#include "main.h"
#include "icm_sensor_clock.h"
#include <stdio.h>
GPIO_TypeDef fake_gpio;
TIM_TypeDef fake_tim;
uint32_t SystemCoreClock = 240000000u, fake_timer_hz = 240000000u, fake_sys_source = 3u;
bool fake_clock_enabled, fake_hse_ready = true, fake_pll_ready = true, fake_stuck, fake_block_gpio;
unsigned fake_nops;

int main(void)
{
    assert(!icm_sensor_clock_start(NULL));
    SystemCoreClock = 250000000u;
    assert(!icm_sensor_clock_prepare());
    SystemCoreClock = 240000000u;
    fake_timer_hz = 250000000u;
    assert(!icm_sensor_clock_prepare());
    fake_timer_hz = 240000000u;
    fake_hse_ready = false;
    assert(!icm_sensor_clock_prepare());
    fake_hse_ready = true;
    fake_pll_ready = false;
    assert(!icm_sensor_clock_prepare());
    fake_pll_ready = true;
    assert(icm_sensor_clock_prepare());
    assert(fake_gpio.mode == LL_GPIO_MODE_ANALOG && fake_tim.DIER == 0u);
    assert(icm_sensor_clock_start(NULL));
    assert(fake_gpio.af == 1u && fake_tim.ARR == 7499u && fake_tim.CCR1 == 3750u);
    assert(icm_sensor_clock_is_running(NULL));
    assert(!icm_sensor_clock_prepare());
    fake_tim.PSC = 1u;
    assert(!icm_sensor_clock_is_running(NULL));
    assert(icm_sensor_clock_stop(NULL));
    assert(fake_gpio.mode == LL_GPIO_MODE_ANALOG && fake_tim.CR1 == TIM_CR1_ARPE);
    assert(fake_tim.CCER == 0u && fake_tim.BDTR == 0u);
    fake_stuck = true;
    fake_nops = 0u;
    assert(!icm_sensor_clock_start(NULL));
    assert(fake_nops == 64u && fake_gpio.mode == LL_GPIO_MODE_ANALOG);
    fake_stuck = false;
    assert(icm_sensor_clock_start(NULL));
    fake_block_gpio = true;
    assert(!icm_sensor_clock_stop(NULL));
    assert(icm_sensor_clock_is_running(NULL));
    assert(!icm_sensor_clock_prepare());
    puts("PASS: REV07 PA8/TIM1 clock arithmetic, gating, source errors and bounded recovery");
    return 0;
}
