#include "icm_sensor_clock.h"
#include <stddef.h>
#include "main.h"
#include "stm32_system.h"

static bool prepared;
static bool running;
static bool output_state_unknown;

static bool source_valid(void)
{
    return SystemCoreClock == ICM_SENSOR_CLOCK_TIMER_INPUT_HZ &&
           LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PLL1 &&
           LL_RCC_HSE_IsReady() && LL_RCC_PLL1_IsReady() &&
           stm32_system_pclk2_timer_clock_hz() == ICM_SENSOR_CLOCK_TIMER_INPUT_HZ;
}

static bool pin_high_z(void)
{
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_8, LL_GPIO_MODE_ANALOG);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_8, LL_GPIO_PULL_NO);
    return LL_GPIO_GetPinMode(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_MODE_ANALOG &&
           LL_GPIO_GetPinPull(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_PULL_NO;
}

static bool pin_output(void)
{
    return LL_GPIO_GetPinMode(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_MODE_ALTERNATE &&
           LL_GPIO_GetAFPin_8_15(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_AF_1 &&
           LL_GPIO_GetPinPull(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_PULL_NO &&
           LL_GPIO_GetPinOutputType(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_OUTPUT_PUSHPULL &&
           LL_GPIO_GetPinSpeed(GPIOA, LL_GPIO_PIN_8) == LL_GPIO_SPEED_FREQ_LOW;
}

static void configure_stopped(void)
{
    TIM1->CR1 = TIM_CR1_ARPE;
    TIM1->CCER = 0u;
    TIM1->BDTR = 0u;
    TIM1->CR2 = 0u;
    TIM1->SMCR = 0u;
    TIM1->DIER = 0u;
    TIM1->PSC = 0u;
    TIM1->ARR = ICM_SENSOR_CLOCK_PERIOD_TICKS - 1u;
    TIM1->CCR1 = ICM_SENSOR_CLOCK_COMPARE;
    TIM1->RCR = 0u;
    TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
    TIM1->CCMR2 = 0u;
    TIM1->CNT = 0u;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0u;
}

static bool timer_valid(bool expect_running)
{
    return LL_APB2_GRP1_IsEnabledClock(LL_APB2_GRP1_PERIPH_TIM1) &&
           TIM1->CR1 == (TIM_CR1_ARPE | (expect_running ? TIM_CR1_CEN : 0u)) &&
           TIM1->CR2 == 0u && TIM1->SMCR == 0u && TIM1->DIER == 0u &&
           TIM1->CCER == (expect_running ? TIM_CCER_CC1E : 0u) &&
           TIM1->BDTR == (expect_running ? TIM_BDTR_MOE : 0u) &&
           TIM1->PSC == 0u && TIM1->ARR == ICM_SENSOR_CLOCK_PERIOD_TICKS - 1u &&
           TIM1->CCR1 == ICM_SENSOR_CLOCK_COMPARE && TIM1->RCR == 0u &&
           TIM1->CCMR1 == ((6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE) &&
           TIM1->CCMR2 == 0u &&
           (expect_running || TIM1->CNT == 0u);
}

static bool counter_progresses(void)
{
    const uint32_t first = LL_TIM_GetCounter(TIM1);
    for (uint32_t attempt = 0u; attempt < 64u; ++attempt) {
        __NOP();
        if (LL_TIM_GetCounter(TIM1) != first) return true;
    }
    return false;
}

bool icm_sensor_clock_prepare(void)
{
    if (running || output_state_unknown) return false;
    prepared = false;
    if (!source_valid()) return false;
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    if (!pin_high_z()) { output_state_unknown = true; return false; }
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_8, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetPinOutputType(GPIOA, LL_GPIO_PIN_8, LL_GPIO_OUTPUT_PUSHPULL);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
    LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_TIM1);
    LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_TIM1);
    configure_stopped();
    prepared = timer_valid(false);
    return prepared;
}

bool icm_sensor_clock_start(void *user)
{
    (void)user;
    if (!prepared || output_state_unknown || !source_valid()) return false;
    if (running) return icm_sensor_clock_is_running(NULL);
    configure_stopped();
    if (!timer_valid(false)) return false;
    /* The driver verifies pin 9 as CLKIN before invoking this callback.
     * Connect while stopped at CNT=0, then enable channel, MOE, and counter. */
    LL_GPIO_SetAFPin_8_15(GPIOA, LL_GPIO_PIN_8, LL_GPIO_AF_1);
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_8, LL_GPIO_MODE_ALTERNATE);
    if (!pin_output()) { output_state_unknown = !pin_high_z(); return false; }
    TIM1->CCER = TIM_CCER_CC1E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;
    running = timer_valid(true) && counter_progresses();
    if (!running) (void)icm_sensor_clock_stop(NULL);
    return running;
}

bool icm_sensor_clock_stop(void *user)
{
    (void)user;
    if (!prepared) return false;
    /* Disconnect the sensor before stopping the waveform. */
    const bool safe = pin_high_z();
    configure_stopped();
    running = false;
    output_state_unknown = !safe;
    return safe && timer_valid(false);
}

bool icm_sensor_clock_is_running(void *user)
{
    (void)user;
    if (output_state_unknown) return true;
    return prepared && running && source_valid() &&
           pin_output() && timer_valid(true) && counter_progresses();
}
