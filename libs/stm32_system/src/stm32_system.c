#include "stm32_system.h"

#include <stddef.h>

#if defined(STM32H5xx)
#include "stm32h5xx_hal.h"
#include "stm32h5xx_ll_exti.h"
#include "stm32h5xx_ll_rcc.h"
#include "stm32h5xx_ll_tim.h"
#else
#include "stm32c5xx_hal.h"
#include "stm32c5xx_hal_rcc.h"
#include "stm32c5xx_ll_exti.h"
#include "stm32c5xx_ll_rcc.h"
#include "stm32c5xx_ll_tim.h"
#endif

#define STM32_SYSTEM_VECTOR_ALIGNMENT 128u
#define STM32_SYSTEM_NVIC_CLEAR_WORDS 8u
#define STM32_SYSTEM_SYSTICK_HZ 1000u

static bool stm32c5_clock_expected(uint32_t expected, uint32_t actual)
{
    return expected == STM32_SYSTEM_CLOCK_DONT_CARE || expected == actual;
}

static bool stm32_system_image_vector_valid(uint32_t image_base,
                                              uint32_t stack,
                                              uint32_t reset)
{
    if ((image_base % STM32_SYSTEM_VECTOR_ALIGNMENT) != 0u) {
        return false;
    }
    if (stack == 0u || stack == UINT32_MAX || (stack & 0x3u) != 0u) {
        return false;
    }
    if (reset == 0u || reset == UINT32_MAX || (reset & 0x1u) == 0u) {
        return false;
    }
    return true;
}

void stm32_system_clear_flash_empty_flag(void)
{
#if defined(FLASH_ACR_EMPTY)
    /*
     * Fresh STM32C5 debug/provisioning flows can leave EMPTY set. If it stays
     * set across reset, boot can enter system memory instead of user flash.
     */
    FLASH->ACR &= ~FLASH_ACR_EMPTY;
#endif
}

void stm32_system_mask_flash_ecc_nmi(void)
{
#if defined(SBS) && defined(SBS_ECCNMIR_ECCNMI_MASK_EN)
    /*
     * Bootloaders may probe erased or partially programmed metadata rows.
     * Masking the Flash double-ECC NMI avoids trapping in the weak NMI handler.
     */
    SBS->ECCNMIR |= SBS_ECCNMIR_ECCNMI_MASK_EN;
#endif
}

uint32_t stm32_system_pclk2_timer_clock_hz(void)
{
    uint32_t pclk_hz = HAL_RCC_GetPCLK2Freq();

#if defined(STM32H5xx)
    if (LL_RCC_GetAPB2Prescaler() != LL_RCC_APB2_DIV_1 &&
#else
    if (HAL_RCC_GetPCLK2Prescaler() != HAL_RCC_PCLK_PRESCALER1 &&
#endif
        pclk_hz <= (UINT32_MAX / 2u)) {
        pclk_hz *= 2u;
    }
    return pclk_hz;
}

static bool stm32_system_systick_reload(uint32_t cpu_hz, uint32_t *reload)
{
    uint64_t ticks;

    if (reload == NULL) {
        return false;
    }
    if (cpu_hz == 0u) {
        cpu_hz = SystemCoreClock;
    }
    if (cpu_hz == 0u) {
        return false;
    }

    ticks = ((uint64_t)cpu_hz + (STM32_SYSTEM_SYSTICK_HZ / 2u)) /
            STM32_SYSTEM_SYSTICK_HZ;
    if (ticks == 0u || ticks > ((uint64_t)SysTick_LOAD_RELOAD_Msk + 1u)) {
        return false;
    }

    *reload = (uint32_t)ticks - 1u;
    return true;
}

bool stm32_system_configure_systick_1ms(uint32_t cpu_hz,
                                          uint32_t priority)
{
    uint32_t reload;

    if (priority > STM32_SYSTEM_IRQ_PRIORITY_LOWEST ||
        !stm32_system_systick_reload(cpu_hz, &reload)) {
        return false;
    }

    SysTick->CTRL = 0u;
    SysTick->LOAD = reload;
    SysTick->VAL = 0u;
    NVIC_SetPriority(SysTick_IRQn, priority);
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
    return true;
}

bool stm32_system_systick_1ms_ready(uint32_t cpu_hz)
{
    uint32_t reload;
    const uint32_t required_ctrl = SysTick_CTRL_CLKSOURCE_Msk |
                                   SysTick_CTRL_TICKINT_Msk |
                                   SysTick_CTRL_ENABLE_Msk;

    return stm32_system_systick_reload(cpu_hz, &reload) &&
           SysTick->LOAD == reload &&
           (SysTick->CTRL & required_ctrl) == required_ctrl;
}

bool stm32_system_jump_to_image(uint32_t image_base,
                                  stm32_system_pre_jump_cb_t pre_jump,
                                  void *user)
{
    uint32_t app_stack = *(volatile uint32_t *)(uintptr_t)image_base;
    uint32_t app_reset =
        *(volatile uint32_t *)(uintptr_t)(image_base + sizeof(uint32_t));
    void (*app_entry)(void) = (void (*)(void))(uintptr_t)app_reset;

    if (!stm32_system_image_vector_valid(image_base, app_stack, app_reset)) {
        return false;
    }

    if (pre_jump != NULL) {
        pre_jump(user);
    }

    (void)HAL_DeInit();

    __disable_irq();
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL = 0u;
    for (uint32_t i = 0u; i < STM32_SYSTEM_NVIC_CLEAR_WORDS; i++) {
        NVIC->ICER[i] = 0xffffffffu;
        NVIC->ICPR[i] = 0xffffffffu;
    }

    SCB->VTOR = image_base;
    __set_CONTROL(0u);
#if defined(__ARM_FEATURE_CMSE) || defined(__ARM_ARCH_8M_MAIN__)
    __set_MSPLIM(0u);
    __set_PSPLIM(0u);
#endif
    __set_MSP(app_stack);
    __DSB();
    __ISB();
    __enable_irq();
    app_entry();

    while (1) {
    }
}

bool stm32_system_clock_capture(stm32_system_clock_snapshot_t *snapshot)
{
    uint32_t ready_flags = 0u;

    if (snapshot == NULL) {
        return false;
    }

    if (LL_RCC_HSE_IsReady() != 0u) {
        ready_flags |= STM32_SYSTEM_CLOCK_READY_HSE;
    }
#if defined(STM32H5xx)
    if (LL_RCC_PLL1_IsReady() != 0u) {
#else
    if (LL_RCC_PSIS_IsReady() != 0u) {
#endif
        ready_flags |= STM32_SYSTEM_CLOCK_READY_PSIS;
    }

    snapshot->system_core_clock_hz = SystemCoreClock;
#if defined(STM32H5xx)
    snapshot->sysclk_hz = HAL_RCC_GetSysClockFreq();
#else
    snapshot->sysclk_hz = HAL_RCC_GetSYSCLKFreq();
#endif
    snapshot->hclk_hz = HAL_RCC_GetHCLKFreq();
    snapshot->pclk1_hz = HAL_RCC_GetPCLK1Freq();
    snapshot->pclk2_hz = HAL_RCC_GetPCLK2Freq();
    snapshot->pclk3_hz = HAL_RCC_GetPCLK3Freq();
    snapshot->sysclk_source = LL_RCC_GetSysClkSource();
    snapshot->ready_flags = ready_flags;
    return true;
}

bool stm32_system_clock_expect_all_equal(
    stm32_system_clock_expectation_t *expectation,
    uint32_t clock_hz,
    uint32_t sysclk_source,
    uint32_t required_ready_flags)
{
    if (expectation == NULL) {
        return false;
    }

    expectation->system_core_clock_hz = clock_hz;
    expectation->sysclk_hz = clock_hz;
    expectation->hclk_hz = clock_hz;
    expectation->pclk1_hz = clock_hz;
    expectation->pclk2_hz = clock_hz;
    expectation->pclk3_hz = clock_hz;
    expectation->sysclk_source = sysclk_source;
    expectation->required_ready_flags = required_ready_flags;
    return true;
}

uint32_t stm32_system_clock_validate(
    const stm32_system_clock_expectation_t *expectation,
    stm32_system_clock_snapshot_t *snapshot)
{
    stm32_system_clock_snapshot_t actual;
    uint32_t faults = STM32_SYSTEM_CLOCK_FAULT_NONE;

    if (expectation == NULL) {
        return STM32_SYSTEM_CLOCK_FAULT_ARGUMENT;
    }

    if (!stm32_system_clock_capture(&actual)) {
        return STM32_SYSTEM_CLOCK_FAULT_ARGUMENT;
    }

    if (!stm32c5_clock_expected(expectation->system_core_clock_hz,
                                actual.system_core_clock_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_CORE;
    }
    if (!stm32c5_clock_expected(expectation->sysclk_hz, actual.sysclk_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_SYSCLK;
    }
    if (!stm32c5_clock_expected(expectation->hclk_hz, actual.hclk_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_HCLK;
    }
    if (!stm32c5_clock_expected(expectation->pclk1_hz, actual.pclk1_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_PCLK1;
    }
    if (!stm32c5_clock_expected(expectation->pclk2_hz, actual.pclk2_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_PCLK2;
    }
    if (!stm32c5_clock_expected(expectation->pclk3_hz, actual.pclk3_hz)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_PCLK3;
    }
    if (!stm32c5_clock_expected(expectation->sysclk_source,
                                actual.sysclk_source)) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_SOURCE;
    }
    if ((actual.ready_flags & expectation->required_ready_flags) !=
        expectation->required_ready_flags) {
        faults |= STM32_SYSTEM_CLOCK_FAULT_READY_FLAGS;
    }

    if (snapshot != NULL) {
        *snapshot = actual;
    }
    return faults;
}

bool stm32_system_configure_irq_priorities(
    const stm32_system_irq_priority_t *priorities,
    size_t priority_count)
{
    uint32_t grouping;

    if (priorities == NULL && priority_count != 0u) {
        return false;
    }

    grouping = NVIC_GetPriorityGrouping();
    for (size_t i = 0u; i < priority_count; i++) {
        NVIC_SetPriority(
            priorities[i].irqn,
            NVIC_EncodePriority(grouping,
                                priorities[i].preempt_priority,
                                priorities[i].sub_priority));
    }
    return true;
}

bool stm32_system_configure_gpio_exti_irq(uint32_t exti_line,
                                            uint32_t exti_port,
                                            uint32_t exti_gpio_line,
                                            IRQn_Type irqn,
                                            uint32_t trigger_mask,
                                            bool enable_irq)
{
    const uint32_t supported_triggers = STM32_SYSTEM_EXTI_TRIGGER_RISING |
                                        STM32_SYSTEM_EXTI_TRIGGER_FALLING;

    if (exti_line == 0u) {
        return false;
    }
    trigger_mask &= supported_triggers;
    if (enable_irq && trigger_mask == 0u) {
        return false;
    }

    LL_EXTI_DisableIT_0_31(exti_line);
    LL_EXTI_DisableRisingTrig_0_31(exti_line);
    LL_EXTI_DisableFallingTrig_0_31(exti_line);
    LL_EXTI_SetEXTISource(exti_port, exti_gpio_line);
    LL_EXTI_ClearRisingFlag_0_31(exti_line);
    LL_EXTI_ClearFallingFlag_0_31(exti_line);
    NVIC_ClearPendingIRQ(irqn);

    if (!enable_irq) {
        NVIC_DisableIRQ(irqn);
        return true;
    }

    if ((trigger_mask & STM32_SYSTEM_EXTI_TRIGGER_RISING) != 0u) {
        LL_EXTI_EnableRisingTrig_0_31(exti_line);
    }
    if ((trigger_mask & STM32_SYSTEM_EXTI_TRIGGER_FALLING) != 0u) {
        LL_EXTI_EnableFallingTrig_0_31(exti_line);
    }
    LL_EXTI_EnableIT_0_31(exti_line);
    NVIC_EnableIRQ(irqn);
    return true;
}

void stm32_system_stop_exti_irq(uint32_t exti_line, IRQn_Type irqn)
{
    if (exti_line != 0u) {
        LL_EXTI_DisableIT_0_31(exti_line);
        LL_EXTI_DisableRisingTrig_0_31(exti_line);
        LL_EXTI_DisableFallingTrig_0_31(exti_line);
        LL_EXTI_ClearRisingFlag_0_31(exti_line);
        LL_EXTI_ClearFallingFlag_0_31(exti_line);
    }
    NVIC_ClearPendingIRQ(irqn);
    NVIC_DisableIRQ(irqn);
}

bool stm32_system_configure_update_irq_timer(TIM_TypeDef *timer,
                                               IRQn_Type irqn,
                                               uint32_t timer_clock_hz,
                                               uint32_t update_hz,
                                               uint32_t max_period_ticks)
{
    uint32_t prescaler = 0u;
    uint32_t timer_tick_hz;
    uint32_t period_ticks;
    uint64_t max_timer_rate;

    if (timer == NULL || update_hz == 0u) {
        return false;
    }
    if (timer_clock_hz == 0u) {
        timer_clock_hz = SystemCoreClock;
    }
    if (max_period_ticks == 0u || max_period_ticks > UINT16_MAX) {
        max_period_ticks = UINT16_MAX;
    }

    max_timer_rate = (uint64_t)update_hz * (uint64_t)max_period_ticks;
    if (max_timer_rate != 0u && (uint64_t)timer_clock_hz > max_timer_rate) {
        prescaler = (uint32_t)(((uint64_t)timer_clock_hz + max_timer_rate - 1u) /
                               max_timer_rate);
        if (prescaler != 0u) {
            prescaler--;
        }
    }

    timer_tick_hz = timer_clock_hz / (prescaler + 1u);
    period_ticks = (timer_tick_hz + (update_hz / 2u)) / update_hz;
    if (period_ticks == 0u) {
        period_ticks = 1u;
    } else if (period_ticks > UINT16_MAX) {
        period_ticks = UINT16_MAX;
    }

    LL_TIM_DisableCounter(timer);
    LL_TIM_DisableIT_UPDATE(timer);
    LL_TIM_SetPrescaler(timer, prescaler);
    LL_TIM_SetAutoReload(timer, period_ticks - 1u);
    LL_TIM_SetCounter(timer, 0u);
    LL_TIM_GenerateEvent_UPDATE(timer);
    LL_TIM_ClearFlag_UPDATE(timer);
    LL_TIM_EnableIT_UPDATE(timer);
    NVIC_ClearPendingIRQ(irqn);
    NVIC_EnableIRQ(irqn);
    LL_TIM_EnableCounter(timer);
    return true;
}

void stm32_system_stop_update_irq_timer(TIM_TypeDef *timer, IRQn_Type irqn)
{
    if (timer != NULL) {
        LL_TIM_DisableCounter(timer);
        LL_TIM_DisableIT_UPDATE(timer);
        LL_TIM_ClearFlag_UPDATE(timer);
    }
    NVIC_ClearPendingIRQ(irqn);
    NVIC_DisableIRQ(irqn);
}
