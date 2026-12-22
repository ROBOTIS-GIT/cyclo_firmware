#ifndef STM32_SYSTEM_H
#define STM32_SYSTEM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#if defined(STM32H5xx)
#include "stm32h5xx.h"
#elif defined(STM32C532xx) || defined(STM32C542xx) || defined(STM32C5xx)
#include "stm32c5xx.h"
#else
#error "stm32_system requires an STM32C5 or STM32H5 target macro"
#endif

#ifdef __cplusplus
extern "C" {
#endif

void stm32_system_clear_flash_empty_flag(void);
void stm32_system_mask_flash_ecc_nmi(void);
uint32_t stm32_system_pclk2_timer_clock_hz(void);

#define STM32_SYSTEM_IRQ_PRIORITY_LOWEST ((1u << __NVIC_PRIO_BITS) - 1u)

bool stm32_system_configure_systick_1ms(uint32_t cpu_hz,
                                          uint32_t priority);
bool stm32_system_systick_1ms_ready(uint32_t cpu_hz);

typedef void (*stm32_system_pre_jump_cb_t)(void *user);

bool stm32_system_jump_to_image(uint32_t image_base,
                                  stm32_system_pre_jump_cb_t pre_jump,
                                  void *user);

#define STM32_SYSTEM_CLOCK_DONT_CARE UINT32_MAX

#define STM32_SYSTEM_CLOCK_READY_HSE  (1u << 0)
#define STM32_SYSTEM_CLOCK_READY_PSIS (1u << 1)

#define STM32_SYSTEM_CLOCK_FAULT_NONE        0u
#define STM32_SYSTEM_CLOCK_FAULT_ARGUMENT    (1u << 0)
#define STM32_SYSTEM_CLOCK_FAULT_CORE        (1u << 1)
#define STM32_SYSTEM_CLOCK_FAULT_SYSCLK      (1u << 2)
#define STM32_SYSTEM_CLOCK_FAULT_HCLK        (1u << 3)
#define STM32_SYSTEM_CLOCK_FAULT_PCLK1       (1u << 4)
#define STM32_SYSTEM_CLOCK_FAULT_PCLK2       (1u << 5)
#define STM32_SYSTEM_CLOCK_FAULT_PCLK3       (1u << 6)
#define STM32_SYSTEM_CLOCK_FAULT_SOURCE      (1u << 7)
#define STM32_SYSTEM_CLOCK_FAULT_READY_FLAGS (1u << 8)

typedef struct {
    uint32_t system_core_clock_hz;
    uint32_t sysclk_hz;
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
    uint32_t pclk2_hz;
    uint32_t pclk3_hz;
    uint32_t sysclk_source;
    uint32_t ready_flags;
} stm32_system_clock_snapshot_t;

typedef struct {
    uint32_t system_core_clock_hz;
    uint32_t sysclk_hz;
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
    uint32_t pclk2_hz;
    uint32_t pclk3_hz;
    uint32_t sysclk_source;
    uint32_t required_ready_flags;
} stm32_system_clock_expectation_t;

bool stm32_system_clock_capture(stm32_system_clock_snapshot_t *snapshot);
bool stm32_system_clock_expect_all_equal(
    stm32_system_clock_expectation_t *expectation,
    uint32_t clock_hz,
    uint32_t sysclk_source,
    uint32_t required_ready_flags);
uint32_t stm32_system_clock_validate(
    const stm32_system_clock_expectation_t *expectation,
    stm32_system_clock_snapshot_t *snapshot);

typedef struct {
    IRQn_Type irqn;
    uint32_t preempt_priority;
    uint32_t sub_priority;
} stm32_system_irq_priority_t;

bool stm32_system_configure_irq_priorities(
    const stm32_system_irq_priority_t *priorities,
    size_t priority_count);

#define STM32_SYSTEM_EXTI_TRIGGER_RISING  (1u << 0)
#define STM32_SYSTEM_EXTI_TRIGGER_FALLING (1u << 1)

bool stm32_system_configure_gpio_exti_irq(uint32_t exti_line,
                                            uint32_t exti_port,
                                            uint32_t exti_gpio_line,
                                            IRQn_Type irqn,
                                            uint32_t trigger_mask,
                                            bool enable_irq);
void stm32_system_stop_exti_irq(uint32_t exti_line, IRQn_Type irqn);
bool stm32_system_configure_update_irq_timer(TIM_TypeDef *timer,
                                               IRQn_Type irqn,
                                               uint32_t timer_clock_hz,
                                               uint32_t update_hz,
                                               uint32_t max_period_ticks);
void stm32_system_stop_update_irq_timer(TIM_TypeDef *timer, IRQn_Type irqn);

#ifdef __cplusplus
}
#endif

#endif
