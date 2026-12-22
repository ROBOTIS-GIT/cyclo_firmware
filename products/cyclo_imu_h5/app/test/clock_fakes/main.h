#ifndef REV07_CLOCK_FAKE_MAIN_H
#define REV07_CLOCK_FAKE_MAIN_H
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
typedef struct { uint32_t mode, pull, af, speed, type; } GPIO_TypeDef;
typedef struct {
    uint32_t CR1, CR2, SMCR, DIER, CCER, BDTR, PSC, ARR, CCR1, RCR,
             CCMR1, CCMR2, CNT, EGR, SR;
} TIM_TypeDef;
extern GPIO_TypeDef fake_gpio;
extern TIM_TypeDef fake_tim;
extern uint32_t SystemCoreClock, fake_timer_hz, fake_sys_source;
extern bool fake_clock_enabled, fake_hse_ready, fake_pll_ready, fake_stuck, fake_block_gpio;
extern unsigned fake_nops;
#define GPIOA (&fake_gpio)
#define TIM1 (&fake_tim)
#define LL_GPIO_PIN_8 256u
#define LL_GPIO_MODE_ANALOG 3u
#define LL_GPIO_MODE_ALTERNATE 2u
#define LL_GPIO_PULL_NO 0u
#define LL_GPIO_OUTPUT_PUSHPULL 0u
#define LL_GPIO_SPEED_FREQ_LOW 0u
#define LL_GPIO_AF_1 1u
#define LL_RCC_SYS_CLKSOURCE_STATUS_PLL1 3u
#define LL_AHB2_GRP1_PERIPH_GPIOA 1u
#define LL_APB2_GRP1_PERIPH_TIM1 1u
#define TIM_CR1_ARPE 128u
#define TIM_CR1_CEN 1u
#define TIM_CCER_CC1E 1u
#define TIM_BDTR_MOE 32768u
#define TIM_CCMR1_OC1M_Pos 4u
#define TIM_CCMR1_OC1PE 8u
#define TIM_EGR_UG 1u
#define __NOP() (++fake_nops)
static inline uint32_t LL_RCC_GetSysClkSource(void) { return fake_sys_source; }
static inline bool LL_RCC_HSE_IsReady(void) { return fake_hse_ready; }
static inline bool LL_RCC_PLL1_IsReady(void) { return fake_pll_ready; }
static inline void LL_AHB2_GRP1_EnableClock(uint32_t x) { (void)x; }
static inline void LL_APB2_GRP1_EnableClock(uint32_t x) { (void)x; fake_clock_enabled = true; }
static inline bool LL_APB2_GRP1_IsEnabledClock(uint32_t x) { (void)x; return fake_clock_enabled; }
static inline void LL_APB2_GRP1_ForceReset(uint32_t x) { (void)x; }
static inline void LL_APB2_GRP1_ReleaseReset(uint32_t x) { (void)x; }
static inline void LL_GPIO_SetPinMode(GPIO_TypeDef *p, uint32_t pin, uint32_t v) {
    assert(pin == LL_GPIO_PIN_8);
    if (v == LL_GPIO_MODE_ALTERNATE) {
        assert(TIM1->CNT == 0u && TIM1->CCER == 0u && TIM1->BDTR == 0u);
        assert((TIM1->CR1 & TIM_CR1_CEN) == 0u);
    }
    if (!fake_block_gpio) p->mode = v;
}
#define CLOCK_FAKE_FIELD(name, field) \
static inline void LL_GPIO_Set##name(GPIO_TypeDef *p, uint32_t pin, uint32_t v) { (void)pin; p->field = v; } \
static inline uint32_t LL_GPIO_Get##name(GPIO_TypeDef *p, uint32_t pin) { (void)pin; return p->field; }
CLOCK_FAKE_FIELD(PinPull, pull)
CLOCK_FAKE_FIELD(PinOutputType, type)
CLOCK_FAKE_FIELD(PinSpeed, speed)
CLOCK_FAKE_FIELD(AFPin_8_15, af)
static inline uint32_t LL_GPIO_GetPinMode(GPIO_TypeDef *p, uint32_t pin) { (void)pin; return p->mode; }
static inline uint32_t LL_TIM_GetCounter(TIM_TypeDef *p) {
    if ((p->CR1 & TIM_CR1_CEN) && !fake_stuck) p->CNT = (p->CNT + 1u) % (p->ARR + 1u);
    return p->CNT;
}
#endif
