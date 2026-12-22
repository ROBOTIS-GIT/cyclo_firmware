#ifndef TEST_FAKE_STM32C5XX_H
#define TEST_FAKE_STM32C5XX_H

#include <stdint.h>

#define __CORTEX_M 33U

#define DWT_CTRL_CYCCNTENA_Msk (1UL << 0)
#define DWT_CTRL_NOCYCCNT_Msk  (1UL << 25)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define SysTick_CTRL_ENABLE_Msk (1UL << 0)

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t CYCCNT;
} DWT_Type;

typedef struct {
    volatile uint32_t DEMCR;
} CoreDebug_Type;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
} SysTick_Type;

extern DWT_Type cyclo_test_dwt;
extern CoreDebug_Type cyclo_test_core_debug;
extern SysTick_Type cyclo_test_systick;
extern uint32_t SystemCoreClock;

#define DWT (&cyclo_test_dwt)
#define CoreDebug (&cyclo_test_core_debug)
#define SysTick (&cyclo_test_systick)

uint32_t cyclo_test_get_primask(void);
void cyclo_test_disable_irq(void);
void cyclo_test_set_primask(uint32_t value);
void cyclo_test_nop(void);

#define __get_PRIMASK() cyclo_test_get_primask()
#define __disable_irq() cyclo_test_disable_irq()
#define __set_PRIMASK(value) cyclo_test_set_primask(value)
#define __NOP() cyclo_test_nop()

#endif
