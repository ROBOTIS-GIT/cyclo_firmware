#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"

/* Both images enter here from the CMSIS Reset_Handler, before C runtime
 * initialization. Keep PB15 driven low even on a direct loader-to-app jump.
 * Do not use globals, HAL timeouts or a separate input-mode transition. */
void __real_SystemInit(void);

void __wrap_SystemInit(void)
{
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);
  GPIOB->BSRR = GPIO_BSRR_BR15;
  GPIOB->OTYPER &= ~GPIO_OTYPER_OT15;
  GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE15_Msk) |
                 (1u << GPIO_MODER_MODE15_Pos);
  __DSB();
  __real_SystemInit();
}
