#include "main.h"
#include "stm32c5xx_it.h"

#include "hat_boot_uart.h"

void NMI_Handler(void)
{
    if (LL_RCC_IsActiveFlag_HSECSS() != 0u) {
        LL_RCC_ClearFlag_HSECSS();
    }
    if (LL_RCC_IsActiveFlag_LSECSS() != 0u) {
        LL_RCC_ClearFlag_LSECSS();
    }

    if (LL_FLASH_IsActiveFlag_ECCC(FLASH) != 0u) {
        LL_FLASH_ClearFlag_ECCC(FLASH);
    }
    if (LL_FLASH_IsActiveFlag_ECCD(FLASH) != 0u) {
        LL_FLASH_ClearFlag_ECCD(FLASH);
    }
}

void USART2_IRQHandler(void)
{
    hat_boot_uart_irq_handler();
}
