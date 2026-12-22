#include "main.h"
#include "stm32h5xx_it.h"

#include "icm_boot_uart.h"

void NMI_Handler(void) { NVIC_SystemReset(); }
void HardFault_Handler(void) { NVIC_SystemReset(); }
void SysTick_Handler(void) { HAL_IncTick(); }

void UART5_IRQHandler(void)
{
    icm_boot_uart_irq_handler();
}
