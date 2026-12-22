/* SPDX-License-Identifier: Apache-2.0 */
#ifndef DXL_STM32_UART_DMAT_H
#define DXL_STM32_UART_DMAT_H

/* Include after the target USART LL header.
 * ES0565 Rev 8, 2.16.2: H562/H563/H573 stop issuing TX DMA requests if
 * DMAT is cleared and then set again. Keep it enabled between transfers,
 * including abort/suspend/reinit. The DMA channel itself is stopped/reset
 * by the caller, so leaving the peripheral request enabled cannot send data.
 * Toggling UE is unsuitable here because the receiver must remain active.
 * https://www.st.com/resource/en/errata_sheet/es0565-stm32h562xx563xx573xx-device-errata-stmicroelectronics.pdf
 */
static inline void dxl_stm32_uart_release_tx_request(USART_TypeDef *usart)
{
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx)
    (void)usart;
#else
    LL_USART_DisableDMAReq_TX(usart);
#endif
}
#endif
