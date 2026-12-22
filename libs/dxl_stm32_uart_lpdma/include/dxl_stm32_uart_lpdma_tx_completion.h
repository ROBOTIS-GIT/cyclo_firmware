/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * HAL-independent classification of an STM32 UART/LPDMA TX observation.
 */

#ifndef DXL_STM32_UART_LPDMA_TX_COMPLETION_H
#define DXL_STM32_UART_LPDMA_TX_COMPLETION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DXL_STM32_UART_LPDMA_TX_NO_TRANSITION = 0,
    DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
    DXL_STM32_UART_LPDMA_TX_MAY_COMPLETE,
} dxl_stm32_uart_lpdma_tx_decision_t;

typedef struct {
    bool busy;
    bool transitioning;
    bool usart_transfer_complete;
    bool dma_transfer_complete;
    bool dma_data_transfer_error;
    bool dma_update_link_error;
    bool dma_user_setting_error;
    uint32_t dma_remaining;
    uint16_t staged_length;
} dxl_stm32_uart_lpdma_tx_observation_t;

/*
 * A completion decision requires independent proof that both DMA and USART
 * finished the same non-empty transfer. DMA errors and impossible counters
 * abort immediately. An idle or already-claimed transition is never changed
 * by a stale observer.
 */
dxl_stm32_uart_lpdma_tx_decision_t
dxl_stm32_uart_lpdma_classify_tx(
    const dxl_stm32_uart_lpdma_tx_observation_t *observation);

/* The DMA can empty before the UART shifts the last byte. Bound both an
 * inactive DMA and the entire 8N1 frame, including that final UART drain. */
typedef struct {
    uint32_t start_ms;
    uint32_t checked_ms;
    uint32_t budget_ms;
    uint16_t remaining;
} dxl_stm32_uart_lpdma_tx_watch_t;

void dxl_stm32_uart_lpdma_tx_watch_start(dxl_stm32_uart_lpdma_tx_watch_t *watch,
                                         uint32_t now_ms, uint16_t length,
                                         uint32_t baud, uint32_t stall_ms);
bool dxl_stm32_uart_lpdma_tx_expired(dxl_stm32_uart_lpdma_tx_watch_t *watch,
                                     uint32_t now_ms, uint32_t remaining,
                                     uint32_t stall_ms);

/* Convert milliseconds to a saturating microsecond deadline. */
uint32_t dxl_stm32_uart_lpdma_timeout_us(uint32_t timeout_ms);

/*
 * Return a finite emergency poll limit for flush_tx. Normal completion is
 * governed by a real timebase deadline; this limit only guarantees escape if
 * that timebase stops advancing.
 */
uint32_t dxl_stm32_uart_lpdma_flush_hard_poll_limit(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
