/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "dxl_stm32_uart_lpdma_tx_completion.h"

#include <limits.h>
#include <stddef.h>

dxl_stm32_uart_lpdma_tx_decision_t
dxl_stm32_uart_lpdma_classify_tx(
    const dxl_stm32_uart_lpdma_tx_observation_t *observation)
{
    if (observation == NULL ||
        !observation->busy ||
        observation->transitioning) {
        return DXL_STM32_UART_LPDMA_TX_NO_TRANSITION;
    }

    if (observation->dma_data_transfer_error ||
        observation->dma_update_link_error ||
        observation->dma_user_setting_error ||
        observation->staged_length == 0u ||
        observation->dma_remaining > observation->staged_length) {
        return DXL_STM32_UART_LPDMA_TX_MUST_ABORT;
    }

    if (!observation->usart_transfer_complete) {
        return DXL_STM32_UART_LPDMA_TX_NO_TRANSITION;
    }

    if (!observation->dma_transfer_complete ||
        observation->dma_remaining != 0u) {
        return DXL_STM32_UART_LPDMA_TX_MUST_ABORT;
    }

    return DXL_STM32_UART_LPDMA_TX_MAY_COMPLETE;
}

void dxl_stm32_uart_lpdma_tx_watch_start(dxl_stm32_uart_lpdma_tx_watch_t *watch,
                                         uint32_t now_ms, uint16_t length,
                                         uint32_t baud, uint32_t stall_ms)
{
    /* Ten bits per byte. The numerator fits in 32 bits for all uint16_t
     * lengths. Round up without adding a potentially large baud rate. */
    const uint32_t wire_ms = length && baud ? 1u + (10000u * length - 1u) / baud : 0u;
    watch->start_ms = watch->checked_ms = now_ms;
    watch->remaining = length;
    watch->budget_ms = stall_ms > UINT32_MAX - wire_ms ? UINT32_MAX : wire_ms + stall_ms;
}

bool dxl_stm32_uart_lpdma_tx_expired(dxl_stm32_uart_lpdma_tx_watch_t *watch,
                                     uint32_t now_ms, uint32_t remaining,
                                     uint32_t stall_ms)
{
    if (now_ms - watch->start_ms > watch->budget_ms) return true;
    if (now_ms - watch->checked_ms <= stall_ms) return false;
    if (remaining != 0u && remaining >= watch->remaining) return true;
    watch->remaining = (uint16_t)remaining;
    watch->checked_ms = now_ms;
    return false;
}

#define DXL_STM32_UART_LPDMA_FLUSH_POLLS_PER_MS 4096u
#define DXL_STM32_UART_LPDMA_FLUSH_MAX_POLLS 262144u

uint32_t dxl_stm32_uart_lpdma_timeout_us(uint32_t timeout_ms)
{
    if (timeout_ms > UINT32_MAX / 1000u) {
        return UINT32_MAX;
    }
    return timeout_ms * 1000u;
}

uint32_t dxl_stm32_uart_lpdma_flush_hard_poll_limit(uint32_t timeout_ms)
{
    uint32_t poll_limit;

    if (timeout_ms == 0u) {
        return 0u;
    }
    if (timeout_ms >
        DXL_STM32_UART_LPDMA_FLUSH_MAX_POLLS /
            DXL_STM32_UART_LPDMA_FLUSH_POLLS_PER_MS) {
        return DXL_STM32_UART_LPDMA_FLUSH_MAX_POLLS;
    }
    poll_limit = timeout_ms * DXL_STM32_UART_LPDMA_FLUSH_POLLS_PER_MS;
    return poll_limit == 0u ? 1u : poll_limit;
}
