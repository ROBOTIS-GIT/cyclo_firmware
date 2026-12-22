/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "dxl_stm32_uart_lpdma_tx_completion.h"

static void require_decision(
    dxl_stm32_uart_lpdma_tx_decision_t actual,
    dxl_stm32_uart_lpdma_tx_decision_t expected,
    const char *message)
{
    if (actual != expected) {
        fprintf(stderr,
                "FAIL: %s (actual=%u expected=%u)\n",
                message,
                (unsigned)actual,
                (unsigned)expected);
        exit(1);
    }
}

static dxl_stm32_uart_lpdma_tx_decision_t reference_decision(
    const dxl_stm32_uart_lpdma_tx_observation_t *observation)
{
    if (!observation->busy || observation->transitioning) {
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

static dxl_stm32_uart_lpdma_tx_observation_t valid_completion(void)
{
    const dxl_stm32_uart_lpdma_tx_observation_t observation = {
        .busy = true,
        .transitioning = false,
        .usart_transfer_complete = true,
        .dma_transfer_complete = true,
        .dma_data_transfer_error = false,
        .dma_update_link_error = false,
        .dma_user_setting_error = false,
        .dma_remaining = 0u,
        .staged_length = 16u,
    };

    return observation;
}

static void test_named_safety_cases(void)
{
    dxl_stm32_uart_lpdma_tx_observation_t observation =
        valid_completion();

    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(NULL),
        DXL_STM32_UART_LPDMA_TX_NO_TRANSITION,
        "null observation cannot alter TX state");
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MAY_COMPLETE,
        "complete DMA and USART transfer may complete");

    observation.busy = false;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_NO_TRANSITION,
        "stale idle observer cannot complete");
    observation = valid_completion();
    observation.transitioning = true;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_NO_TRANSITION,
        "losing completion/abort racer cannot overwrite winner");

    observation = valid_completion();
    observation.dma_data_transfer_error = true;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "DMA data-transfer error aborts");
    observation = valid_completion();
    observation.dma_update_link_error = true;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "DMA update-link error aborts");
    observation = valid_completion();
    observation.dma_user_setting_error = true;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "DMA user-setting error aborts");

    observation = valid_completion();
    observation.staged_length = 0u;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "busy transfer with no staged packet aborts");
    observation = valid_completion();
    observation.dma_remaining = 17u;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "remaining count above staged length aborts");

    observation = valid_completion();
    observation.usart_transfer_complete = false;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_NO_TRANSITION,
        "DMA completion waits for final byte on wire");
    observation = valid_completion();
    observation.dma_transfer_complete = false;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "USART completion without DMA completion aborts");
    observation = valid_completion();
    observation.dma_remaining = 1u;
    require_decision(
        dxl_stm32_uart_lpdma_classify_tx(&observation),
        DXL_STM32_UART_LPDMA_TX_MUST_ABORT,
        "USART completion with a partial DMA block aborts");
}

static void test_exhaustive_boolean_and_counter_matrix(void)
{
    static const uint16_t staged_lengths[] = {
        0u, 1u, 16u, UINT16_MAX,
    };
    static const uint32_t remaining_counts[] = {
        0u, 1u, 16u, 17u, UINT16_MAX, UINT32_MAX,
    };
    uint32_t no_transition_count = 0u;
    uint32_t abort_count = 0u;
    uint32_t complete_count = 0u;

    for (uint32_t bits = 0u; bits < UINT32_C(128); bits++) {
        for (size_t staged_index = 0u;
             staged_index <
                 sizeof(staged_lengths) / sizeof(staged_lengths[0]);
             staged_index++) {
            for (size_t remaining_index = 0u;
                 remaining_index <
                     sizeof(remaining_counts) / sizeof(remaining_counts[0]);
                 remaining_index++) {
                const dxl_stm32_uart_lpdma_tx_observation_t observation = {
                    .busy = (bits & (UINT32_C(1) << 0)) != 0u,
                    .transitioning =
                        (bits & (UINT32_C(1) << 1)) != 0u,
                    .usart_transfer_complete =
                        (bits & (UINT32_C(1) << 2)) != 0u,
                    .dma_transfer_complete =
                        (bits & (UINT32_C(1) << 3)) != 0u,
                    .dma_data_transfer_error =
                        (bits & (UINT32_C(1) << 4)) != 0u,
                    .dma_update_link_error =
                        (bits & (UINT32_C(1) << 5)) != 0u,
                    .dma_user_setting_error =
                        (bits & (UINT32_C(1) << 6)) != 0u,
                    .dma_remaining =
                        remaining_counts[remaining_index],
                    .staged_length = staged_lengths[staged_index],
                };
                const dxl_stm32_uart_lpdma_tx_decision_t expected =
                    reference_decision(&observation);
                const dxl_stm32_uart_lpdma_tx_decision_t actual =
                    dxl_stm32_uart_lpdma_classify_tx(&observation);

                require_decision(
                    actual,
                    expected,
                    "exhaustive TX classification mismatch");
                if (actual == DXL_STM32_UART_LPDMA_TX_NO_TRANSITION) {
                    no_transition_count++;
                } else if (actual ==
                           DXL_STM32_UART_LPDMA_TX_MUST_ABORT) {
                    abort_count++;
                } else if (actual ==
                           DXL_STM32_UART_LPDMA_TX_MAY_COMPLETE) {
                    complete_count++;
                } else {
                    require_decision(
                        actual,
                        DXL_STM32_UART_LPDMA_TX_NO_TRANSITION,
                        "classifier returned an unknown decision");
                }
            }
        }
    }

    if (no_transition_count == 0u ||
        abort_count == 0u ||
        complete_count == 0u) {
        fprintf(stderr, "FAIL: exhaustive matrix missed an outcome\n");
        exit(1);
    }
}

static void require_budget(uint32_t actual,
                           uint32_t expected,
                           const char *message)
{
    if (actual != expected) {
        fprintf(stderr,
                "FAIL: %s (actual=%lu expected=%lu)\n",
                message,
                (unsigned long)actual,
                (unsigned long)expected);
        exit(1);
    }
}

static void test_tx_wire_time_and_stalls(void)
{
    static const uint32_t rates[] = {9600, 57600, 115200, 1000000, 2000000,
                                     3000000, 4000000, 4500000, 6000000};
    static const uint16_t sizes[] = {14, 75, 675, 1024, 1152};
    const uint32_t start = UINT32_MAX - 4u;
    dxl_stm32_uart_lpdma_tx_watch_t watch;
    for (unsigned r = 0; r < sizeof(rates) / sizeof(rates[0]); ++r) {
        for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
            const uint32_t wire = (sizes[i] * 10000u + rates[r] - 1u) / rates[r];
            dxl_stm32_uart_lpdma_tx_watch_start(&watch, start, sizes[i], rates[r], 5u);
            require_budget(watch.budget_ms, wire + 5u, "8N1 budget");
            for (uint32_t ms = 1; ms < wire; ++ms) {
                const uint32_t remaining = sizes[i] - ms * rates[r] / 10000u;
                require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + ms, remaining, 5u),
                               false, "healthy DMA across tick wrap");
            }
            require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + wire, 0u, 5u),
                           false, "DMA empty while UART still drains");
            require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + wire + 6u, 0u, 5u),
                           true, "missing USART TC has a finite deadline");
            dxl_stm32_uart_lpdma_tx_watch_start(&watch, start, sizes[i], rates[r], 5u);
            require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + 6u, sizes[i], 5u),
                           true, "frozen DMA does not get an entire frame budget");
        }
    }
    dxl_stm32_uart_lpdma_tx_watch_start(&watch, start, 675u, 9600u, 5u);
    require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + 6u, 670u, 5u),
                   false, "progress renews the inactivity window");
    require_budget(dxl_stm32_uart_lpdma_tx_expired(&watch, start + 12u, 670u, 5u),
                   true, "DMA stopped mid-frame");
    dxl_stm32_uart_lpdma_tx_watch_start(&watch, start, UINT16_MAX, 1u, UINT32_MAX);
    require_budget(watch.budget_ms, UINT32_MAX, "total budget saturates");
}

static void test_flush_deadlines_are_finite_and_saturating(void)
{
    require_budget(
        dxl_stm32_uart_lpdma_timeout_us(6u),
        6000u,
        "six-millisecond deadline");
    require_budget(
        dxl_stm32_uart_lpdma_timeout_us(UINT32_MAX),
        UINT32_MAX,
        "microsecond deadline saturates instead of wrapping");
    require_budget(
        dxl_stm32_uart_lpdma_flush_hard_poll_limit(6u),
        24576u,
        "six-millisecond emergency poll limit");
    require_budget(
        dxl_stm32_uart_lpdma_flush_hard_poll_limit(UINT32_MAX),
        262144u,
        "emergency poll limit is capped");
    require_budget(
        dxl_stm32_uart_lpdma_flush_hard_poll_limit(0u),
        0u,
        "zero timeout does not poll");
}

int main(void)
{
    test_named_safety_cases();
    test_exhaustive_boolean_and_counter_matrix();
    test_tx_wire_time_and_stalls();
    test_flush_deadlines_are_finite_and_saturating();
    puts("LPDMA TX completion tests passed");
    return 0;
}
