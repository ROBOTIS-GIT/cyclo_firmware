#include "dxl_stm32_uart_lpdma.h"
#include "dxl_stm32_uart_lpdma_tx_completion.h"

#include <string.h>

#include "cyclo_stm32_timebase.h"
#include "dxl_slave.h"

#if defined(STM32C532xx) || defined(STM32C542xx) || defined(STM32C5xx)
#include "stm32c5xx_hal.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_dma.h"
#include "stm32c5xx_ll_usart.h"
#elif defined(STM32H5xx)
#include "stm32h5xx_hal.h"
#include "stm32h5xx_ll_bus.h"
#include "stm32h5xx_ll_dma.h"
#include "stm32h5xx_ll_usart.h"
#include "stm32h5_dma_channel.h"
#else
#error "dxl_stm32_uart_lpdma requires an STM32 target macro"
#endif

#include "dxl_stm32_uart_dmat.h"
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
#include "dxl_lpdma_rx_ring.h"
static dxl_lpdma_rx_ring_t rx_ring;
static volatile bool rx_gap_pending;
static volatile uint16_t rx_gap_head;
#endif

#ifndef DXL_STM32_UART_LPDMA_FAST_RESPONSE_MIN_LEN
#define DXL_STM32_UART_LPDMA_FAST_RESPONSE_MIN_LEN 60u
#endif

#ifndef DXL_STM32_UART_LPDMA_PROFILE_MARKS
#define DXL_STM32_UART_LPDMA_PROFILE_MARKS 1
#endif

#ifndef DXL_STM32_UART_LPDMA_DIAGNOSTICS
#define DXL_STM32_UART_LPDMA_DIAGNOSTICS DXL_STM32_UART_LPDMA_PROFILE_MARKS
#endif

#ifndef DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
#define DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS 0
#endif

#ifndef DXL_STM32_UART_LPDMA_TX_STALL_TIMEOUT_MS
#define DXL_STM32_UART_LPDMA_TX_STALL_TIMEOUT_MS 5u
#endif

#ifndef DXL_STM32_UART_LPDMA_REACK_TIMEOUT_ITER
#define DXL_STM32_UART_LPDMA_REACK_TIMEOUT_ITER 10000u
#endif

#ifndef DXL_STM32_UART_LPDMA_WAIT_REACK_AFTER_RX_UNMUTE
#define DXL_STM32_UART_LPDMA_WAIT_REACK_AFTER_RX_UNMUTE false
#endif

#ifndef DXL_STM32_UART_LPDMA_MUTE_RX_DURING_TX
#define DXL_STM32_UART_LPDMA_MUTE_RX_DURING_TX true
#endif

#ifndef DXL_STM32_UART_LPDMA_FLUSH_RX_AFTER_TX
#define DXL_STM32_UART_LPDMA_FLUSH_RX_AFTER_TX true
#endif

typedef struct {
    uint32_t usart_clock_hz;
    uint32_t oversampling;
    uint32_t tx_stall_timeout_ms;
    uint32_t reack_timeout_iter;
    uint16_t fast_response_min_len;
    bool wait_reack_after_rx_unmute;
    bool mute_rx_during_tx;
    bool flush_rx_after_tx;
} dxl_stm32_uart_lpdma_runtime_profile_t;

static dxl_stm32_uart_lpdma_config_t lpdma_cfg;
static dxl_stm32_uart_lpdma_runtime_profile_t lpdma_uart_runtime_profile = {
    .usart_clock_hz = 0u,
    .oversampling = 0u,
    .tx_stall_timeout_ms = DXL_STM32_UART_LPDMA_TX_STALL_TIMEOUT_MS,
    .reack_timeout_iter = DXL_STM32_UART_LPDMA_REACK_TIMEOUT_ITER,
    .fast_response_min_len = DXL_STM32_UART_LPDMA_FAST_RESPONSE_MIN_LEN,
    .wait_reack_after_rx_unmute = DXL_STM32_UART_LPDMA_WAIT_REACK_AFTER_RX_UNMUTE,
    .mute_rx_during_tx = DXL_STM32_UART_LPDMA_MUTE_RX_DURING_TX,
    .flush_rx_after_tx = DXL_STM32_UART_LPDMA_FLUSH_RX_AFTER_TX,
};

static uint8_t *rx_buf;
static uint8_t *tx_buf;
static uint16_t rx_buf_size;
static uint16_t tx_buf_size;
static volatile uint16_t rx_tail;
#if DXL_UART_RX_END_TIMESTAMP
/* Remaining bytes from the consumer cursor to the most recent IDLE boundary.
 * Crossing the boundary invalidates it, including across DMA ring wrap. */
static volatile int32_t rx_idle_distance = -1;
static volatile uint32_t rx_idle_us;
static uint32_t rx_char_us;

static bool lpdma_rx_end_time_us(dxl_hal_t *hal, uint32_t *timestamp)
{
    (void)hal;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool matched = rx_idle_distance == 0;
    if (matched) *timestamp = rx_idle_us;
    __set_PRIMASK(mask);
    return matched;
}
#endif
static volatile bool tx_busy_flag;
static volatile uint32_t tx_generation;
static volatile dxl_stm32_uart_lpdma_tx_state_t tx_state =
    DXL_STM32_UART_LPDMA_TX_IDLE;
static volatile bool tx_transitioning;
static volatile bool rx_dma_active;
static uint32_t current_baudrate;
static dxl_stm32_uart_lpdma_tx_watch_t tx_watch;
static uint16_t tx_staged_len;
static uint32_t tx_profile_rx_idle_cycle;
static bool tx_profile_is_fast;
static dxl_stm32_uart_lpdma_diagnostics_t lpdma_diag;
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
static dxl_stm32_uart_lpdma_profile_t lpdma_profile;
static uint32_t lpdma_profile_event_cycles[128];
static bool lpdma_profile_current_is_fast;
#endif
static bool lpdma_configured;

#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
#define LPDMA_LATENCY_VALID_ENABLED          (1u << 0)
#define LPDMA_LATENCY_VALID_FOREGROUND       (1u << 1)
#define LPDMA_LATENCY_VALID_FAST_BULK        (1u << 2)
#define LPDMA_LATENCY_VALID_UNMATCHED        (1u << 3)
#define LPDMA_LATENCY_VALID_IDLE_OVERWRITTEN (1u << 4)
#define LPDMA_LATENCY_VALID_UART_RX_ERROR    (1u << 5)
#define LPDMA_LATENCY_VALID_SATURATED        (1u << 6)

static volatile dxl_stm32_uart_lpdma_latency_diagnostics_t
    lpdma_latency_diag;
static volatile uint32_t lpdma_latency_idle_generation;
static volatile uint32_t lpdma_latency_idle_cycle;
static volatile uint32_t lpdma_latency_foreground_generation;
static volatile uint16_t lpdma_latency_idle_head;
static volatile bool lpdma_latency_idle_valid;
#endif

static void lpdma_enable_dma_clocks(void)
{
#if defined(STM32C532xx) || defined(STM32C542xx) || defined(STM32C5xx)
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_LPDMA1 |
                             LL_AHB1_GRP1_PERIPH_LPDMA2);
#elif defined(STM32H5xx)
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPDMA1);
#if defined(LL_AHB1_GRP1_PERIPH_GPDMA2)
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_GPDMA2);
#endif
#endif
}

static uint32_t lpdma_default_u32(uint32_t value, uint32_t fallback)
{
    return value != 0u ? value : fallback;
}

static uint16_t lpdma_default_u16(uint16_t value, uint16_t fallback)
{
    return value != 0u ? value : fallback;
}

static bool lpdma_config_is_valid(const dxl_stm32_uart_lpdma_config_t *config)
{
    return config != NULL &&
           config->usart != NULL &&
           config->tx_channel != NULL &&
           config->rx_channel != NULL &&
           config->usart_clock_hz != 0u &&
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
           config->rx_lli_reg != NULL && config->rx_lli_reg() != NULL &&
           !config->flush_rx_after_tx && !config->mute_rx_during_tx &&
#endif
           config->rx_buffer != NULL &&
           config->rx_buffer_size > 0u &&
           config->tx_buffer != NULL &&
           config->tx_buffer_size > 0u;
}

static bool lpdma_apply_config(const dxl_stm32_uart_lpdma_config_t *config)
{
    if (!lpdma_config_is_valid(config)) {
        lpdma_configured = false;
        rx_buf = NULL;
        tx_buf = NULL;
        rx_buf_size = 0u;
        tx_buf_size = 0u;
        return false;
    }

    lpdma_cfg = *config;
    rx_buf = lpdma_cfg.rx_buffer;
    tx_buf = lpdma_cfg.tx_buffer;
    rx_buf_size = lpdma_cfg.rx_buffer_size;
    tx_buf_size = lpdma_cfg.tx_buffer_size;
    lpdma_uart_runtime_profile.usart_clock_hz = lpdma_cfg.usart_clock_hz;
    lpdma_uart_runtime_profile.oversampling = lpdma_cfg.oversampling;
    lpdma_uart_runtime_profile.tx_stall_timeout_ms =
        lpdma_default_u32(lpdma_cfg.tx_stall_timeout_ms,
                          DXL_STM32_UART_LPDMA_TX_STALL_TIMEOUT_MS);
    lpdma_uart_runtime_profile.reack_timeout_iter =
        lpdma_default_u32(lpdma_cfg.reack_timeout_iter,
                          DXL_STM32_UART_LPDMA_REACK_TIMEOUT_ITER);
    lpdma_uart_runtime_profile.fast_response_min_len =
        lpdma_default_u16(lpdma_cfg.fast_response_min_len,
                          DXL_STM32_UART_LPDMA_FAST_RESPONSE_MIN_LEN);
    lpdma_uart_runtime_profile.wait_reack_after_rx_unmute =
        lpdma_cfg.wait_reack_after_rx_unmute;
    lpdma_uart_runtime_profile.mute_rx_during_tx = lpdma_cfg.mute_rx_during_tx;
    lpdma_uart_runtime_profile.flush_rx_after_tx = lpdma_cfg.flush_rx_after_tx;
    lpdma_configured = true;
    return true;
}

static uint32_t *lpdma_rx_lli_reg(void)
{
    return lpdma_cfg.rx_lli_reg != NULL ? lpdma_cfg.rx_lli_reg() : NULL;
}

static uint32_t lpdma_cycle_now(void)
{
    return cyclo_stm32_timebase_cycles_now();
}

#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
static void lpdma_latency_mark_saturated(void)
{
    lpdma_latency_diag.validity_flags |= LPDMA_LATENCY_VALID_SATURATED;
}

static void lpdma_latency_increment(volatile uint32_t *value)
{
    if (*value != UINT32_MAX) {
        (*value)++;
    } else {
        lpdma_latency_mark_saturated();
    }
}

static void lpdma_latency_observe(volatile uint32_t *count,
                                  volatile uint32_t *min_cycles,
                                  volatile uint32_t *max_cycles,
                                  uint32_t delta_cycles)
{
    if (*count == 0u || delta_cycles < *min_cycles) {
        *min_cycles = delta_cycles;
    }
    if (*count == 0u || delta_cycles > *max_cycles) {
        *max_cycles = delta_cycles;
    }
    lpdma_latency_increment(count);
}

static uint32_t lpdma_latency_next_generation(uint32_t generation)
{
    generation++;
    return generation != 0u ? generation : 1u;
}

static void lpdma_latency_note_idle(uint32_t cycle,
                                    uint16_t head,
                                    bool valid)
{
    if (lpdma_latency_idle_generation !=
        lpdma_latency_foreground_generation) {
        lpdma_latency_increment(&lpdma_latency_diag.overwritten_idle_count);
        lpdma_latency_diag.validity_flags |=
            LPDMA_LATENCY_VALID_IDLE_OVERWRITTEN;
    }
    lpdma_latency_idle_generation =
        lpdma_latency_next_generation(lpdma_latency_idle_generation);
    lpdma_latency_idle_cycle = cycle;
    lpdma_latency_idle_head = head;
    lpdma_latency_idle_valid = valid;
    if (!valid) {
        lpdma_latency_diag.validity_flags |=
            LPDMA_LATENCY_VALID_UART_RX_ERROR;
    }
}

static void lpdma_latency_note_foreground(uint16_t pending,
                                          uint16_t current_rx_head,
                                          uint32_t cycle)
{
    const bool idle_matches_packet =
        pending != 0u &&
        lpdma_latency_idle_generation != 0u &&
        lpdma_latency_idle_head == current_rx_head;

    if (idle_matches_packet &&
        lpdma_latency_foreground_generation !=
            lpdma_latency_idle_generation) {
        lpdma_latency_foreground_generation =
            lpdma_latency_idle_generation;
        if (lpdma_latency_idle_valid) {
            lpdma_latency_observe(
                &lpdma_latency_diag.foreground_count,
                &lpdma_latency_diag.foreground_min_cycles,
                &lpdma_latency_diag.foreground_max_cycles,
                cycle - lpdma_latency_idle_cycle);
            lpdma_latency_diag.validity_flags |=
                LPDMA_LATENCY_VALID_FOREGROUND;
        }
    }
}

static void lpdma_latency_note_dma_enabled(uint16_t response_length,
                                          uint16_t current_rx_head,
                                          uint32_t cycle)
{
    /*
     * A single-device Fast Bulk 84:40 reply is exactly 52 bytes. The
     * characterization runner sends no other 52-byte response, so matching
     * by response size here avoids enabling the broad fast-engine profiler.
     */
    if (response_length != 52u) {
        return;
    }

    if (lpdma_latency_idle_generation != 0u &&
        lpdma_latency_idle_head == current_rx_head &&
        lpdma_latency_idle_valid) {
        lpdma_latency_observe(
            &lpdma_latency_diag.fast_bulk_count,
            &lpdma_latency_diag.fast_bulk_min_cycles,
            &lpdma_latency_diag.fast_bulk_max_cycles,
            cycle - lpdma_latency_idle_cycle);
        lpdma_latency_diag.validity_flags |=
            LPDMA_LATENCY_VALID_FAST_BULK;
    } else {
        lpdma_latency_increment(
            &lpdma_latency_diag.unmatched_fast_bulk_count);
        lpdma_latency_diag.validity_flags |=
            LPDMA_LATENCY_VALID_UNMATCHED;
    }
}
#endif

#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
static uint8_t lpdma_profile_context(uint16_t length)
{
    if (length <= 64u) {
        return 0u;
    }
    if (length <= 128u) {
        return 1u;
    }
    return 2u;
}

static bool lpdma_profile_instruction_is_fast(uint16_t instruction)
{
    return instruction == DXL_INST_FAST_SYNC_READ ||
           instruction == DXL_INST_FAST_BULK_READ ||
           instruction == DXL_INST_FAST_SYNC_OPT;
}

static void lpdma_profile_note_instruction(uint16_t instruction)
{
    lpdma_profile_current_is_fast = lpdma_profile_instruction_is_fast(instruction);
}

static void lpdma_profile_publish_event(uint16_t event, uint32_t cycle)
{
    lpdma_profile.last_profile_event = event;
    lpdma_profile.last_profile_cycle = cycle;
}
#endif

#if DXL_STM32_UART_LPDMA_DIAGNOSTICS || DXL_STM32_UART_LPDMA_PROFILE_MARKS
static void lpdma_observe_delta(uint32_t *count,
                             uint32_t *min_cycles,
                             uint32_t *max_cycles,
                             uint32_t delta_cycles)
{
    if (count == NULL || min_cycles == NULL || max_cycles == NULL) {
        return;
    }
    if (*count == 0u || delta_cycles < *min_cycles) {
        *min_cycles = delta_cycles;
    }
    if (*count == 0u || delta_cycles > *max_cycles) {
        *max_cycles = delta_cycles;
    }
    (*count)++;
}
#endif

#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
static void lpdma_record_tx_start_idle_delta(uint32_t delta_cycles)
{
    lpdma_observe_delta(&lpdma_diag.tx_start_idle_delta_count,
                     &lpdma_diag.tx_start_idle_delta_min_cycles,
                     &lpdma_diag.tx_start_idle_delta_max_cycles,
                     delta_cycles);
}

static void lpdma_record_tx_dma_idle_delta(uint32_t delta_cycles)
{
    lpdma_observe_delta(&lpdma_diag.tx_dma_enable_idle_delta_count,
                     &lpdma_diag.tx_dma_enable_idle_delta_min_cycles,
                     &lpdma_diag.tx_dma_enable_idle_delta_max_cycles,
                     delta_cycles);
}
#endif

#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
static void lpdma_record_profile_tx_context(uint16_t length, uint32_t delta_cycles)
{
    uint8_t ctx = lpdma_profile_context(length);
    lpdma_observe_delta(&lpdma_profile.tx_ctx_idle_delta_count[ctx],
                     &lpdma_profile.tx_ctx_idle_delta_min_cycles[ctx],
                     &lpdma_profile.tx_ctx_idle_delta_max_cycles[ctx],
                     delta_cycles);
}

static void lpdma_record_profile_dma_context(uint16_t length, uint32_t delta_cycles)
{
    uint8_t ctx = lpdma_profile_context(length);
    lpdma_observe_delta(&lpdma_profile.dma_ctx_idle_delta_count[ctx],
                     &lpdma_profile.dma_ctx_idle_delta_min_cycles[ctx],
                     &lpdma_profile.dma_ctx_idle_delta_max_cycles[ctx],
                     delta_cycles);
}

static void lpdma_record_profile_complete_context(uint16_t length, uint32_t delta_cycles)
{
    uint8_t ctx = lpdma_profile_context(length);
    lpdma_observe_delta(&lpdma_profile.complete_ctx_idle_delta_count[ctx],
                     &lpdma_profile.complete_ctx_idle_delta_min_cycles[ctx],
                     &lpdma_profile.complete_ctx_idle_delta_max_cycles[ctx],
                     delta_cycles);
}

static uint32_t lpdma_profile_cycle(uint16_t event)
{
    return (event < (uint16_t)(sizeof(lpdma_profile_event_cycles) /
                               sizeof(lpdma_profile_event_cycles[0]))) ?
           lpdma_profile_event_cycles[event] :
           0u;
}
#endif

static uint32_t lpdma_tx_stall_timeout_ms(void)
{
    return lpdma_uart_runtime_profile.tx_stall_timeout_ms;
}

static uint32_t lpdma_reack_timeout_iter(void)
{
    return lpdma_uart_runtime_profile.reack_timeout_iter;
}

static uint16_t rx_dma_head(void)
{
    uint32_t remaining;

    if (!lpdma_configured || rx_buf_size == 0u) {
        return 0u;
    }
    remaining = LL_DMA_GetBlkDataLength(lpdma_cfg.rx_channel);
    if (remaining == 0u || remaining > rx_buf_size) {
        return 0u;
    }
    return (uint16_t)(rx_buf_size - remaining);
}

/* The position alone is useful for IDLE telemetry. It must never advance
 * the foreground observer or acknowledge a DMA event in the UART ISR. */
static uint16_t rx_position_pending(void)
{
    uint16_t head = rx_dma_head();
    uint16_t tail = rx_tail;
    if (rx_buf_size == 0u) {
        return 0u;
    }
    return (head >= tail) ? (uint16_t)(head - tail)
                          : (uint16_t)(rx_buf_size - tail + head);
}

#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
void dxl_stm32_uart_lpdma_rx_dma_irq_handler(void)
{
    (void)dxl_lpdma_ring_claim_tc(&rx_ring, lpdma_cfg.rx_channel);
}

static uint16_t ring_pending(void)
{
    if (!rx_dma_active) return 0u;
    const uint16_t pending = dxl_lpdma_ring_pending(&rx_ring, lpdma_cfg.rx_channel, rx_buf_size);
    return rx_gap_pending ? 0u : pending;
}
#else
#define ring_pending rx_position_pending
#endif

static void lpdma_record_rx_errors(uint32_t status)
{
    uint32_t error_flags = 0u;
    if ((status & USART_ISR_ORE) != 0u) {
        LL_USART_ClearFlag_ORE(lpdma_cfg.usart);
        lpdma_diag.overrun_error_count++;
        lpdma_diag.rx_error_count++;
        error_flags |= 0x01u;
    }
    if ((status & USART_ISR_FE) != 0u) {
        LL_USART_ClearFlag_FE(lpdma_cfg.usart);
        lpdma_diag.framing_error_count++;
        lpdma_diag.rx_error_count++;
        error_flags |= 0x02u;
    }
    if ((status & USART_ISR_NE) != 0u) {
        LL_USART_ClearFlag_NE(lpdma_cfg.usart);
        lpdma_diag.noise_error_count++;
        lpdma_diag.rx_error_count++;
        error_flags |= 0x04u;
    }
    LL_USART_RequestRxDataFlush(lpdma_cfg.usart);
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    lpdma_diag.last_error_cycle = lpdma_cycle_now();
#endif
#if DXL_UART_RX_END_TIMESTAMP
    rx_idle_distance = -1;
#endif
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    /* The DMA can stay enabled across a line error. Mark the observed
     * boundary and let the foreground invalidate the borrowed packet. */
    rx_gap_head = rx_dma_head();
    rx_gap_pending = true;
#endif
    lpdma_diag.last_error_flags = error_flags;
}

/* Both the UART ISR and foreground can service these flags. Keep the
 * normal case to one status read and recheck a fault under the lock. */
static inline bool lpdma_service_rx_errors(void)
{
    const uint32_t errors = USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE;
    if ((lpdma_cfg.usart->ISR & errors) == 0u) return false;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t status = lpdma_cfg.usart->ISR & errors;
    if (status != 0u) lpdma_record_rx_errors(status);
    __set_PRIMASK(mask);
    return status != 0u;
}

static void lpdma_stop_rx_dma(void)
{
    if (!lpdma_configured) {
        return;
    }

#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    LL_DMA_DisableIT_TC(lpdma_cfg.rx_channel);
#endif
    LL_USART_DisableDMAReq_RX(lpdma_cfg.usart);
    if (LL_DMA_IsEnabledChannel(lpdma_cfg.rx_channel) != 0u) {
        LL_DMA_DisableChannel(lpdma_cfg.rx_channel);
    }
    LL_DMA_ClearFlag(lpdma_cfg.rx_channel, LL_DMA_FLAG_ALL);
    rx_dma_active = false;
}

static void lpdma_start_rx_dma(void)
{
    uint32_t *lli = lpdma_rx_lli_reg();

    if (!lpdma_configured) {
        return;
    }

    if (rx_dma_active || LL_DMA_IsEnabledChannel(lpdma_cfg.rx_channel) != 0u) {
        lpdma_diag.rx_dma_recovery_count++;
    }
    lpdma_stop_rx_dma();
#if DXL_UART_RX_END_TIMESTAMP
    rx_idle_distance = -1;
#endif
    rx_tail = 0u;
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    rx_gap_pending = false;
    dxl_lpdma_ring_reset(&rx_ring);
    NVIC_ClearPendingIRQ(lpdma_cfg.rx_irqn);
    /* A self-linked queue never ends. Count the first block too. */
    const uint32_t event = LL_DMA_LINKEDLIST_XFER_EVENT_BLOCK;
#else
    memset(rx_buf, 0, rx_buf_size);
    const uint32_t event = LL_DMA_LINKEDLIST_XFER_EVENT_Q;
#endif

    LL_DMA_SetPeriphRequest(lpdma_cfg.rx_channel, lpdma_cfg.rx_request);
    LL_DMA_SetTransferEventMode(lpdma_cfg.rx_channel, event);
    LL_DMA_ConfigTransfer(lpdma_cfg.rx_channel,
                          LL_DMA_SRC_ADDR_FIXED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                          LL_DMA_DEST_ADDR_INCREMENTED | LL_DMA_DEST_DATA_WIDTH_BYTE);
    LL_DMA_SetBlkDataLength(lpdma_cfg.rx_channel, rx_buf_size);
    LL_DMA_ConfigAddresses(lpdma_cfg.rx_channel,
                           (uint32_t)&lpdma_cfg.usart->RDR,
                           (uint32_t)rx_buf);

    if (lli != NULL) {
        lli[LL_DMA_NODE_CTR1_REG_OFFSET] = LL_DMA_SRC_ADDR_FIXED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                                           LL_DMA_DEST_ADDR_INCREMENTED | LL_DMA_DEST_DATA_WIDTH_BYTE;
        lli[LL_DMA_NODE_CTR2_REG_OFFSET] = lpdma_cfg.rx_request |
                                           LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
        lli[LL_DMA_NODE_CBR1_REG_OFFSET] = rx_buf_size;
        lli[LL_DMA_NODE_CSAR_REG_OFFSET] = (uint32_t)&lpdma_cfg.usart->RDR;
        lli[LL_DMA_NODE_CDAR_REG_OFFSET] = (uint32_t)rx_buf;
        lli[LL_DMA_NODE_CLLR_REG_OFFSET] = LL_DMA_UPDATE_ALL | ((uint32_t)lli & DMA_CLLR_LA);
        LL_DMA_SetLinkedListBaseAddr(lpdma_cfg.rx_channel, (uint32_t)lli);
        LL_DMA_ConfigLinkUpdate(lpdma_cfg.rx_channel, LL_DMA_UPDATE_ALL, (uint32_t)lli);
    }

    LL_USART_ClearFlag_FE(lpdma_cfg.usart);
    LL_USART_ClearFlag_NE(lpdma_cfg.usart);
    LL_USART_ClearFlag_ORE(lpdma_cfg.usart);
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    LL_DMA_EnableIT_TC(lpdma_cfg.rx_channel);
    NVIC_EnableIRQ(lpdma_cfg.rx_irqn);
#endif
    LL_USART_EnableDMAReq_RX(lpdma_cfg.usart);
    LL_DMA_EnableChannel(lpdma_cfg.rx_channel);
    rx_dma_active = true;
}

#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
static void lpdma_release_rx_window(void)
{
    rx_ring.consumed = rx_ring.producer.produced_count;
    rx_tail = rx_ring.producer.head;
    rx_ring.state = CYCLO_DMA_RING_READY;
}
#endif

static void lpdma_align_rx_tail(void)
{
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    if (!rx_dma_active) return;
    (void)ring_pending();
    if (!rx_gap_pending && rx_ring.state == CYCLO_DMA_RING_READY) {
        lpdma_release_rx_window();
    } else {
        /* An explicit flush at an uncertain boundary needs a new epoch. */
        lpdma_start_rx_dma();
    }
#else
    rx_tail = rx_dma_head();
#endif
}

static void lpdma_ensure_rx_dma_active(void)
{
    if (!lpdma_configured) {
        return;
    }

    if (!rx_dma_active || LL_DMA_IsEnabledChannel(lpdma_cfg.rx_channel) == 0u) {
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
        /* An ISR may request a restart, never replace a borrowed RX epoch. */
        rx_gap_pending = true;
#else
        lpdma_start_rx_dma();
#endif
    }
}

static void lpdma_restore_rx_after_tx(void)
{
    uint32_t timeout = lpdma_reack_timeout_iter();

    if (lpdma_uart_runtime_profile.flush_rx_after_tx) {
        LL_USART_RequestRxDataFlush(lpdma_cfg.usart);
#if DXL_UART_RX_END_TIMESTAMP
        rx_idle_distance = -1;
#endif
        lpdma_align_rx_tail();
        LL_USART_ClearFlag_ORE(lpdma_cfg.usart);
        LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    }
    LL_USART_EnableDirectionRx(lpdma_cfg.usart);
    if (lpdma_uart_runtime_profile.wait_reack_after_rx_unmute) {
        while (LL_USART_IsActiveFlag_REACK(lpdma_cfg.usart) == 0u && timeout-- > 0u) {
        }
        if (LL_USART_IsActiveFlag_REACK(lpdma_cfg.usart) == 0u) {
            lpdma_diag.rx_reack_timeout_count++;
        }
    }
    lpdma_ensure_rx_dma_active();
}

static bool lpdma_begin_tx_transition(void)
{
    uint32_t primask = __get_PRIMASK();
    bool claimed = false;

    __disable_irq();
    if (tx_busy_flag && !tx_transitioning) {
        tx_transitioning = true;
        claimed = true;
    }
    if (primask == 0u) {
        __enable_irq();
    }
    return claimed;
}

static void lpdma_end_tx_transition(
    dxl_stm32_uart_lpdma_tx_state_t final_state)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    tx_state = final_state;
    tx_busy_flag = false;
    tx_transitioning = false;
    if (primask == 0u) {
        __enable_irq();
    }
}

static bool lpdma_abort_tx(void)
{
    if (!lpdma_begin_tx_transition()) {
        return false;
    }

    dxl_stm32_uart_release_tx_request(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_DMA_DisableChannel(lpdma_cfg.tx_channel);
    LL_DMA_ClearFlag(lpdma_cfg.tx_channel, LL_DMA_FLAG_ALL);
    lpdma_diag.tx_abort_count++;
    lpdma_restore_rx_after_tx();
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    LL_USART_EnableIT_IDLE(lpdma_cfg.usart);
    tx_staged_len = 0u;
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
    lpdma_end_tx_transition(DXL_STM32_UART_LPDMA_TX_ABORTED);
    return true;
}

static bool lpdma_resolve_tx(uint32_t *remaining)
{
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    uint32_t tx_complete_cycle;
#endif
    /* Observe the USART first: a completed wire transmission must be
     * checked against an equally recent DMA completion/error snapshot. */
    const bool usart_complete = LL_USART_IsActiveFlag_TC(lpdma_cfg.usart) != 0u;
    const uint32_t dma_status = lpdma_cfg.tx_channel->CSR;
    const dxl_stm32_uart_lpdma_tx_observation_t observation = {
        .busy = tx_busy_flag,
        .transitioning = tx_transitioning,
        .usart_transfer_complete = usart_complete,
        .dma_transfer_complete = (dma_status & DMA_CSR_TCF) != 0u,
        .dma_data_transfer_error = (dma_status & DMA_CSR_DTEF) != 0u,
        .dma_update_link_error = (dma_status & DMA_CSR_ULEF) != 0u,
        .dma_user_setting_error = (dma_status & DMA_CSR_USEF) != 0u,
        .dma_remaining =
            LL_DMA_GetBlkDataLength(lpdma_cfg.tx_channel),
        .staged_length = tx_staged_len,
    };
    if (remaining != NULL) *remaining = observation.dma_remaining;
    const dxl_stm32_uart_lpdma_tx_decision_t decision =
        dxl_stm32_uart_lpdma_classify_tx(&observation);

    if (decision == DXL_STM32_UART_LPDMA_TX_NO_TRANSITION) {
        return false;
    }
    if (decision == DXL_STM32_UART_LPDMA_TX_MUST_ABORT) {
        if (lpdma_abort_tx()) {
            lpdma_diag.tx_error_count++;
            return true;
        }
        return false;
    }
    if (!lpdma_begin_tx_transition()) {
        return false;
    }

    dxl_stm32_uart_release_tx_request(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_DMA_DisableChannel(lpdma_cfg.tx_channel);
    LL_DMA_ClearFlag(lpdma_cfg.tx_channel, LL_DMA_FLAG_ALL);
    LL_USART_ClearFlag_TC(lpdma_cfg.usart);

#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    tx_complete_cycle = lpdma_cycle_now();
    lpdma_diag.last_tx_complete_cycle = tx_complete_cycle;
    lpdma_diag.last_tx_duration_cycles = tx_complete_cycle - lpdma_diag.last_tx_start_cycle;
    lpdma_diag.last_tx_dma_transfer_cycles =
        tx_complete_cycle - lpdma_diag.last_tx_dma_enable_cycle;
    lpdma_diag.tx_complete_count++;
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
    if (tx_profile_is_fast && tx_profile_rx_idle_cycle != 0u) {
        lpdma_record_profile_complete_context(lpdma_diag.last_tx_length,
                                           tx_complete_cycle - tx_profile_rx_idle_cycle);
    }
#endif
#endif
    lpdma_restore_rx_after_tx();
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    LL_USART_EnableIT_IDLE(lpdma_cfg.usart);
    tx_staged_len = 0u;
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
    lpdma_end_tx_transition(DXL_STM32_UART_LPDMA_TX_COMPLETE);
    return true;
}

static void lpdma_recover_tx_rx_state(void)
{
    if (!lpdma_configured) {
        return;
    }

    if (lpdma_service_rx_errors()) {
        lpdma_ensure_rx_dma_active();
    }

    if (tx_busy_flag) {
        uint32_t remaining;
        if (lpdma_resolve_tx(&remaining) || !tx_busy_flag) return;
        const uint32_t now = HAL_GetTick();
        const uint32_t stall = lpdma_tx_stall_timeout_ms();
        if (dxl_stm32_uart_lpdma_tx_expired(&tx_watch, now, remaining, stall) &&
            lpdma_abort_tx()) {
            lpdma_diag.tx_stall_recovery_count++;
            lpdma_diag.tx_error_count++;
            lpdma_diag.tx_timeout_count++;
        }
        return;
    }
    if ((lpdma_cfg.usart->CR1 & USART_CR1_RE) == 0u) {
        lpdma_restore_rx_after_tx();
        if ((lpdma_cfg.usart->CR1 & USART_CR1_RE) == 0u) {
            lpdma_diag.rx_muted_recovery_count++;
            lpdma_diag.rx_error_count++;
        }
    }
}

static bool lpdma_init(dxl_hal_t *hal, void *user_data)
{
    (void)user_data;
    if (hal == NULL) {
        return false;
    }
    if (!rx_dma_active) {
        lpdma_start_rx_dma();
    }
#if DXL_UART_RX_END_TIMESTAMP
    rx_idle_distance = -1;
#endif
    lpdma_align_rx_tail();
    tx_busy_flag = false;
    tx_transitioning = false;
    tx_state = DXL_STM32_UART_LPDMA_TX_IDLE;
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
    return true;
}

static bool lpdma_set_baudrate(dxl_hal_t *hal, uint32_t baudrate)
{
    bool restart_rx;

    if (!lpdma_configured || baudrate == 0u) {
        return false;
    }

    restart_rx = rx_dma_active;
    if (restart_rx) {
        lpdma_stop_rx_dma();
    }
    LL_USART_Disable(lpdma_cfg.usart);
    LL_USART_SetBaudRate(lpdma_cfg.usart,
                         lpdma_uart_runtime_profile.usart_clock_hz,
                         LL_USART_PRESCALER_DIV1,
                         lpdma_uart_runtime_profile.oversampling,
                         baudrate);
    LL_USART_ClearFlag_TC(lpdma_cfg.usart);
    LL_USART_Enable(lpdma_cfg.usart);
    current_baudrate = baudrate;
#if DXL_UART_RX_END_TIMESTAMP
    rx_char_us = (10000000u + baudrate / 2u) / baudrate; /* 8N1 */
#endif
    if (hal != NULL) {
        hal->baudrate = baudrate;
    }
    if (restart_rx) {
        lpdma_start_rx_dma();
    }
    return true;
}

static uint32_t lpdma_get_baudrate(dxl_hal_t *hal)
{
    (void)hal;
    return current_baudrate;
}

static void lpdma_set_direction(dxl_hal_t *hal, dxl_dir_t dir)
{
    (void)hal;
    if (!lpdma_configured) {
        return;
    }
    if (dir == DXL_DIR_RX) {
        LL_USART_EnableDirectionRx(lpdma_cfg.usart);
    } else {
        LL_USART_EnableDirectionTx(lpdma_cfg.usart);
    }
}

/* Both the tail and the accepted distance are smaller than one ring. */
static uint16_t rx_ring_index(uint16_t tail, uint16_t distance)
{
    uint32_t index = (uint32_t)tail + distance;
    if (index >= rx_buf_size) {
        index -= rx_buf_size;
    }
    return (uint16_t)index;
}

/* Half duplex can flush the tail from the TX completion ISR. With TC
 * tracking the foreground is the only consumer, so no packet-sized IRQ
 * critical section is required. The commit still revalidates the span. */
static inline uint32_t lpdma_rx_lock(void)
{
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    return 0u;
#else
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
#endif
}

static inline void lpdma_rx_unlock(uint32_t mask)
{
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    (void)mask;
#else
    __set_PRIMASK(mask);
#endif
}

static uint16_t lpdma_rx_peek(dxl_hal_t *hal, uint16_t offset, uint8_t *buffer, uint16_t length)
{
    uint16_t pending;
    uint16_t copied = 0u;

    (void)hal;
    if (!lpdma_configured || buffer == NULL || length == 0u) {
        return 0u;
    }

    const uint32_t primask = lpdma_rx_lock();
    pending = ring_pending();
    if (offset < pending) {
        uint16_t index = rx_ring_index(rx_tail, offset);
        copied = (uint16_t)(pending - offset);
        if (copied > length) {
            copied = length;
        }

        const uint16_t to_end = (uint16_t)(rx_buf_size - index);
        if (copied <= to_end) {
            memcpy(buffer, &rx_buf[index], copied);
        } else {
            memcpy(buffer, &rx_buf[index], to_end);
            memcpy(buffer + to_end, rx_buf, copied - to_end);
        }
    }
    lpdma_rx_unlock(primask);
    return copied;
}

static uint16_t lpdma_rx_view(dxl_hal_t *hal, uint16_t offset, const uint8_t **data, uint16_t length)
{
    uint16_t pending;
    uint16_t index;
    uint16_t contiguous;

    (void)hal;
    if (!lpdma_configured || data == NULL || length == 0u) {
        return 0u;
    }
    *data = NULL;

    const uint32_t primask = lpdma_rx_lock();
    pending = ring_pending();
    if (offset >= pending) {
        lpdma_rx_unlock(primask);
        return 0u;
    }

    index = rx_ring_index(rx_tail, offset);
    contiguous = (uint16_t)(pending - offset);
    if (contiguous > (uint16_t)(rx_buf_size - index)) {
        contiguous = (uint16_t)(rx_buf_size - index);
    }
    if (contiguous > length) {
        contiguous = length;
    }
    *data = &rx_buf[index];
    lpdma_rx_unlock(primask);
    return contiguous;
}

static bool lpdma_rx_consume(dxl_hal_t *hal, uint16_t length)
{
    uint16_t pending;

    (void)hal;
    if (!lpdma_configured || rx_buf_size == 0u) {
        return false;
    }

    const uint32_t primask = lpdma_rx_lock();
    pending = ring_pending();
    if (length > pending) {
        lpdma_rx_unlock(primask);
        return false;
    }
    lpdma_diag.last_rx_consume_length = length;
#if DXL_UART_RX_END_TIMESTAMP
    if (rx_idle_distance >= 0) {
        rx_idle_distance = length > rx_idle_distance ? -1 : rx_idle_distance - length;
    }
#endif
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
    rx_ring.consumed += length;
#endif
    rx_tail = rx_ring_index(rx_tail, length);
    lpdma_rx_unlock(primask);
    return true;
}

static uint16_t lpdma_available(dxl_hal_t *hal)
{
    (void)hal;
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    {
        const uint32_t primask = __get_PRIMASK();
        uint16_t pending;
        uint16_t current_rx_head;
        uint32_t cycle;

        __disable_irq();
        pending = ring_pending();
        current_rx_head = rx_dma_head();
        cycle = lpdma_cycle_now();
        lpdma_latency_note_foreground(pending,
                                      current_rx_head,
                                      cycle);
        if (primask == 0u) {
            __enable_irq();
        }
        return pending;
    }
#else
    return ring_pending();
#endif
}

static uint16_t lpdma_read(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
    uint16_t count = lpdma_rx_peek(hal, 0u, buffer, length);
    return count != 0u && lpdma_rx_consume(hal, count) ? count : 0u;
}

static void lpdma_flush_rx(dxl_hal_t *hal)
{
    (void)hal;
    if (!lpdma_configured) {
        return;
    }
#if DXL_UART_RX_END_TIMESTAMP
    rx_idle_distance = -1;
#endif
    lpdma_align_rx_tail();
    while (LL_USART_IsActiveFlag_RXNE_RXFNE(lpdma_cfg.usart) != 0u) {
        (void)LL_USART_ReceiveData8(lpdma_cfg.usart);
    }
    LL_USART_ClearFlag_ORE(lpdma_cfg.usart);
}

/* The foreground is the sole TX producer. Check ownership before writing
 * the staging buffer. The ISR can only release an outstanding transfer. */
static bool lpdma_start_tx(const uint8_t *buffer, uint16_t length, bool stage)
{
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    uint32_t tx_write_entry_cycle = lpdma_cycle_now();
    uint32_t tx_start_cycle;
    uint32_t tx_dma_enable_cycle;
#endif

    if (!lpdma_configured || buffer == NULL || length == 0u || (stage && length > tx_buf_size)) {
        return false;
    }
    lpdma_recover_tx_rx_state();
    if (tx_busy_flag) {
        lpdma_diag.tx_busy_reject_count++;
        lpdma_diag.tx_error_count++;
        return false;
    }

    if (stage) {
        memcpy(tx_buf, buffer, length);
        buffer = tx_buf;
    }

    tx_generation++;
    if (tx_generation == 0u) {
        tx_generation = 1u;
    }
    tx_staged_len = length;
    dxl_stm32_uart_lpdma_tx_watch_start(&tx_watch, HAL_GetTick(), length,
                                         current_baudrate, lpdma_tx_stall_timeout_ms());
    tx_state = DXL_STM32_UART_LPDMA_TX_BUSY;
    tx_transitioning = false;
    tx_busy_flag = true;
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    tx_start_cycle = lpdma_cycle_now();
    lpdma_diag.tx_start_count++;
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
    tx_profile_rx_idle_cycle = lpdma_diag.last_rx_idle_cycle;
    tx_profile_is_fast = tx_profile_rx_idle_cycle != 0u &&
                         (lpdma_profile_current_is_fast ||
                          length >= lpdma_uart_runtime_profile.fast_response_min_len);
#endif
    lpdma_diag.last_tx_write_entry_cycle = tx_write_entry_cycle;
    lpdma_diag.last_tx_write_entry_to_start_cycles = tx_start_cycle - tx_write_entry_cycle;
    lpdma_diag.last_tx_start_cycle = tx_start_cycle;
    lpdma_diag.last_tx_length = length;
    lpdma_diag.last_tx_start_idle_delta_cycles =
        (lpdma_diag.last_rx_idle_cycle == 0u) ? 0u :
        (uint32_t)(tx_start_cycle - lpdma_diag.last_rx_idle_cycle);
    if (lpdma_diag.last_rx_idle_cycle != 0u) {
        lpdma_record_tx_start_idle_delta(lpdma_diag.last_tx_start_idle_delta_cycles);
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
        if (tx_profile_is_fast) {
            lpdma_record_profile_tx_context(length,
                                         lpdma_diag.last_tx_start_idle_delta_cycles);
        }
#endif
    }
#else
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
#endif

    LL_DMA_DisableChannel(lpdma_cfg.tx_channel);
    LL_DMA_ClearFlag(lpdma_cfg.tx_channel, LL_DMA_FLAG_ALL);
    LL_USART_DisableIT_IDLE(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_USART_ClearFlag_TC(lpdma_cfg.usart);
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    if (lpdma_uart_runtime_profile.mute_rx_during_tx) {
        LL_USART_DisableDirectionRx(lpdma_cfg.usart);
    }
    LL_USART_EnableDirectionTx(lpdma_cfg.usart);

    LL_DMA_SetPeriphRequest(lpdma_cfg.tx_channel, lpdma_cfg.tx_request);
    LL_DMA_SetDataTransferDirection(lpdma_cfg.tx_channel, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
    LL_DMA_ConfigTransfer(lpdma_cfg.tx_channel,
                          LL_DMA_SRC_ADDR_INCREMENTED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                          LL_DMA_DEST_ADDR_FIXED | LL_DMA_DEST_DATA_WIDTH_BYTE);
    LL_DMA_SetBlkDataLength(lpdma_cfg.tx_channel, length);
    LL_DMA_ConfigAddresses(lpdma_cfg.tx_channel,
                           (uint32_t)buffer,
                           (uint32_t)&lpdma_cfg.usart->TDR);
    LL_USART_EnableDMAReq_TX(lpdma_cfg.usart);
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    {
        const uint32_t primask = __get_PRIMASK();
        uint32_t dma_enable_cycle;
        uint16_t current_rx_head;

        __disable_irq();
        current_rx_head = rx_dma_head();
        LL_DMA_EnableChannel(lpdma_cfg.tx_channel);
        dma_enable_cycle = lpdma_cycle_now();
        if (primask == 0u) {
            __enable_irq();
        }
        lpdma_latency_note_dma_enabled(length,
                                      current_rx_head,
                                      dma_enable_cycle);
    }
#else
    LL_DMA_EnableChannel(lpdma_cfg.tx_channel);
#endif
    /* A board running a polled transmitter may enable UART IRQ for RX IDLE. */
#if !DXL_UART_POLL_TX_COMPLETE
    LL_USART_EnableIT_TC(lpdma_cfg.usart);
#endif
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
    tx_dma_enable_cycle = lpdma_cycle_now();
    lpdma_diag.last_tx_dma_enable_cycle = tx_dma_enable_cycle;
    lpdma_diag.last_tx_dma_setup_cycles = tx_dma_enable_cycle - tx_start_cycle;
    lpdma_diag.last_tx_write_entry_to_dma_enable_cycles =
        tx_dma_enable_cycle - tx_write_entry_cycle;
    lpdma_diag.last_tx_dma_enable_idle_delta_cycles =
        (lpdma_diag.last_rx_idle_cycle == 0u) ? 0u :
        (uint32_t)(tx_dma_enable_cycle - lpdma_diag.last_rx_idle_cycle);
    if (lpdma_diag.last_rx_idle_cycle != 0u) {
        lpdma_record_tx_dma_idle_delta(lpdma_diag.last_tx_dma_enable_idle_delta_cycles);
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
        if (tx_profile_is_fast) {
            lpdma_record_profile_dma_context(length,
                                          lpdma_diag.last_tx_dma_enable_idle_delta_cycles);
        }
#endif
    }
#endif

    return true;
}

static uint16_t lpdma_write(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    return lpdma_start_tx(buffer, length, false) ? length : 0u;
}

static bool lpdma_tx_start_copy(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    return lpdma_start_tx(buffer, length, true);
}

static bool lpdma_tx_start_view(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    return lpdma_start_tx(buffer, length, false);
}

static bool lpdma_tx_busy(dxl_hal_t *hal)
{
    (void)hal;
    /* RX maintenance belongs to service entry and the budget hook.
     * Only outstanding TX needs completion and deadline checks here. */
    if (!tx_busy_flag) return false;
    lpdma_recover_tx_rx_state();
    return tx_busy_flag;
}

static void lpdma_flush_tx(dxl_hal_t *hal)
{
    uint32_t hard_poll_limit;
    uint32_t start_us;
    uint32_t timeout_ms;
    uint32_t timeout_us;

    (void)hal;
    if (!lpdma_configured) {
        return;
    }

    if (!tx_busy_flag) return;
    timeout_ms = tx_watch.budget_ms;
    if (timeout_ms < UINT32_MAX) {
        timeout_ms++;
    }
    timeout_us = dxl_stm32_uart_lpdma_timeout_us(timeout_ms);
    hard_poll_limit =
        dxl_stm32_uart_lpdma_flush_hard_poll_limit(timeout_ms);
    start_us = cyclo_stm32_timebase_micros();

    /* The emergency count bounds a frozen timebase, not a long, healthy
     * frame. The absolute deadline still applies while the clock advances. */
    const uint32_t max_polls = hard_poll_limit;
    uint32_t previous_us = 0u;
    while (tx_busy_flag && hard_poll_limit > 0u) {
        lpdma_recover_tx_rx_state();
        const uint32_t elapsed_us = cyclo_stm32_timebase_elapsed_us(start_us);
        if (elapsed_us >= timeout_us) break;
        hard_poll_limit = elapsed_us == previous_us ? hard_poll_limit - 1u : max_polls;
        previous_us = elapsed_us;
    }

    /*
     * The microsecond deadline is authoritative. The finite poll limit is an
     * independent escape path if every firmware timebase stops advancing.
     */
    if (tx_busy_flag && lpdma_abort_tx()) {
        lpdma_diag.tx_stall_recovery_count++;
        lpdma_diag.tx_error_count++;
        lpdma_diag.tx_timeout_count++;
    }
}

static uint32_t lpdma_get_time_us(dxl_hal_t *hal)
{
    (void)hal;
    return cyclo_stm32_timebase_micros();
}

static uint32_t lpdma_cycle_now_hal(dxl_hal_t *hal)
{
    (void)hal;
    return lpdma_cycle_now();
}

static void lpdma_delay_us(dxl_hal_t *hal, uint32_t us)
{
    (void)hal;
    cyclo_stm32_timebase_delay_us(us);
}

#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
static void lpdma_profile_mark(dxl_hal_t *hal, uint16_t event, uint16_t value, uint32_t aux)
{
    (void)hal;
    uint32_t now = lpdma_cycle_now();
    uint32_t previous;

    if (event < (uint16_t)(sizeof(lpdma_profile_event_cycles) /
                           sizeof(lpdma_profile_event_cycles[0]))) {
        lpdma_profile_event_cycles[event] = now;
    }

    switch (event) {
        case DXL_FAST_PROFILE_ENTER:
            lpdma_profile_current_is_fast = false;
            memset(lpdma_profile_event_cycles, 0, sizeof(lpdma_profile_event_cycles));
            lpdma_profile_event_cycles[event] = now;
            if (lpdma_diag.last_rx_idle_cycle != 0u) {
                lpdma_profile.irq_idle_to_fast_enter_cycles =
                    now - lpdma_diag.last_rx_idle_cycle;
            }
            break;
        case DXL_FAST_PROFILE_PACKET_VALID:
            lpdma_profile_current_is_fast = lpdma_profile_instruction_is_fast(value);
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_ENTER);
            if (previous != 0u) {
                lpdma_profile.fast_enter_to_packet_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_REQUEST_CRC_DONE:
            lpdma_profile_note_instruction(value);
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_PACKET_VALID);
            if (previous != 0u) {
                lpdma_profile.packet_to_request_crc_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_DISPATCH_BEGIN:
            lpdma_profile_note_instruction(value);
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_REQUEST_CRC_DONE);
            if (previous != 0u) {
                lpdma_profile.crc_to_dispatch_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_FAST_SYNC_PARAMS_DONE:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_DISPATCH_BEGIN);
            if (previous != 0u) {
                lpdma_profile.fast_sync_parse_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_DISPATCH_DONE:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_DISPATCH_BEGIN);
            if (previous != 0u) {
                lpdma_profile.dispatch_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_READ_VIEW_READY:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_READ_VIEW_BEGIN);
            if (previous != 0u) {
                lpdma_profile.read_view_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_FAST_SYNC_BEFORE_SEND:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_READ_VIEW_READY);
            if (previous != 0u) {
                lpdma_profile.fast_sync_prepare_send_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_STATUS_DIR_TX:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_BEGIN);
            if (previous != 0u) {
                lpdma_profile.status_build_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_STATUS_PAYLOAD_PATCHED:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_DIR_TX);
            if (previous != 0u) {
                lpdma_profile.status_dir_to_payload_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_STATUS_PARAM_CRC_DONE:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_PAYLOAD_PATCHED);
            if (previous != 0u) {
                lpdma_profile.status_payload_to_crc_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_STATUS_TX_START_BEGIN:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_DIR_TX);
            if (previous != 0u) {
                lpdma_profile.dir_to_tx_start_cycles = now - previous;
            }
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_CRC_PATCHED);
            if (previous != 0u && (int32_t)(now - previous) >= 0) {
                lpdma_profile.status_crc_to_tx_begin_cycles = now - previous;
            } else {
                lpdma_profile.status_crc_to_tx_begin_cycles = 0u;
            }
            if (lpdma_diag.last_rx_idle_cycle != 0u) {
                lpdma_record_profile_tx_context(aux > 0u ? (uint16_t)aux : value,
                                             now - lpdma_diag.last_rx_idle_cycle);
            }
            break;
        case DXL_FAST_PROFILE_STATUS_TX_STARTED:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_TX_START_BEGIN);
            if (previous != 0u) {
                lpdma_profile.tx_start_call_cycles = now - previous;
            }
            break;
        case DXL_FAST_PROFILE_DONE:
            if (!lpdma_profile_current_is_fast) {
                break;
            }
            lpdma_profile_publish_event(event, now);
            previous = lpdma_profile_cycle(DXL_FAST_PROFILE_STATUS_TX_STARTED);
            if (previous != 0u) {
                lpdma_profile.tx_started_to_done_cycles = now - previous;
            }
            break;
        default:
            break;
    }
}
#endif

bool dxl_stm32_uart_lpdma_setup_with_config(
    dxl_hal_t *hal,
    const dxl_stm32_uart_lpdma_config_t *config,
    uint32_t baudrate)
{
    if (!lpdma_apply_config(config)) {
        if (hal != NULL) {
            dxl_hal_init_struct(hal);
        }
        return false;
    }

    dxl_stm32_uart_lpdma_setup(hal, baudrate);
    return hal != NULL;
}

void dxl_stm32_uart_lpdma_setup(dxl_hal_t *hal, uint32_t baudrate)
{
    cyclo_stm32_timebase_init();
    if (hal == NULL || !lpdma_configured) {
        if (hal != NULL) {
            dxl_hal_init_struct(hal);
        }
        return;
    }

    memset(&lpdma_diag, 0, sizeof(lpdma_diag));
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
    memset(&lpdma_profile, 0, sizeof(lpdma_profile));
    memset(lpdma_profile_event_cycles, 0, sizeof(lpdma_profile_event_cycles));
    lpdma_profile_current_is_fast = false;
#endif
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    memset((void *)&lpdma_latency_diag, 0, sizeof(lpdma_latency_diag));
    lpdma_latency_diag.cycle_frequency_hz = SystemCoreClock;
    lpdma_latency_diag.validity_flags = LPDMA_LATENCY_VALID_ENABLED;
    lpdma_latency_idle_generation = 0u;
    lpdma_latency_idle_cycle = 0u;
    lpdma_latency_foreground_generation = 0u;
    lpdma_latency_idle_head = 0u;
    lpdma_latency_idle_valid = false;
#endif
#if DXL_UART_RX_END_TIMESTAMP
    rx_idle_distance = -1;
#endif
    rx_tail = 0u;
    tx_busy_flag = false;
    tx_generation = 0u;
    tx_state = DXL_STM32_UART_LPDMA_TX_IDLE;
    tx_transitioning = false;
    rx_dma_active = false;
    tx_staged_len = 0u;

    lpdma_enable_dma_clocks();
    NVIC_DisableIRQ(lpdma_cfg.tx_irqn);
    NVIC_DisableIRQ(lpdma_cfg.rx_irqn);
    LL_DMA_DisableIT(lpdma_cfg.tx_channel, LL_DMA_IT_TC | LL_DMA_IT_DTE | LL_DMA_IT_ULE | LL_DMA_IT_USE);
    LL_DMA_DisableIT(lpdma_cfg.rx_channel, LL_DMA_IT_TC | LL_DMA_IT_DTE | LL_DMA_IT_ULE | LL_DMA_IT_USE);

    dxl_hal_init_struct(hal);
    hal->init = lpdma_init;
    hal->set_baudrate = lpdma_set_baudrate;
    hal->get_baudrate = lpdma_get_baudrate;
    hal->set_direction = lpdma_set_direction;
    hal->read = lpdma_read;
    hal->write = lpdma_write;
    hal->write_stream = lpdma_write;
    hal->rx_pending = lpdma_available;
    hal->rx_peek = lpdma_rx_peek;
    hal->rx_view = lpdma_rx_view;
    hal->rx_consume = lpdma_rx_consume;
    hal->tx_start_copy = lpdma_tx_start_copy;
    hal->tx_start_view = lpdma_tx_start_view;
    hal->tx_start_streaming = NULL; /* Finalized immutable packets only. */
    hal->tx_patch = NULL;
    hal->tx_busy = lpdma_tx_busy;
    hal->tx_start_async = true;
    hal->tx_start_controls_direction = true;
    hal->available = lpdma_available;
    hal->flush_rx = lpdma_flush_rx;
    hal->flush_tx = lpdma_flush_tx;
    hal->get_time_us = lpdma_get_time_us;
#if DXL_UART_RX_END_TIMESTAMP
    hal->rx_end_time_us = lpdma_rx_end_time_us;
#endif
    hal->cycle_now = lpdma_cycle_now_hal;
    hal->delay_us = lpdma_delay_us;
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
    hal->profile_mark = lpdma_profile_mark;
#endif
    hal->user_data = NULL;

    LL_USART_DisableIT_RXNE_RXFNE(lpdma_cfg.usart);
    LL_USART_DisableIT_IDLE(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_USART_ClearFlag_FE(lpdma_cfg.usart);
    LL_USART_ClearFlag_NE(lpdma_cfg.usart);
    LL_USART_ClearFlag_ORE(lpdma_cfg.usart);
    LL_USART_EnableIT_ERROR(lpdma_cfg.usart);
    dxl_stm32_uart_release_tx_request(lpdma_cfg.usart);
    (void)lpdma_set_baudrate(hal, baudrate);
    lpdma_start_rx_dma();
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    LL_USART_EnableIT_IDLE(lpdma_cfg.usart);
    LL_USART_EnableDirectionRx(lpdma_cfg.usart);
}

bool dxl_stm32_uart_lpdma_irq_handler(void)
{
    bool handled = false;
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    bool rx_error_seen = false;
#endif

    if (!lpdma_configured) {
        return false;
    }

    bool rx_error = lpdma_service_rx_errors();
    if (rx_error) {
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
        rx_error_seen = true;
#endif
        lpdma_ensure_rx_dma_active();
        handled = true;
    }
    if (LL_USART_IsActiveFlag_IDLE(lpdma_cfg.usart) != 0u) {
#if DXL_UART_RX_END_TIMESTAMP
        if (!rx_error && !tx_busy_flag && !(lpdma_cfg.usart->ISR & USART_ISR_BUSY)) {
            rx_idle_us = cyclo_stm32_timebase_micros() - rx_char_us;
            rx_idle_distance = rx_position_pending();
        }
#endif
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS || \
    DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
        const uint32_t idle_cycle = lpdma_cycle_now();
#endif
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
        const uint16_t idle_head = rx_dma_head();
#endif
        LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
        lpdma_diag.last_rx_idle_cycle = idle_cycle;
        lpdma_diag.last_rx_idle_pending = rx_position_pending();
#endif
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
        lpdma_latency_note_idle(idle_cycle, idle_head, !rx_error_seen);
#endif
        handled = true;
    }
    if (LL_USART_IsEnabledIT_TC(lpdma_cfg.usart) != 0u &&
        LL_USART_IsActiveFlag_TC(lpdma_cfg.usart) != 0u) {
        (void)lpdma_resolve_tx(NULL);
    }

    return handled;
}

void dxl_stm32_uart_lpdma_begin_process_budget(uint16_t byte_budget)
{
    (void)byte_budget;
    lpdma_recover_tx_rx_state();
}

uint16_t dxl_stm32_uart_lpdma_rx_pending(void)
{
    lpdma_recover_tx_rx_state();
    return ring_pending();
}

uint16_t dxl_stm32_uart_lpdma_rx_peek(uint16_t offset, uint8_t *buffer, uint16_t length)
{
    return lpdma_rx_peek(NULL, offset, buffer, length);
}

bool dxl_stm32_uart_lpdma_rx_consume(uint16_t length)
{
    return lpdma_rx_consume(NULL, length);
}

bool dxl_stm32_uart_lpdma_tx_start_copy(const uint8_t *data, uint16_t length)
{
    return lpdma_tx_start_copy(NULL, data, length);
}

bool dxl_stm32_uart_lpdma_tx_busy(void)
{
    return lpdma_tx_busy(NULL);
}

void dxl_stm32_uart_lpdma_get_tx_status(
    dxl_stm32_uart_lpdma_tx_status_t *status)
{
    uint32_t primask;

    if (status == NULL) {
        return;
    }
    lpdma_recover_tx_rx_state();
    primask = __get_PRIMASK();
    __disable_irq();
    status->generation = tx_generation;
    status->state = tx_state;
    if (primask == 0u) {
        __enable_irq();
    }
}

void dxl_stm32_uart_lpdma_flush_tx(void)
{
    lpdma_flush_tx(NULL);
}

void dxl_stm32_uart_lpdma_flush_rx(void)
{
    lpdma_flush_rx(NULL);
}

bool dxl_stm32_uart_lpdma_suspend(void)
{
    if (!lpdma_configured) {
        return false;
    }
    lpdma_flush_tx(NULL);
    lpdma_stop_rx_dma();
    LL_USART_DisableIT_IDLE(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_USART_DisableIT_ERROR(lpdma_cfg.usart);
    dxl_stm32_uart_release_tx_request(lpdma_cfg.usart);
    LL_USART_DisableDMAReq_RX(lpdma_cfg.usart);
    LL_DMA_DisableChannel(lpdma_cfg.tx_channel);
    LL_DMA_ClearFlag(lpdma_cfg.tx_channel, LL_DMA_FLAG_ALL);
    LL_USART_EnableDirectionRx(lpdma_cfg.usart);
    LL_USART_EnableDirectionTx(lpdma_cfg.usart);
    tx_busy_flag = false;
    tx_state = DXL_STM32_UART_LPDMA_TX_IDLE;
    tx_transitioning = false;
    tx_staged_len = 0u;
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    lpdma_latency_idle_valid = false;
#endif
    lpdma_flush_rx(NULL);
    return true;
}

bool dxl_stm32_uart_lpdma_resume(uint32_t baudrate)
{
    if (!lpdma_configured) {
        return false;
    }
    if (baudrate == 0u) {
        baudrate = current_baudrate;
    }
    if (baudrate == 0u) {
        return false;
    }
    tx_busy_flag = false;
    tx_state = DXL_STM32_UART_LPDMA_TX_IDLE;
    tx_transitioning = false;
    tx_staged_len = 0u;
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    lpdma_latency_idle_valid = false;
#endif
    LL_USART_DisableIT_RXNE_RXFNE(lpdma_cfg.usart);
    LL_USART_DisableIT_TC(lpdma_cfg.usart);
    LL_USART_DisableIT_ERROR(lpdma_cfg.usart);
    dxl_stm32_uart_release_tx_request(lpdma_cfg.usart);
    (void)lpdma_set_baudrate(NULL, baudrate);
    lpdma_start_rx_dma();
    LL_USART_ClearFlag_IDLE(lpdma_cfg.usart);
    LL_USART_EnableIT_IDLE(lpdma_cfg.usart);
    LL_USART_EnableDirectionRx(lpdma_cfg.usart);
    return true;
}

#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
bool dxl_stm32_uart_lpdma_rx_idle(void)
{
    return dxl_stm32_uart_lpdma_rx_pending() == 0u && rx_dma_active &&
           !rx_gap_pending && rx_ring.state == CYCLO_DMA_RING_READY;
}

bool dxl_stm32_uart_lpdma_recover_rx_gap(void)
{
    if (!rx_gap_pending && !dxl_lpdma_ring_lost(&rx_ring)) return false;
    if (!rx_dma_active) return false;
    if (rx_gap_pending && LL_DMA_IsEnabledChannel(lpdma_cfg.rx_channel)) {
        /* Clear before sampling. A newer ISR then leaves its own gap
         * pending. Do not reset a running DMA or lose a subsequent frame. */
        rx_gap_pending = false;
        const uint16_t boundary = rx_gap_head;
        (void)ring_pending();
        if (rx_gap_pending) return true;
        if (rx_ring.state == CYCLO_DMA_RING_READY) {
            rx_tail = dxl_lpdma_ring_skip_gap(&rx_ring, rx_tail, boundary, rx_buf_size);
            return true;
        }
    }
    if (!rx_gap_pending && rx_ring.state == CYCLO_DMA_RING_OVERFLOW) {
        /* Release only the confirmed backlog. New arrivals remain readable. */
        const uint32_t lost = rx_ring.producer.produced_count - rx_ring.consumed;
        const uint16_t reported = lost > UINT16_MAX ? UINT16_MAX : (uint16_t)lost;
        lpdma_diag.rx_overflow_count++;
        lpdma_diag.rx_overflow_dropped_bytes += lost;
        lpdma_diag.rx_overflow_last_available = reported;
        lpdma_diag.rx_overflow_last_dropped = reported;
        lpdma_diag.rx_overflow_last_head = rx_ring.producer.head;
        lpdma_diag.rx_overflow_last_tail = rx_tail;
        lpdma_release_rx_window();
    } else {
        /* Preserve the DMA cause before clearing CSR. A torn reload has
         * no confirmed byte count. An existing UART error is counted once. */
        if (rx_ring.state == CYCLO_DMA_RING_RECOVER) {
#if DXL_STM32_UART_LPDMA_DIAGNOSTICS
            lpdma_diag.last_error_cycle = lpdma_cycle_now();
#endif
            lpdma_diag.last_error_flags = lpdma_cfg.rx_channel->CSR & DXL_LPDMA_RX_FAULTS;
            lpdma_diag.rx_error_count++;
        }
        lpdma_start_rx_dma();
    }
    return true;
}
#endif

void dxl_stm32_uart_lpdma_get_diagnostics(dxl_stm32_uart_lpdma_diagnostics_t *diagnostics)
{
    if (diagnostics != NULL) {
        *diagnostics = lpdma_diag;
    }
}

void dxl_stm32_uart_lpdma_get_profile(dxl_stm32_uart_lpdma_profile_t *profile)
{
    if (profile != NULL) {
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
        *profile = lpdma_profile;
#else
        memset(profile, 0, sizeof(*profile));
#endif
    }
}

void dxl_stm32_uart_lpdma_reset_timing(void)
{
    lpdma_diag.last_tx_start_cycle = 0u;
    lpdma_diag.last_tx_dma_enable_cycle = 0u;
    lpdma_diag.last_tx_complete_cycle = 0u;
    lpdma_diag.last_tx_duration_cycles = 0u;
    lpdma_diag.last_tx_dma_setup_cycles = 0u;
    lpdma_diag.last_tx_dma_transfer_cycles = 0u;
    lpdma_diag.last_tx_start_idle_delta_cycles = 0u;
    lpdma_diag.last_tx_dma_enable_idle_delta_cycles = 0u;
    lpdma_diag.last_rx_idle_cycle = 0u;
    lpdma_diag.last_rx_idle_pending = 0u;
    lpdma_diag.tx_start_idle_delta_count = 0u;
    lpdma_diag.tx_start_idle_delta_min_cycles = 0u;
    lpdma_diag.tx_start_idle_delta_max_cycles = 0u;
    lpdma_diag.tx_dma_enable_idle_delta_count = 0u;
    lpdma_diag.tx_dma_enable_idle_delta_min_cycles = 0u;
    lpdma_diag.tx_dma_enable_idle_delta_max_cycles = 0u;
#if DXL_STM32_UART_LPDMA_PROFILE_MARKS
    memset(&lpdma_profile, 0, sizeof(lpdma_profile));
    memset(lpdma_profile_event_cycles, 0, sizeof(lpdma_profile_event_cycles));
    lpdma_profile_current_is_fast = false;
#endif
    tx_profile_rx_idle_cycle = 0u;
    tx_profile_is_fast = false;
}

void dxl_stm32_uart_lpdma_get_latency_diagnostics(
    dxl_stm32_uart_lpdma_latency_diagnostics_t *diagnostics)
{
    if (diagnostics == NULL) {
        return;
    }

#if DXL_STM32_UART_LPDMA_LATENCY_DIAGNOSTICS
    {
        const uint32_t primask = __get_PRIMASK();

        __disable_irq();
        diagnostics->cycle_frequency_hz =
            lpdma_latency_diag.cycle_frequency_hz;
        diagnostics->foreground_count =
            lpdma_latency_diag.foreground_count;
        diagnostics->foreground_min_cycles =
            lpdma_latency_diag.foreground_min_cycles;
        diagnostics->foreground_max_cycles =
            lpdma_latency_diag.foreground_max_cycles;
        diagnostics->fast_bulk_count =
            lpdma_latency_diag.fast_bulk_count;
        diagnostics->fast_bulk_min_cycles =
            lpdma_latency_diag.fast_bulk_min_cycles;
        diagnostics->fast_bulk_max_cycles =
            lpdma_latency_diag.fast_bulk_max_cycles;
        diagnostics->unmatched_fast_bulk_count =
            lpdma_latency_diag.unmatched_fast_bulk_count;
        diagnostics->overwritten_idle_count =
            lpdma_latency_diag.overwritten_idle_count;
        diagnostics->uart_rx_error_count = lpdma_diag.rx_error_count;
        diagnostics->validity_flags =
            lpdma_latency_diag.validity_flags;
        if (lpdma_diag.rx_error_count != 0u) {
            diagnostics->validity_flags |=
                LPDMA_LATENCY_VALID_UART_RX_ERROR;
        }
        if (primask == 0u) {
            __enable_irq();
        }
    }
#else
    memset(diagnostics, 0, sizeof(*diagnostics));
#endif
}
