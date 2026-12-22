#ifndef DXL_STM32_UART_LPDMA_H
#define DXL_STM32_UART_LPDMA_H

#include <stdbool.h>
#include <stdint.h>

#include "dxl_hal.h"

#if defined(STM32C532xx) || defined(STM32C542xx) || defined(STM32C5xx)
#include "stm32c5xx.h"
#elif defined(STM32H5xx)
#include "stm32h5xx.h"
#else
#error "dxl_stm32_uart_lpdma requires an STM32 target macro"
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
#define DXL_STM32_UART_LPDMA_RX_WRAP_IRQ 0
#endif

typedef uint32_t *(*dxl_stm32_uart_lpdma_rx_lli_reg_fn_t)(void);

typedef enum {
    DXL_STM32_UART_LPDMA_TX_IDLE = 0,
    DXL_STM32_UART_LPDMA_TX_BUSY,
    DXL_STM32_UART_LPDMA_TX_COMPLETE,
    DXL_STM32_UART_LPDMA_TX_ABORTED,
} dxl_stm32_uart_lpdma_tx_state_t;

typedef struct {
    uint32_t generation;
    dxl_stm32_uart_lpdma_tx_state_t state;
} dxl_stm32_uart_lpdma_tx_status_t;

typedef struct {
    USART_TypeDef *usart;
    DMA_Channel_TypeDef *tx_channel;
    DMA_Channel_TypeDef *rx_channel;
    IRQn_Type tx_irqn;
    IRQn_Type rx_irqn;
    uint32_t tx_request;
    uint32_t rx_request;
    dxl_stm32_uart_lpdma_rx_lli_reg_fn_t rx_lli_reg;
    uint32_t usart_clock_hz;
    uint32_t oversampling;
    uint8_t *rx_buffer;
    uint16_t rx_buffer_size;
    uint8_t *tx_buffer;
    uint16_t tx_buffer_size;
    uint32_t tx_stall_timeout_ms;  /* Inactivity allowance, in addition to wire time. */
    uint32_t reack_timeout_iter;
    uint16_t fast_response_min_len;
    bool wait_reack_after_rx_unmute;
    bool mute_rx_during_tx;
    bool flush_rx_after_tx;
} dxl_stm32_uart_lpdma_config_t;

typedef struct {
    uint32_t overrun_error_count;
    uint32_t framing_error_count;
    uint32_t noise_error_count;
    uint32_t rx_error_count;
    uint32_t tx_error_count;
    uint32_t tx_start_count;
    uint32_t tx_complete_count;
    uint32_t tx_abort_count;
    uint32_t tx_timeout_count;
    uint32_t tx_stall_recovery_count;
    uint32_t rx_muted_recovery_count;
    uint32_t rx_reack_timeout_count;
    uint32_t tx_busy_reject_count;
    uint32_t tx_patch_error_count;
    uint32_t rx_overflow_count;
    uint32_t rx_dma_recovery_count;
    uint32_t last_tx_start_cycle;
    uint32_t last_tx_dma_enable_cycle;
    uint32_t last_tx_complete_cycle;
    uint32_t last_tx_duration_cycles;
    uint32_t last_tx_dma_setup_cycles;
    uint32_t last_tx_dma_transfer_cycles;
    uint32_t last_tx_write_entry_cycle;
    uint32_t last_tx_write_entry_to_start_cycles;
    uint32_t last_tx_write_entry_to_dma_enable_cycles;
    uint32_t last_tx_start_idle_delta_cycles;
    uint32_t last_tx_dma_enable_idle_delta_cycles;
    uint32_t last_tx_length;
    uint32_t last_rx_idle_cycle;
    uint32_t last_rx_idle_pending;
    uint32_t last_error_cycle;
    /* UART ORE/FE/NE in bits 0..2, or RX DMA DTEF/ULEF/USEF in bits 10..12.
     * An indeterminate DMA observation has no corresponding flag. */
    uint32_t last_error_flags;
    uint32_t last_rx_consume_length;
    uint32_t tx_start_idle_delta_count;
    uint32_t tx_start_idle_delta_min_cycles;
    uint32_t tx_start_idle_delta_max_cycles;
    uint32_t tx_dma_enable_idle_delta_count;
    uint32_t tx_dma_enable_idle_delta_min_cycles;
    uint32_t tx_dma_enable_idle_delta_max_cycles;
    uint32_t rx_overflow_dropped_bytes;
    uint16_t rx_overflow_last_available;
    uint16_t rx_overflow_last_dropped;
    uint16_t rx_overflow_last_head;
    uint16_t rx_overflow_last_tail;
} dxl_stm32_uart_lpdma_diagnostics_t;

typedef struct {
    uint32_t irq_idle_to_fast_enter_cycles;
    uint32_t fast_enter_to_packet_cycles;
    uint32_t packet_to_request_crc_cycles;
    uint32_t crc_to_dispatch_cycles;
    uint32_t dispatch_cycles;
    uint32_t fast_sync_parse_cycles;
    uint32_t fast_sync_prepare_send_cycles;
    uint32_t read_view_cycles;
    uint32_t status_build_cycles;
    uint32_t status_dir_to_payload_cycles;
    uint32_t status_payload_to_crc_cycles;
    uint32_t status_crc_to_tx_begin_cycles;
    uint32_t dir_to_tx_start_cycles;
    uint32_t tx_start_call_cycles;
    uint32_t tx_started_to_done_cycles;
    uint32_t last_profile_event;
    uint32_t last_profile_cycle;
    uint32_t tx_ctx_idle_delta_count[3];
    uint32_t tx_ctx_idle_delta_min_cycles[3];
    uint32_t tx_ctx_idle_delta_max_cycles[3];
    uint32_t dma_ctx_idle_delta_count[3];
    uint32_t dma_ctx_idle_delta_min_cycles[3];
    uint32_t dma_ctx_idle_delta_max_cycles[3];
    uint32_t complete_ctx_idle_delta_count[3];
    uint32_t complete_ctx_idle_delta_min_cycles[3];
    uint32_t complete_ctx_idle_delta_max_cycles[3];
} dxl_stm32_uart_lpdma_profile_t;

/*
 * Dedicated low-perturbation timing probe. A sample is accepted only when one
 * RX-IDLE generation can be matched to a foreground RX query and to a 52-byte
 * response. The controlled characterization stream makes that response a
 * single-device Fast Bulk read with a 40-byte payload.
 */
typedef struct {
    uint32_t cycle_frequency_hz;
    uint32_t foreground_count;
    uint32_t foreground_min_cycles;
    uint32_t foreground_max_cycles;
    uint32_t fast_bulk_count;
    uint32_t fast_bulk_min_cycles;
    uint32_t fast_bulk_max_cycles;
    uint32_t unmatched_fast_bulk_count;
    uint32_t overwritten_idle_count;
    uint32_t uart_rx_error_count;
    uint32_t validity_flags;
} dxl_stm32_uart_lpdma_latency_diagnostics_t;

bool dxl_stm32_uart_lpdma_setup_with_config(
    dxl_hal_t *hal,
    const dxl_stm32_uart_lpdma_config_t *config,
    uint32_t baudrate);
void dxl_stm32_uart_lpdma_setup(dxl_hal_t *hal, uint32_t baudrate);
bool dxl_stm32_uart_lpdma_irq_handler(void);
void dxl_stm32_uart_lpdma_begin_process_budget(uint16_t byte_budget);
uint16_t dxl_stm32_uart_lpdma_rx_pending(void);
uint16_t dxl_stm32_uart_lpdma_rx_peek(uint16_t offset, uint8_t *buffer, uint16_t length);
bool dxl_stm32_uart_lpdma_rx_consume(uint16_t length);
bool dxl_stm32_uart_lpdma_tx_start_copy(const uint8_t *data, uint16_t length);
bool dxl_stm32_uart_lpdma_tx_busy(void);
void dxl_stm32_uart_lpdma_get_tx_status(
    dxl_stm32_uart_lpdma_tx_status_t *status);
void dxl_stm32_uart_lpdma_flush_tx(void);
void dxl_stm32_uart_lpdma_flush_rx(void);
bool dxl_stm32_uart_lpdma_suspend(void);
bool dxl_stm32_uart_lpdma_resume(uint32_t baudrate);
#if DXL_STM32_UART_LPDMA_RX_WRAP_IRQ
/* Wire the RX channel vector to this handler. Only the foreground owner
 * may discard a lost window, together with its partial protocol state. */
void dxl_stm32_uart_lpdma_rx_dma_irq_handler(void);
bool dxl_stm32_uart_lpdma_recover_rx_gap(void);
bool dxl_stm32_uart_lpdma_rx_idle(void);
#endif
void dxl_stm32_uart_lpdma_get_diagnostics(dxl_stm32_uart_lpdma_diagnostics_t *diagnostics);
void dxl_stm32_uart_lpdma_get_profile(dxl_stm32_uart_lpdma_profile_t *profile);
void dxl_stm32_uart_lpdma_reset_timing(void);
void dxl_stm32_uart_lpdma_get_latency_diagnostics(
    dxl_stm32_uart_lpdma_latency_diagnostics_t *diagnostics);

#ifdef __cplusplus
}
#endif

#endif
