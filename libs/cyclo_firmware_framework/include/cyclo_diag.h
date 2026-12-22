#ifndef CYCLO_DIAG_H_
#define CYCLO_DIAG_H_

#include <stdint.h>

#include "cyclo_dxl_timing_profile.h"
#include "dxl_control_table.h"
#include "dxl_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t dxl_rx_packet_count;
  uint32_t dxl_tx_packet_count;
  uint32_t dxl_rx_error_count;
  uint32_t uart_rx_error_count;
  uint32_t uart_tx_error_count;
  uint32_t uart_ore_count;
  uint32_t uart_fe_count;
  uint32_t uart_ne_count;
  uint32_t uart_tx_timeout_count;
  uint32_t uart_tx_stall_recovery_count;
  uint32_t uart_rx_muted_recovery_count;
  uint32_t uart_rx_reack_timeout_count;
  uint32_t fast_deferred_wait_count;
  uint32_t fast_snoop_byte_count;
  uint32_t fast_deferred_send_count;
  uint32_t fast_tail_drain_byte_count;
  uint32_t fast_tail_drain_incomplete_count;
  uint32_t fast_validation_error_count;
  uint32_t fast_residue_timeout_count;
  uint32_t last_rx_cycle;
  uint32_t last_tx_start_cycle;
  uint32_t last_tx_dma_enable_cycle;
  uint32_t last_tx_complete_cycle;
  uint32_t last_tx_start_idle_delta_cycles;
  uint32_t last_tx_dma_enable_idle_delta_cycles;
  uint32_t last_tx_dma_setup_cycles;
  uint32_t last_tx_dma_transfer_cycles;
  uint32_t tx_start_idle_delta_count;
  uint32_t tx_start_idle_delta_min_cycles;
  uint32_t tx_start_idle_delta_max_cycles;
  uint32_t tx_dma_enable_idle_delta_count;
  uint32_t tx_dma_enable_idle_delta_min_cycles;
  uint32_t tx_dma_enable_idle_delta_max_cycles;
  uint16_t last_tx_length;
} cyclo_diag_snapshot_t;

typedef struct {
  uint32_t rx_error_count;
  uint32_t tx_error_count;
  uint32_t overrun_error_count;
  uint32_t framing_error_count;
  uint32_t noise_error_count;
  uint32_t tx_timeout_count;
  uint32_t tx_stall_recovery_count;
  uint32_t rx_muted_recovery_count;
  uint32_t rx_reack_timeout_count;
  uint32_t tx_start_count;
  uint32_t tx_complete_count;
  uint32_t tx_abort_count;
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
  uint32_t last_tx_start_idle_delta_cycles;
  uint32_t last_tx_dma_enable_idle_delta_cycles;
  uint32_t last_tx_length;
  uint32_t last_rx_idle_cycle;
  uint32_t last_rx_idle_pending;
  uint32_t last_error_cycle;
  uint32_t last_error_flags;
  uint32_t last_rx_consume_length;
  uint32_t tx_start_idle_delta_count;
  uint32_t tx_start_idle_delta_min_cycles;
  uint32_t tx_start_idle_delta_max_cycles;
  uint32_t tx_dma_enable_idle_delta_count;
  uint32_t tx_dma_enable_idle_delta_min_cycles;
  uint32_t tx_dma_enable_idle_delta_max_cycles;
} cyclo_diag_uart_dma_snapshot_t;

typedef struct {
  uint32_t sequence;
  uint32_t count;
  uint32_t last_cycles;
  uint32_t min_cycles;
  uint32_t max_cycles;
  uint64_t sum_cycles;
} cyclo_diag_timing_window_t;

typedef struct {
  uint32_t sequence;
  uint32_t count;
  uint32_t last_cycles;
  uint32_t min_cycles;
  uint32_t max_cycles;
  uint32_t avg_cycles;
} cyclo_diag_timing_window_snapshot_t;

typedef struct {
  uint16_t schema_version;
  uint16_t runtime_profile_id;
  uint8_t diagnostics_level;
  uint32_t measurement_sequence;
} cyclo_diag_profile_snapshot_t;

#define CYCLO_DIAG_CT_ADDR_UNUSED 0xFFFFu

typedef struct {
  uint16_t schema_version_addr;
  uint16_t runtime_profile_id_addr;
  uint16_t diagnostics_level_addr;
  uint16_t measurement_sequence_addr;
} cyclo_diag_profile_ct_map_t;

typedef struct {
  uint16_t last_rx_cycle_addr;
  uint16_t last_tx_start_cycle_addr;
  uint16_t last_tx_dma_enable_cycle_addr;
  uint16_t last_tx_complete_cycle_addr;
  uint16_t last_tx_length_addr;
  uint16_t last_tx_start_idle_delta_cycles_addr;
  uint16_t last_tx_dma_enable_idle_delta_cycles_addr;
  uint16_t last_tx_dma_setup_cycles_addr;
  uint16_t last_tx_dma_transfer_cycles_addr;
  uint16_t tx_start_idle_delta_count_addr;
  uint16_t tx_start_idle_delta_min_cycles_addr;
  uint16_t tx_start_idle_delta_max_cycles_addr;
  uint16_t tx_dma_enable_idle_delta_count_addr;
  uint16_t tx_dma_enable_idle_delta_min_cycles_addr;
  uint16_t tx_dma_enable_idle_delta_max_cycles_addr;
} cyclo_diag_timing_ct_map_t;

#define CYCLO_DIAG_TIMING_CT_MAP(                                      \
    LAST_RX_CYCLE_ADDR,                                                \
    LAST_TX_START_CYCLE_ADDR,                                          \
    LAST_TX_DMA_ENABLE_CYCLE_ADDR,                                     \
    LAST_TX_COMPLETE_CYCLE_ADDR,                                       \
    LAST_TX_LENGTH_ADDR,                                               \
    LAST_TX_START_IDLE_DELTA_CYCLES_ADDR,                              \
    LAST_TX_DMA_ENABLE_IDLE_DELTA_CYCLES_ADDR,                         \
    LAST_TX_DMA_SETUP_CYCLES_ADDR,                                     \
    LAST_TX_DMA_TRANSFER_CYCLES_ADDR,                                  \
    TX_START_IDLE_DELTA_COUNT_ADDR,                                    \
    TX_START_IDLE_DELTA_MIN_CYCLES_ADDR,                               \
    TX_START_IDLE_DELTA_MAX_CYCLES_ADDR,                               \
    TX_DMA_ENABLE_IDLE_DELTA_COUNT_ADDR,                               \
    TX_DMA_ENABLE_IDLE_DELTA_MIN_CYCLES_ADDR,                          \
    TX_DMA_ENABLE_IDLE_DELTA_MAX_CYCLES_ADDR)                          \
  {                                                                    \
    .last_rx_cycle_addr = (LAST_RX_CYCLE_ADDR),                        \
    .last_tx_start_cycle_addr = (LAST_TX_START_CYCLE_ADDR),            \
    .last_tx_dma_enable_cycle_addr =                                   \
        (LAST_TX_DMA_ENABLE_CYCLE_ADDR),                               \
    .last_tx_complete_cycle_addr = (LAST_TX_COMPLETE_CYCLE_ADDR),      \
    .last_tx_length_addr = (LAST_TX_LENGTH_ADDR),                      \
    .last_tx_start_idle_delta_cycles_addr =                            \
        (LAST_TX_START_IDLE_DELTA_CYCLES_ADDR),                        \
    .last_tx_dma_enable_idle_delta_cycles_addr =                       \
        (LAST_TX_DMA_ENABLE_IDLE_DELTA_CYCLES_ADDR),                   \
    .last_tx_dma_setup_cycles_addr = (LAST_TX_DMA_SETUP_CYCLES_ADDR),  \
    .last_tx_dma_transfer_cycles_addr =                                \
        (LAST_TX_DMA_TRANSFER_CYCLES_ADDR),                            \
    .tx_start_idle_delta_count_addr =                                  \
        (TX_START_IDLE_DELTA_COUNT_ADDR),                              \
    .tx_start_idle_delta_min_cycles_addr =                             \
        (TX_START_IDLE_DELTA_MIN_CYCLES_ADDR),                         \
    .tx_start_idle_delta_max_cycles_addr =                             \
        (TX_START_IDLE_DELTA_MAX_CYCLES_ADDR),                         \
    .tx_dma_enable_idle_delta_count_addr =                             \
        (TX_DMA_ENABLE_IDLE_DELTA_COUNT_ADDR),                         \
    .tx_dma_enable_idle_delta_min_cycles_addr =                        \
        (TX_DMA_ENABLE_IDLE_DELTA_MIN_CYCLES_ADDR),                    \
    .tx_dma_enable_idle_delta_max_cycles_addr =                        \
        (TX_DMA_ENABLE_IDLE_DELTA_MAX_CYCLES_ADDR),                    \
  }

typedef struct {
  uint16_t dxl_rx_packet_count_addr;
  uint16_t dxl_tx_packet_count_addr;
  uint16_t dxl_rx_error_count_addr;
  uint16_t fast_deferred_wait_count_addr;
  uint16_t fast_snoop_byte_count_addr;
  uint16_t fast_deferred_send_count_addr;
  uint16_t fast_tail_drain_byte_count_addr;
  uint16_t fast_tail_drain_incomplete_count_addr;
  uint16_t fast_validation_error_count_addr;
  uint16_t fast_residue_timeout_count_addr;
  uint16_t uart_rx_error_count_addr;
  uint16_t uart_tx_error_count_addr;
  uint16_t uart_ore_count_addr;
  uint16_t uart_fe_count_addr;
  uint16_t uart_ne_count_addr;
  uint16_t uart_tx_timeout_count_addr;
  uint16_t uart_tx_stall_recovery_count_addr;
  uint16_t uart_rx_muted_recovery_count_addr;
  uint16_t uart_rx_reack_timeout_count_addr;
} cyclo_diag_counter_ct_map_t;

typedef struct {
  uint16_t tx_start_count_addr;
  uint16_t tx_complete_count_addr;
  uint16_t tx_abort_count_addr;
  uint16_t tx_busy_reject_count_addr;
  uint16_t tx_patch_error_count_addr;
  uint16_t rx_overflow_count_addr;
  uint16_t rx_dma_recovery_count_addr;
  uint16_t last_tx_duration_cycles_addr;
  uint16_t last_rx_idle_pending_addr;
  uint16_t last_error_cycle_addr;
  uint16_t last_error_flags_addr;
  uint16_t last_rx_consume_length_addr;
} cyclo_diag_uart_dma_ct_map_t;

typedef struct {
  const cyclo_diag_counter_ct_map_t *counter;
  const cyclo_diag_timing_ct_map_t *timing;
  const cyclo_diag_uart_dma_ct_map_t *uart_dma;
} cyclo_diag_ct_map_t;

void cyclo_diag_clear(cyclo_diag_snapshot_t *diag);
void cyclo_diag_collect_dxl_slave(cyclo_diag_snapshot_t *diag,
                                  const dxl_slave_t *slave);
void cyclo_diag_collect_uart_dma(cyclo_diag_snapshot_t *diag,
                                 const cyclo_diag_uart_dma_snapshot_t *uart);
void cyclo_diag_write_timing_ct(dxl_control_table_t *ct,
                                const cyclo_diag_timing_ct_map_t *map,
                                const cyclo_diag_snapshot_t *diag);
void cyclo_diag_write_counter_ct(dxl_control_table_t *ct,
                                 const cyclo_diag_counter_ct_map_t *map,
                                 const cyclo_diag_snapshot_t *diag);
void cyclo_diag_write_uart_dma_ct(dxl_control_table_t *ct,
                                  const cyclo_diag_uart_dma_ct_map_t *map,
                                  const cyclo_diag_uart_dma_snapshot_t *uart);
void cyclo_diag_write_ct(dxl_control_table_t *ct,
                         const cyclo_diag_ct_map_t *map,
                         const cyclo_diag_snapshot_t *diag,
                         const cyclo_diag_uart_dma_snapshot_t *uart);
void cyclo_diag_profile_snapshot_from_runtime(
    cyclo_diag_profile_snapshot_t *snapshot,
    const cyclo_dxl_runtime_profile_t *profile,
    uint32_t measurement_sequence);
void cyclo_diag_write_profile_ct(
    dxl_control_table_t *ct,
    const cyclo_diag_profile_ct_map_t *map,
    const cyclo_diag_profile_snapshot_t *profile);
void cyclo_diag_timing_window_init(cyclo_diag_timing_window_t *window);
void cyclo_diag_timing_window_reset(cyclo_diag_timing_window_t *window);
void cyclo_diag_timing_window_observe(cyclo_diag_timing_window_t *window,
                                      uint32_t cycles);
void cyclo_diag_timing_window_snapshot(
    const cyclo_diag_timing_window_t *window,
    cyclo_diag_timing_window_snapshot_t *snapshot);
uint32_t cyclo_diag_uart_error_total(const cyclo_diag_snapshot_t *diag);
uint32_t cyclo_diag_dxl_error_total(const cyclo_diag_snapshot_t *diag);

#ifdef __cplusplus
}
#endif

#endif
