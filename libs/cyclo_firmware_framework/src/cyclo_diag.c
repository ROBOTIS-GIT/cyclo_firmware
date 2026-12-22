#include "cyclo_diag.h"

#include <string.h>

static void write32_if_mapped(dxl_control_table_t *ct,
                              uint16_t address,
                              uint32_t value)
{
  if (ct != NULL && address != CYCLO_DIAG_CT_ADDR_UNUSED) {
    dxl_ct_write32(ct, address, value);
  }
}

static void write16_if_mapped(dxl_control_table_t *ct,
                              uint16_t address,
                              uint16_t value)
{
  if (ct != NULL && address != CYCLO_DIAG_CT_ADDR_UNUSED) {
    dxl_ct_write16(ct, address, value);
  }
}

static void write8_if_mapped(dxl_control_table_t *ct,
                             uint16_t address,
                             uint8_t value)
{
  if (ct != NULL && address != CYCLO_DIAG_CT_ADDR_UNUSED) {
    dxl_ct_write8(ct, address, value);
  }
}

void cyclo_diag_clear(cyclo_diag_snapshot_t *diag)
{
  if (diag != NULL) {
    memset(diag, 0, sizeof(*diag));
  }
}

void cyclo_diag_collect_dxl_slave(cyclo_diag_snapshot_t *diag,
                                  const dxl_slave_t *slave)
{
  if (diag == NULL) {
    return;
  }

  if (slave == NULL) {
    cyclo_diag_clear(diag);
    return;
  }

  dxl_slave_get_stats(slave,
                      &diag->dxl_rx_packet_count,
                      &diag->dxl_tx_packet_count,
                      &diag->dxl_rx_error_count);
  dxl_slave_get_fast_diagnostics(slave,
                                 &diag->fast_deferred_wait_count,
                                 &diag->fast_snoop_byte_count,
                                 &diag->fast_deferred_send_count,
                                 &diag->fast_tail_drain_byte_count,
                                 &diag->fast_tail_drain_incomplete_count,
                                 &diag->fast_validation_error_count);
  diag->fast_residue_timeout_count = dxl_slave_get_fast_residue_timeout_count(slave);
}

void cyclo_diag_collect_uart_dma(cyclo_diag_snapshot_t *diag,
                                 const cyclo_diag_uart_dma_snapshot_t *uart)
{
  if (diag == NULL || uart == NULL) {
    return;
  }

  diag->uart_rx_error_count = uart->rx_error_count;
  diag->uart_tx_error_count = uart->tx_error_count;
  diag->uart_ore_count = uart->overrun_error_count;
  diag->uart_fe_count = uart->framing_error_count;
  diag->uart_ne_count = uart->noise_error_count;
  diag->uart_tx_timeout_count = uart->tx_timeout_count;
  diag->uart_tx_stall_recovery_count = uart->tx_stall_recovery_count;
  diag->uart_rx_muted_recovery_count = uart->rx_muted_recovery_count;
  diag->uart_rx_reack_timeout_count = uart->rx_reack_timeout_count;
  diag->last_rx_cycle = uart->last_rx_idle_cycle;
  diag->last_tx_start_cycle = uart->last_tx_start_cycle;
  diag->last_tx_dma_enable_cycle = uart->last_tx_dma_enable_cycle;
  diag->last_tx_complete_cycle = uart->last_tx_complete_cycle;
  diag->last_tx_start_idle_delta_cycles = uart->last_tx_start_idle_delta_cycles;
  diag->last_tx_dma_enable_idle_delta_cycles =
      uart->last_tx_dma_enable_idle_delta_cycles;
  diag->last_tx_dma_setup_cycles = uart->last_tx_dma_setup_cycles;
  diag->last_tx_dma_transfer_cycles = uart->last_tx_dma_transfer_cycles;
  diag->tx_start_idle_delta_count =
      uart->tx_start_idle_delta_count;
  diag->tx_start_idle_delta_min_cycles =
      uart->tx_start_idle_delta_min_cycles;
  diag->tx_start_idle_delta_max_cycles =
      uart->tx_start_idle_delta_max_cycles;
  diag->tx_dma_enable_idle_delta_count =
      uart->tx_dma_enable_idle_delta_count;
  diag->tx_dma_enable_idle_delta_min_cycles =
      uart->tx_dma_enable_idle_delta_min_cycles;
  diag->tx_dma_enable_idle_delta_max_cycles =
      uart->tx_dma_enable_idle_delta_max_cycles;
  diag->last_tx_length = (uint16_t)uart->last_tx_length;
}

void cyclo_diag_write_timing_ct(dxl_control_table_t *ct,
                                const cyclo_diag_timing_ct_map_t *map,
                                const cyclo_diag_snapshot_t *diag)
{
  if (ct == NULL || map == NULL || diag == NULL) {
    return;
  }

  write32_if_mapped(ct, map->last_rx_cycle_addr, diag->last_rx_cycle);
  write32_if_mapped(ct, map->last_tx_start_cycle_addr,
                    diag->last_tx_start_cycle);
  write32_if_mapped(ct, map->last_tx_dma_enable_cycle_addr,
                    diag->last_tx_dma_enable_cycle);
  write32_if_mapped(ct, map->last_tx_complete_cycle_addr,
                    diag->last_tx_complete_cycle);
  write32_if_mapped(ct, map->last_tx_length_addr,
                    diag->last_tx_length);
  write32_if_mapped(ct, map->last_tx_start_idle_delta_cycles_addr,
                    diag->last_tx_start_idle_delta_cycles);
  write32_if_mapped(ct, map->last_tx_dma_enable_idle_delta_cycles_addr,
                    diag->last_tx_dma_enable_idle_delta_cycles);
  write32_if_mapped(ct, map->last_tx_dma_setup_cycles_addr,
                    diag->last_tx_dma_setup_cycles);
  write32_if_mapped(ct, map->last_tx_dma_transfer_cycles_addr,
                    diag->last_tx_dma_transfer_cycles);
  write32_if_mapped(ct, map->tx_start_idle_delta_count_addr,
                    diag->tx_start_idle_delta_count);
  write32_if_mapped(ct, map->tx_start_idle_delta_min_cycles_addr,
                    diag->tx_start_idle_delta_min_cycles);
  write32_if_mapped(ct, map->tx_start_idle_delta_max_cycles_addr,
                    diag->tx_start_idle_delta_max_cycles);
  write32_if_mapped(ct, map->tx_dma_enable_idle_delta_count_addr,
                    diag->tx_dma_enable_idle_delta_count);
  write32_if_mapped(ct, map->tx_dma_enable_idle_delta_min_cycles_addr,
                    diag->tx_dma_enable_idle_delta_min_cycles);
  write32_if_mapped(ct, map->tx_dma_enable_idle_delta_max_cycles_addr,
                    diag->tx_dma_enable_idle_delta_max_cycles);
}

void cyclo_diag_write_counter_ct(dxl_control_table_t *ct,
                                 const cyclo_diag_counter_ct_map_t *map,
                                 const cyclo_diag_snapshot_t *diag)
{
  if (ct == NULL || map == NULL || diag == NULL) {
    return;
  }

  write32_if_mapped(ct, map->dxl_rx_packet_count_addr,
                    diag->dxl_rx_packet_count);
  write32_if_mapped(ct, map->dxl_tx_packet_count_addr,
                    diag->dxl_tx_packet_count);
  write32_if_mapped(ct, map->dxl_rx_error_count_addr,
                    diag->dxl_rx_error_count);
  write32_if_mapped(ct, map->fast_deferred_wait_count_addr,
                    diag->fast_deferred_wait_count);
  write32_if_mapped(ct, map->fast_snoop_byte_count_addr,
                    diag->fast_snoop_byte_count);
  write32_if_mapped(ct, map->fast_deferred_send_count_addr,
                    diag->fast_deferred_send_count);
  write32_if_mapped(ct, map->fast_tail_drain_byte_count_addr,
                    diag->fast_tail_drain_byte_count);
  write32_if_mapped(ct, map->fast_tail_drain_incomplete_count_addr,
                    diag->fast_tail_drain_incomplete_count);
  write32_if_mapped(ct, map->fast_validation_error_count_addr,
                    diag->fast_validation_error_count);
  write32_if_mapped(ct, map->fast_residue_timeout_count_addr,
                    diag->fast_residue_timeout_count);
  write32_if_mapped(ct, map->uart_rx_error_count_addr,
                    diag->uart_rx_error_count);
  write32_if_mapped(ct, map->uart_tx_error_count_addr,
                    diag->uart_tx_error_count);
  write32_if_mapped(ct, map->uart_ore_count_addr,
                    diag->uart_ore_count);
  write32_if_mapped(ct, map->uart_fe_count_addr,
                    diag->uart_fe_count);
  write32_if_mapped(ct, map->uart_ne_count_addr,
                    diag->uart_ne_count);
  write32_if_mapped(ct, map->uart_tx_timeout_count_addr,
                    diag->uart_tx_timeout_count);
  write32_if_mapped(ct, map->uart_tx_stall_recovery_count_addr,
                    diag->uart_tx_stall_recovery_count);
  write32_if_mapped(ct, map->uart_rx_muted_recovery_count_addr,
                    diag->uart_rx_muted_recovery_count);
  write32_if_mapped(ct, map->uart_rx_reack_timeout_count_addr,
                    diag->uart_rx_reack_timeout_count);
}

void cyclo_diag_write_uart_dma_ct(dxl_control_table_t *ct,
                                  const cyclo_diag_uart_dma_ct_map_t *map,
                                  const cyclo_diag_uart_dma_snapshot_t *uart)
{
  if (ct == NULL || map == NULL || uart == NULL) {
    return;
  }

  write32_if_mapped(ct, map->tx_start_count_addr, uart->tx_start_count);
  write32_if_mapped(ct, map->tx_complete_count_addr,
                    uart->tx_complete_count);
  write32_if_mapped(ct, map->tx_abort_count_addr, uart->tx_abort_count);
  write32_if_mapped(ct, map->tx_busy_reject_count_addr,
                    uart->tx_busy_reject_count);
  write32_if_mapped(ct, map->tx_patch_error_count_addr,
                    uart->tx_patch_error_count);
  write32_if_mapped(ct, map->rx_overflow_count_addr,
                    uart->rx_overflow_count);
  write32_if_mapped(ct, map->rx_dma_recovery_count_addr,
                    uart->rx_dma_recovery_count);
  write32_if_mapped(ct, map->last_tx_duration_cycles_addr,
                    uart->last_tx_duration_cycles);
  write32_if_mapped(ct, map->last_rx_idle_pending_addr,
                    uart->last_rx_idle_pending);
  write32_if_mapped(ct, map->last_error_cycle_addr, uart->last_error_cycle);
  write32_if_mapped(ct, map->last_error_flags_addr, uart->last_error_flags);
  write32_if_mapped(ct, map->last_rx_consume_length_addr,
                    uart->last_rx_consume_length);
}

void cyclo_diag_write_ct(dxl_control_table_t *ct,
                         const cyclo_diag_ct_map_t *map,
                         const cyclo_diag_snapshot_t *diag,
                         const cyclo_diag_uart_dma_snapshot_t *uart)
{
  if (ct == NULL || map == NULL) {
    return;
  }

  cyclo_diag_write_counter_ct(ct, map->counter, diag);
  cyclo_diag_write_timing_ct(ct, map->timing, diag);
  cyclo_diag_write_uart_dma_ct(ct, map->uart_dma, uart);
}

void cyclo_diag_profile_snapshot_from_runtime(
    cyclo_diag_profile_snapshot_t *snapshot,
    const cyclo_dxl_runtime_profile_t *profile,
    uint32_t measurement_sequence)
{
  if (snapshot == NULL) {
    return;
  }

  memset(snapshot, 0, sizeof(*snapshot));
  if (profile == NULL) {
    return;
  }

  snapshot->schema_version = profile->schema_version;
  snapshot->runtime_profile_id = profile->profile_id;
  snapshot->diagnostics_level = (uint8_t)profile->diagnostics_level;
  snapshot->measurement_sequence = measurement_sequence;
}

void cyclo_diag_write_profile_ct(
    dxl_control_table_t *ct,
    const cyclo_diag_profile_ct_map_t *map,
    const cyclo_diag_profile_snapshot_t *profile)
{
  if (ct == NULL || map == NULL || profile == NULL) {
    return;
  }

  write16_if_mapped(ct, map->schema_version_addr,
                    profile->schema_version);
  write16_if_mapped(ct, map->runtime_profile_id_addr,
                    profile->runtime_profile_id);
  write8_if_mapped(ct, map->diagnostics_level_addr,
                   profile->diagnostics_level);
  write32_if_mapped(ct, map->measurement_sequence_addr,
                    profile->measurement_sequence);
}

void cyclo_diag_timing_window_init(cyclo_diag_timing_window_t *window)
{
  if (window != NULL) {
    memset(window, 0, sizeof(*window));
  }
}

void cyclo_diag_timing_window_reset(cyclo_diag_timing_window_t *window)
{
  uint32_t next_sequence;

  if (window == NULL) {
    return;
  }

  next_sequence = window->sequence + 1u;
  memset(window, 0, sizeof(*window));
  window->sequence = next_sequence;
}

void cyclo_diag_timing_window_observe(cyclo_diag_timing_window_t *window,
                                      uint32_t cycles)
{
  if (window == NULL) {
    return;
  }

  window->last_cycles = cycles;
  if (window->count == 0u) {
    window->min_cycles = cycles;
    window->max_cycles = cycles;
  } else {
    if (cycles < window->min_cycles) {
      window->min_cycles = cycles;
    }
    if (cycles > window->max_cycles) {
      window->max_cycles = cycles;
    }
  }
  window->count++;
  window->sum_cycles += cycles;
}

void cyclo_diag_timing_window_snapshot(
    const cyclo_diag_timing_window_t *window,
    cyclo_diag_timing_window_snapshot_t *snapshot)
{
  if (snapshot == NULL) {
    return;
  }

  memset(snapshot, 0, sizeof(*snapshot));
  if (window == NULL) {
    return;
  }

  snapshot->sequence = window->sequence;
  snapshot->count = window->count;
  snapshot->last_cycles = window->last_cycles;
  snapshot->min_cycles = window->min_cycles;
  snapshot->max_cycles = window->max_cycles;
  if (window->count != 0u) {
    snapshot->avg_cycles = (uint32_t)(window->sum_cycles / window->count);
  }
}

uint32_t cyclo_diag_uart_error_total(const cyclo_diag_snapshot_t *diag)
{
  if (diag == NULL) {
    return 0u;
  }
  return diag->uart_rx_error_count +
         diag->uart_tx_error_count +
         diag->uart_ore_count +
         diag->uart_fe_count +
         diag->uart_ne_count +
         diag->uart_tx_timeout_count +
         diag->uart_tx_stall_recovery_count +
         diag->uart_rx_muted_recovery_count +
         diag->uart_rx_reack_timeout_count;
}

uint32_t cyclo_diag_dxl_error_total(const cyclo_diag_snapshot_t *diag)
{
  if (diag == NULL) {
    return 0u;
  }
  return diag->dxl_rx_error_count +
         diag->fast_validation_error_count +
         diag->fast_residue_timeout_count;
}
