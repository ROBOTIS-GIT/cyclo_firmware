/* SPDX-License-Identifier: Apache-2.0 */
#ifndef STM32_SPI_LPDMA_PROFILE_H_
#define STM32_SPI_LPDMA_PROFILE_H_

#include <stdint.h>

#define STM32_SPI_LPDMA_PROFILE_FLAG_CYCLE_COUNTER \
  (UINT32_C(1) << 0)
#define STM32_SPI_LPDMA_PROFILE_FLAG_LATE_REAP_ACCEPTED \
  (UINT32_C(1) << 1)
#define STM32_SPI_LPDMA_PROFILE_FLAG_PHYSICAL_LATE_REJECTED \
  (UINT32_C(1) << 2)
#define STM32_SPI_LPDMA_PROFILE_FLAG_UNPROVEN_LATE_REJECTED \
  (UINT32_C(1) << 3)
#define STM32_SPI_LPDMA_PROFILE_FLAG_FOREGROUND_DMA_ERROR \
  (UINT32_C(1) << 4)

typedef struct {
  uint32_t start_total_last_cycles;
  uint32_t start_total_max_cycles;
  uint32_t start_prepare_last_cycles;
  uint32_t start_prepare_max_cycles;
  uint32_t start_dma_reset_last_cycles;
  uint32_t start_dma_reset_max_cycles;
  uint32_t start_spi_reset_last_cycles;
  uint32_t start_spi_reset_max_cycles;
  uint32_t start_rx_config_last_cycles;
  uint32_t start_rx_config_max_cycles;
  uint32_t start_tx_config_last_cycles;
  uint32_t start_tx_config_max_cycles;
  uint32_t start_enable_last_cycles;
  uint32_t start_enable_max_cycles;
  uint32_t complete_total_last_cycles;
  uint32_t complete_total_max_cycles;
  uint32_t complete_stop_last_cycles;
  uint32_t complete_stop_max_cycles;
  uint32_t complete_copy_last_cycles;
  uint32_t complete_copy_max_cycles;
  uint32_t transfer_last_bytes;
  uint32_t transfer_max_bytes;
  uint32_t transfer_count;
  uint32_t rx_done_from_start_last_cycles;
  uint32_t rx_done_from_start_max_cycles;
  uint32_t rx_done_to_complete_last_cycles;
  uint32_t rx_done_to_complete_max_cycles;
  /*
   * Count only transfers with a captured, on-time physical RX completion
   * that foreground consumed after the service deadline. This is scheduler
   * latency, not an SPI transfer failure. Physically late or unprovably late
   * completions increment timeout_count instead.
   */
  uint32_t late_complete_count;
  uint32_t late_complete_last_cycles;
  uint32_t late_complete_max_cycles;
  uint32_t timeout_count;
  uint32_t tx_error_irq_count;
  uint32_t rx_error_irq_count;
  uint32_t abort_count;
  uint32_t timeout_context_packed;
  uint32_t timeout_spi_sr;
  uint32_t timeout_spi_cr1;
  uint32_t timeout_spi_cr2;
  uint32_t timeout_spi_cfg1;
  uint32_t timeout_spi_cfg2;
  uint32_t timeout_spi_ier;
  uint32_t timeout_spi_autocr;
  uint32_t timeout_dma_rx_csr;
  uint32_t timeout_dma_rx_ccr;
  uint32_t timeout_dma_rx_ctr1;
  uint32_t timeout_dma_rx_ctr2;
  uint32_t timeout_dma_rx_cbr1;
  uint32_t timeout_dma_rx_csar;
  uint32_t timeout_dma_rx_cdar;
  uint32_t timeout_dma_tx_csr;
  uint32_t timeout_dma_tx_ccr;
  uint32_t timeout_dma_tx_ctr1;
  uint32_t timeout_dma_tx_ctr2;
  uint32_t timeout_dma_tx_cbr1;
  uint32_t timeout_dma_tx_csar;
  uint32_t timeout_dma_tx_cdar;
  uint32_t eot_recovery_count;
  uint32_t eot_recovery_fail_count;
  uint32_t eot_recovery_last_sr_before;
  uint32_t eot_recovery_last_sr_after;
  uint32_t flags;
} stm32_spi_lpdma_profile_t;

#endif
