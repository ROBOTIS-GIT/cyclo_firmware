/* SPDX-License-Identifier: Apache-2.0 */
#ifndef IMU_FIFO_TRACE_H
#define IMU_FIFO_TRACE_H

#include "cyclo_service_event.h"
#include "icm42670p.h"
#include "stm32_spi_lpdma_profile.h"

/* Optional diagnostics, owned by the single foreground IMU service.
 * Only a selected poll needs an IRQ snapshot and an SPI profile. */
typedef struct {
  uint32_t imu_ready_before_dxl_rt_count;
  uint32_t dxl_rt_while_imu_ready_last_cycles;
  uint32_t dxl_rt_while_imu_ready_max_cycles;
  uint32_t dxl_rt_while_imu_ready_last_processed;
  uint32_t dxl_rt_while_imu_ready_max_processed;
  uint32_t slow_enter_while_imu_ready_count;
  uint32_t imu_ready_after_background_count;
  uint32_t imu_ready_after_slow_count;
} imu_fifo_schedule_t;

typedef struct {
  uint32_t cycle;
  uint32_t poll_cycles;
  uint32_t exti_to_poll_last_cycles;
  uint32_t exti_to_poll_max_cycles;
  uint32_t last_event_batch;
  uint32_t max_event_batch;
  uint32_t missed_event_count;
  uint32_t no_sample_count;
  uint32_t poll_count;
  uint32_t sample_count;
  uint8_t pending_before;
  uint8_t pending_index_before;
  uint8_t async_before;
  bool service_pending_before;
  bool updated;
  bool dxl_irq_pending;
} imu_fifo_poll_t;

typedef void (*imu_fifo_store_t)(uint16_t address, uint32_t value);

uint8_t imu_fifo_trace_select(const icm42670p_t *sensor);
void imu_fifo_trace_capture(uint8_t events, const icm42670p_t *sensor,
                            const imu_fifo_poll_t *poll,
                            const imu_fifo_schedule_t *schedule,
                            const cyclo_service_event_snapshot_t *irq,
                            const stm32_spi_lpdma_profile_t *spi);

void imu_fifo_trace_publish_backlog(imu_fifo_store_t store);
void imu_fifo_trace_publish_histogram(imu_fifo_store_t store, const icm42670p_t *sensor);
void imu_fifo_trace_publish_burst(imu_fifo_store_t store, const icm42670p_t *sensor,
                                  const imu_fifo_schedule_t *schedule,
                                  const stm32_spi_lpdma_profile_t *spi, bool has_cycles);
void imu_fifo_trace_publish_precount(imu_fifo_store_t store, const icm42670p_t *sensor,
                                     bool has_cycles);
void imu_fifo_trace_publish_sequence(imu_fifo_store_t store, bool has_cycles);

#endif
