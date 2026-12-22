/* SPDX-License-Identifier: Apache-2.0 */
#include "imu_fifo_trace.h"
#include "icm_dxl_ct.h"

#include <assert.h>
#include <stdio.h>

/* Exercise the wire offsets, including the frozen/live boundary, without
 * the STM32 register definitions or access to the IRQ handlers. */
static uint32_t output[ICM_CT_SIZE];
static icm42670p_t sensor;
static imu_fifo_poll_t poll;
static imu_fifo_schedule_t schedule;
static cyclo_service_event_snapshot_t irq;
static stm32_spi_lpdma_profile_t spi;

static void store(uint16_t address, uint32_t value)
{
  assert((uint32_t)address + 4u <= ICM_CT_SIZE);
  output[address] = value;
}

static bool decode(uint32_t count, uint32_t samples)
{
  sensor.profile_fifo_decode_count = count;
  sensor.profile_fifo_decode_samples_last = samples;
  if (samples > sensor.profile_fifo_decode_samples_max) {
    sensor.profile_fifo_decode_samples_max = samples;
  }
  uint8_t events = imu_fifo_trace_select(&sensor);
  if (events == 0u) return false;
  imu_fifo_trace_capture(events, &sensor, &poll, &schedule, &irq, &spi);
  return true;
}

int main(void)
{
  assert(!decode(0u, 0u));
  assert(decode(1u, 2u));
  assert(!decode(1u, 2u));
  imu_fifo_trace_publish_sequence(store, false);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_CAPTURE_COUNT] == 0u);

  poll.cycle = 83u;
  poll.pending_before = 7u;
  poll.pending_index_before = 1u;
  poll.service_pending_before = true;
  poll.updated = true;
  poll.dxl_irq_pending = true;
  sensor.pending_count = 8u;
  sensor.pending_index = 3u;
  sensor.profile_fifo_count_wait_last_cycles = 131u;
  sensor.profile_running_temp_count = 41u;
  spi.rx_done_to_complete_last_cycles = 17u;
  spi.timeout_count = 500u;
  spi.tx_error_irq_count = 1u;
  spi.rx_error_irq_count = 2u;
  spi.abort_count = 256u;
  assert(decode(2u, 3u));
  assert(!decode(3u, 3u));
  imu_fifo_trace_publish_backlog(store);
  imu_fifo_trace_publish_sequence(store, true);
  assert(output[ICM_CT_FIFO_BACKLOG_CAPTURE_COUNT] == 2u);
  assert(output[ICM_CT_FIFO_BACKLOG_CYCLE] == 83u);
  assert(output[ICM_CT_FIFO_BACKLOG_PENDING_BEFORE] == 0x0701u);
  assert(output[ICM_CT_FIFO_BACKLOG_PENDING_REMAINING_AFTER] == 5u);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_CAPTURE_COUNT] == 1u);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_CYCLE] == 83u);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_FLAGS] == (1u | 4u | 8u | 16u | 32u));
  assert(output[ICM_CT_FIFO_SEQ_TRACE_SPI_ERROR_COUNTS_PACKED] == 0xff0201ffu);

  sensor.profile_fifo_count_wait_last_cycles = 300u;
  sensor.profile_running_temp_count = 99u;
  sensor.profile_fifo_decode_samples_3_4_count = 2u;
  spi.rx_done_to_complete_last_cycles = 15u;
  imu_fifo_trace_publish_histogram(store, &sensor);
  imu_fifo_trace_publish_burst(store, &sensor, &schedule, &spi, true);
  imu_fifo_trace_publish_precount(store, &sensor, false);
  assert(output[ICM_CT_FIFO_DECODE_SAMPLES_3_4_COUNT] == 2u);
  assert(output[ICM_CT_FIFO_BURST_TRACE_COUNT_WAIT_CYCLES] == 131u);
  assert(output[ICM_CT_FIFO_BURST_COUNT_WAIT_LAST_CYCLES] == 300u);
  assert(output[ICM_CT_FIFO_BURST_TRACE_SPI_RX_DONE_TO_COMPLETE_CYCLES] == 17u);
  assert(output[ICM_CT_FIFO_BURST_SPI_RX_DONE_TO_COMPLETE_LAST_CYCLES] == 15u);
  assert(output[ICM_CT_FIFO_PRECOUNT_TRACE_TEMP_COUNT] == 41u);
  assert(output[ICM_CT_FIFO_PRECOUNT_TEMP_COUNT] == 99u);

  sensor.pending_index = 9u;
  assert(decode(4u, 9u));
  assert(!decode(4u, 9u));
  assert(decode(5u, 9u));
  imu_fifo_trace_publish_sequence(store, false);
  imu_fifo_trace_publish_backlog(store);
  assert(output[ICM_CT_FIFO_BACKLOG_PENDING_REMAINING_AFTER] == 0u);
  assert(output[ICM_CT_FIFO_BACKLOG_CAPTURE_COUNT] == 3u);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_CAPTURE_COUNT] == 3u);
  assert(output[ICM_CT_FIFO_SEQ_TRACE_FLAGS] == (2u | 8u | 16u | 32u));

  /* Inject out-of-range bytes to check widening and cursor wrap handling. */
  sensor.pending_count = 250u;
  sensor.pending_index = 81u;
  assert(decode(6u, 10u));
  imu_fifo_trace_publish_backlog(store);
  assert(output[ICM_CT_FIFO_BACKLOG_PENDING_REMAINING_AFTER] == 169u);
  puts("IMU FIFO trace tests passed");
  return 0;
}
