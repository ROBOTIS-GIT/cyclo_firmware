/* SPDX-License-Identifier: Apache-2.0 */
#include "imu_fifo_trace.h"

#include "icm_dxl_ct.h"

/* Frozen words are indexed by their named control-table addresses. The tails
 * of the burst and pre-count regions hold live counters sampled at read time. */
static uint32_t backlog[ICM_CT_FIFO_BACKLOG_CONTEXT_LEN / 4u];
static uint32_t burst[(ICM_CT_FIFO_BURST_COUNT_WAIT_LAST_CYCLES -
                       ICM_CT_FIFO_BURST_TRACE_BASE) / 4u];
static uint32_t precount[(ICM_CT_FIFO_PRECOUNT_COUNT_START_INTERVAL_LAST_CYCLES -
                          ICM_CT_FIFO_PRECOUNT_TRACE_BASE) / 4u];
static uint32_t sequence[ICM_CT_FIFO_SEQ_TRACE_LEN / 4u];

#define BACKLOG(field) backlog[(ICM_CT_FIFO_BACKLOG_##field - ICM_CT_FIFO_BACKLOG_CONTEXT_BASE) / 4u]
#define BURST(field) burst[(ICM_CT_FIFO_BURST_TRACE_##field - ICM_CT_FIFO_BURST_TRACE_BASE) / 4u]
#define PRECOUNT(field) precount[(ICM_CT_FIFO_PRECOUNT_TRACE_##field - ICM_CT_FIFO_PRECOUNT_TRACE_BASE) / 4u]
#define SEQ(field) sequence[(ICM_CT_FIFO_SEQ_TRACE_##field - ICM_CT_FIFO_SEQ_TRACE_BASE) / 4u]

enum {
  PEAK = 1u,
  LARGE_BATCH = 2u,
  NEW_SEQUENCE_MAX = 4u
};

uint8_t imu_fifo_trace_select(const icm42670p_t *sensor)
{
  static uint32_t last_decode;
  static uint32_t max_batch;
  uint8_t events = sensor->profile_fifo_decode_samples_max > BACKLOG(SAMPLES_MAX) ? PEAK : 0u;
  const uint32_t count = sensor->profile_fifo_decode_count;
  if (count == 0u || count == last_decode) return events;
  last_decode = count;

  const uint32_t samples = sensor->profile_fifo_decode_samples_last;
  if (samples > max_batch) {
    max_batch = samples;
    if (samples >= 3u) events |= NEW_SEQUENCE_MAX;
  }
  if (samples >= 9u) events |= LARGE_BATCH;
  return events;
}

static uint32_t capped_byte(uint32_t n)
{
  return n < 256u ? n : 255u;
}

void imu_fifo_trace_capture(uint8_t events, const icm42670p_t *sensor,
                            const imu_fifo_poll_t *poll,
                            const imu_fifo_schedule_t *schedule,
                            const cyclo_service_event_snapshot_t *irq,
                            const stm32_spi_lpdma_profile_t *spi)
{
  const uint32_t pending_before = ((uint32_t)poll->pending_before << 8u) | poll->pending_index_before;
  const uint32_t pending_after = ((uint32_t)sensor->pending_count << 8u) | sensor->pending_index;
  const uint32_t phases = ((uint32_t)poll->async_before << 8u) | sensor->async_phase;

  if (events & PEAK) {
    /* A reset can invalidate the cursor. Underflow is outside the byte range. */
    const uint32_t delta = (uint32_t)sensor->pending_count - sensor->pending_index;
    const uint32_t remaining = delta <= UINT8_MAX ? delta : 0u;
    BACKLOG(CAPTURE_COUNT)++;
    BACKLOG(SAMPLES_MAX) = sensor->profile_fifo_decode_samples_max;
    BACKLOG(SAMPLES_LAST) = sensor->profile_fifo_decode_samples_last;
    BACKLOG(CYCLE) = poll->cycle;
    BACKLOG(POLL_COUNT) = poll->poll_count;
    BACKLOG(SAMPLE_COUNT) = poll->sample_count;
    BACKLOG(PENDING_BEFORE) = pending_before;
    BACKLOG(PENDING_AFTER) = pending_after;
    BACKLOG(PENDING_REMAINING_AFTER) = remaining;
    BACKLOG(ASYNC_BEFORE) = poll->async_before;
    BACKLOG(ASYNC_AFTER) = sensor->async_phase;
    BACKLOG(SERVICE_PENDING_BEFORE) = poll->service_pending_before;
    BACKLOG(IMU_UPDATED) = poll->updated;
    BACKLOG(POLL_CYCLES) = poll->poll_cycles;
    BACKLOG(EVENTS_PENDING) = irq->pending_count;
    BACKLOG(LAST_EVENT_BATCH) = poll->last_event_batch;
    BACKLOG(MAX_EVENT_BATCH) = poll->max_event_batch;
    BACKLOG(MISSED_EVENTS) = poll->missed_event_count;
    BACKLOG(EXTI_TO_POLL_LAST_CYCLES) = poll->exti_to_poll_last_cycles;
    BACKLOG(EXTI_TO_POLL_MAX_CYCLES) = poll->exti_to_poll_max_cycles;
    BACKLOG(INT1_LAST_INTERVAL_CYCLES) = irq->last_interval_cycles;
    BACKLOG(INT1_MAX_INTERVAL_CYCLES) = irq->max_interval_cycles;
    BACKLOG(NO_SAMPLE_COUNT) = poll->no_sample_count;
    BACKLOG(DXL_IRQ_PENDING) = poll->dxl_irq_pending;

    BURST(CAPTURE_COUNT)++;
    BURST(SAMPLES_MAX) = sensor->profile_fifo_decode_samples_max;
    BURST(SAMPLES_LAST) = sensor->profile_fifo_decode_samples_last;
    BURST(CYCLE) = poll->cycle;
    BURST(COUNT_WAIT_CYCLES) = sensor->profile_fifo_count_wait_last_cycles;
    BURST(DATA_WAIT_CYCLES) = sensor->profile_fifo_data_wait_last_cycles;
    BURST(COUNT_SAMPLES) = sensor->profile_fifo_count_samples_last;
    BURST(DATA_SAMPLES) = sensor->profile_fifo_data_samples_last;
    BURST(SPI_RX_DONE_TO_COMPLETE_CYCLES) = spi->rx_done_to_complete_last_cycles;
    BURST(IMU_READY_BEFORE_DXL_RT_COUNT) = schedule->imu_ready_before_dxl_rt_count;
    BURST(DXL_RT_WHILE_IMU_READY_MAX_CYCLES) = schedule->dxl_rt_while_imu_ready_max_cycles;
    BURST(DXL_RT_WHILE_IMU_READY_MAX_PROCESSED) = schedule->dxl_rt_while_imu_ready_max_processed;
    BURST(PENDING_REMAINING_AFTER) = remaining;
    BURST(ASYNC_BEFORE_AFTER) = phases;

    PRECOUNT(COUNT_START_INTERVAL_CYCLES) = sensor->profile_fifo_count_start_interval_last_cycles;
    PRECOUNT(DECODE_INTERVAL_CYCLES) = sensor->profile_fifo_decode_interval_last_cycles;
    PRECOUNT(PRE_FIFO_CYCLES) = sensor->profile_running_pre_fifo_last_cycles;
    PRECOUNT(TEMP_CYCLES) = sensor->profile_running_temp_last_cycles;
    PRECOUNT(REG_CHECK_CYCLES) = sensor->profile_running_reg_check_last_cycles;
    PRECOUNT(TEMP_COUNT) = sensor->profile_running_temp_count;
    PRECOUNT(REG_CHECK_COUNT) = sensor->profile_running_reg_check_count;

  }

  if (!(events & (LARGE_BATCH | NEW_SEQUENCE_MAX))) return;
  const uint32_t flags = (events & (LARGE_BATCH | NEW_SEQUENCE_MAX)) |
                         (poll->service_pending_before ? 8u : 0u) |
                         (poll->updated ? 16u : 0u) |
                         (poll->dxl_irq_pending ? 32u : 0u);
  SEQ(CAPTURE_COUNT)++;
  SEQ(DECODE_COUNT) = sensor->profile_fifo_decode_count;
  SEQ(SAMPLES) = sensor->profile_fifo_decode_samples_last;
  SEQ(CYCLE) = poll->cycle;
  SEQ(INT1_IRQ_COUNT) = irq->signal_count;
  SEQ(MISSED_EVENT_COUNT) = poll->missed_event_count;
  SEQ(POLL_COUNT) = poll->poll_count;
  SEQ(SAMPLE_COUNT) = poll->sample_count;
  SEQ(NO_SAMPLE_COUNT) = poll->no_sample_count;
  SEQ(PENDING_BEFORE) = pending_before;
  SEQ(PENDING_AFTER) = pending_after;
  SEQ(ASYNC_BEFORE_AFTER) = phases;
  SEQ(SERVICE_PENDING_BEFORE) = poll->service_pending_before;
  SEQ(IMU_UPDATED) = poll->updated;
  SEQ(POLL_CYCLES) = poll->poll_cycles;
  SEQ(COUNT_WAIT_CYCLES) = sensor->profile_fifo_count_wait_last_cycles;
  SEQ(DATA_WAIT_CYCLES) = sensor->profile_fifo_data_wait_last_cycles;
  SEQ(COUNT_SAMPLES) = sensor->profile_fifo_count_samples_last;
  SEQ(DATA_SAMPLES) = sensor->profile_fifo_data_samples_last;
  SEQ(DECODE_CYCLES) = sensor->profile_fifo_decode_last_cycles;
  SEQ(COUNT_START_INTERVAL_CYCLES) = sensor->profile_fifo_count_start_interval_last_cycles;
  SEQ(DECODE_INTERVAL_CYCLES) = sensor->profile_fifo_decode_interval_last_cycles;
  SEQ(EXTI_TO_POLL_CYCLES) = poll->exti_to_poll_last_cycles;
  SEQ(INT1_INTERVAL_CYCLES) = irq->last_interval_cycles;
  SEQ(DXL_RT_MAX_CYCLES) = schedule->dxl_rt_while_imu_ready_max_cycles;
  SEQ(DXL_RT_MAX_PROCESSED) = schedule->dxl_rt_while_imu_ready_max_processed;
  SEQ(EVENTS_PENDING) = irq->pending_count;
  SEQ(FLAGS) = flags;
  SEQ(COUNT_START_COUNT) = sensor->profile_fifo_count_start_count;
  SEQ(COUNT_EMPTY_COUNT) = sensor->profile_fifo_count_empty_count;
  SEQ(COUNT_NONEMPTY_COUNT) = sensor->profile_fifo_count_nonempty_count;
  SEQ(COUNT_RAW_LAST) = sensor->profile_fifo_count_raw_last;
  SEQ(COUNT_RAW_AT_DECODE) = sensor->profile_fifo_count_raw_at_decode;
  SEQ(COUNT_ATTEMPTS_LAST_DECODE) = sensor->profile_fifo_count_attempts_last_decode;
  SEQ(COUNT_EMPTY_LAST_DECODE) = sensor->profile_fifo_count_empty_last_decode;
  SEQ(COUNT_ATTEMPTS_SINCE_DECODE) = sensor->profile_fifo_count_attempts_since_decode;
  SEQ(COUNT_EMPTY_SINCE_DECODE) = sensor->profile_fifo_count_empty_since_decode;
  SEQ(COUNT_START_FAIL_COUNT) = sensor->profile_fifo_count_start_fail_count;
  SEQ(DATA_START_FAIL_COUNT) = sensor->profile_fifo_data_start_fail_count;
  SEQ(COUNT_COMPLETE_FAIL_COUNT) = sensor->profile_fifo_count_complete_fail_count;
  SEQ(DATA_COMPLETE_FAIL_COUNT) = sensor->profile_fifo_data_complete_fail_count;
  SEQ(DECODE_FAIL_COUNT) = sensor->profile_fifo_decode_fail_count;
  SEQ(BAD_HEADER_COUNT) = sensor->bad_header_count;
  SEQ(SPI_ERROR_COUNTS_PACKED) =
      capped_byte(spi->timeout_count) |
      (capped_byte(spi->tx_error_irq_count) << 8u) |
      (capped_byte(spi->rx_error_irq_count) << 16u) |
      (capped_byte(spi->abort_count) << 24u);
  SEQ(SPI_TIMEOUT_CONTEXT_PACKED) = spi->timeout_context_packed;
}

static void publish(imu_fifo_store_t store, uint16_t address, const uint32_t *words, size_t bytes)
{
  for (size_t i = 0; i < bytes / sizeof(*words); ++i) {
    store(address, words[i]);
    address = (uint16_t)(address + 4u);
  }
}

void imu_fifo_trace_publish_backlog(imu_fifo_store_t store)
{
  publish(store, ICM_CT_FIFO_BACKLOG_CONTEXT_BASE, backlog, sizeof(backlog));
}

void imu_fifo_trace_publish_histogram(imu_fifo_store_t store, const icm42670p_t *sensor)
{
  store(ICM_CT_FIFO_DECODE_SAMPLES_0_COUNT, sensor->profile_fifo_decode_samples_0_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_1_COUNT, sensor->profile_fifo_decode_samples_1_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_2_COUNT, sensor->profile_fifo_decode_samples_2_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_3_4_COUNT, sensor->profile_fifo_decode_samples_3_4_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_5_8_COUNT, sensor->profile_fifo_decode_samples_5_8_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_9_16_COUNT, sensor->profile_fifo_decode_samples_9_16_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_17_32_COUNT, sensor->profile_fifo_decode_samples_17_32_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_OVER_32_COUNT,
        sensor->profile_fifo_decode_samples_over_32_count);
  store(ICM_CT_FIFO_DECODE_SAMPLES_SUM, sensor->profile_fifo_decode_samples_sum);
  store(ICM_CT_FIFO_PENDING_DEPTH_LAST, sensor->profile_pending_depth_last);
  store(ICM_CT_FIFO_PENDING_DEPTH_MAX, sensor->profile_pending_depth_max);
  store(ICM_CT_FIFO_DECODE_HIST_FLAGS, 0u);
}

void imu_fifo_trace_publish_burst(imu_fifo_store_t store, const icm42670p_t *sensor,
                                  const imu_fifo_schedule_t *schedule,
                                  const stm32_spi_lpdma_profile_t *spi, bool has_cycles)
{
  publish(store, ICM_CT_FIFO_BURST_TRACE_BASE, burst, sizeof(burst));
  store(ICM_CT_FIFO_BURST_COUNT_WAIT_LAST_CYCLES, sensor->profile_fifo_count_wait_last_cycles);
  store(ICM_CT_FIFO_BURST_COUNT_WAIT_MAX_CYCLES, sensor->profile_fifo_count_wait_max_cycles);
  store(ICM_CT_FIFO_BURST_DATA_WAIT_LAST_CYCLES, sensor->profile_fifo_data_wait_last_cycles);
  store(ICM_CT_FIFO_BURST_DATA_WAIT_MAX_CYCLES, sensor->profile_fifo_data_wait_max_cycles);
  store(ICM_CT_FIFO_BURST_COUNT_SAMPLES_LAST, sensor->profile_fifo_count_samples_last);
  store(ICM_CT_FIFO_BURST_COUNT_SAMPLES_MAX, sensor->profile_fifo_count_samples_max);
  store(ICM_CT_FIFO_BURST_DATA_SAMPLES_LAST, sensor->profile_fifo_data_samples_last);
  store(ICM_CT_FIFO_BURST_DATA_SAMPLES_MAX, sensor->profile_fifo_data_samples_max);
  store(ICM_CT_FIFO_BURST_SPI_RX_DONE_FROM_START_LAST_CYCLES, spi->rx_done_from_start_last_cycles);
  store(ICM_CT_FIFO_BURST_SPI_RX_DONE_FROM_START_MAX_CYCLES, spi->rx_done_from_start_max_cycles);
  store(ICM_CT_FIFO_BURST_SPI_RX_DONE_TO_COMPLETE_LAST_CYCLES,
        spi->rx_done_to_complete_last_cycles);
  store(ICM_CT_FIFO_BURST_SPI_RX_DONE_TO_COMPLETE_MAX_CYCLES, spi->rx_done_to_complete_max_cycles);
  store(ICM_CT_FIFO_BURST_SCHED_IMU_READY_BEFORE_DXL_RT_COUNT,
        schedule->imu_ready_before_dxl_rt_count);
  store(ICM_CT_FIFO_BURST_SCHED_DXL_RT_WHILE_IMU_READY_LAST_CYCLES,
        schedule->dxl_rt_while_imu_ready_last_cycles);
  store(ICM_CT_FIFO_BURST_SCHED_DXL_RT_WHILE_IMU_READY_MAX_CYCLES,
        schedule->dxl_rt_while_imu_ready_max_cycles);
  store(ICM_CT_FIFO_BURST_SCHED_DXL_RT_WHILE_IMU_READY_LAST_PROCESSED,
        schedule->dxl_rt_while_imu_ready_last_processed);
  store(ICM_CT_FIFO_BURST_SCHED_DXL_RT_WHILE_IMU_READY_MAX_PROCESSED,
        schedule->dxl_rt_while_imu_ready_max_processed);
  store(ICM_CT_FIFO_BURST_SCHED_SLOW_ENTER_WHILE_IMU_READY_COUNT,
        schedule->slow_enter_while_imu_ready_count);
  store(ICM_CT_FIFO_BURST_SCHED_IMU_READY_AFTER_BACKGROUND_COUNT,
        schedule->imu_ready_after_background_count);
  store(ICM_CT_FIFO_BURST_SCHED_IMU_READY_AFTER_SLOW_COUNT, schedule->imu_ready_after_slow_count);
  store(ICM_CT_FIFO_BURST_TRACE_FLAGS, has_cycles ? 1u : 0u);
}

void imu_fifo_trace_publish_precount(imu_fifo_store_t store, const icm42670p_t *sensor,
                                     bool has_cycles)
{
  publish(store, ICM_CT_FIFO_PRECOUNT_TRACE_BASE, precount, sizeof(precount));
  store(ICM_CT_FIFO_PRECOUNT_COUNT_START_INTERVAL_LAST_CYCLES,
        sensor->profile_fifo_count_start_interval_last_cycles);
  store(ICM_CT_FIFO_PRECOUNT_COUNT_START_INTERVAL_MAX_CYCLES,
        sensor->profile_fifo_count_start_interval_max_cycles);
  store(ICM_CT_FIFO_PRECOUNT_DECODE_INTERVAL_LAST_CYCLES,
        sensor->profile_fifo_decode_interval_last_cycles);
  store(ICM_CT_FIFO_PRECOUNT_DECODE_INTERVAL_MAX_CYCLES,
        sensor->profile_fifo_decode_interval_max_cycles);
  store(ICM_CT_FIFO_PRECOUNT_PRE_FIFO_LAST_CYCLES, sensor->profile_running_pre_fifo_last_cycles);
  store(ICM_CT_FIFO_PRECOUNT_PRE_FIFO_MAX_CYCLES, sensor->profile_running_pre_fifo_max_cycles);
  store(ICM_CT_FIFO_PRECOUNT_TEMP_LAST_CYCLES, sensor->profile_running_temp_last_cycles);
  store(ICM_CT_FIFO_PRECOUNT_TEMP_MAX_CYCLES, sensor->profile_running_temp_max_cycles);
  store(ICM_CT_FIFO_PRECOUNT_TEMP_COUNT, sensor->profile_running_temp_count);
  store(ICM_CT_FIFO_PRECOUNT_REG_CHECK_LAST_CYCLES, sensor->profile_running_reg_check_last_cycles);
  store(ICM_CT_FIFO_PRECOUNT_REG_CHECK_MAX_CYCLES, sensor->profile_running_reg_check_max_cycles);
  store(ICM_CT_FIFO_PRECOUNT_REG_CHECK_COUNT, sensor->profile_running_reg_check_count);
  store(ICM_CT_FIFO_PRECOUNT_TRACE_FLAGS, has_cycles ? 1u : 0u);
}

void imu_fifo_trace_publish_sequence(imu_fifo_store_t store, bool has_cycles)
{
  SEQ(FLAGS) = (SEQ(FLAGS) & ~UINT32_C(1)) | (has_cycles ? 1u : 0u);
  publish(store, ICM_CT_FIFO_SEQ_TRACE_BASE, sequence, sizeof(sequence));
}
