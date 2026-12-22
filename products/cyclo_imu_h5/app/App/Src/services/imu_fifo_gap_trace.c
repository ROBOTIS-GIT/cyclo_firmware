/* SPDX-License-Identifier: Apache-2.0 */
#include "imu_fifo_gap_trace.h"
#include "cyclo_stm32_timebase.h"
#include "icm_dxl_ct.h"

/* Record the busiest interval between FIFO decode and next count request. */
static bool fifo_gap_active;
static uint32_t fifo_gap_last_decode_count_seen;
static uint32_t fifo_gap_current_decode_count;
static uint32_t fifo_gap_current_imu_poll_cycles;
static uint32_t fifo_gap_current_imu_poll_count;
static uint32_t fifo_gap_current_imu_sample_cycles;
static uint32_t fifo_gap_current_imu_sample_count;
static uint32_t fifo_gap_current_dxl_rt_cycles;
static uint32_t fifo_gap_current_dxl_rt_count;
static uint32_t fifo_gap_current_dxl_slow_cycles;
static uint32_t fifo_gap_current_dxl_slow_count;
static uint32_t fifo_gap_current_led_cycles;
static uint32_t fifo_gap_current_led_count;
static uint32_t fifo_gap_trace_capture_count;
static uint32_t fifo_gap_trace_interval_cycles;
static uint32_t fifo_gap_trace_imu_poll_cycles;
static uint32_t fifo_gap_trace_imu_poll_count;
static uint32_t fifo_gap_trace_imu_sample_cycles;
static uint32_t fifo_gap_trace_imu_sample_count;
static uint32_t fifo_gap_trace_dxl_rt_cycles;
static uint32_t fifo_gap_trace_dxl_rt_count;
static uint32_t fifo_gap_trace_dxl_slow_cycles;
static uint32_t fifo_gap_trace_dxl_slow_count;
static uint32_t fifo_gap_trace_led_cycles;
static uint32_t fifo_gap_trace_led_count;
static uint32_t fifo_gap_trace_known_cycles;
static uint32_t fifo_gap_trace_unaccounted_cycles;
static uint32_t fifo_gap_trace_count_start_cycle;
static uint32_t fifo_gap_trace_decode_count;
static uint32_t fifo_gap_trace_pending_remaining;
static uint32_t fifo_gap_trace_events_pending;
static uint32_t fifo_gap_trace_async_before_after;
static uint32_t fifo_gap_trace_last_interval_cycles;
static uint32_t fifo_gap_trace_max_interval_cycles;

void fifo_gap_trace_reset(void)
{
  fifo_gap_active = false;
  fifo_gap_last_decode_count_seen = 0u;
  fifo_gap_current_decode_count = 0u;
  fifo_gap_current_imu_poll_cycles = 0u;
  fifo_gap_current_imu_poll_count = 0u;
  fifo_gap_current_imu_sample_cycles = 0u;
  fifo_gap_current_imu_sample_count = 0u;
  fifo_gap_current_dxl_rt_cycles = 0u;
  fifo_gap_current_dxl_rt_count = 0u;
  fifo_gap_current_dxl_slow_cycles = 0u;
  fifo_gap_current_dxl_slow_count = 0u;
  fifo_gap_current_led_cycles = 0u;
  fifo_gap_current_led_count = 0u;
  fifo_gap_trace_capture_count = 0u;
  fifo_gap_trace_interval_cycles = 0u;
  fifo_gap_trace_imu_poll_cycles = 0u;
  fifo_gap_trace_imu_poll_count = 0u;
  fifo_gap_trace_imu_sample_cycles = 0u;
  fifo_gap_trace_imu_sample_count = 0u;
  fifo_gap_trace_dxl_rt_cycles = 0u;
  fifo_gap_trace_dxl_rt_count = 0u;
  fifo_gap_trace_dxl_slow_cycles = 0u;
  fifo_gap_trace_dxl_slow_count = 0u;
  fifo_gap_trace_led_cycles = 0u;
  fifo_gap_trace_led_count = 0u;
  fifo_gap_trace_known_cycles = 0u;
  fifo_gap_trace_unaccounted_cycles = 0u;
  fifo_gap_trace_count_start_cycle = 0u;
  fifo_gap_trace_decode_count = 0u;
  fifo_gap_trace_pending_remaining = 0u;
  fifo_gap_trace_events_pending = 0u;
  fifo_gap_trace_async_before_after = 0u;
  fifo_gap_trace_last_interval_cycles = 0u;
  fifo_gap_trace_max_interval_cycles = 0u;
}

static void fifo_gap_trace_clear_current(void)
{
  fifo_gap_current_imu_poll_cycles = 0u;
  fifo_gap_current_imu_poll_count = 0u;
  fifo_gap_current_imu_sample_cycles = 0u;
  fifo_gap_current_imu_sample_count = 0u;
  fifo_gap_current_dxl_rt_cycles = 0u;
  fifo_gap_current_dxl_rt_count = 0u;
  fifo_gap_current_dxl_slow_cycles = 0u;
  fifo_gap_current_dxl_slow_count = 0u;
  fifo_gap_current_led_cycles = 0u;
  fifo_gap_current_led_count = 0u;
}

void fifo_gap_trace_note_decode(icm42670p_t *sensor)
{
  icm42670p_profile_t profile;

  icm42670p_get_profile(sensor, &profile);
  if (profile.fifo_decode_count == 0u ||
      profile.fifo_decode_count == fifo_gap_last_decode_count_seen) {
    return;
  }

  fifo_gap_last_decode_count_seen = profile.fifo_decode_count;
  fifo_gap_current_decode_count = profile.fifo_decode_count;
  fifo_gap_trace_clear_current();
  fifo_gap_active = true;
}

void fifo_gap_trace_note_count_start(icm42670p_t *sensor,
                                     const cyclo_service_event_t *event,
                                     uint8_t async_before)
{
  icm42670p_profile_t profile;
  uint32_t interval;
  uint32_t known;
  uint32_t pending_remaining;

  if (!fifo_gap_active) {
    return;
  }

  icm42670p_get_profile(sensor, &profile);
  interval = profile.fifo_count_start_interval_last_cycles;
  if (interval == 0u) {
    return;
  }

  known = fifo_gap_current_imu_poll_cycles +
          fifo_gap_current_imu_sample_cycles +
          fifo_gap_current_dxl_rt_cycles +
          fifo_gap_current_dxl_slow_cycles +
          fifo_gap_current_led_cycles;
  pending_remaining = (sensor->pending_count >= sensor->pending_index) ?
                      (uint32_t)(sensor->pending_count - sensor->pending_index) : 0u;
  fifo_gap_trace_last_interval_cycles = interval;
  if (interval >= fifo_gap_trace_max_interval_cycles) {
    fifo_gap_trace_capture_count++;
    fifo_gap_trace_max_interval_cycles = interval;
    fifo_gap_trace_interval_cycles = interval;
    fifo_gap_trace_imu_poll_cycles = fifo_gap_current_imu_poll_cycles;
    fifo_gap_trace_imu_poll_count = fifo_gap_current_imu_poll_count;
    fifo_gap_trace_imu_sample_cycles = fifo_gap_current_imu_sample_cycles;
    fifo_gap_trace_imu_sample_count = fifo_gap_current_imu_sample_count;
    fifo_gap_trace_dxl_rt_cycles = fifo_gap_current_dxl_rt_cycles;
    fifo_gap_trace_dxl_rt_count = fifo_gap_current_dxl_rt_count;
    fifo_gap_trace_dxl_slow_cycles = fifo_gap_current_dxl_slow_cycles;
    fifo_gap_trace_dxl_slow_count = fifo_gap_current_dxl_slow_count;
    fifo_gap_trace_led_cycles = fifo_gap_current_led_cycles;
    fifo_gap_trace_led_count = fifo_gap_current_led_count;
    fifo_gap_trace_known_cycles = known;
    fifo_gap_trace_unaccounted_cycles = (interval > known) ? (interval - known) : 0u;
    fifo_gap_trace_count_start_cycle = cyclo_stm32_timebase_cycles_now();
    fifo_gap_trace_decode_count = fifo_gap_current_decode_count;
    fifo_gap_trace_pending_remaining = pending_remaining;
    fifo_gap_trace_events_pending =
        cyclo_service_event_pending(event);
    fifo_gap_trace_async_before_after = ((uint32_t)async_before << 8u) | sensor->async_phase;
  }

  fifo_gap_active = false;
}

void fifo_gap_trace_add_imu_poll(uint32_t cycles)
{
  if (fifo_gap_active) {
    fifo_gap_current_imu_poll_cycles += cycles;
    fifo_gap_current_imu_poll_count++;
  }
}

void fifo_gap_trace_add_imu_samples(uint32_t cycles, uint8_t samples)
{
  if (fifo_gap_active) {
    fifo_gap_current_imu_sample_cycles += cycles;
    fifo_gap_current_imu_sample_count += samples;
  }
}

void fifo_gap_trace_add_dxl_rt(uint32_t cycles)
{
  if (fifo_gap_active) {
    fifo_gap_current_dxl_rt_cycles += cycles;
    fifo_gap_current_dxl_rt_count++;
  }
}

void fifo_gap_trace_add_dxl_slow(uint32_t cycles)
{
  if (fifo_gap_active) {
    fifo_gap_current_dxl_slow_cycles += cycles;
    fifo_gap_current_dxl_slow_count++;
  }
}

void fifo_gap_trace_add_led(uint32_t cycles)
{
  if (fifo_gap_active) {
    fifo_gap_current_led_cycles += cycles;
    fifo_gap_current_led_count++;
  }
}

void fifo_gap_trace_update_ct(void (*diag_write32)(uint16_t, uint32_t))
{
  uint16_t address = ICM_CT_FIFO_GAP_TRACE_BASE;
  uint32_t flags = 0u;

  if (cyclo_stm32_timebase_has_cycle_counter()) {
    flags |= 1u;
  }
  if (fifo_gap_active) {
    flags |= 2u;
  }

  diag_write32(address, fifo_gap_trace_capture_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_interval_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_imu_poll_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_imu_poll_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_imu_sample_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_imu_sample_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_dxl_rt_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_dxl_rt_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_dxl_slow_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_dxl_slow_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_led_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_led_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_known_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_unaccounted_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_count_start_cycle); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_decode_count); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_pending_remaining); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_events_pending); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_async_before_after); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_last_interval_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, fifo_gap_trace_max_interval_cycles); address = (uint16_t)(address + 4u);
  diag_write32(address, flags);
}
