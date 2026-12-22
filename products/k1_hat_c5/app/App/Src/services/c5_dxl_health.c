#include "services/c5_dxl_health.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

static uint32_t counter_delta(uint32_t current, uint32_t previous)
{
  return current - previous;
}

static uint16_t saturating_add_u16(uint16_t value, uint32_t increment)
{
  if (increment >= (uint32_t)(UINT16_MAX - value)) {
    return UINT16_MAX;
  }
  return (uint16_t)(value + increment);
}

void c5_dxl_health_init(c5_dxl_health_t *health)
{
  if (health != NULL) {
    memset(health, 0, sizeof(*health));
  }
}

void c5_dxl_health_update(c5_dxl_health_t *health,
                          const c5_dxl_health_sample_t *sample,
                          uint32_t now_ms)
{
  uint32_t error_delta;
  uint32_t packet_delta;

  if (health == NULL || sample == NULL) {
    return;
  }
  if (health->initialized == 0u) {
    health->previous = *sample;
    health->initialized = 1u;
    return;
  }

  packet_delta = counter_delta(sample->rx_packet_count,
                               health->previous.rx_packet_count);
  error_delta = counter_delta(sample->rx_error_count,
                              health->previous.rx_error_count) +
                counter_delta(sample->tx_abort_count,
                              health->previous.tx_abort_count) +
                counter_delta(sample->tx_patch_error_count,
                              health->previous.tx_patch_error_count) +
                counter_delta(sample->rx_overflow_count,
                              health->previous.rx_overflow_count);
  health->previous = *sample;

  if (health->fault_active != 0u) {
    if (error_delta != 0u) {
      health->recovery_packet_count = 0u;
      return;
    }
    health->recovery_packet_count =
      saturating_add_u16(health->recovery_packet_count, packet_delta);
    if (health->recovery_packet_count >= C5_DXL_HEALTH_RECOVERY_PACKETS) {
      health->fault_active = 0u;
      health->error_count = 0u;
      health->recovery_packet_count = 0u;
    }
    return;
  }

  /* A packet received in the same sampling interval as a transport error is
   * not a clean recovery packet.  Account errors first so a busy, degraded
   * link cannot hide every overflow/abort behind otherwise valid traffic. */
  if (error_delta == 0u) {
    if (packet_delta != 0u) {
      health->error_count = 0u;
    }
    return;
  }

  if (health->error_count == 0u ||
      (uint32_t)(now_ms - health->error_window_started_ms) >
        C5_DXL_HEALTH_ERROR_WINDOW_MS) {
    health->error_window_started_ms = now_ms;
    health->error_count = 0u;
  }
  health->error_count = saturating_add_u16(health->error_count, error_delta);
  if (health->error_count >= C5_DXL_HEALTH_ERROR_THRESHOLD) {
    health->fault_active = 1u;
    health->recovery_packet_count = 0u;
  }
}

bool c5_dxl_health_fault_active(const c5_dxl_health_t *health)
{
  return health != NULL && health->fault_active != 0u;
}
