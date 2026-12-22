#include "imu_control_service_liveness.h"

#include <stddef.h>
#include <string.h>

static void increment_saturating_u32(uint32_t *value)
{
  if (*value != UINT32_MAX) {
    ++(*value);
  }
}

static bool record_timeout_if_due(
    imu_control_service_liveness_snapshot_t *state)
{
  if (state->transaction_timed_out ||
      state->last_age_us < state->deadline_us) {
    return false;
  }

  state->transaction_timed_out = true;
  state->timeout_latched = true;
  increment_saturating_u32(&state->timeout_count);
  return true;
}

static void update_age(
    imu_control_service_liveness_snapshot_t *state,
    uint32_t now_us)
{
  state->last_age_us =
      now_us - state->transaction_start_us;
  if (state->last_age_us > state->maximum_age_us) {
    state->maximum_age_us = state->last_age_us;
  }
}

bool imu_control_service_liveness_init(
    imu_control_service_liveness_t *monitor,
    uint32_t deadline_us)
{
  if (monitor == NULL || deadline_us == 0u) {
    return false;
  }

  memset(monitor, 0, sizeof(*monitor));
  monitor->state.deadline_us = deadline_us;
  return true;
}

bool imu_control_service_liveness_observe(
    imu_control_service_liveness_t *monitor,
    bool pending,
    uint32_t now_us,
    imu_control_service_blocker_mask_t blocker_mask)
{
  imu_control_service_liveness_snapshot_t *state;
  bool timeout_started = false;

  if (monitor == NULL || monitor->state.deadline_us == 0u) {
    return false;
  }
  state = &monitor->state;

  if (pending) {
    if (!state->pending) {
      state->pending = true;
      state->transaction_start_us = now_us;
      state->last_age_us = 0u;
      state->blocker_mask = blocker_mask;
      state->transaction_timed_out = false;
    } else {
      update_age(state, now_us);
      state->blocker_mask |= blocker_mask;
    }
    timeout_started = record_timeout_if_due(state);
  } else if (state->pending) {
    update_age(state, now_us);
    timeout_started = record_timeout_if_due(state);
    state->pending = false;
    increment_saturating_u32(&state->completion_count);
  }

  return timeout_started;
}

bool imu_control_service_liveness_is_pending(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL && monitor->state.pending;
}

bool imu_control_service_liveness_transaction_timed_out(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL &&
         monitor->state.transaction_timed_out;
}

bool imu_control_service_liveness_timeout_latched(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL && monitor->state.timeout_latched;
}

uint32_t imu_control_service_liveness_deadline_us(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.deadline_us : 0u;
}

uint32_t imu_control_service_liveness_last_age_us(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.last_age_us : 0u;
}

uint32_t imu_control_service_liveness_maximum_age_us(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.maximum_age_us : 0u;
}

imu_control_service_blocker_mask_t
imu_control_service_liveness_blocker_mask(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.blocker_mask : 0u;
}

uint32_t imu_control_service_liveness_completion_count(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.completion_count : 0u;
}

uint32_t imu_control_service_liveness_timeout_count(
    const imu_control_service_liveness_t *monitor)
{
  return monitor != NULL ? monitor->state.timeout_count : 0u;
}

bool imu_control_service_liveness_snapshot(
    const imu_control_service_liveness_t *monitor,
    imu_control_service_liveness_snapshot_t *snapshot)
{
  if (monitor == NULL || snapshot == NULL ||
      monitor->state.deadline_us == 0u) {
    return false;
  }

  *snapshot = monitor->state;
  return true;
}
