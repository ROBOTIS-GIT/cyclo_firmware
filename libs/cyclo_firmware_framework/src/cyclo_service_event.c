#include "cyclo_service_event.h"

#include <limits.h>
#include <string.h>

static uint32_t event_guard_lock(const cyclo_service_event_guard_t *guard)
{
  if (guard != NULL && guard->lock != NULL) {
    return guard->lock(guard->user);
  }
  return 0u;
}

static void event_guard_unlock(const cyclo_service_event_guard_t *guard,
                               uint32_t state)
{
  if (guard != NULL && guard->unlock != NULL) {
    guard->unlock(state, guard->user);
  }
}

static void event_increment_or_overrun(volatile uint32_t *value,
                                       volatile uint32_t *overrun)
{
  if (*value < UINT32_MAX) {
    (*value)++;
  } else if (*overrun < UINT32_MAX) {
    (*overrun)++;
  }
}

void cyclo_service_event_init(cyclo_service_event_t *event)
{
  if (event == NULL) {
    return;
  }
  memset((void *)event, 0, sizeof(*event));
}

void cyclo_service_event_guard_init(
    cyclo_service_event_guard_t *guard,
    cyclo_service_event_lock_cb_t lock,
    cyclo_service_event_unlock_cb_t unlock,
    void *user)
{
  if (guard == NULL) {
    return;
  }

  memset(guard, 0, sizeof(*guard));
  guard->lock = lock;
  guard->unlock = unlock;
  guard->user = user;
}

void cyclo_service_event_reset(cyclo_service_event_t *event,
                               const cyclo_service_event_guard_t *guard)
{
  uint32_t state;

  if (event == NULL) {
    return;
  }

  state = event_guard_lock(guard);
  memset((void *)event, 0, sizeof(*event));
  event_guard_unlock(guard, state);
}

void cyclo_service_event_note_signal(cyclo_service_event_t *event,
                                     uint32_t cycle_now)
{
  uint32_t prior_signal_count;
  uint32_t last_cycle;

  if (event == NULL) {
    return;
  }

  prior_signal_count = event->signal_count;
  event_increment_or_overrun(&event->signal_count, &event->overrun_count);
  last_cycle = event->last_signal_cycle;
  if (prior_signal_count != 0u && event->last_signal_cycle_valid) {
    uint32_t interval = cycle_now - last_cycle;
    event->last_interval_cycles = interval;
    if (event->min_interval_cycles == 0u ||
        interval < event->min_interval_cycles) {
      event->min_interval_cycles = interval;
    }
    if (interval > event->max_interval_cycles) {
      event->max_interval_cycles = interval;
    }
  }
  event->last_signal_cycle = cycle_now;
  event->last_signal_cycle_valid = true;
}

void cyclo_service_event_note_signal_no_timestamp(
    cyclo_service_event_t *event)
{
  if (event == NULL) {
    return;
  }

  event_increment_or_overrun(&event->signal_count, &event->overrun_count);
  event->last_signal_cycle_valid = false;
}

void cyclo_service_event_signal(cyclo_service_event_t *event,
                                uint32_t cycle_now)
{
  if (event == NULL) {
    return;
  }

  cyclo_service_event_note_signal(event, cycle_now);
  event_increment_or_overrun(&event->pending_count, &event->overrun_count);
}

void cyclo_service_event_signal_no_timestamp(cyclo_service_event_t *event)
{
  if (event == NULL) {
    return;
  }

  cyclo_service_event_note_signal_no_timestamp(event);
  event_increment_or_overrun(&event->pending_count, &event->overrun_count);
}

uint32_t cyclo_service_event_take_pending(
    cyclo_service_event_t *event,
    uint32_t *last_signal_cycle,
    const cyclo_service_event_guard_t *guard)
{
  return cyclo_service_event_take_pending_ex(
      event, last_signal_cycle, NULL, guard);
}

uint32_t cyclo_service_event_take_pending_ex(
    cyclo_service_event_t *event,
    uint32_t *last_signal_cycle,
    bool *last_signal_cycle_valid,
    const cyclo_service_event_guard_t *guard)
{
  uint32_t state;
  uint32_t pending;

  if (event == NULL) {
    if (last_signal_cycle != NULL) {
      *last_signal_cycle = 0u;
    }
    if (last_signal_cycle_valid != NULL) {
      *last_signal_cycle_valid = false;
    }
    return 0u;
  }

  state = event_guard_lock(guard);
  pending = event->pending_count;
  if (last_signal_cycle != NULL) {
    *last_signal_cycle = event->last_signal_cycle;
  }
  if (last_signal_cycle_valid != NULL) {
    *last_signal_cycle_valid = event->last_signal_cycle_valid;
  }
  event->pending_count = 0u;
  event_guard_unlock(guard, state);
  return pending;
}

uint32_t cyclo_service_event_pending(const cyclo_service_event_t *event)
{
  return event != NULL ? event->pending_count : 0u;
}

uint32_t cyclo_service_event_signal_count(const cyclo_service_event_t *event)
{
  return event != NULL ? event->signal_count : 0u;
}

uint32_t cyclo_service_event_overrun_count(const cyclo_service_event_t *event)
{
  return event != NULL ? event->overrun_count : 0u;
}

bool cyclo_service_event_has_pending(const cyclo_service_event_t *event)
{
  return cyclo_service_event_pending(event) != 0u;
}

void cyclo_service_event_snapshot(
    const cyclo_service_event_t *event,
    cyclo_service_event_snapshot_t *snapshot)
{
  if (snapshot == NULL) {
    return;
  }
  memset(snapshot, 0, sizeof(*snapshot));
  if (event == NULL) {
    return;
  }

  snapshot->pending_count = event->pending_count;
  snapshot->signal_count = event->signal_count;
  snapshot->overrun_count = event->overrun_count;
  snapshot->last_signal_cycle = event->last_signal_cycle;
  snapshot->last_interval_cycles = event->last_interval_cycles;
  snapshot->min_interval_cycles = event->min_interval_cycles;
  snapshot->max_interval_cycles = event->max_interval_cycles;
  snapshot->last_signal_cycle_valid =
      event->last_signal_cycle_valid;
}

void cyclo_service_event_snapshot_guarded(
    const cyclo_service_event_t *event,
    cyclo_service_event_snapshot_t *snapshot,
    const cyclo_service_event_guard_t *guard)
{
  uint32_t state;

  if (snapshot == NULL) {
    return;
  }

  state = event_guard_lock(guard);
  cyclo_service_event_snapshot(event, snapshot);
  event_guard_unlock(guard, state);
}

bool cyclo_service_event_watchdog_due(const cyclo_service_event_t *event,
                                      const cyclo_service_event_guard_t *guard,
                                      uint32_t now_cycles,
                                      uint32_t cycles_per_us,
                                      uint32_t timeout_us,
                                      uint32_t *age_us)
{
  cyclo_service_event_snapshot_t snapshot;
  uint32_t elapsed_cycles;
  uint32_t age;

  cyclo_service_event_snapshot_guarded(event, &snapshot, guard);
  if (snapshot.signal_count == 0u ||
      !snapshot.last_signal_cycle_valid) {
    if (age_us != NULL) {
      *age_us = UINT32_MAX;
    }
    return true;
  }
  if (cycles_per_us == 0u) {
    return false;
  }

  elapsed_cycles = now_cycles - snapshot.last_signal_cycle;
  /*
   * The caller can sample now_cycles immediately before this guarded
   * snapshot. If an IRQ publishes a newer event in that narrow interval,
   * unsigned subtraction otherwise turns the sub-millisecond ordering race
   * into an apparent multi-second timeout. Modular timestamps are ordered
   * unambiguously inside half their uint32_t range; watchdog deadlines are
   * required to be far shorter than that range. Treat a snapshot that is
   * newer than the supplied "now" as age zero. Genuine counter wrap remains
   * valid because its forward elapsed value is below the half-range.
   */
  if (elapsed_cycles > UINT32_C(0x7fffffff)) {
    age = 0u;
  } else {
    age = elapsed_cycles / cycles_per_us;
  }
  if (age_us != NULL) {
    *age_us = age;
  }
  return age >= timeout_us;
}
