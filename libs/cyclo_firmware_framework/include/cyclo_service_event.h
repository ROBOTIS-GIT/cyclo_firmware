#ifndef CYCLO_SERVICE_EVENT_H_
#define CYCLO_SERVICE_EVENT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t (*cyclo_service_event_lock_cb_t)(void *user);
typedef void (*cyclo_service_event_unlock_cb_t)(uint32_t state, void *user);

typedef struct {
  cyclo_service_event_lock_cb_t lock;
  cyclo_service_event_unlock_cb_t unlock;
  void *user;
} cyclo_service_event_guard_t;

typedef struct {
  uint32_t pending_count;
  uint32_t signal_count;
  uint32_t overrun_count;
  uint32_t last_signal_cycle;
  uint32_t last_interval_cycles;
  uint32_t min_interval_cycles;
  uint32_t max_interval_cycles;
  bool last_signal_cycle_valid;
} cyclo_service_event_snapshot_t;

typedef struct {
  volatile uint32_t pending_count;
  volatile uint32_t signal_count;
  volatile uint32_t overrun_count;
  volatile uint32_t last_signal_cycle;
  volatile uint32_t last_interval_cycles;
  volatile uint32_t min_interval_cycles;
  volatile uint32_t max_interval_cycles;
  volatile bool last_signal_cycle_valid;
} cyclo_service_event_t;

void cyclo_service_event_guard_init(
    cyclo_service_event_guard_t *guard,
    cyclo_service_event_lock_cb_t lock,
    cyclo_service_event_unlock_cb_t unlock,
    void *user);
void cyclo_service_event_init(cyclo_service_event_t *event);
void cyclo_service_event_reset(cyclo_service_event_t *event,
                               const cyclo_service_event_guard_t *guard);
/*
 * Every uint32_t value, including zero after a counter wrap, is valid here.
 * Keep timestamped and no-timestamp signaling on separate event instances
 * when interval or watchdog timing is consumed.
 */
void cyclo_service_event_note_signal(cyclo_service_event_t *event,
                                     uint32_t cycle_now);
void cyclo_service_event_note_signal_no_timestamp(
    cyclo_service_event_t *event);
void cyclo_service_event_signal(cyclo_service_event_t *event,
                                uint32_t cycle_now);
void cyclo_service_event_signal_no_timestamp(cyclo_service_event_t *event);
uint32_t cyclo_service_event_take_pending(
    cyclo_service_event_t *event,
    uint32_t *last_signal_cycle,
    const cyclo_service_event_guard_t *guard);
/*
 * Extended take preserves timestamp provenance. A cycle value of zero may be
 * returned with last_signal_cycle_valid=true after CYCCNT wraps.
 */
uint32_t cyclo_service_event_take_pending_ex(
    cyclo_service_event_t *event,
    uint32_t *last_signal_cycle,
    bool *last_signal_cycle_valid,
    const cyclo_service_event_guard_t *guard);
uint32_t cyclo_service_event_pending(const cyclo_service_event_t *event);
uint32_t cyclo_service_event_signal_count(const cyclo_service_event_t *event);
uint32_t cyclo_service_event_overrun_count(const cyclo_service_event_t *event);
bool cyclo_service_event_has_pending(const cyclo_service_event_t *event);
void cyclo_service_event_snapshot(
    const cyclo_service_event_t *event,
    cyclo_service_event_snapshot_t *snapshot);
void cyclo_service_event_snapshot_guarded(
    const cyclo_service_event_t *event,
    cyclo_service_event_snapshot_t *snapshot,
    const cyclo_service_event_guard_t *guard);
bool cyclo_service_event_watchdog_due(const cyclo_service_event_t *event,
                                      const cyclo_service_event_guard_t *guard,
                                      uint32_t now_cycles,
                                      uint32_t cycles_per_us,
                                      uint32_t timeout_us,
                                      uint32_t *age_us);

#ifdef __cplusplus
}
#endif

#endif /* CYCLO_SERVICE_EVENT_H_ */
