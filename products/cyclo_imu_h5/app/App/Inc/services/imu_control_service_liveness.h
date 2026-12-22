#ifndef IMU_CONTROL_SERVICE_LIVENESS_H
#define IMU_CONTROL_SERVICE_LIVENESS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t imu_control_service_blocker_mask_t;

#define IMU_CONTROL_SERVICE_BLOCKER_RESPONSE \
  (UINT32_C(1) << 0)
#define IMU_CONTROL_SERVICE_BLOCKER_TX \
  (UINT32_C(1) << 1)
#define IMU_CONTROL_SERVICE_BLOCKER_SAMPLE \
  (UINT32_C(1) << 2)
#define IMU_CONTROL_SERVICE_BLOCKER_DMA \
  (UINT32_C(1) << 3)
#define IMU_CONTROL_SERVICE_BLOCKER_FAIRNESS \
  (UINT32_C(1) << 4)
#define IMU_CONTROL_SERVICE_BLOCKER_HANDLER \
  (UINT32_C(1) << 5)
#define IMU_CONTROL_SERVICE_BLOCKER_PERSISTENCE \
  (UINT32_C(1) << 6)

typedef struct {
  uint32_t deadline_us;
  uint32_t transaction_start_us;
  /* Latest observed age, retained as the final age after completion. */
  uint32_t last_age_us;
  /* Lifetime maximum since initialization. */
  uint32_t maximum_age_us;
  /* OR of blockers for the pending or most recently completed transaction. */
  imu_control_service_blocker_mask_t blocker_mask;
  uint32_t completion_count;
  uint32_t timeout_count;
  bool pending;
  /* Result for the pending or most recently completed transaction. */
  bool transaction_timed_out;
  /* Remains set after any timeout until explicit reinitialization. */
  bool timeout_latched;
} imu_control_service_liveness_snapshot_t;

typedef struct {
  imu_control_service_liveness_snapshot_t state;
} imu_control_service_liveness_t;

/*
 * Initialize a fixed-allocation control-service monitor. A zero deadline is
 * invalid because it would make every newly accepted transaction late.
 */
bool imu_control_service_liveness_init(
    imu_control_service_liveness_t *monitor,
    uint32_t deadline_us);

/*
 * Advance an explicit control-transaction lifecycle.
 *
 * The return value is true only for the first observation that proves the
 * current transaction reached its deadline. Timeout detection records
 * evidence but never changes the caller-owned pending state.
 *
 * `pending=true` begins a transaction only when none is active, otherwise it
 * ages that same transaction. `pending=false` explicitly completes an active
 * transaction. The caller must drive these transitions from accepted-write
 * ownership; queue snapshots alone are not a valid source of lifecycle
 * transitions because a no-status write may be created and consumed between
 * two scheduler observations.
 *
 * Unsigned subtraction makes age calculation safe across one uint32_t
 * microsecond-clock wrap, provided a transaction cannot remain pending for a
 * complete 2^32-us clock period without observation.
 */
bool imu_control_service_liveness_observe(
    imu_control_service_liveness_t *monitor,
    bool pending,
    uint32_t now_us,
    imu_control_service_blocker_mask_t blocker_mask);

bool imu_control_service_liveness_is_pending(
    const imu_control_service_liveness_t *monitor);
bool imu_control_service_liveness_transaction_timed_out(
    const imu_control_service_liveness_t *monitor);
bool imu_control_service_liveness_timeout_latched(
    const imu_control_service_liveness_t *monitor);
uint32_t imu_control_service_liveness_deadline_us(
    const imu_control_service_liveness_t *monitor);
uint32_t imu_control_service_liveness_last_age_us(
    const imu_control_service_liveness_t *monitor);
uint32_t imu_control_service_liveness_maximum_age_us(
    const imu_control_service_liveness_t *monitor);
imu_control_service_blocker_mask_t
imu_control_service_liveness_blocker_mask(
    const imu_control_service_liveness_t *monitor);
uint32_t imu_control_service_liveness_completion_count(
    const imu_control_service_liveness_t *monitor);
uint32_t imu_control_service_liveness_timeout_count(
    const imu_control_service_liveness_t *monitor);

bool imu_control_service_liveness_snapshot(
    const imu_control_service_liveness_t *monitor,
    imu_control_service_liveness_snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif
