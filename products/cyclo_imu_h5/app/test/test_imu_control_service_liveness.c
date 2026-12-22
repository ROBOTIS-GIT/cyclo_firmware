#include "imu_control_service_liveness.h"

#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static void test_initialization_and_getters(void)
{
  imu_control_service_liveness_t monitor = {
      .state = {
          .deadline_us = 123u,
      },
  };
  imu_control_service_liveness_snapshot_t snapshot;

  assert(!imu_control_service_liveness_init(NULL, 100u));
  assert(!imu_control_service_liveness_init(&monitor, 0u));
  assert(monitor.state.deadline_us == 123u);

  assert(imu_control_service_liveness_init(&monitor, 100u));
  assert(imu_control_service_liveness_deadline_us(&monitor) ==
         100u);
  assert(!imu_control_service_liveness_is_pending(&monitor));
  assert(!imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(!imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         0u);
  assert(imu_control_service_liveness_maximum_age_us(
             &monitor) == 0u);
  assert(imu_control_service_liveness_blocker_mask(&monitor) ==
         0u);
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 0u);
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         0u);
  assert(imu_control_service_liveness_snapshot(
      &monitor, &snapshot));
  assert(snapshot.deadline_us == 100u);
  assert(!snapshot.pending);

  assert(!imu_control_service_liveness_snapshot(NULL, &snapshot));
  assert(!imu_control_service_liveness_snapshot(&monitor, NULL));
  assert(!imu_control_service_liveness_is_pending(NULL));
  assert(!imu_control_service_liveness_transaction_timed_out(
      NULL));
  assert(!imu_control_service_liveness_timeout_latched(NULL));
  assert(imu_control_service_liveness_deadline_us(NULL) == 0u);
  assert(imu_control_service_liveness_last_age_us(NULL) == 0u);
  assert(imu_control_service_liveness_maximum_age_us(NULL) ==
         0u);
  assert(imu_control_service_liveness_blocker_mask(NULL) == 0u);
  assert(imu_control_service_liveness_completion_count(NULL) ==
         0u);
  assert(imu_control_service_liveness_timeout_count(NULL) == 0u);
}

static void test_deadline_is_one_shot_and_never_clears_pending(void)
{
  imu_control_service_liveness_t monitor;
  imu_control_service_liveness_snapshot_t snapshot;

  assert(imu_control_service_liveness_init(&monitor, 100u));

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 1000u,
      IMU_CONTROL_SERVICE_BLOCKER_RESPONSE));
  assert(imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         0u);

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 1099u,
      IMU_CONTROL_SERVICE_BLOCKER_TX));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         99u);

  assert(imu_control_service_liveness_observe(
      &monitor, true, 1100u,
      IMU_CONTROL_SERVICE_BLOCKER_SAMPLE));
  assert(imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         1u);

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 1500u,
      IMU_CONTROL_SERVICE_BLOCKER_DMA |
          IMU_CONTROL_SERVICE_BLOCKER_FAIRNESS));
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         1u);
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         500u);
  assert(imu_control_service_liveness_maximum_age_us(&monitor) ==
         500u);
  assert(imu_control_service_liveness_blocker_mask(&monitor) ==
         (IMU_CONTROL_SERVICE_BLOCKER_RESPONSE |
          IMU_CONTROL_SERVICE_BLOCKER_TX |
          IMU_CONTROL_SERVICE_BLOCKER_SAMPLE |
          IMU_CONTROL_SERVICE_BLOCKER_DMA |
          IMU_CONTROL_SERVICE_BLOCKER_FAIRNESS));

  assert(!imu_control_service_liveness_observe(
      &monitor, false, 1600u, UINT32_MAX));
  assert(!imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         600u);
  assert(imu_control_service_liveness_maximum_age_us(&monitor) ==
         600u);
  assert(imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(imu_control_service_liveness_blocker_mask(&monitor) !=
         UINT32_MAX);

  assert(imu_control_service_liveness_snapshot(
      &monitor, &snapshot));
  assert(snapshot.transaction_start_us == 1000u);
  assert(snapshot.last_age_us == 600u);
  assert(snapshot.completion_count == 1u);
  assert(snapshot.timeout_count == 1u);

  assert(!imu_control_service_liveness_observe(
      &monitor, false, 1700u, 0u));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
}

static void test_completion_can_prove_timeout_at_final_age(void)
{
  imu_control_service_liveness_t monitor;

  assert(imu_control_service_liveness_init(&monitor, 25u));
  assert(!imu_control_service_liveness_observe(
      &monitor, true, 400u,
      IMU_CONTROL_SERVICE_BLOCKER_FAIRNESS));

  assert(imu_control_service_liveness_observe(
      &monitor, false, 425u, 0u));
  assert(!imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         25u);
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         1u);
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
}

static void
test_no_response_transaction_completes_within_one_turn(void)
{
  imu_control_service_liveness_t monitor;

  assert(imu_control_service_liveness_init(&monitor, 100u));

  /*
   * Model a broadcast/no-status write: explicit callback admission starts the
   * lifecycle and committed follow-up finishes it in the same scheduler turn.
   * No queue-state observation exists between those two boundaries.
   */
  assert(!imu_control_service_liveness_observe(
      &monitor,
      true,
      1000u,
      IMU_CONTROL_SERVICE_BLOCKER_HANDLER));
  assert(!imu_control_service_liveness_observe(
      &monitor, false, 1007u, 0u));
  assert(!imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         7u);
  assert(imu_control_service_liveness_blocker_mask(&monitor) ==
         IMU_CONTROL_SERVICE_BLOCKER_HANDLER);
}

static void
test_synchronous_persistence_timeout_is_recorded_on_finish(void)
{
  imu_control_service_liveness_t monitor;

  assert(imu_control_service_liveness_init(&monitor, 50u));

  /*
   * Model a synchronous flash handler that does not return to the scheduler
   * before the deadline. Explicit completion must evaluate the final age;
   * otherwise before/after queue snapshots would miss the transaction.
   */
  assert(!imu_control_service_liveness_observe(
      &monitor,
      true,
      4000u,
      IMU_CONTROL_SERVICE_BLOCKER_HANDLER |
          IMU_CONTROL_SERVICE_BLOCKER_PERSISTENCE));
  assert(imu_control_service_liveness_observe(
      &monitor, false, 4051u, 0u));
  assert(!imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         1u);
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         51u);
}

static void
test_recursive_subwrite_cannot_restart_or_finish_owner(void)
{
  imu_control_service_liveness_t monitor;
  bool outer_started_here;
  bool subwrite_started_here;

  assert(imu_control_service_liveness_init(&monitor, 100u));

  outer_started_here =
      !imu_control_service_liveness_is_pending(&monitor);
  assert(outer_started_here);
  assert(!imu_control_service_liveness_observe(
      &monitor, true, 7000u,
      IMU_CONTROL_SERVICE_BLOCKER_HANDLER));

  /*
   * This is the guard used by ct_write_cb for recursively mapped indirect
   * bytes. A rejected sub-write did not create the owner, so it has no
   * authority to emit the lifecycle's completion transition.
   */
  subwrite_started_here =
      !imu_control_service_liveness_is_pending(&monitor);
  assert(!subwrite_started_here);
  assert(imu_control_service_liveness_is_pending(&monitor));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 0u);
  assert(imu_control_service_liveness_snapshot(
      &monitor,
      &(imu_control_service_liveness_snapshot_t){0}));
  assert(monitor.state.transaction_start_us == 7000u);

  assert(!imu_control_service_liveness_observe(
      &monitor, false, 7010u, 0u));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
}

static void test_next_transaction_rearms_one_shot(void)
{
  imu_control_service_liveness_t monitor;

  assert(imu_control_service_liveness_init(&monitor, 10u));
  assert(!imu_control_service_liveness_observe(
      &monitor, true, 100u,
      IMU_CONTROL_SERVICE_BLOCKER_RESPONSE));
  assert(imu_control_service_liveness_observe(
      &monitor, true, 110u,
      IMU_CONTROL_SERVICE_BLOCKER_TX));
  assert(!imu_control_service_liveness_observe(
      &monitor, false, 111u, 0u));

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 1000u,
      IMU_CONTROL_SERVICE_BLOCKER_DMA));
  assert(imu_control_service_liveness_is_pending(&monitor));
  assert(!imu_control_service_liveness_transaction_timed_out(
      &monitor));
  assert(imu_control_service_liveness_timeout_latched(
      &monitor));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         0u);
  assert(imu_control_service_liveness_blocker_mask(&monitor) ==
         IMU_CONTROL_SERVICE_BLOCKER_DMA);
  assert(imu_control_service_liveness_maximum_age_us(&monitor) ==
         11u);

  assert(imu_control_service_liveness_observe(
      &monitor, true, 1010u,
      IMU_CONTROL_SERVICE_BLOCKER_SAMPLE));
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         2u);
  assert(!imu_control_service_liveness_observe(
      &monitor, false, 1011u, 0u));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 2u);
}

static void test_uint32_microsecond_wrap(void)
{
  imu_control_service_liveness_t monitor;
  const uint32_t start_us = UINT32_MAX - 9u;

  assert(imu_control_service_liveness_init(&monitor, 16u));
  assert(!imu_control_service_liveness_observe(
      &monitor, true, start_us,
      IMU_CONTROL_SERVICE_BLOCKER_RESPONSE));
  assert(!imu_control_service_liveness_observe(
      &monitor, true, 5u,
      IMU_CONTROL_SERVICE_BLOCKER_TX));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         15u);

  assert(imu_control_service_liveness_observe(
      &monitor, true, 6u,
      IMU_CONTROL_SERVICE_BLOCKER_DMA));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         16u);
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         1u);

  assert(!imu_control_service_liveness_observe(
      &monitor, false, 10u, 0u));
  assert(imu_control_service_liveness_last_age_us(&monitor) ==
         20u);
  assert(imu_control_service_liveness_completion_count(
             &monitor) == 1u);
}

static void test_counters_saturate(void)
{
  imu_control_service_liveness_t monitor;

  assert(imu_control_service_liveness_init(&monitor, 1u));
  monitor.state.completion_count = UINT32_MAX - 1u;
  monitor.state.timeout_count = UINT32_MAX - 1u;

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 0u, 0u));
  assert(imu_control_service_liveness_observe(
      &monitor, false, 1u, 0u));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == UINT32_MAX);
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         UINT32_MAX);

  assert(!imu_control_service_liveness_observe(
      &monitor, true, 2u, 0u));
  assert(imu_control_service_liveness_observe(
      &monitor, true, 3u, 0u));
  assert(!imu_control_service_liveness_observe(
      &monitor, false, 4u, 0u));
  assert(imu_control_service_liveness_completion_count(
             &monitor) == UINT32_MAX);
  assert(imu_control_service_liveness_timeout_count(&monitor) ==
         UINT32_MAX);
}

int main(void)
{
  test_initialization_and_getters();
  test_deadline_is_one_shot_and_never_clears_pending();
  test_completion_can_prove_timeout_at_final_age();
  test_no_response_transaction_completes_within_one_turn();
  test_synchronous_persistence_timeout_is_recorded_on_finish();
  test_recursive_subwrite_cannot_restart_or_finish_owner();
  test_next_transaction_rearms_one_shot();
  test_uint32_microsecond_wrap();
  test_counters_saturate();
  return 0;
}
