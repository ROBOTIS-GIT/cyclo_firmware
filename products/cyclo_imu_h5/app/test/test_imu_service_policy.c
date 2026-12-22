#include "imu_service_policy.h"

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define TEST_PENDING_CAPACITY 32u

typedef enum {
  TEST_DRIVER_IDLE = 0,
  TEST_DRIVER_WAIT_COUNT,
  TEST_DRIVER_WAIT_DATA,
} test_driver_phase_t;

typedef struct {
  test_driver_phase_t phase;
  unsigned int watermark;
  unsigned int pending_samples;
  unsigned int decoded_samples;
  unsigned int processed_samples;
  unsigned int skipped_samples;
  unsigned int maximum_pending_samples;
  unsigned int poll_calls;
  unsigned int process_calls;
} cadence_probe_t;

static imu_service_action_t expected_action(bool event_pending,
                                            bool acquisition_allowed,
                                            bool driver_pending,
                                            bool driver_ready,
                                            bool sample_pending)
{
  if (driver_pending && driver_ready) {
    return IMU_SERVICE_ACTION_POLL_DRIVER;
  }
  if (!driver_pending && event_pending && acquisition_allowed) {
    return IMU_SERVICE_ACTION_POLL_DRIVER;
  }
  if (sample_pending) {
    return IMU_SERVICE_ACTION_PROCESS_SAMPLES;
  }
  return IMU_SERVICE_ACTION_NONE;
}

static void test_exhaustive_input_matrix(void)
{
  unsigned int bits;

  for (bits = 0u; bits < 32u; ++bits) {
    const bool event_pending = (bits & 1u) != 0u;
    const bool acquisition_allowed = (bits & 2u) != 0u;
    const bool driver_pending = (bits & 4u) != 0u;
    const bool driver_ready = (bits & 8u) != 0u;
    const bool sample_pending = (bits & 16u) != 0u;

    assert(imu_service_select_action(event_pending,
                                     acquisition_allowed,
                                     driver_pending,
                                     driver_ready,
                                     sample_pending) ==
           expected_action(event_pending,
                           acquisition_allowed,
                           driver_pending,
                           driver_ready,
                           sample_pending));
  }
}

static void test_idle_decoded_queue_is_drained(void)
{
  assert(imu_service_select_action(
             false, true, false, false, true) ==
         IMU_SERVICE_ACTION_PROCESS_SAMPLES);
}

static void test_waiting_transfer_does_not_busy_poll(void)
{
  assert(imu_service_select_action(
             false, false, true, false, false) ==
         IMU_SERVICE_ACTION_NONE);
}

static void test_queue_advances_while_transfer_is_in_flight(void)
{
  assert(imu_service_select_action(
             false, false, true, false, true) ==
         IMU_SERVICE_ACTION_PROCESS_SAMPLES);
}

static void test_ready_transfer_has_priority_over_queue(void)
{
  assert(imu_service_select_action(
             false, false, true, true, true) ==
         IMU_SERVICE_ACTION_POLL_DRIVER);
}

static void test_admitted_event_precedes_sample_stage(void)
{
  assert(imu_service_select_action(
             true, true, false, false, true) ==
         IMU_SERVICE_ACTION_POLL_DRIVER);
}

static void test_event_waits_until_acquisition_is_admitted(void)
{
  assert(imu_service_select_action(
             true, false, false, false, true) ==
         IMU_SERVICE_ACTION_PROCESS_SAMPLES);
  assert(imu_service_select_action(
             true, false, false, false, false) ==
         IMU_SERVICE_ACTION_NONE);
}

static void test_acquisition_requires_empty_decoded_queue(void)
{
  assert(imu_service_decoded_queue_empty(0u, 0u));
  assert(imu_service_decoded_queue_empty(1u, 1u));
  assert(imu_service_decoded_queue_empty(32u, 32u));

  assert(!imu_service_decoded_queue_empty(1u, 0u));
  assert(!imu_service_decoded_queue_empty(32u, 31u));

  /* Corrupt queue metadata must never make acquisition look safe. */
  assert(!imu_service_decoded_queue_empty(0u, 1u));
  assert(!imu_service_decoded_queue_empty(31u, 32u));
}

static void test_sample_freshness_uses_fifo_position(void)
{
  uint32_t age_us = UINT32_MAX;

  assert(imu_service_classify_sample_freshness(
             1200u, 1000u, true,
             0u, 1u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_FRESH);
  assert(age_us == 200u);

  /*
   * A four-sample 1 kHz backlog is already at the three-millisecond
   * deadline at its oldest packet even when serviced at the IRQ anchor.
   */
  assert(imu_service_classify_sample_freshness(
             1000u, 1000u, true,
             0u, 4u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_EXPIRED);
  assert(age_us == 3000u);
  assert(imu_service_classify_sample_freshness(
             1200u, 1000u, true,
             3u, 4u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_FRESH);
  assert(age_us == 200u);

  /* The normal 4 kHz watermark-four profile remains well within budget. */
  assert(imu_service_classify_sample_freshness(
             1400u, 1000u, true,
             0u, 4u, 250u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_FRESH);
  assert(age_us == 1150u);
}

static void test_sample_freshness_is_wrap_safe(void)
{
  uint32_t age_us = 0u;

  assert(imu_service_classify_sample_freshness(
             99u, UINT32_MAX - 100u, true,
             0u, 1u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_FRESH);
  assert(age_us == 200u);

  /* A future or older-than-half-range anchor cannot be distinguished. */
  assert(imu_service_classify_sample_freshness(
             1000u, 1100u, true,
             0u, 1u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(age_us == 0u);
}

static void test_sample_freshness_fails_closed(void)
{
  uint32_t age_us = UINT32_MAX;

  assert(imu_service_classify_sample_freshness(
             1000u, 900u, false,
             0u, 1u, 1000u, 3000u,
             &age_us) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(age_us == 0u);
  assert(imu_service_classify_sample_freshness(
             1000u, 900u, true,
             0u, 0u, 1000u, 3000u,
             NULL) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(imu_service_classify_sample_freshness(
             1000u, 900u, true,
             1u, 1u, 1000u, 3000u,
             NULL) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(imu_service_classify_sample_freshness(
             1000u, 900u, true,
             0u, 1u, 0u, 3000u,
             NULL) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(imu_service_classify_sample_freshness(
             1000u, 900u, true,
             0u, 1u, 1000u, 0u,
             NULL) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
  assert(imu_service_classify_sample_freshness(
             1000u, 900u, true,
             0u, 1u, 1000u, (uint32_t)INT32_MAX,
             NULL) ==
         IMU_SERVICE_SAMPLE_FRESHNESS_INVALID);
}

static void test_event_anchor_preserves_source_and_validity(void)
{
  imu_service_event_anchor_t anchor;

  anchor = imu_service_select_event_anchor(
      true, 11u, true, true, 22u, true);
  assert(anchor.cycle == 11u);
  assert(anchor.cycle_valid);

  /*
   * INT2 must not silently substitute for an INT1 timestamp whose provenance
   * was unavailable. The caller will install a fresh invalid fallback anchor.
   */
  anchor = imu_service_select_event_anchor(
      true, 33u, false, true, 44u, true);
  assert(anchor.cycle == 33u);
  assert(!anchor.cycle_valid);

  anchor = imu_service_select_event_anchor(
      false, 55u, true, true, 66u, true);
  assert(anchor.cycle == 66u);
  assert(anchor.cycle_valid);

  anchor = imu_service_select_event_anchor(
      false, 77u, true, true, 88u, false);
  assert(anchor.cycle == 88u);
  assert(!anchor.cycle_valid);

  /* A wrapped cycle value of zero is valid when provenance says it is. */
  anchor = imu_service_select_event_anchor(
      false, 99u, false, true, 0u, true);
  assert(anchor.cycle == 0u);
  assert(anchor.cycle_valid);

  anchor = imu_service_select_event_anchor(
      false, 101u, true, false, 202u, true);
  assert(anchor.cycle == 0u);
  assert(!anchor.cycle_valid);
}

static void test_acquisition_epoch_separates_startup_driver_progress(void)
{
  imu_service_acquisition_epoch_t epoch;
  imu_service_acquisition_decision_t decision;

  imu_service_acquisition_epoch_init(&epoch, 0u);
  assert(epoch.initialized);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_PRE_RUNNING);

  /*
   * Watchdog work before RUNNING advances only the driver state machine. It
   * neither starts FIFO acquisition nor consumes the later RUNNING grace.
   */
  decision = imu_service_acquisition_epoch_decide(
      &epoch, false, 0u, false, false, true,
      1000000u, 144u, 2000u);
  assert(decision == IMU_SERVICE_ACQUISITION_DRIVER_PROGRESS);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_PRE_RUNNING);

  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 1u, 2000000u);
  assert(epoch.state ==
         IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ);
  assert(epoch.running_enter_cycle == 2000000u);
  assert(epoch.reset_generation == 1u);
}

static void test_first_timestamped_irq_wins_at_timeout_boundary(void)
{
  const uint32_t cycles_per_us = 144u;
  const uint32_t timeout_us = 2000u;
  const uint32_t running_cycle = 500000u;
  const uint32_t timeout_cycles = cycles_per_us * timeout_us;
  imu_service_acquisition_epoch_t epoch;

  imu_service_acquisition_epoch_init(&epoch, 4u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 4u, running_cycle);

  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 4u, false, false, true,
             running_cycle + timeout_cycles - 1u,
             cycles_per_us, timeout_us) ==
         IMU_SERVICE_ACQUISITION_NONE);
  assert(epoch.state ==
         IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ);

  /*
   * A captured INT1 and watchdog expiry can be observed in the same scheduler
   * visit. The hardware event must win exactly at the boundary.
   */
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 4u, true, true, true,
             running_cycle + timeout_cycles,
             cycles_per_us, timeout_us) ==
         IMU_SERVICE_ACQUISITION_IRQ);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_ACTIVE);
}

static void test_missing_or_invalid_first_irq_remains_fail_closed(void)
{
  const uint32_t cycles_per_us = 144u;
  const uint32_t timeout_us = 2000u;
  const uint32_t running_cycle = 900000u;
  const uint32_t timeout_cycle =
      running_cycle + cycles_per_us * timeout_us;
  imu_service_acquisition_epoch_t epoch;

  imu_service_acquisition_epoch_init(&epoch, 8u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 8u, running_cycle);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 8u, false, false, true,
             timeout_cycle, cycles_per_us, timeout_us) ==
         IMU_SERVICE_ACQUISITION_FALLBACK);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_ACTIVE);

  /*
   * An IRQ with failed timestamp provenance is still serviced and therefore
   * still wins over fallback in that visit, but it does not qualify the epoch.
   * The next due watchdog remains an invalid-provenance fallback.
   */
  imu_service_acquisition_epoch_init(&epoch, 9u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 9u, running_cycle);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 9u, true, false, true,
             timeout_cycle, cycles_per_us, timeout_us) ==
         IMU_SERVICE_ACQUISITION_IRQ);
  assert(epoch.state ==
         IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 9u, false, false, true,
             timeout_cycle, cycles_per_us, timeout_us) ==
         IMU_SERVICE_ACQUISITION_FALLBACK);

  /*
   * A broken cycle scale cannot justify waiting. Enter the existing invalid
   * fallback immediately so its genuine timestamp fault remains visible.
   */
  imu_service_acquisition_epoch_init(&epoch, 10u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 10u, running_cycle);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 10u, false, false, true,
             running_cycle, 0u, timeout_us) ==
         IMU_SERVICE_ACQUISITION_FALLBACK);
}

static void test_acquisition_epoch_rearms_on_recovery_and_reset(void)
{
  imu_service_acquisition_epoch_t epoch;

  imu_service_acquisition_epoch_init(&epoch, 1u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 1u, 100u);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 1u, true, true, false,
             200u, 1u, 2000u) ==
         IMU_SERVICE_ACQUISITION_IRQ);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_ACTIVE);

  imu_service_acquisition_epoch_observe_driver(
      &epoch, false, 1u, 300u);
  assert(epoch.state == IMU_SERVICE_ACQUISITION_PRE_RUNNING);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, false, 1u, false, false, true,
             400u, 1u, 2000u) ==
         IMU_SERVICE_ACQUISITION_DRIVER_PROGRESS);

  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 2u, 500u);
  assert(epoch.state ==
         IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ);
  assert(epoch.running_enter_cycle == 500u);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 2u, false, false, true,
             2499u, 1u, 2000u) ==
         IMU_SERVICE_ACQUISITION_NONE);

  /*
   * A generation change is sufficient to rearm even if an intermediate
   * non-RUNNING observation was unavailable.
   */
  epoch.state = IMU_SERVICE_ACQUISITION_ACTIVE;
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 3u, 3000u);
  assert(epoch.state ==
         IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ);
  assert(epoch.running_enter_cycle == 3000u);
  assert(epoch.reset_generation == 3u);
}

static void test_acquisition_epoch_timeout_handles_cycle_wrap(void)
{
  const uint32_t running_cycle = UINT32_MAX - 100u;
  imu_service_acquisition_epoch_t epoch;

  imu_service_acquisition_epoch_init(&epoch, 7u);
  imu_service_acquisition_epoch_observe_driver(
      &epoch, true, 7u, running_cycle);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 7u, false, false, true,
             98u, 1u, 200u) ==
         IMU_SERVICE_ACQUISITION_NONE);
  assert(imu_service_acquisition_epoch_decide(
             &epoch, true, 7u, false, false, true,
             99u, 1u, 200u) ==
         IMU_SERVICE_ACQUISITION_FALLBACK);
}

static bool cadence_process_sample(void *user)
{
  cadence_probe_t *probe = user;

  assert(probe != NULL);
  ++probe->process_calls;
  if (probe->pending_samples == 0u) {
    return false;
  }
  --probe->pending_samples;
  ++probe->processed_samples;
  return true;
}

static bool cadence_poll_driver(void *user)
{
  cadence_probe_t *probe = user;

  assert(probe != NULL);
  ++probe->poll_calls;
  if (probe->phase == TEST_DRIVER_IDLE) {
    probe->phase = TEST_DRIVER_WAIT_COUNT;
    return false;
  }
  if (probe->phase == TEST_DRIVER_WAIT_COUNT) {
    probe->phase = TEST_DRIVER_WAIT_DATA;
    return false;
  }

  assert(probe->phase == TEST_DRIVER_WAIT_DATA);
  probe->phase = TEST_DRIVER_IDLE;
  for (unsigned int sample = 0u; sample < probe->watermark; ++sample) {
    ++probe->decoded_samples;
    if (probe->pending_samples >= TEST_PENDING_CAPACITY) {
      ++probe->skipped_samples;
    } else {
      ++probe->pending_samples;
      if (probe->pending_samples > probe->maximum_pending_samples) {
        probe->maximum_pending_samples = probe->pending_samples;
      }
    }
  }
  return false;
}

static bool cadence_run_once(cadence_probe_t *probe,
                             bool event_pending,
                             bool driver_ready)
{
  const unsigned int poll_calls_before = probe->poll_calls;
  const unsigned int process_calls_before = probe->process_calls;
  const bool result = imu_service_execute_one(
      event_pending,
      true,
      probe->phase != TEST_DRIVER_IDLE,
      driver_ready,
      probe->pending_samples != 0u,
      cadence_poll_driver,
      cadence_process_sample,
      probe);

  assert((probe->poll_calls - poll_calls_before) +
         (probe->process_calls - process_calls_before) <= 1u);
  return result;
}

static void run_cadence(unsigned int watermark,
                        bool delayed_dma)
{
  cadence_probe_t probe = {
    .watermark = watermark,
  };
  const unsigned int batches = 64u;

  for (unsigned int batch = 0u; batch < batches; ++batch) {
    assert(probe.phase == TEST_DRIVER_IDLE);
    (void)cadence_run_once(&probe, true, false);
    assert(probe.phase == TEST_DRIVER_WAIT_COUNT);

    if (delayed_dma) {
      assert(!cadence_run_once(&probe, false, false));
      assert(probe.phase == TEST_DRIVER_WAIT_COUNT);
    }
    (void)cadence_run_once(&probe, false, true);
    assert(probe.phase == TEST_DRIVER_WAIT_DATA);

    if (delayed_dma) {
      assert(!cadence_run_once(&probe, false, false));
      assert(probe.phase == TEST_DRIVER_WAIT_DATA);
    }
    (void)cadence_run_once(&probe, false, true);
    assert(probe.phase == TEST_DRIVER_IDLE);

    while (probe.pending_samples != 0u) {
      assert(cadence_run_once(&probe, false, false));
    }
  }

  assert(probe.decoded_samples == batches * watermark);
  assert(probe.processed_samples == probe.decoded_samples);
  assert(probe.skipped_samples == 0u);
  assert(probe.pending_samples == 0u);
  assert(probe.maximum_pending_samples <= watermark);
  assert(!cadence_run_once(&probe, false, false));
}

static void test_stateful_profile_cadence_is_lossless(void)
{
  const unsigned int watermarks[] = {1u, 2u, 4u, 8u};

  for (unsigned int index = 0u;
       index < sizeof(watermarks) / sizeof(watermarks[0]);
       ++index) {
    run_cadence(watermarks[index], false);
    run_cadence(watermarks[index], true);
  }
}

typedef struct {
  unsigned int poll_calls;
  unsigned int process_calls;
  bool poll_result;
  bool process_result;
} dispatch_probe_t;

static bool dispatch_poll(void *user)
{
  dispatch_probe_t *probe = user;

  assert(probe != NULL);
  ++probe->poll_calls;
  return probe->poll_result;
}

static bool dispatch_process(void *user)
{
  dispatch_probe_t *probe = user;

  assert(probe != NULL);
  ++probe->process_calls;
  return probe->process_result;
}

static void test_execute_one_never_runs_both_callbacks(void)
{
  dispatch_probe_t probe = {
    .poll_result = false,
    .process_result = true,
  };

  assert(!imu_service_execute_one(
      true, true, false, false, true,
      dispatch_poll, dispatch_process, &probe));
  assert(probe.poll_calls == 1u);
  assert(probe.process_calls == 0u);

  memset(&probe, 0, sizeof(probe));
  probe.process_result = true;
  assert(imu_service_execute_one(
      false, false, true, false, true,
      dispatch_poll, dispatch_process, &probe));
  assert(probe.poll_calls == 0u);
  assert(probe.process_calls == 1u);

  assert(imu_service_execute_one(
      false, true, false, false, true,
      dispatch_poll, dispatch_process, &probe));
  assert(probe.poll_calls == 0u);
  assert(probe.process_calls == 2u);
}

static void test_execute_one_rejects_missing_callbacks(void)
{
  assert(!imu_service_execute_one(
      true, true, false, false, false,
      NULL, NULL, NULL));
  assert(!imu_service_execute_one(
      false, true, false, false, true,
      NULL, NULL, NULL));
}

#define SCHED_MODEL_QUEUE_CAPACITY 32u
#define SCHED_MODEL_MAX_BATCH_SAMPLES 32u
#define SCHED_MODEL_JOB_STAGES 12u
/*
 * Logical interleaving slots, deliberately not a CPU-throughput model.
 * Hardware CYCCNT qualification supplies the independent 144 MHz deadline
 * evidence; this model proves ordering, reservation, and loss behavior only.
 */
#define SCHED_MODEL_ORDERING_SLOTS_PER_MS 512u
#define SCHED_MODEL_EVENT_COUNT 24u

typedef struct {
  uint32_t pending_count;
  uint32_t signaled_count;
  uint32_t taken_count;
  uint32_t last_signal_sequence;
  uint32_t last_signal_slot;
  uint32_t last_taken_sequence;
  uint32_t last_taken_slot;
} scheduler_event_latch_t;

typedef struct {
  test_driver_phase_t driver_phase;
  scheduler_event_latch_t int1;
  scheduler_event_latch_t int2;
  uint32_t queue[SCHED_MODEL_QUEUE_CAPACITY];
  uint32_t queue_head;
  uint32_t queue_tail;
  uint32_t queue_count;
  uint32_t maximum_queue_count;
  uint32_t backlog_size;
  uint32_t unread_sensor_batches;
  uint32_t event_sequence;
  uint32_t event_take_batches;
  uint32_t dispatch_event_count;
  uint32_t started_acquisitions;
  uint32_t completed_acquisitions;
  uint32_t data_batches;
  uint32_t generated_samples;
  uint32_t processed_samples;
  uint32_t next_source_sequence;
  uint32_t next_expected_sequence;
  uint32_t active_sequence;
  uint32_t job_stages_remaining;
  uint32_t current_slot;
  uint32_t dma_ready_slot;
  uint32_t service_actions;
  uint32_t unpreempted_slots;
  uint32_t dxl_preemptions;
  uint32_t event_while_job_active_count;
  uint32_t event_preserved_while_dma_count;
  uint32_t acquisition_started_while_job_active_count;
  uint32_t job_stage_while_dma_active_count;
  uint32_t watchdog_pending;
  uint32_t watchdog_signaled;
  uint32_t watchdog_taken;
  uint32_t watchdog_max_pending;
  uint32_t poll_calls;
  uint32_t process_calls;
  uint32_t lost_samples;
  uint32_t prng_state;
  bool force_first_period_stall;
  bool injected_wait_count_event;
  bool injected_wait_data_event;
} scheduler_model_t;

static uint32_t scheduler_model_random(scheduler_model_t *model)
{
  uint32_t value = model->prng_state;

  value ^= value << 13u;
  value ^= value >> 17u;
  value ^= value << 5u;
  model->prng_state = value;
  return value;
}

static bool scheduler_model_job_active(const scheduler_model_t *model)
{
  return model->job_stages_remaining != 0u;
}

static void scheduler_model_signal_event(
    scheduler_model_t *model,
    scheduler_event_latch_t *latch,
    bool sensor_batch_ready)
{
  assert(model != NULL);
  assert(latch != NULL);
  assert(latch->pending_count != UINT32_MAX);

  if (scheduler_model_job_active(model)) {
    ++model->event_while_job_active_count;
  }
  ++model->event_sequence;
  ++latch->pending_count;
  ++latch->signaled_count;
  latch->last_signal_sequence = model->event_sequence;
  latch->last_signal_slot = model->current_slot;
  if (sensor_batch_ready) {
    ++model->unread_sensor_batches;
  }
}

static uint32_t scheduler_model_take_pending(
    scheduler_event_latch_t *latch)
{
  const uint32_t count = latch->pending_count;

  if (count == 0u) {
    return 0u;
  }
  assert(latch->last_signal_sequence >
         latch->last_taken_sequence);
  assert(UINT32_MAX - latch->taken_count >= count);
  latch->taken_count += count;
  latch->pending_count = 0u;
  latch->last_taken_sequence =
      latch->last_signal_sequence;
  latch->last_taken_slot =
      latch->last_signal_slot;
  return count;
}

static void scheduler_model_enqueue_batch(scheduler_model_t *model)
{
  /*
   * The acquisition was admitted only when the decoded queue was empty.
   * The active job, if any, is held outside this queue.
   */
  assert(model->backlog_size <= SCHED_MODEL_MAX_BATCH_SAMPLES);
  assert(model->queue_count <=
         SCHED_MODEL_QUEUE_CAPACITY - model->backlog_size);
  for (uint32_t index = 0u; index < model->backlog_size; ++index) {
    if (model->queue_count == SCHED_MODEL_QUEUE_CAPACITY) {
      ++model->lost_samples;
      continue;
    }
    model->queue[model->queue_tail] =
        model->next_source_sequence++;
    model->queue_tail =
        (model->queue_tail + 1u) % SCHED_MODEL_QUEUE_CAPACITY;
    ++model->queue_count;
    ++model->generated_samples;
    if (model->queue_count > model->maximum_queue_count) {
      model->maximum_queue_count = model->queue_count;
    }
  }
}

static bool scheduler_model_poll_driver(void *user)
{
  scheduler_model_t *model = user;

  assert(model != NULL);
  ++model->poll_calls;
  ++model->service_actions;

  if (model->driver_phase == TEST_DRIVER_IDLE) {
    assert(model->dispatch_event_count != 0u);
    model->dispatch_event_count = 0u;
    ++model->started_acquisitions;
    if (scheduler_model_job_active(model)) {
      ++model->acquisition_started_while_job_active_count;
    }
    model->driver_phase = TEST_DRIVER_WAIT_COUNT;
  } else if (model->driver_phase == TEST_DRIVER_WAIT_COUNT) {
    model->driver_phase = TEST_DRIVER_WAIT_DATA;
  } else {
    assert(model->driver_phase == TEST_DRIVER_WAIT_DATA);
    model->driver_phase = TEST_DRIVER_IDLE;
    ++model->completed_acquisitions;
    if (model->unread_sensor_batches != 0u) {
      --model->unread_sensor_batches;
      ++model->data_batches;
      scheduler_model_enqueue_batch(model);
    }
  }
  model->dma_ready_slot = model->current_slot + 2u;
  return true;
}

static bool scheduler_model_process_sample(void *user)
{
  scheduler_model_t *model = user;

  assert(model != NULL);
  ++model->process_calls;
  ++model->service_actions;
  if (model->driver_phase != TEST_DRIVER_IDLE) {
    ++model->job_stage_while_dma_active_count;
  }

  if (!scheduler_model_job_active(model)) {
    assert(model->queue_count != 0u);
    model->active_sequence = model->queue[model->queue_head];
    model->queue_head =
        (model->queue_head + 1u) % SCHED_MODEL_QUEUE_CAPACITY;
    --model->queue_count;
    assert(model->active_sequence ==
           model->next_expected_sequence);
    model->job_stages_remaining = SCHED_MODEL_JOB_STAGES;
  }

  --model->job_stages_remaining;
  if (!scheduler_model_job_active(model)) {
    ++model->next_expected_sequence;
    ++model->processed_samples;
  }
  return true;
}

static bool scheduler_model_dxl_preempts(scheduler_model_t *model,
                                         uint32_t forced_stall_action)
{
  if (model->force_first_period_stall &&
      model->current_slot <
          SCHED_MODEL_ORDERING_SLOTS_PER_MS &&
      model->service_actions >= forced_stall_action) {
    return true;
  }
  return (scheduler_model_random(model) & UINT32_C(0x0f)) == 0u;
}

static void scheduler_model_step(scheduler_model_t *model,
                                 uint32_t forced_stall_action)
{
  const uint32_t polls_before = model->poll_calls;
  const uint32_t processes_before = model->process_calls;
  bool acquisition_allowed;
  bool driver_pending;
  bool driver_ready;
  uint32_t int1_events = 0u;
  uint32_t int2_events = 0u;

  if (model->driver_phase != TEST_DRIVER_IDLE &&
      (model->int1.pending_count != 0u ||
       model->int2.pending_count != 0u)) {
    ++model->event_preserved_while_dma_count;
  }
  if (scheduler_model_dxl_preempts(model, forced_stall_action)) {
    ++model->dxl_preemptions;
    return;
  }
  ++model->unpreempted_slots;

  /*
   * Match the application priority: reap ready DMA, start an admitted
   * acquisition, then advance one immutable sample stage. A waiting DMA can
   * therefore overlap estimator CPU work, while events remain latched until
   * the driver is idle and every older decoded sample has left the queue.
   */
  driver_pending =
      model->driver_phase != TEST_DRIVER_IDLE;
  driver_ready =
      driver_pending &&
      model->current_slot >= model->dma_ready_slot;
  acquisition_allowed =
      !driver_pending && model->queue_count == 0u;

  /*
   * Match imu_service_run_due_impl(): watchdog ticks are independent, while
   * INT1/INT2 stay latched until the decoded queue is empty.
   */
  model->watchdog_taken += model->watchdog_pending;
  model->watchdog_pending = 0u;
  if (acquisition_allowed) {
    int1_events = scheduler_model_take_pending(
        &model->int1);
    int2_events = scheduler_model_take_pending(
        &model->int2);
    model->dispatch_event_count =
        int1_events + int2_events;
    if (model->dispatch_event_count != 0u) {
      ++model->event_take_batches;
    }
  }

  (void)imu_service_execute_one(
      model->dispatch_event_count != 0u,
      acquisition_allowed,
      driver_pending,
      driver_ready,
      scheduler_model_job_active(model) ||
          model->queue_count != 0u,
      scheduler_model_poll_driver,
      scheduler_model_process_sample,
      model);
  assert(model->dispatch_event_count == 0u);

  assert((model->poll_calls - polls_before) +
         (model->process_calls - processes_before) <= 1u);
}

static void scheduler_model_signal_1khz_event(
    scheduler_model_t *model)
{
  scheduler_model_signal_event(
      model, &model->int1, true);
  assert(model->watchdog_pending != UINT32_MAX);
  ++model->watchdog_pending;
  ++model->watchdog_signaled;
  if (model->watchdog_pending >
      model->watchdog_max_pending) {
    model->watchdog_max_pending =
        model->watchdog_pending;
  }
}

static void scheduler_model_inject_pending_phase_events(
    scheduler_model_t *model)
{
  if (model->driver_phase == TEST_DRIVER_WAIT_COUNT &&
      !model->injected_wait_count_event) {
    model->injected_wait_count_event = true;
    scheduler_model_signal_event(
        model, &model->int1, false);
  }
  if (model->driver_phase == TEST_DRIVER_WAIT_DATA &&
      !model->injected_wait_data_event) {
    model->injected_wait_data_event = true;
    scheduler_model_signal_event(
        model, &model->int2, false);
  }
}

static bool scheduler_model_idle(const scheduler_model_t *model)
{
  return model->int1.pending_count == 0u &&
         model->int2.pending_count == 0u &&
         model->dispatch_event_count == 0u &&
         model->driver_phase == TEST_DRIVER_IDLE &&
         model->queue_count == 0u &&
         model->unread_sensor_batches == 0u &&
         !scheduler_model_job_active(model);
}

static void run_scheduler_model(uint32_t backlog_size)
{
  scheduler_model_t model = {
    .backlog_size = backlog_size,
    .prng_state = UINT32_C(0x9e3779b9) ^ backlog_size,
    .force_first_period_stall = true,
  };
  const uint32_t actions_per_event =
      3u + backlog_size * SCHED_MODEL_JOB_STAGES;
  const uint32_t forced_stall_action =
      backlog_size == SCHED_MODEL_MAX_BATCH_SAMPLES ?
          actions_per_event - 5u :
          8u;
  const uint32_t event_slots =
      SCHED_MODEL_EVENT_COUNT *
      SCHED_MODEL_ORDERING_SLOTS_PER_MS;
  const uint32_t drain_limit =
      event_slots +
      4u * SCHED_MODEL_ORDERING_SLOTS_PER_MS;

  assert(backlog_size != 0u);
  assert(backlog_size <= SCHED_MODEL_MAX_BATCH_SAMPLES);

  for (model.current_slot = 0u;
       model.current_slot < event_slots;
       ++model.current_slot) {
    if ((model.current_slot %
         SCHED_MODEL_ORDERING_SLOTS_PER_MS) == 0u) {
      scheduler_model_signal_1khz_event(&model);
    }
    scheduler_model_inject_pending_phase_events(&model);
    scheduler_model_step(&model, forced_stall_action);
  }

  model.force_first_period_stall = false;
  while (!scheduler_model_idle(&model) &&
         model.current_slot < drain_limit) {
    scheduler_model_inject_pending_phase_events(&model);
    scheduler_model_step(&model, UINT32_MAX);
    ++model.current_slot;
  }

  assert(scheduler_model_idle(&model));
  assert(model.injected_wait_count_event);
  assert(model.injected_wait_data_event);
  assert(model.event_preserved_while_dma_count != 0u);
  assert(model.event_while_job_active_count != 0u);
  assert(model.acquisition_started_while_job_active_count != 0u);
  assert(model.job_stage_while_dma_active_count != 0u);
  assert(model.started_acquisitions ==
         model.event_take_batches);
  assert(model.completed_acquisitions ==
         model.started_acquisitions);
  assert(model.data_batches == SCHED_MODEL_EVENT_COUNT);
  assert(model.int1.signaled_count ==
         SCHED_MODEL_EVENT_COUNT + 1u);
  assert(model.int2.signaled_count == 1u);
  assert(model.int1.taken_count ==
         model.int1.signaled_count);
  assert(model.int2.taken_count ==
         model.int2.signaled_count);
  assert(model.int1.last_taken_sequence ==
         model.int1.last_signal_sequence);
  assert(model.int2.last_taken_sequence ==
         model.int2.last_signal_sequence);
  assert(model.int1.last_taken_slot ==
         model.int1.last_signal_slot);
  assert(model.int2.last_taken_slot ==
         model.int2.last_signal_slot);
  assert(model.watchdog_taken ==
         model.watchdog_signaled);
  assert(model.watchdog_max_pending <= 1u);
  assert(model.generated_samples ==
         SCHED_MODEL_EVENT_COUNT * backlog_size);
  assert(model.processed_samples == model.generated_samples);
  assert(model.next_expected_sequence ==
         model.next_source_sequence);
  assert(model.maximum_queue_count <=
         SCHED_MODEL_QUEUE_CAPACITY);
  assert(model.lost_samples == 0u);
  assert(model.dxl_preemptions != 0u);
  assert(model.service_actions ==
         model.started_acquisitions * 3u +
         model.generated_samples * SCHED_MODEL_JOB_STAGES);
  assert(model.unpreempted_slots >= model.service_actions);
}

static void
test_scheduler_model_preserves_events_and_order_under_preemption(void)
{
  static const uint32_t backlog_sizes[] = {
    1u, 2u, 4u, 8u, 11u, 32u,
  };

  for (uint32_t index = 0u;
       index < sizeof(backlog_sizes) / sizeof(backlog_sizes[0]);
       ++index) {
    run_scheduler_model(backlog_sizes[index]);
  }
}

static void simulate_background_calibration_command(
    bool sample_transaction_active,
    unsigned int *calibration_generation)
{
  assert(calibration_generation != NULL);
  if (imu_service_dxl_background_allowed(
          sample_transaction_active)) {
    ++(*calibration_generation);
  }
}

static void
test_background_calibration_command_waits_for_sample_commit(void)
{
  unsigned int calibration_generation = 7u;

  simulate_background_calibration_command(
      true, &calibration_generation);
  assert(calibration_generation == 7u);

  simulate_background_calibration_command(
      false, &calibration_generation);
  assert(calibration_generation == 8u);
}

typedef struct {
  bool raw_rx_pending;
  unsigned int raw_rx_dispatch_count;
  unsigned int committed_control_count;
  unsigned int housekeeping_count;
} production_slow_probe_t;

static bool production_slow_process_committed_control(void *user)
{
  production_slow_probe_t *probe = user;

  ++probe->committed_control_count;
  return true;
}

static void production_slow_update_housekeeping(void *user)
{
  production_slow_probe_t *probe = user;

  ++probe->housekeeping_count;
  /*
   * Model an RX interrupt in the exact vulnerable window: after the final
   * scheduler pending check, while the slow tail is already executing.
   */
  probe->raw_rx_pending = true;
}

static void
test_production_slow_tail_cannot_dispatch_late_raw_rx(void)
{
  production_slow_probe_t probe = {0};

  assert(!imu_service_execute_production_slow(
      false,
      production_slow_process_committed_control,
      production_slow_update_housekeeping,
      &probe));
  assert(probe.raw_rx_pending);
  assert(probe.raw_rx_dispatch_count == 0u);
  assert(probe.committed_control_count == 0u);
  assert(probe.housekeeping_count == 1u);

  /*
   * Even an already-granted transaction advances only committed control.
   * The later raw request remains pending for the realtime RX callback.
   */
  assert(imu_service_execute_production_slow(
      true,
      production_slow_process_committed_control,
      production_slow_update_housekeeping,
      &probe));
  assert(probe.raw_rx_pending);
  assert(probe.raw_rx_dispatch_count == 0u);
  assert(probe.committed_control_count == 1u);
  assert(probe.housekeeping_count == 2u);

  /* Missing optional callbacks are bounded no-ops, never an RX fallback. */
  assert(!imu_service_execute_production_slow(
      true, NULL, NULL, &probe));
  assert(probe.raw_rx_pending);
  assert(probe.raw_rx_dispatch_count == 0u);
}

static void
test_deferred_control_gets_bounded_post_commit_slot(void)
{
  /* Missing work, a private transaction, and ready DMA all deny entry. */
  assert(!imu_service_deferred_control_slot_due(
      false, false, false, true, false));
  assert(!imu_service_deferred_control_slot_due(
      true, true, false, true, false));
  assert(!imu_service_deferred_control_slot_due(
      true, false, true, true, false));

  /*
   * Either common watermark=1 boundary is admissible. The next INT1 may be
   * latched with no decoded successor, or it may overlap a queued successor.
   * Both are represented by IMU progress being due and neither can veto the
   * first acknowledged-control transaction.
   */
  {
    const bool acquisition_event_pending = true;
    const bool decoded_successor_pending = false;
    const bool imu_progress_due =
        acquisition_event_pending ||
        decoded_successor_pending;

    assert(imu_service_deferred_control_slot_due(
        true, false, false, imu_progress_due, false));
  }
  {
    const bool acquisition_event_pending = true;
    const bool decoded_successor_pending = true;
    const bool imu_progress_due =
        acquisition_event_pending ||
        decoded_successor_pending;

    assert(imu_service_deferred_control_slot_due(
        true, false, false, imu_progress_due, false));
  }

  /* A consumed turn must be followed by real IMU progress when work is due. */
  assert(!imu_service_deferred_control_slot_due(
      true, false, false, true, true));

  /* Idle CPU while DMA is in flight may advance a bounded follow-up step. */
  assert(imu_service_deferred_control_slot_due(
      true, false, false, false, true));

  /*
   * Model the exact hardware regression: the command arrives while a staged
   * sample is active. At every later COMMIT the next periodic IRQ is already
   * latched. It waits through the private transaction, then runs once without
   * requiring an impossible globally idle instant.
   */
  {
    bool command_pending = true;
    bool sample_transaction_active = true;
    const bool periodic_imu_progress_due = true;

    assert(!imu_service_deferred_control_slot_due(
        command_pending,
        sample_transaction_active,
        false,
        periodic_imu_progress_due,
        false));

    sample_transaction_active = false;
    assert(imu_service_deferred_control_slot_due(
        command_pending,
        sample_transaction_active,
        false,
        periodic_imu_progress_due,
        false));

    command_pending = false;
    assert(!imu_service_deferred_control_slot_due(
        command_pending,
        sample_transaction_active,
        false,
        periodic_imu_progress_due,
        false));
  }

  /* A completed driver transfer still preempts exactly once. */
  assert(!imu_service_deferred_control_slot_due(
      true, false, true, true, false));
  assert(imu_service_deferred_control_slot_due(
      true, false, false, true, false));
}

static void
test_deferred_control_slots_alternate_with_realtime_progress(void)
{
  bool control_pending = true;
  bool previous_control_slot_consumed = false;
  unsigned int imu_progress_count = 0u;
  unsigned int control_service_count = 0u;

  /*
   * Model a persistence operation that remains pending across many service
   * calls while the decoded queue is continuously nonempty. Every forced
   * control visit consumes its permit; repeated queries cannot issue another
   * permit until a real IMU state-machine step has run.
   */
  for (unsigned int iteration = 0u; iteration < 32u; ++iteration) {
    if (imu_service_deferred_control_slot_due(
            control_pending,
            false,
            false,
            true,
            previous_control_slot_consumed)) {
      ++control_service_count;
      previous_control_slot_consumed = true;
      assert(!imu_service_deferred_control_slot_due(
          control_pending,
          false,
          false,
          true,
          previous_control_slot_consumed));
    } else {
      ++imu_progress_count;
      previous_control_slot_consumed = false;
    }
  }

  assert(control_service_count == 16u);
  assert(imu_progress_count == 16u);
}

static void
test_deferred_control_grant_preserves_urgent_preemption(void)
{
  assert(!imu_service_deferred_control_grant_should_yield(
      false, false, false, false));
  assert(imu_service_deferred_control_grant_should_yield(
      true, false, false, false));
  assert(imu_service_deferred_control_grant_should_yield(
      false, true, false, false));
  assert(imu_service_deferred_control_grant_should_yield(
      false, false, true, false));
  assert(imu_service_deferred_control_grant_should_yield(
      false, false, false, true));

  /*
   * IRQ/watchdog and raw RX are deliberately absent from this predicate:
   * their latches/rings remain untouched during the one bounded transaction.
   */
  assert(!imu_service_deferred_control_grant_should_yield(
      false, false, false, false));
}

static void
test_deferred_control_blocks_phase_aligned_new_rx(void)
{
  assert(!imu_service_deferred_control_blocks_new_rx(false));

  /*
   * Ownership starts when the write is accepted, not when its response and
   * physical TX happen to become idle. The response-only service drains that
   * older work while every later request remains buffered.
   */
  assert(imu_service_deferred_control_blocks_new_rx(true));
}

static void
test_new_rx_fence_covers_response_tx_and_deferred_control(void)
{
  assert(!imu_service_new_rx_fenced(false, false, false));
  assert(imu_service_new_rx_fenced(true, false, false));
  assert(imu_service_new_rx_fenced(false, true, false));
  assert(imu_service_new_rx_fenced(false, false, true));
  assert(imu_service_new_rx_fenced(true, true, true));
}

static void
test_continuous_rx_waits_for_response_sample_and_control(void)
{
  bool deferred_control_pending = true;
  bool response_pending = true;
  bool tx_busy = false;
  bool sample_transaction_active = true;
  bool driver_completion_ready = false;
  bool previous_control_slot_consumed = false;
  unsigned int response_steps = 0u;
  unsigned int tx_steps = 0u;
  unsigned int imu_steps = 0u;
  unsigned int control_steps = 0u;
  unsigned int raw_rx_steps = 0u;

  /*
   * A newer Fast Bulk packet is available on every iteration. Model the
   * production callback ordering: raw RX is queried first, then the older
   * response path, IMU progress, and finally the committed-control slot.
   */
  for (unsigned int iteration = 0u; iteration < 8u; ++iteration) {
    if (!imu_service_new_rx_fenced(
            response_pending,
            tx_busy,
            deferred_control_pending)) {
      ++raw_rx_steps;
    }

    if (response_pending &&
        imu_service_dxl_background_allowed(
            sample_transaction_active)) {
      response_pending = false;
      tx_busy = true;
      ++response_steps;
    } else if (tx_busy) {
      tx_busy = false;
      ++tx_steps;
    } else if (sample_transaction_active) {
      sample_transaction_active = false;
      ++imu_steps;
    } else if (imu_service_deferred_control_slot_due(
                   deferred_control_pending,
                   sample_transaction_active,
                   driver_completion_ready,
                   true,
                   previous_control_slot_consumed)) {
      deferred_control_pending = false;
      previous_control_slot_consumed = true;
      ++control_steps;
    }
  }

  assert(response_steps == 1u);
  assert(tx_steps == 1u);
  assert(imu_steps == 1u);
  assert(control_steps == 1u);
  assert(raw_rx_steps == 4u);
  /*
   * All four post-control loop turns may consume RX. During the initial
   * sample turn, the older deferred-control mailbox—not the sample
   * transaction itself—is the RX fence.
   */
}

static void test_immediate_control_mutation_reproduces_staged_rollback(void)
{
  unsigned int authoritative_generation = 7u;
  const unsigned int staged_candidate_generation =
      authoritative_generation;

  /*
   * This is the old failure ordering: a command mutates authoritative state
   * between private job stages, then COMMIT restores the older candidate.
   */
  ++authoritative_generation;
  assert(authoritative_generation == 8u);
  authoritative_generation = staged_candidate_generation;
  assert(authoritative_generation == 7u);
}

static void test_serialized_control_mutation_survives_staged_commit(void)
{
  unsigned int authoritative_generation = 7u;
  const unsigned int staged_candidate_generation =
      authoritative_generation;
  bool command_pending = true;

  simulate_background_calibration_command(
      true, &authoritative_generation);
  assert(authoritative_generation == 7u);
  authoritative_generation = staged_candidate_generation;
  assert(authoritative_generation == 7u);

  simulate_background_calibration_command(
      false, &authoritative_generation);
  command_pending = false;
  assert(authoritative_generation == 8u);
  assert(!command_pending);
}

static void test_control_command_slot_applies_backpressure(void)
{
  assert(imu_service_control_command_write_allowed(0u, 1u, 4u));
  assert(imu_service_control_command_write_allowed(0u, 4u, 4u));
  assert(!imu_service_control_command_write_allowed(0u, 5u, 4u));
  assert(imu_service_control_command_write_allowed(0u, 5u, 5u));
  assert(!imu_service_control_command_write_allowed(0u, 6u, 5u));

  /*
   * An accepted nonzero byte stays occupied until the deferred callback
   * consumes it. Neither replacement nor host cancellation is permitted.
   */
  assert(!imu_service_control_command_write_allowed(1u, 2u, 4u));
  assert(!imu_service_control_command_write_allowed(1u, 0u, 4u));
  assert(imu_service_control_command_write_allowed(0u, 2u, 4u));
}

static void test_driver_fault_policy_distinguishes_startup_and_runtime(void)
{
  imu_service_driver_fault_observation_t observation = {
    .maximum_recovery_attempts = 3u,
  };

  assert(imu_service_classify_driver_fault(&observation) == 0u);

  observation.configuration_error = true;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION);

  observation.accepted_sample_seen = true;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION);

  observation.driver_error = true;
  observation.recovery_attempt_count = 2u;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION);

  observation.recovery_attempt_count = 3u;
  assert(imu_service_classify_driver_fault(&observation) ==
         (IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION |
          IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED));

  observation.configuration_error = false;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED);
}

static void test_driver_fault_policy_keeps_identity_and_self_test_fatal(void)
{
  imu_service_driver_fault_observation_t observation = {
    .accepted_sample_seen = true,
    .maximum_recovery_attempts = 3u,
  };

  observation.identity_error = true;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL);

  observation.identity_error = false;
  observation.self_test_failed = true;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL);

  observation.configuration_error = true;
  assert(imu_service_classify_driver_fault(&observation) ==
         (IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL |
          IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION));

  assert(imu_service_classify_driver_fault(NULL) ==
         IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL);
}

static void test_zero_retry_budget_is_immediately_exhausted(void)
{
  imu_service_driver_fault_observation_t observation = {
    .accepted_sample_seen = true,
    .driver_error = true,
  };

  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED);

  observation.accepted_sample_seen = false;
  assert(imu_service_classify_driver_fault(&observation) ==
         IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED);
}

static void test_driver_policy_maps_to_exact_internal_faults(void)
{
  assert(imu_service_driver_policy_faults(0u) == 0u);
  assert(imu_service_driver_policy_faults(
             IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL) ==
         IMU_FAULT_SELF_TEST);
  assert(imu_service_driver_policy_faults(
             IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION) ==
         IMU_FAULT_CONFIGURATION);
  assert(imu_service_driver_policy_faults(
             IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION) ==
         IMU_FAULT_CONFIGURATION);
  assert(imu_service_driver_policy_faults(
             IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION |
             IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED) ==
         (IMU_FAULT_CONFIGURATION |
          IMU_FAULT_RECOVERY_TIMEOUT));
  assert(imu_service_driver_policy_faults(UINT32_MAX) ==
         (IMU_FAULT_SELF_TEST |
          IMU_FAULT_CONFIGURATION |
          IMU_FAULT_RECOVERY_TIMEOUT));
}

int main(void)
{
  test_exhaustive_input_matrix();
  test_idle_decoded_queue_is_drained();
  test_waiting_transfer_does_not_busy_poll();
  test_queue_advances_while_transfer_is_in_flight();
  test_ready_transfer_has_priority_over_queue();
  test_admitted_event_precedes_sample_stage();
  test_event_waits_until_acquisition_is_admitted();
  test_acquisition_requires_empty_decoded_queue();
  test_sample_freshness_uses_fifo_position();
  test_sample_freshness_is_wrap_safe();
  test_sample_freshness_fails_closed();
  test_event_anchor_preserves_source_and_validity();
  test_acquisition_epoch_separates_startup_driver_progress();
  test_first_timestamped_irq_wins_at_timeout_boundary();
  test_missing_or_invalid_first_irq_remains_fail_closed();
  test_acquisition_epoch_rearms_on_recovery_and_reset();
  test_acquisition_epoch_timeout_handles_cycle_wrap();
  test_stateful_profile_cadence_is_lossless();
  test_execute_one_never_runs_both_callbacks();
  test_execute_one_rejects_missing_callbacks();
  test_scheduler_model_preserves_events_and_order_under_preemption();
  test_background_calibration_command_waits_for_sample_commit();
  test_production_slow_tail_cannot_dispatch_late_raw_rx();
  test_deferred_control_gets_bounded_post_commit_slot();
  test_deferred_control_slots_alternate_with_realtime_progress();
  test_deferred_control_grant_preserves_urgent_preemption();
  test_deferred_control_blocks_phase_aligned_new_rx();
  test_new_rx_fence_covers_response_tx_and_deferred_control();
  test_continuous_rx_waits_for_response_sample_and_control();
  test_immediate_control_mutation_reproduces_staged_rollback();
  test_serialized_control_mutation_survives_staged_commit();
  test_control_command_slot_applies_backpressure();
  test_driver_fault_policy_distinguishes_startup_and_runtime();
  test_driver_fault_policy_keeps_identity_and_self_test_fatal();
  test_zero_retry_budget_is_immediately_exhausted();
  test_driver_policy_maps_to_exact_internal_faults();
  puts("imu service policy tests passed");
  return 0;
}
