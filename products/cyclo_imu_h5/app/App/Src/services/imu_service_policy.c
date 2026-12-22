#include "imu_service_policy.h"
#include "imu_core_fifo_batch.h"

#include <stddef.h>
#include <string.h>

imu_service_action_t imu_service_select_action(bool event_pending,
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

bool imu_service_execute_one(bool event_pending,
                             bool acquisition_allowed,
                             bool driver_pending,
                             bool driver_ready,
                             bool sample_pending,
                             imu_service_work_fn poll_driver,
                             imu_service_work_fn process_sample,
                             void *user)
{
  const imu_service_action_t action =
      imu_service_select_action(event_pending,
                                acquisition_allowed,
                                driver_pending,
                                driver_ready,
                                sample_pending);

  if (action == IMU_SERVICE_ACTION_POLL_DRIVER) {
    return poll_driver != NULL && poll_driver(user);
  }
  if (action == IMU_SERVICE_ACTION_PROCESS_SAMPLES) {
    return process_sample != NULL && process_sample(user);
  }
  return false;
}

imu_service_event_anchor_t imu_service_select_event_anchor(
    bool primary_pending,
    uint32_t primary_cycle,
    bool primary_cycle_valid,
    bool exception_pending,
    uint32_t exception_cycle,
    bool exception_cycle_valid)
{
  imu_service_event_anchor_t anchor = {0u, false};

  if (primary_pending) {
    anchor.cycle = primary_cycle;
    anchor.cycle_valid = primary_cycle_valid;
  } else if (exception_pending) {
    anchor.cycle = exception_cycle;
    anchor.cycle_valid = exception_cycle_valid;
  }
  return anchor;
}

void imu_service_acquisition_epoch_init(
    imu_service_acquisition_epoch_t *epoch,
    uint32_t reset_generation)
{
  if (epoch == NULL) {
    return;
  }

  memset(epoch, 0, sizeof(*epoch));
  epoch->reset_generation = reset_generation;
  epoch->state = IMU_SERVICE_ACQUISITION_PRE_RUNNING;
  epoch->initialized = true;
}

void imu_service_acquisition_epoch_observe_driver(
    imu_service_acquisition_epoch_t *epoch,
    bool driver_running,
    uint32_t reset_generation,
    uint32_t now_cycle)
{
  if (epoch == NULL) {
    return;
  }
  if (!epoch->initialized) {
    imu_service_acquisition_epoch_init(epoch, reset_generation);
  }

  if (!driver_running) {
    epoch->reset_generation = reset_generation;
    epoch->state = IMU_SERVICE_ACQUISITION_PRE_RUNNING;
    return;
  }

  if (epoch->state == IMU_SERVICE_ACQUISITION_PRE_RUNNING ||
      epoch->reset_generation != reset_generation ||
      epoch->state > IMU_SERVICE_ACQUISITION_ACTIVE) {
    epoch->reset_generation = reset_generation;
    epoch->running_enter_cycle = now_cycle;
    epoch->state =
        IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ;
  }
}

imu_service_acquisition_decision_t
imu_service_acquisition_epoch_decide(
    imu_service_acquisition_epoch_t *epoch,
    bool driver_running,
    uint32_t reset_generation,
    bool irq_pending,
    bool irq_timestamp_valid,
    bool watchdog_due,
    uint32_t now_cycle,
    uint32_t cycles_per_us,
    uint32_t watchdog_timeout_us)
{
  uint32_t elapsed_us;

  if (epoch == NULL) {
    return IMU_SERVICE_ACQUISITION_NONE;
  }
  imu_service_acquisition_epoch_observe_driver(
      epoch, driver_running, reset_generation, now_cycle);

  /*
   * Hardware interrupt work has strict priority over a simultaneous watchdog
   * expiry. An interrupt whose timestamp conversion failed is still serviced,
   * but it cannot qualify the acquisition epoch as timestamped.
   */
  if (irq_pending) {
    if (!driver_running) {
      return IMU_SERVICE_ACQUISITION_DRIVER_PROGRESS;
    }
    if (irq_timestamp_valid) {
      epoch->state = IMU_SERVICE_ACQUISITION_ACTIVE;
    }
    return IMU_SERVICE_ACQUISITION_IRQ;
  }
  if (!watchdog_due) {
    return IMU_SERVICE_ACQUISITION_NONE;
  }
  if (!driver_running) {
    return IMU_SERVICE_ACQUISITION_DRIVER_PROGRESS;
  }
  if (epoch->state !=
      IMU_SERVICE_ACQUISITION_WAIT_FIRST_TIMESTAMPED_IRQ) {
    return IMU_SERVICE_ACQUISITION_FALLBACK;
  }

  /*
   * An unusable MCU cycle scale cannot safely establish a waiting interval.
   * Fall back immediately with invalid provenance so the existing pipeline
   * latches the timebase failure instead of hanging startup.
   */
  if (cycles_per_us == 0u || watchdog_timeout_us == 0u) {
    epoch->state = IMU_SERVICE_ACQUISITION_ACTIVE;
    return IMU_SERVICE_ACQUISITION_FALLBACK;
  }
  elapsed_us =
      (now_cycle - epoch->running_enter_cycle) / cycles_per_us;
  if (elapsed_us < watchdog_timeout_us) {
    return IMU_SERVICE_ACQUISITION_NONE;
  }

  epoch->state = IMU_SERVICE_ACQUISITION_ACTIVE;
  return IMU_SERVICE_ACQUISITION_FALLBACK;
}

bool imu_service_dxl_background_allowed(
    bool sample_transaction_active)
{
  return !sample_transaction_active;
}

bool imu_service_decoded_queue_empty(
    uint8_t pending_count,
    uint8_t pending_index)
{
  return pending_index <= pending_count &&
         pending_index == pending_count;
}

imu_service_sample_freshness_t
imu_service_classify_sample_freshness(
    uint32_t now_us,
    uint32_t irq_timestamp_us,
    bool batch_end_anchor_valid,
    uint8_t fifo_batch_index,
    uint8_t fifo_batch_count,
    uint32_t sample_period_us,
    uint32_t maximum_age_us,
    uint32_t *estimated_age_us)
{
  const uint32_t irq_age_us =
      now_us - irq_timestamp_us;
  uint64_t age_us;
  uint32_t older_sample_periods;

  if (estimated_age_us != NULL) {
    *estimated_age_us = 0u;
  }
  if (!batch_end_anchor_valid ||
      fifo_batch_count == 0u ||
      fifo_batch_index >= fifo_batch_count ||
      sample_period_us == 0u ||
      maximum_age_us == 0u ||
      maximum_age_us >= INT32_MAX ||
      irq_age_us >= INT32_MAX) {
    return IMU_SERVICE_SAMPLE_FRESHNESS_INVALID;
  }

  older_sample_periods =
      (uint32_t)fifo_batch_count - 1u -
      (uint32_t)fifo_batch_index;
  age_us = (uint64_t)irq_age_us +
           (uint64_t)older_sample_periods *
               (uint64_t)sample_period_us;
  if (age_us > UINT32_MAX) {
    if (estimated_age_us != NULL) {
      *estimated_age_us = UINT32_MAX;
    }
    return IMU_SERVICE_SAMPLE_FRESHNESS_EXPIRED;
  }
  if (estimated_age_us != NULL) {
    *estimated_age_us = (uint32_t)age_us;
  }
  return age_us >= maximum_age_us ?
      IMU_SERVICE_SAMPLE_FRESHNESS_EXPIRED :
      IMU_SERVICE_SAMPLE_FRESHNESS_FRESH;
}

imu_service_fifo_gap_action_t imu_service_fifo_gap_action(
    bool known_gap_pending,
    uint8_t batch_index,
    uint8_t batch_count)
{
  if (!known_gap_pending || batch_count == 0u ||
      batch_count > IMU_FIFO_BATCH_HARD_MAX_SAMPLE_COUNT || batch_index >= batch_count) {
    /* Invalid metadata must reach the existing fail-closed pipeline validator. */
    return IMU_SERVICE_FIFO_PROCESS;
  }
  return batch_index == 0u ? IMU_SERVICE_FIFO_RESYNC_AT_START :
                            IMU_SERVICE_FIFO_DISCARD_REMAINDER;
}

bool imu_service_execute_production_slow(
    bool committed_control_slot_granted,
    imu_service_work_fn process_committed_control,
    imu_service_housekeeping_fn update_housekeeping,
    void *user)
{
  bool control_processed = false;

  if (committed_control_slot_granted &&
      process_committed_control != NULL) {
    control_processed = process_committed_control(user);
  }
  if (update_housekeeping != NULL) {
    update_housekeeping(user);
  }
  return control_processed;
}

bool imu_service_deferred_control_slot_due(
    bool deferred_control_pending,
    bool sample_transaction_active,
    bool driver_completion_ready,
    bool imu_progress_due,
    bool previous_control_slot_consumed)
{
  return deferred_control_pending &&
         !sample_transaction_active &&
         !driver_completion_ready &&
         (!previous_control_slot_consumed ||
          !imu_progress_due);
}

bool imu_service_deferred_control_grant_should_yield(
    bool sample_transaction_active,
    bool driver_completion_ready,
    bool dxl_response_pending,
    bool dxl_tx_busy)
{
  return sample_transaction_active ||
         driver_completion_ready ||
         dxl_response_pending ||
         dxl_tx_busy;
}

bool imu_service_deferred_control_blocks_new_rx(
    bool deferred_control_pending)
{
  return deferred_control_pending;
}

bool imu_service_new_rx_fenced(
    bool dxl_response_pending,
    bool dxl_tx_busy,
    bool deferred_control_pending)
{
  return dxl_response_pending ||
         dxl_tx_busy ||
         imu_service_deferred_control_blocks_new_rx(
             deferred_control_pending);
}

bool imu_service_control_command_write_allowed(
    uint8_t current_command,
    uint8_t incoming_command,
    uint8_t maximum_command)
{
  return current_command == 0u &&
         incoming_command <= maximum_command;
}

imu_service_driver_fault_policy_t
imu_service_classify_driver_fault(
    const imu_service_driver_fault_observation_t *observation)
{
  imu_service_driver_fault_policy_t policy = 0u;
  bool recovery_exhausted;

  if (observation == NULL) {
    return IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL;
  }

  recovery_exhausted =
      observation->driver_error &&
      (observation->maximum_recovery_attempts == 0u ||
       observation->recovery_attempt_count >=
           observation->maximum_recovery_attempts);

  if (observation->identity_error ||
      observation->self_test_failed) {
    policy |= IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL;
  }
  if (observation->configuration_error) {
    policy |= observation->accepted_sample_seen ?
        IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION :
        IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION;
  }
  if (recovery_exhausted) {
    policy |= IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED;
  }
  return policy;
}

imu_faults_t imu_service_driver_policy_faults(
    imu_service_driver_fault_policy_t policy)
{
  imu_faults_t faults = 0u;

  if ((policy & IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL) != 0u) {
    faults |= IMU_FAULT_SELF_TEST;
  }
  if ((policy &
       (IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION |
        IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION)) != 0u) {
    faults |= IMU_FAULT_CONFIGURATION;
  }
  if ((policy &
       IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED) != 0u) {
    faults |= IMU_FAULT_RECOVERY_TIMEOUT;
  }
  return faults;
}
