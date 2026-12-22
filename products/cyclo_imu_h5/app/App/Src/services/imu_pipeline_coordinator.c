/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_pipeline_coordinator.h"

#include <stddef.h>
#include <string.h>

static void coordinator_transaction_invalidate(
    imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL) {
    return;
  }
  transaction->active = false;
  transaction->prepared_result =
      IMU_PIPELINE_COORDINATOR_INVALID;
  transaction->coordinator_candidate.pipeline = NULL;
}

static uint32_t saturating_increment(uint32_t value)
{
  return value == UINT32_MAX ? value : value + 1u;
}

/* Match stored bit patterns, including the sign of zero. Comparing one
 * scalar at a time lets Cortex-M use aligned word loads for the common
 * unchanged case without aliasing float storage as integer pointers. */
static bool same_calibration_vector(const float left[3], const float right[3])
{
  _Static_assert(sizeof(float) == sizeof(uint32_t), "32-bit IMU samples");
  for (size_t i = 0; i < 3u; ++i) {
    uint32_t a, b;
    memcpy(&a, &left[i], sizeof(a));
    memcpy(&b, &right[i], sizeof(b));
    if (a != b) {
      return false;
    }
  }
  return true;
}

/* The eager and staged paths must agree on which samples change the
 * calibration domain. Only acquire a writable pipeline on a change. */
static bool record_input(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_input_t *input,
    const imu_pipeline_calibration_meaning_t *current)
{
  const imu_pipeline_calibration_meaning_t *previous =
      &coordinator->calibration_meaning;

  coordinator->input_count =
      saturating_increment(coordinator->input_count);
  coordinator->last_input_sequence = input->sequence;
  coordinator->last_input_reset_generation =
      input->reset_generation;
  coordinator->last_input_irq_timestamp_us =
      input->irq_timestamp_us;
  coordinator->last_input_flags = input->flags;
  coordinator->last_transition =
      IMU_PIPELINE_CALIBRATION_TRANSITION_NO_CHANGE;
  coordinator->last_gyro_meaning_changed = false;
  coordinator->last_accel_meaning_changed = false;
  coordinator->last_calibration_committed = false;

  if (!coordinator->have_calibration_meaning) {
    coordinator->calibration_meaning = *current;
    coordinator->have_calibration_meaning = true;
    return false;
  }

  coordinator->last_gyro_meaning_changed =
      current->gyro_valid != previous->gyro_valid ||
      !same_calibration_vector(current->gyro_bias_body_rad_s,
                               previous->gyro_bias_body_rad_s);
  coordinator->last_accel_meaning_changed =
      current->accel_valid != previous->accel_valid ||
      !same_calibration_vector(current->accel_bias_g, previous->accel_bias_g) ||
      !same_calibration_vector(current->accel_scale, previous->accel_scale);
  return coordinator->last_gyro_meaning_changed ||
         coordinator->last_accel_meaning_changed;
}

static bool transition_calibration(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_calibration_meaning_t *current_meaning)
{
  uint32_t next_generation;

  coordinator->transition_attempt_count =
      saturating_increment(coordinator->transition_attempt_count);
  if (coordinator->calibration_generation == UINT32_MAX) {
    coordinator->last_transition =
        IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID;
    return false;
  }
  next_generation = coordinator->calibration_generation + 1u;
  coordinator->last_transition = imu_pipeline_transition_calibration(
      coordinator->pipeline,
      coordinator->calibration_meaning.gyro_bias_body_rad_s,
      current_meaning->gyro_bias_body_rad_s,
      coordinator->last_gyro_meaning_changed,
      coordinator->last_accel_meaning_changed,
      next_generation);
  if (coordinator->last_transition ==
      IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID) {
    return false;
  }

  /*
   * The pipeline transition is now active and requires the immediately
   * following push to carry the new generation. Commit the application
   * provenance at this exact point; rejected transitions never reach here.
   */
  coordinator->calibration_generation = next_generation;
  coordinator->calibration_meaning = *current_meaning;
  coordinator->transition_commit_count =
      saturating_increment(coordinator->transition_commit_count);
  coordinator->last_calibration_committed = true;
  return true;
}

static void record_output(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_output_t *output)
{
  coordinator->pipeline_take_count =
      saturating_increment(coordinator->pipeline_take_count);
  coordinator->output_count =
      saturating_increment(coordinator->output_count);
  coordinator->last_output_sequence = output->sequence;
  coordinator->last_output_calibration_generation =
      output->calibration_generation;
}

static bool reject_transition(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_input_t *input)
{
  const imu_pipeline_fault_event_t event = {
    .mcu_time_us = input->irq_timestamp_us,
    .reset_generation = input->reset_generation,
    .faults = IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL,
  };

  coordinator->transition_rejection_count =
      saturating_increment(coordinator->transition_rejection_count);
  coordinator->fault_event_count =
      saturating_increment(coordinator->fault_event_count);
  return imu_pipeline_report_fault_event(coordinator->pipeline, &event);
}

static imu_pipeline_coordinator_result_t publish_transition_rejection(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_input_t *input,
    imu_pipeline_output_t *output)
{
  if (!reject_transition(coordinator, input) ||
      !imu_pipeline_take_output(coordinator->pipeline, output)) {
    coordinator->invariant_failure_count =
        saturating_increment(coordinator->invariant_failure_count);
    return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
  }
  record_output(coordinator, output);
  return IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT;
}

static bool prepare_transaction_rejection(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_input_t *input)
{
  imu_pipeline_coordinator_t *candidate = &transaction->coordinator_candidate;

  if (!reject_transition(candidate, input) ||
      !imu_pipeline_transaction_adopt_prepared_output(
          &transaction->pipeline_transaction)) {
    candidate->invariant_failure_count =
        saturating_increment(candidate->invariant_failure_count);
    return false;
  }
  transaction->prepared_result =
      IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT;
  return true;
}

bool imu_pipeline_coordinator_init(
    imu_pipeline_coordinator_t *coordinator,
    imu_pipeline_t *pipeline,
    const imu_pipeline_calibration_meaning_t *initial_meaning,
    uint32_t initial_calibration_generation)
{
  if (coordinator == NULL || pipeline == NULL ||
      !pipeline->initialized || pipeline->output_ready ||
      pipeline->calibration_boundary_pending) {
    return false;
  }

  memset(coordinator, 0, sizeof(*coordinator));
  coordinator->pipeline = pipeline;
  coordinator->calibration_generation =
      initial_calibration_generation;
  coordinator->last_transition =
      IMU_PIPELINE_CALIBRATION_TRANSITION_NO_CHANGE;
  if (initial_meaning != NULL) {
    coordinator->calibration_meaning = *initial_meaning;
    coordinator->have_calibration_meaning = true;
  }
  coordinator->initialized = true;
  return true;
}

imu_pipeline_coordinator_result_t imu_pipeline_coordinator_process(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input,
    imu_pipeline_output_t *output)
{
  imu_pipeline_input_t pipeline_input;

  if (coordinator == NULL || !coordinator->initialized ||
      coordinator->pipeline == NULL || current_meaning == NULL ||
      input == NULL || output == NULL) {
    return IMU_PIPELINE_COORDINATOR_INVALID;
  }
  if (!coordinator->pipeline->initialized ||
      coordinator->pipeline->output_ready) {
    coordinator->invariant_failure_count =
        saturating_increment(coordinator->invariant_failure_count);
    return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
  }

  if (record_input(coordinator, input, current_meaning) &&
      !transition_calibration(coordinator, current_meaning)) {
    return publish_transition_rejection(coordinator, input, output);
  }

  pipeline_input = *input;
  pipeline_input.calibration_generation =
      coordinator->calibration_generation;
  coordinator->pipeline_push_count =
      saturating_increment(coordinator->pipeline_push_count);
  if (!imu_pipeline_push(
          coordinator->pipeline, &pipeline_input)) {
    /*
     * No output is normal between 1 kHz publication boundaries. In contrast,
     * an accepted calibration transition promises that its first new-domain
     * sample publishes exactly one boundary or interval.
     */
    if (coordinator->last_calibration_committed) {
      coordinator->invariant_failure_count =
          saturating_increment(coordinator->invariant_failure_count);
      return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
    }
    return IMU_PIPELINE_COORDINATOR_NO_OUTPUT;
  }

  if (!imu_pipeline_take_output(coordinator->pipeline, output)) {
    coordinator->invariant_failure_count =
        saturating_increment(coordinator->invariant_failure_count);
    return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
  }
  record_output(coordinator, output);
  return IMU_PIPELINE_COORDINATOR_OUTPUT;
}

static bool coordinator_transaction_begin_internal(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_coordinator_t *committed,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input,
    bool allow_cached_candidate)
{
  imu_pipeline_coordinator_t *candidate;
  imu_pipeline_input_t *candidate_input;

  if (transaction == NULL || committed == NULL ||
      !committed->initialized || committed->pipeline == NULL ||
      current_meaning == NULL || input == NULL ||
      !committed->pipeline->initialized ||
      committed->pipeline->output_ready) {
    return false;
  }

  /*
   * The inner transaction overwrites its candidate and input.  Mark the
   * outer transaction inactive first instead of clearing the entire nested
   * multi-kilobyte object, which was redundant and consumed production
   * foreground margin at every sample.
   */
  coordinator_transaction_invalidate(transaction);
  if (!(allow_cached_candidate ?
        imu_pipeline_transaction_begin_cached(
            &transaction->pipeline_transaction,
            committed->pipeline, input) :
        imu_pipeline_transaction_begin(
            &transaction->pipeline_transaction,
            committed->pipeline, input))) {
    return false;
  }
  candidate_input = imu_pipeline_transaction_input_candidate(
      &transaction->pipeline_transaction);
  if (candidate_input == NULL) {
    imu_pipeline_transaction_cancel(
        &transaction->pipeline_transaction);
    return false;
  }

  transaction->coordinator_candidate = *committed;
  candidate = &transaction->coordinator_candidate;
  /* Only a calibration transition needs a writable pipeline view. */
  candidate->pipeline = NULL;
  if (record_input(candidate, input, current_meaning)) {
    candidate->pipeline = imu_pipeline_transaction_candidate(
        &transaction->pipeline_transaction);
    if (candidate->pipeline == NULL) {
      imu_pipeline_transaction_cancel(
          &transaction->pipeline_transaction);
      return false;
    }
    if (!transition_calibration(candidate, current_meaning)) {
      if (!prepare_transaction_rejection(transaction, candidate_input)) {
        imu_pipeline_transaction_cancel(
            &transaction->pipeline_transaction);
        coordinator_transaction_invalidate(transaction);
        return false;
      }
      transaction->active = true;
      return true;
    }
  }

  candidate_input->calibration_generation =
      candidate->calibration_generation;
  candidate->pipeline_push_count =
      saturating_increment(candidate->pipeline_push_count);
  transaction->prepared_result =
      IMU_PIPELINE_COORDINATOR_NO_OUTPUT;
  transaction->active = true;
  return true;
}

bool imu_pipeline_coordinator_transaction_begin(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_coordinator_t *committed,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input)
{
  return coordinator_transaction_begin_internal(
      transaction, committed, current_meaning, input, false);
}

void imu_pipeline_coordinator_transaction_init(
    imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL) {
    return;
  }
  memset(transaction, 0, sizeof(*transaction));
  imu_pipeline_transaction_init(
      &transaction->pipeline_transaction);
}

bool imu_pipeline_coordinator_transaction_begin_cached(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_coordinator_t *committed,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input)
{
  return coordinator_transaction_begin_internal(
      transaction, committed, current_meaning, input, true);
}

imu_pipeline_transaction_step_result_t
imu_pipeline_coordinator_transaction_step(
    imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL || !transaction->active) {
    return IMU_PIPELINE_TRANSACTION_STEP_INVALID;
  }
  if (transaction->prepared_result ==
      IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT) {
    return imu_pipeline_transaction_phase(
               &transaction->pipeline_transaction) ==
               IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY ?
        IMU_PIPELINE_TRANSACTION_STEP_READY :
        IMU_PIPELINE_TRANSACTION_STEP_INVALID;
  }
  return imu_pipeline_transaction_step(
      &transaction->pipeline_transaction);
}

imu_pipeline_transaction_phase_t
imu_pipeline_coordinator_transaction_phase(
    const imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL || !transaction->active) {
    return IMU_PIPELINE_TRANSACTION_PHASE_IDLE;
  }
  return imu_pipeline_transaction_phase(
      &transaction->pipeline_transaction);
}

const imu_pipeline_t *
imu_pipeline_coordinator_transaction_pipeline_candidate(
    const imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL || !transaction->active) {
    return NULL;
  }
  return imu_pipeline_transaction_prepared(
      &transaction->pipeline_transaction);
}

imu_pipeline_coordinator_result_t
imu_pipeline_coordinator_transaction_commit(
    imu_pipeline_coordinator_transaction_t *transaction,
    imu_pipeline_coordinator_t *committed,
    imu_pipeline_output_t *output)
{
  imu_pipeline_coordinator_t *candidate;
  imu_pipeline_t *committed_pipeline;
  imu_pipeline_coordinator_result_t result;
  const imu_pipeline_t *prepared =
      imu_pipeline_coordinator_transaction_pipeline_candidate(transaction);
  bool have_output = false;

  if (prepared == NULL || committed == NULL || !committed->initialized ||
      committed->pipeline == NULL || output == NULL) {
    return IMU_PIPELINE_COORDINATOR_INVALID;
  }

  committed_pipeline = committed->pipeline;
  candidate = &transaction->coordinator_candidate;
  if (!prepared->output_ready &&
      (transaction->prepared_result ==
           IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT ||
       candidate->last_calibration_committed)) {
    return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
  }
  if (!imu_pipeline_transaction_commit_and_take(
          &transaction->pipeline_transaction,
          committed_pipeline,
          output,
          &have_output)) {
    return IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR;
  }

  if (transaction->prepared_result ==
      IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT) {
    result =
        IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT;
  } else if (have_output) {
    result = IMU_PIPELINE_COORDINATOR_OUTPUT;
  } else {
    result = IMU_PIPELINE_COORDINATOR_NO_OUTPUT;
  }

  if (have_output) {
    record_output(candidate, output);
  }
  candidate->pipeline = committed_pipeline;
  *committed = *candidate;
  coordinator_transaction_invalidate(transaction);
  return result;
}

void imu_pipeline_coordinator_transaction_cancel(
    imu_pipeline_coordinator_transaction_t *transaction)
{
  if (transaction == NULL) {
    return;
  }
  imu_pipeline_transaction_cancel(
      &transaction->pipeline_transaction);
  coordinator_transaction_invalidate(transaction);
}

bool imu_pipeline_coordinator_result_has_output(
    imu_pipeline_coordinator_result_t result)
{
  return result == IMU_PIPELINE_COORDINATOR_OUTPUT ||
         result ==
             IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT;
}
