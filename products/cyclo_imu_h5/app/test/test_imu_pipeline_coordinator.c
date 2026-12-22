/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_pipeline_coordinator.h"
#include "imu_service_policy.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static imu_pipeline_calibration_meaning_t default_meaning(void)
{
  imu_pipeline_calibration_meaning_t meaning;

  memset(&meaning, 0, sizeof(meaning));
  meaning.gyro_valid = true;
  meaning.accel_valid = true;
  meaning.accel_scale[0] = 1.0f;
  meaning.accel_scale[1] = 1.0f;
  meaning.accel_scale[2] = 1.0f;
  return meaning;
}

static imu_pipeline_input_t stationary_input(uint32_t sequence,
                                             uint32_t timestamp_us,
                                             uint32_t reset_generation)
{
  imu_pipeline_input_t input;

  memset(&input, 0, sizeof(input));
  input.sequence = sequence;
  input.sensor_timestamp_us = timestamp_us;
  input.irq_timestamp_us = timestamp_us + 100u;
  input.dma_complete_timestamp_us = timestamp_us + 120u;
  input.irq_timestamp_valid = true;
  input.dma_complete_timestamp_valid = true;
  input.reset_generation = reset_generation;
  input.fifo_batch_sequence = sequence;
  input.fifo_batch_count = 1u;
  input.gyro_flu_rad_s = imu_vec3f(0.0f, 0.0f, 0.2f);
  input.specific_force_flu_m_s2 =
      imu_vec3f(0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2);
  input.temperature_c = 25.0f;
  input.flags = IMU_PIPELINE_INPUT_ONLINE |
                IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                IMU_PIPELINE_INPUT_ACCEL_CALIBRATED |
                IMU_PIPELINE_INPUT_TEMPERATURE_VALID |
                IMU_PIPELINE_INPUT_SELF_TEST_STARTED |
                IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE |
                IMU_PIPELINE_INPUT_SELF_TEST_PASSED;
  return input;
}

static void init_pipeline(imu_pipeline_t *pipeline,
                          uint32_t acquisition_hz)
{
  imu_pipeline_config_t config;

  imu_pipeline_default_config(
      &config, acquisition_hz, (uint16_t)(acquisition_hz / 1000u));
  assert(imu_pipeline_init(pipeline, &config));
}

static void assert_same_output(const imu_pipeline_output_t *left,
                               const imu_pipeline_output_t *right)
{
  assert(left != NULL);
  assert(right != NULL);
  assert(memcmp(left, right, sizeof(*left)) == 0);
}

static void assert_same_coordinator(
    const imu_pipeline_coordinator_t *left,
    const imu_pipeline_coordinator_t *right)
{
  imu_pipeline_coordinator_t left_copy;
  imu_pipeline_coordinator_t right_copy;

  assert(left != NULL);
  assert(right != NULL);
  left_copy = *left;
  right_copy = *right;
  left_copy.pipeline = NULL;
  right_copy.pipeline = NULL;
  assert(memcmp(&left_copy, &right_copy,
                sizeof(left_copy)) == 0);
}

static void assert_same_pipeline_state(
    const imu_pipeline_t *left,
    const imu_pipeline_t *right)
{
  imu_pipeline_t left_copy;
  imu_pipeline_t right_copy;
  const unsigned char *left_bytes;
  const unsigned char *right_bytes;

  assert(left != NULL);
  assert(right != NULL);
  left_copy = *left;
  right_copy = *right;
  /*
   * state_generation is an optimistic-concurrency token, not a count of
   * internal operations. A staged calibration transition, sample push and
   * output take become one atomic commit, while the legacy synchronous path
   * exposes those mutations separately. All estimator and publication state
   * must still be bit-identical.
   */
  left_copy.state_generation = 0u;
  right_copy.state_generation = 0u;
  left_bytes = (const unsigned char *)&left_copy;
  right_bytes = (const unsigned char *)&right_copy;
  if (memcmp(&left_copy, &right_copy,
             sizeof(left_copy)) != 0) {
    for (size_t index = 0u; index < sizeof(left_copy);
         ++index) {
      if (left_bytes[index] != right_bytes[index]) {
        fprintf(stderr,
                "pipeline state mismatch at byte %zu: %u != %u\n",
                index, (unsigned int)left_bytes[index],
                (unsigned int)right_bytes[index]);
        break;
      }
    }
  }
  assert(memcmp(&left_copy, &right_copy,
                sizeof(left_copy)) == 0);
}

static imu_pipeline_coordinator_result_t staged_process(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_calibration_meaning_t *meaning,
    const imu_pipeline_input_t *input,
    imu_pipeline_output_t *output,
    bool prove_private)
{
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_coordinator_t coordinator_before;
  imu_pipeline_t pipeline_before;
  imu_pipeline_transaction_step_result_t step_result;
  unsigned int steps = 0u;

  assert(coordinator != NULL);
  assert(coordinator->pipeline != NULL);
  coordinator_before = *coordinator;
  pipeline_before = *coordinator->pipeline;
  assert(imu_pipeline_coordinator_transaction_begin(
      &transaction, coordinator, meaning, input));

  do {
    if (prove_private) {
      assert(memcmp(coordinator->pipeline, &pipeline_before,
                    sizeof(pipeline_before)) == 0);
      assert_same_coordinator(coordinator,
                              &coordinator_before);
    }
    step_result =
        imu_pipeline_coordinator_transaction_step(
            &transaction);
    assert(step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    ++steps;
    assert(steps <= 8u);
  } while (step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_READY);

  if (prove_private) {
    assert(memcmp(coordinator->pipeline, &pipeline_before,
                  sizeof(pipeline_before)) == 0);
    assert_same_coordinator(coordinator,
                            &coordinator_before);
  }
  return imu_pipeline_coordinator_transaction_commit(
      &transaction, coordinator, output);
}

static imu_pipeline_coordinator_result_t staged_process_reusing_storage(
    imu_pipeline_coordinator_transaction_t *transaction,
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_calibration_meaning_t *meaning,
    const imu_pipeline_input_t *input,
    imu_pipeline_output_t *output)
{
  imu_pipeline_coordinator_t coordinator_before;
  imu_pipeline_t pipeline_before;
  imu_pipeline_transaction_step_result_t step_result;
  unsigned int steps = 0u;

  assert(transaction != NULL);
  assert(coordinator != NULL);
  assert(coordinator->pipeline != NULL);
  coordinator_before = *coordinator;
  pipeline_before = *coordinator->pipeline;
  assert(imu_pipeline_coordinator_transaction_begin(
      transaction, coordinator, meaning, input));
  do {
    assert(memcmp(coordinator->pipeline, &pipeline_before,
                  sizeof(pipeline_before)) == 0);
    assert_same_coordinator(coordinator,
                            &coordinator_before);
    step_result =
        imu_pipeline_coordinator_transaction_step(
            transaction);
    assert(step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    ++steps;
    assert(steps <= 8u);
  } while (step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_READY);
  assert(memcmp(coordinator->pipeline, &pipeline_before,
                sizeof(pipeline_before)) == 0);
  assert_same_coordinator(coordinator, &coordinator_before);
  return imu_pipeline_coordinator_transaction_commit(
      transaction, coordinator, output);
}

static bool direct_push_take(imu_pipeline_t *pipeline,
                             imu_pipeline_input_t input,
                             uint32_t calibration_generation,
                             imu_pipeline_output_t *output)
{
  input.calibration_generation = calibration_generation;
  if (!imu_pipeline_push(pipeline, &input)) {
    return false;
  }
  assert(imu_pipeline_take_output(pipeline, output));
  return true;
}

static void step_transaction_until_ready(
    imu_pipeline_coordinator_transaction_t *transaction)
{
  imu_pipeline_transaction_step_result_t step_result;
  unsigned int steps = 0u;

  assert(transaction != NULL);
  do {
    step_result =
        imu_pipeline_coordinator_transaction_step(transaction);
    assert(step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    ++steps;
    assert(steps <= 8u);
  } while (step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_READY);
}

static void test_initial_adoption_and_no_change(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t meaning = default_meaning();
  imu_pipeline_input_t input;
  imu_pipeline_output_t output;
  imu_pipeline_coordinator_result_t result;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, NULL, 1u));
  assert(!coordinator.have_calibration_meaning);

  input = stationary_input(0u, 1000u, 0u);
  input.calibration_generation = 99u;
  result = imu_pipeline_coordinator_process(
      &coordinator, &meaning, &input, &output);
  assert(result == IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(coordinator.have_calibration_meaning);
  assert(coordinator.calibration_generation == 1u);
  assert(pipeline.calibration_generation == 1u);
  assert(coordinator.transition_attempt_count == 0u);
  assert(coordinator.pipeline_push_count == 1u);
  assert(coordinator.pipeline_take_count == 0u);

  input = stationary_input(1u, 2000u, 0u);
  result = imu_pipeline_coordinator_process(
      &coordinator, &meaning, &input, &output);
  assert(result == IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(imu_pipeline_coordinator_result_has_output(result));
  assert(output.calibration_generation == 1u);
  assert(output.sequence == 0u);
  assert(coordinator.input_count == 2u);
  assert(coordinator.last_input_sequence == 1u);
  assert(coordinator.last_input_reset_generation == 0u);
  assert(coordinator.last_input_irq_timestamp_us == 2100u);
  assert(coordinator.last_input_flags == input.flags);
  assert(coordinator.pipeline_push_count == 2u);
  assert(coordinator.pipeline_take_count == 1u);
  assert(coordinator.output_count == 1u);
  assert(coordinator.last_output_sequence == output.sequence);
  assert(coordinator.last_output_calibration_generation == 1u);
  assert(coordinator.transition_commit_count == 0u);
  assert(coordinator.invariant_failure_count == 0u);
  assert(!imu_pipeline_coordinator_result_has_output(
      IMU_PIPELINE_COORDINATOR_INVALID));
  assert(!imu_pipeline_coordinator_result_has_output(
      IMU_PIPELINE_COORDINATOR_NO_OUTPUT));
  assert(!imu_pipeline_coordinator_result_has_output(
      IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR));
}

static void test_clean_gyro_rebase_matches_direct_pipeline(void)
{
  imu_pipeline_t coordinated_pipeline;
  imu_pipeline_t direct_pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t coordinated_output;
  imu_pipeline_output_t direct_output;
  imu_pipeline_coordinator_result_t result;

  init_pipeline(&coordinated_pipeline, 1000u);
  init_pipeline(&direct_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &coordinated_pipeline, &old_meaning, 1u));

  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input,
             &coordinated_output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(!direct_push_take(
      &direct_pipeline, input, 1u, &direct_output));

  input = stationary_input(1u, 2000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input,
             &coordinated_output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(direct_push_take(
      &direct_pipeline, input, 1u, &direct_output));
  assert_same_output(&coordinated_output, &direct_output);

  new_meaning.gyro_bias_body_rad_s[2] = 0.01f;
  input = stationary_input(2u, 3000u, 0u);
  input.gyro_flu_rad_s.z -=
      new_meaning.gyro_bias_body_rad_s[2];
  result = imu_pipeline_coordinator_process(
      &coordinator, &new_meaning, &input, &coordinated_output);
  assert(result == IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
  assert(coordinator.last_calibration_committed);
  assert(coordinator.last_gyro_meaning_changed);
  assert(!coordinator.last_accel_meaning_changed);
  assert(coordinator.calibration_generation == 2u);

  assert(imu_pipeline_transition_calibration(
             &direct_pipeline,
             old_meaning.gyro_bias_body_rad_s,
             new_meaning.gyro_bias_body_rad_s,
             true, false, 2u) ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
  assert(direct_push_take(
      &direct_pipeline, input, 2u, &direct_output));
  assert_same_output(&coordinated_output, &direct_output);
  assert(coordinator.input_count == 3u);
  assert(coordinator.pipeline_push_count == 3u);
  assert(coordinator.pipeline_take_count == 2u);
  assert(coordinator.output_count == 2u);
  assert(coordinator.transition_attempt_count == 1u);
  assert(coordinator.transition_commit_count == 1u);
  assert(coordinator.transition_rejection_count == 0u);
}

static void test_partial_gyro_change_resets_and_matches_direct(void)
{
  imu_pipeline_t coordinated_pipeline;
  imu_pipeline_t direct_pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t coordinated_output;
  imu_pipeline_output_t direct_output;
  uint32_t estimator_generation_before;

  init_pipeline(&coordinated_pipeline, 4000u);
  init_pipeline(&direct_pipeline, 4000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &coordinated_pipeline, &old_meaning, 1u));

  for (uint32_t index = 0u; index < 2u; ++index) {
    input = stationary_input(index, 1000u + index * 250u, 0u);
    assert(imu_pipeline_coordinator_process(
               &coordinator, &old_meaning, &input,
               &coordinated_output) ==
           IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
    assert(!direct_push_take(
        &direct_pipeline, input, 1u, &direct_output));
  }
  estimator_generation_before =
      coordinated_pipeline.estimator_generation;

  new_meaning.gyro_bias_body_rad_s[0] = 0.015f;
  input = stationary_input(2u, 1500u, 0u);
  input.gyro_flu_rad_s.x -=
      new_meaning.gyro_bias_body_rad_s[0];
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input,
             &coordinated_output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_RESET);
  assert(coordinated_output.validity == 0u);
  assert(coordinated_output.integration_dt_ns == 0u);
  assert(coordinated_output.estimator_generation ==
         estimator_generation_before + 1u);

  assert(imu_pipeline_transition_calibration(
             &direct_pipeline,
             old_meaning.gyro_bias_body_rad_s,
             new_meaning.gyro_bias_body_rad_s,
             true, false, 2u) ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_RESET);
  assert(direct_push_take(
      &direct_pipeline, input, 2u, &direct_output));
  assert_same_output(&coordinated_output, &direct_output);
  assert(coordinator.pipeline_push_count == 3u);
  assert(coordinator.pipeline_take_count == 1u);
  assert(coordinator.output_count == 1u);
}

static void test_accel_change_resets_and_matches_direct(void)
{
  imu_pipeline_t coordinated_pipeline;
  imu_pipeline_t direct_pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t coordinated_output;
  imu_pipeline_output_t direct_output;

  init_pipeline(&coordinated_pipeline, 1000u);
  init_pipeline(&direct_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &coordinated_pipeline, &old_meaning, 5u));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input,
             &coordinated_output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(!direct_push_take(
      &direct_pipeline, input, 5u, &direct_output));

  new_meaning.accel_bias_g[1] = 0.02f;
  input = stationary_input(1u, 2000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input,
             &coordinated_output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
  assert(!coordinator.last_gyro_meaning_changed);
  assert(coordinator.last_accel_meaning_changed);
  assert(coordinator.calibration_generation == 6u);
  assert(coordinated_output.calibration_generation == 6u);
  assert(coordinated_output.validity == 0u);

  assert(imu_pipeline_transition_calibration(
             &direct_pipeline, NULL, NULL,
             false, true, 6u) ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
  assert(direct_push_take(
      &direct_pipeline, input, 6u, &direct_output));
  assert_same_output(&coordinated_output, &direct_output);
}

static void test_rejected_transition_never_commits(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t output;
  imu_pipeline_coordinator_result_t result;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &old_meaning, UINT32_MAX));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);

  new_meaning.gyro_bias_body_rad_s[0] = 0.01f;
  input = stationary_input(1u, 2000u, 0u);
  result = imu_pipeline_coordinator_process(
      &coordinator, &new_meaning, &input, &output);
  assert(result ==
         IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT);
  assert(imu_pipeline_coordinator_result_has_output(result));
  assert(!coordinator.last_calibration_committed);
  assert(coordinator.calibration_generation == UINT32_MAX);
  assert(memcmp(&coordinator.calibration_meaning,
                &old_meaning,
                sizeof(old_meaning)) == 0);
  assert(output.calibration_generation == UINT32_MAX);
  assert(output.validity == 0u);
  assert((output.latched_faults &
          (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL)) ==
         (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL));
  assert(coordinator.input_count == 2u);
  assert(coordinator.pipeline_push_count == 1u);
  assert(coordinator.pipeline_take_count == 1u);
  assert(coordinator.output_count == 1u);
  assert(coordinator.transition_attempt_count == 1u);
  assert(coordinator.transition_commit_count == 0u);
  assert(coordinator.transition_rejection_count == 1u);
  assert(coordinator.fault_event_count == 1u);
  assert(coordinator.invariant_failure_count == 0u);

  /*
   * Exercise rejection returned by the pipeline itself. This represents a
   * violated caller invariant (another calibration boundary already pending)
   * and must still leave the coordinator's active meaning untouched.
   */
  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &old_meaning, 1u));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  pipeline.calibration_boundary_pending = true;
  input = stationary_input(1u, 2000u, 0u);
  result = imu_pipeline_coordinator_process(
      &coordinator, &new_meaning, &input, &output);
  assert(result ==
         IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
  assert(!coordinator.last_calibration_committed);
  assert(coordinator.calibration_generation == 1u);
  assert(memcmp(&coordinator.calibration_meaning,
                &old_meaning,
                sizeof(old_meaning)) == 0);
  assert(coordinator.pipeline_push_count == 1u);
  assert(coordinator.pipeline_take_count == 1u);
  assert(coordinator.transition_rejection_count == 1u);
  assert(!pipeline.calibration_boundary_pending);
}

static void run_transition_failure_case(
    imu_pipeline_input_flags_t extra_flags,
    bool invalid_source,
    bool reset_changed,
    imu_faults_t expected_faults)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &old_meaning, 20u));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);

  new_meaning.accel_scale[0] = 1.01f;
  input = stationary_input(
      1u, 2000u, reset_changed ? 1u : 0u);
  input.flags |= extra_flags;
  if (invalid_source) {
    input.gyro_flu_rad_s = imu_vec3f(NAN, NAN, NAN);
    input.specific_force_flu_m_s2 =
        imu_vec3f(NAN, NAN, NAN);
  }
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
  assert(coordinator.last_calibration_committed);
  assert(coordinator.calibration_generation == 21u);
  assert(output.calibration_generation == 21u);
  assert(output.validity == 0u);
  assert(output.integration_dt_ns == 0u);
  assert(output.estimator_generation == 1u);
  assert((output.active_faults & expected_faults) ==
         expected_faults);
  assert(!pipeline.calibration_boundary_pending);
  assert(!pipeline.calibration_reset_pending);
  assert(coordinator.input_count == 2u);
  assert(coordinator.pipeline_push_count == 2u);
  assert(coordinator.pipeline_take_count == 1u);
  assert(coordinator.output_count == 1u);
  assert(coordinator.transition_attempt_count == 1u);
  assert(coordinator.transition_commit_count == 1u);
  assert(coordinator.transition_rejection_count == 0u);
  assert(coordinator.fault_event_count == 0u);
  assert(coordinator.invariant_failure_count == 0u);
}

static void test_accepted_transition_failure_coalescing(void)
{
  run_transition_failure_case(
      0u, true, false, IMU_FAULT_DATA_INVALID);
  run_transition_failure_case(
      IMU_PIPELINE_INPUT_FIFO_GAP,
      false, true,
      IMU_FAULT_COMMUNICATION |
          IMU_FAULT_FIFO_GAP |
          IMU_FAULT_DATA_INVALID);
  run_transition_failure_case(
      IMU_PIPELINE_INPUT_INTERNAL_ERROR,
      false, false, IMU_FAULT_INTERNAL);
  run_transition_failure_case(
      IMU_PIPELINE_INPUT_CONFIG_ERROR |
          IMU_PIPELINE_INPUT_INTERNAL_ERROR,
      false, false,
      IMU_FAULT_SELF_TEST | IMU_FAULT_INTERNAL);
}

static void test_runtime_configuration_fault_is_not_a_coordinator_error(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t meaning = default_meaning();
  imu_pipeline_input_t input;
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  pipeline.health.state = IMU_HEALTH_RUNNING;

  input = stationary_input(1u, 2000u, 0u);
  input.flags |= IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(output.health_state == IMU_HEALTH_DEGRADED);
  assert((output.active_faults &
          IMU_FAULT_CONFIGURATION) != 0u);
  assert((output.latched_faults &
          IMU_FAULT_CONFIGURATION) != 0u);
  assert((output.latched_faults &
          IMU_FAULT_SELF_TEST) == 0u);
  assert((output.validity &
          (IMU_PIPELINE_VALID_RAW |
           IMU_PIPELINE_VALID_INCREMENTS |
           IMU_PIPELINE_VALID_ATTITUDE |
           IMU_PIPELINE_VALID_TIME_SYNC |
           IMU_PIPELINE_VALID_TEMPERATURE)) == 0u);
  assert(coordinator.invariant_failure_count == 0u);

  input = stationary_input(2u, 3000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(output.health_state != IMU_HEALTH_FAILED);
  assert((output.active_faults &
          IMU_FAULT_CONFIGURATION) == 0u);
  assert((output.latched_faults &
          IMU_FAULT_CONFIGURATION) != 0u);
  assert(coordinator.invariant_failure_count == 0u);

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  pipeline.health.state = IMU_HEALTH_RUNNING;
  input = stationary_input(1u, 2000u, 0u);
  input.flags |= IMU_PIPELINE_INPUT_RECOVERY_EXHAUSTED;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(output.health_state == IMU_HEALTH_FAILED);
  assert((output.latched_faults &
          IMU_FAULT_RECOVERY_TIMEOUT) != 0u);
  assert((output.latched_faults &
          IMU_FAULT_CONFIGURATION) == 0u);
  assert(output.validity == 0u);
  assert(coordinator.invariant_failure_count == 0u);
}

static void test_argument_and_initialization_guards(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_t uninitialized_pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_coordinator_t uninitialized_coordinator;
  imu_pipeline_calibration_meaning_t meaning = default_meaning();
  imu_pipeline_input_t input = stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;

  memset(&uninitialized_pipeline, 0, sizeof(uninitialized_pipeline));
  memset(&uninitialized_coordinator, 0, sizeof(uninitialized_coordinator));
  assert(!imu_pipeline_coordinator_init(NULL, &pipeline, &meaning, 1u));
  assert(!imu_pipeline_coordinator_init(
      &coordinator, NULL, &meaning, 1u));
  assert(!imu_pipeline_coordinator_init(
      &coordinator, &uninitialized_pipeline, &meaning, 1u));

  init_pipeline(&pipeline, 1000u);
  pipeline.output_ready = true;
  assert(!imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  pipeline.output_ready = false;
  pipeline.calibration_boundary_pending = true;
  assert(!imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  pipeline.calibration_boundary_pending = false;
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));

  assert(imu_pipeline_coordinator_process(
             NULL, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  assert(imu_pipeline_coordinator_process(
             &uninitialized_coordinator,
             &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  coordinator.pipeline = NULL;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  coordinator.pipeline = &pipeline;
  assert(imu_pipeline_coordinator_process(
             &coordinator, NULL, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, NULL, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, NULL) ==
         IMU_PIPELINE_COORDINATOR_INVALID);

  coordinator.input_count = UINT32_MAX;
  coordinator.pipeline_push_count = UINT32_MAX;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(coordinator.input_count == UINT32_MAX);
  assert(coordinator.pipeline_push_count == UINT32_MAX);
}

static void test_preexisting_output_is_rejected_without_consumption(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning = default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning = old_meaning;
  imu_pipeline_input_t input = stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &old_meaning, 1u));
  pipeline.output_ready = true;
  new_meaning.gyro_valid = false;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_NO_CHANGE);
  assert(!coordinator.last_calibration_committed);
  assert(coordinator.calibration_generation == 1u);
  assert(coordinator.transition_attempt_count == 0u);
  assert(coordinator.transition_rejection_count == 0u);
  assert(coordinator.fault_event_count == 0u);
  assert(coordinator.invariant_failure_count == 1u);
  assert(coordinator.pipeline_push_count == 0u);
  assert(coordinator.pipeline_take_count == 0u);

  pipeline.output_ready = false;
  pipeline.initialized = false;
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR);
  assert(coordinator.invariant_failure_count == 2u);
}

static void test_staged_matches_synchronous_and_commits_once(void)
{
  imu_pipeline_t synchronous_pipeline;
  imu_pipeline_t staged_pipeline;
  imu_pipeline_coordinator_t synchronous_coordinator;
  imu_pipeline_coordinator_t staged_coordinator;
  imu_pipeline_calibration_meaning_t meaning =
      default_meaning();
  imu_pipeline_input_t input;
  imu_pipeline_output_t synchronous_output;
  imu_pipeline_output_t staged_output;
  imu_pipeline_coordinator_result_t synchronous_result;
  imu_pipeline_coordinator_result_t staged_result;

  init_pipeline(&synchronous_pipeline, 1000u);
  init_pipeline(&staged_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &synchronous_coordinator, &synchronous_pipeline,
      &meaning, 1u));
  assert(imu_pipeline_coordinator_init(
      &staged_coordinator, &staged_pipeline,
      &meaning, 1u));

  for (uint32_t sequence = 0u; sequence < 8u;
       ++sequence) {
    input = stationary_input(
        sequence, 1000u + sequence * 1000u, 0u);
    input.calibration_generation = UINT32_C(0xa5a5a5a5);
    synchronous_result =
        imu_pipeline_coordinator_process(
            &synchronous_coordinator, &meaning,
            &input, &synchronous_output);
    staged_result = staged_process(
        &staged_coordinator, &meaning,
        &input, &staged_output, true);
    assert(staged_result == synchronous_result);
    assert(staged_pipeline.state_generation ==
           synchronous_pipeline.state_generation);
    assert_same_pipeline_state(&staged_pipeline,
                               &synchronous_pipeline);
    assert_same_coordinator(&staged_coordinator,
                            &synchronous_coordinator);
    if (imu_pipeline_coordinator_result_has_output(
            staged_result)) {
      assert_same_output(&staged_output,
                         &synchronous_output);
    }
  }
}

static void test_staged_calibration_transition_is_private(void)
{
  imu_pipeline_t synchronous_pipeline;
  imu_pipeline_t staged_pipeline;
  imu_pipeline_coordinator_t synchronous_coordinator;
  imu_pipeline_coordinator_t staged_coordinator;
  imu_pipeline_calibration_meaning_t old_meaning =
      default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning =
      old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t synchronous_output;
  imu_pipeline_output_t staged_output;
  imu_pipeline_coordinator_result_t synchronous_result;
  imu_pipeline_coordinator_result_t staged_result;

  init_pipeline(&synchronous_pipeline, 1000u);
  init_pipeline(&staged_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &synchronous_coordinator, &synchronous_pipeline,
      &old_meaning, 7u));
  assert(imu_pipeline_coordinator_init(
      &staged_coordinator, &staged_pipeline,
      &old_meaning, 7u));

  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &synchronous_coordinator, &old_meaning,
             &input, &synchronous_output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(staged_process(
             &staged_coordinator, &old_meaning,
             &input, &staged_output, true) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);

  new_meaning.gyro_bias_body_rad_s[1] = 0.0125f;
  input = stationary_input(1u, 2000u, 0u);
  input.gyro_flu_rad_s.y -=
      new_meaning.gyro_bias_body_rad_s[1];
  synchronous_result =
      imu_pipeline_coordinator_process(
          &synchronous_coordinator, &new_meaning,
          &input, &synchronous_output);
  staged_result = staged_process(
      &staged_coordinator, &new_meaning,
      &input, &staged_output, true);
  assert(staged_result == synchronous_result);
  assert(staged_result ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert_same_pipeline_state(&staged_pipeline,
                             &synchronous_pipeline);
  assert(staged_pipeline.state_generation + UINT64_C(1) ==
         synchronous_pipeline.state_generation);
  assert_same_coordinator(&staged_coordinator,
                          &synchronous_coordinator);
  assert_same_output(&staged_output,
                     &synchronous_output);
}

static void test_stale_staged_commit_changes_nothing(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_t pipeline_after_external_event;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_coordinator_t coordinator_before;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t meaning =
      default_meaning();
  imu_pipeline_input_t input =
      stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;
  imu_pipeline_fault_event_t event;
  imu_pipeline_transaction_step_result_t step_result;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  assert(imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &meaning, &input));
  do {
    step_result =
        imu_pipeline_coordinator_transaction_step(
            &transaction);
    assert(step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
  } while (step_result !=
           IMU_PIPELINE_TRANSACTION_STEP_READY);

  memset(&event, 0, sizeof(event));
  event.mcu_time_us = 1500u;
  event.faults = IMU_FAULT_COMMUNICATION;
  assert(imu_pipeline_report_fault_event(&pipeline, &event));
  pipeline_after_external_event = pipeline;
  coordinator_before = coordinator;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR);
  assert(memcmp(&pipeline, &pipeline_after_external_event,
                sizeof(pipeline)) == 0);
  assert_same_coordinator(&coordinator,
                          &coordinator_before);
  imu_pipeline_coordinator_transaction_cancel(
      &transaction);
}

static void test_staged_transaction_dirty_storage_reuse(void)
{
  imu_pipeline_t synchronous_pipeline;
  imu_pipeline_t staged_pipeline;
  imu_pipeline_coordinator_t synchronous_coordinator;
  imu_pipeline_coordinator_t staged_coordinator;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t old_meaning =
      default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning =
      old_meaning;

  init_pipeline(&synchronous_pipeline, 1000u);
  init_pipeline(&staged_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &synchronous_coordinator, &synchronous_pipeline,
      &old_meaning, 11u));
  assert(imu_pipeline_coordinator_init(
      &staged_coordinator, &staged_pipeline,
      &old_meaning, 11u));

  /*
   * The transaction API accepts caller-owned storage without requiring a
   * whole-object clear.  Reuse it across commits and a mid-flight cancel while
   * comparing every committed result with the synchronous implementation.
   */
  memset(&transaction, 0xa5, sizeof(transaction));
  new_meaning.gyro_bias_body_rad_s[0] = 0.0125f;
  for (uint32_t sequence = 0u; sequence < 9u; ++sequence) {
    const imu_pipeline_calibration_meaning_t *meaning =
        sequence < 4u ? &old_meaning : &new_meaning;
    imu_pipeline_input_t input = stationary_input(
        sequence, 1000u + sequence * 1000u, 0u);
    imu_pipeline_output_t synchronous_output;
    imu_pipeline_output_t staged_output;
    imu_pipeline_coordinator_result_t synchronous_result;
    imu_pipeline_coordinator_result_t staged_result;

    if (sequence >= 4u) {
      input.gyro_flu_rad_s.x -=
          new_meaning.gyro_bias_body_rad_s[0];
    }

    if (sequence == 2u) {
      imu_pipeline_t pipeline_before = staged_pipeline;
      imu_pipeline_coordinator_t coordinator_before =
          staged_coordinator;
      imu_pipeline_input_t discarded = input;

      discarded.gyro_flu_rad_s =
          imu_vec3f(-8.0f, 6.0f, 4.0f);
      assert(imu_pipeline_coordinator_transaction_begin(
          &transaction, &staged_coordinator,
          meaning, &discarded));
      assert(imu_pipeline_coordinator_transaction_step(
                 &transaction) ==
             IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
      assert(imu_pipeline_coordinator_transaction_step(
                 &transaction) ==
             IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
      imu_pipeline_coordinator_transaction_cancel(
          &transaction);
      assert(imu_pipeline_coordinator_transaction_phase(
                 &transaction) ==
             IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
      assert(memcmp(&staged_pipeline, &pipeline_before,
                    sizeof(staged_pipeline)) == 0);
      assert_same_coordinator(&staged_coordinator,
                              &coordinator_before);
    }

    if (sequence == 7u) {
      memset(&transaction, 0x5a, sizeof(transaction));
    }

    synchronous_result = imu_pipeline_coordinator_process(
        &synchronous_coordinator, meaning, &input,
        &synchronous_output);
    staged_result = staged_process_reusing_storage(
        &transaction, &staged_coordinator, meaning, &input,
        &staged_output);
    assert(staged_result == synchronous_result);
    assert_same_pipeline_state(&staged_pipeline,
                               &synchronous_pipeline);
    assert_same_coordinator(&staged_coordinator,
                            &synchronous_coordinator);
    if (imu_pipeline_coordinator_result_has_output(
            staged_result)) {
      assert_same_output(&staged_output,
                         &synchronous_output);
    }
  }
}

static void test_staged_rejection_result_is_not_reused(void)
{
  imu_pipeline_t synchronous_pipeline;
  imu_pipeline_t staged_pipeline;
  imu_pipeline_coordinator_t synchronous_coordinator;
  imu_pipeline_coordinator_t staged_coordinator;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t old_meaning =
      default_meaning();
  imu_pipeline_calibration_meaning_t rejected_meaning =
      old_meaning;
  imu_pipeline_input_t input;
  imu_pipeline_output_t synchronous_output;
  imu_pipeline_output_t staged_output;
  imu_pipeline_coordinator_result_t synchronous_result;
  imu_pipeline_coordinator_result_t staged_result;

  init_pipeline(&synchronous_pipeline, 1000u);
  init_pipeline(&staged_pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &synchronous_coordinator, &synchronous_pipeline,
      &old_meaning, UINT32_MAX));
  assert(imu_pipeline_coordinator_init(
      &staged_coordinator, &staged_pipeline,
      &old_meaning, UINT32_MAX));
  memset(&transaction, 0x3c, sizeof(transaction));

  input = stationary_input(0u, 1000u, 0u);
  synchronous_result = imu_pipeline_coordinator_process(
      &synchronous_coordinator, &old_meaning, &input,
      &synchronous_output);
  staged_result = staged_process_reusing_storage(
      &transaction, &staged_coordinator, &old_meaning,
      &input, &staged_output);
  assert(staged_result == synchronous_result);

  rejected_meaning.accel_bias_g[1] = 0.025f;
  input = stationary_input(1u, 2000u, 0u);
  synchronous_result = imu_pipeline_coordinator_process(
      &synchronous_coordinator, &rejected_meaning, &input,
      &synchronous_output);
  staged_result = staged_process_reusing_storage(
      &transaction, &staged_coordinator, &rejected_meaning,
      &input, &staged_output);
  assert(staged_result == synchronous_result);
  assert(staged_result ==
         IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT);
  assert_same_output(&staged_output, &synchronous_output);

  /*
   * Reuse immediately after the rejection.  A retained prepared_result must
   * not turn this ordinary old-meaning sample into another rejection.
   */
  input = stationary_input(2u, 3000u, 0u);
  synchronous_result = imu_pipeline_coordinator_process(
      &synchronous_coordinator, &old_meaning, &input,
      &synchronous_output);
  staged_result = staged_process_reusing_storage(
      &transaction, &staged_coordinator, &old_meaning,
      &input, &staged_output);
  assert(staged_result == synchronous_result);
  assert(staged_result == IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert_same_output(&staged_output, &synchronous_output);
  assert_same_pipeline_state(&staged_pipeline,
                             &synchronous_pipeline);
  assert_same_coordinator(&staged_coordinator,
                          &synchronous_coordinator);
}

static void test_staged_public_api_guards_and_phases(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_t pipeline_before;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_coordinator_t coordinator_before;
  imu_pipeline_coordinator_t invalid_coordinator;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t meaning =
      default_meaning();
  imu_pipeline_input_t input =
      stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;
  imu_pipeline_coordinator_result_t result;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));
  memset(&transaction, 0, sizeof(transaction));

  assert(imu_pipeline_coordinator_transaction_step(NULL) ==
         IMU_PIPELINE_TRANSACTION_STEP_INVALID);
  assert(imu_pipeline_coordinator_transaction_step(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_STEP_INVALID);
  assert(imu_pipeline_coordinator_transaction_phase(NULL) ==
         IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
  assert(imu_pipeline_coordinator_transaction_phase(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
  assert(
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          NULL) == NULL);
  assert(
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          &transaction) == NULL);
  imu_pipeline_coordinator_transaction_cancel(NULL);

  assert(!imu_pipeline_coordinator_transaction_begin(
      NULL, &coordinator, &meaning, &input));
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, NULL, &meaning, &input));

  invalid_coordinator = coordinator;
  invalid_coordinator.initialized = false;
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &invalid_coordinator, &meaning, &input));
  invalid_coordinator = coordinator;
  invalid_coordinator.pipeline = NULL;
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &invalid_coordinator, &meaning, &input));
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, NULL, &input));
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &meaning, NULL));

  pipeline.initialized = false;
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &meaning, &input));
  pipeline.initialized = true;
  pipeline.output_ready = true;
  assert(!imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &meaning, &input));
  pipeline.output_ready = false;

  assert(imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &meaning, &input));
  assert(imu_pipeline_coordinator_transaction_phase(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_PHASE_INGEST);
  assert(
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          &transaction) == NULL);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);

  step_transaction_until_ready(&transaction);
  assert(imu_pipeline_coordinator_transaction_phase(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY);
  assert(
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          &transaction) ==
      &transaction.pipeline_transaction.private_candidate);
  assert(imu_pipeline_coordinator_transaction_commit(
             NULL, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);

  transaction.active = false;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  transaction.active = true;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, NULL, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);

  invalid_coordinator = coordinator;
  invalid_coordinator.initialized = false;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &invalid_coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  invalid_coordinator = coordinator;
  invalid_coordinator.pipeline = NULL;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &invalid_coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_INVALID);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, NULL) ==
         IMU_PIPELINE_COORDINATOR_INVALID);

  /*
   * A rejection result is only valid when the inner transaction actually
   * prepared an output.  Corrupting this cross-object invariant must fail
   * without exposing either candidate.
   */
  coordinator_before = coordinator;
  pipeline_before = pipeline;
  transaction.prepared_result =
      IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT;
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR);
  assert(memcmp(&pipeline, &pipeline_before,
                sizeof(pipeline)) == 0);
  assert_same_coordinator(&coordinator,
                          &coordinator_before);

  transaction.prepared_result =
      IMU_PIPELINE_COORDINATOR_NO_OUTPUT;
  result = imu_pipeline_coordinator_transaction_commit(
      &transaction, &coordinator, &output);
  assert(result == IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(imu_pipeline_coordinator_transaction_phase(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
  assert(
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          &transaction) == NULL);
}

static void test_staged_initial_adoption_and_transition_rejection(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t old_meaning =
      default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning =
      old_meaning;
  imu_pipeline_input_t input =
      stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, NULL, 9u));
  assert(imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &old_meaning, &input));
  assert(transaction.coordinator_candidate
             .have_calibration_meaning);
  assert(memcmp(&transaction.coordinator_candidate
                     .calibration_meaning,
                &old_meaning, sizeof(old_meaning)) == 0);
  step_transaction_until_ready(&transaction);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(coordinator.have_calibration_meaning);

  /*
   * A pre-existing boundary means that accepting another calibration domain
   * would mix provenance.  The staged path must publish the same fail-closed
   * rejection as the synchronous coordinator and leave generation unchanged.
   */
  pipeline.calibration_boundary_pending = true;
  new_meaning.accel_scale[0] = 1.01f;
  input = stationary_input(1u, 2000u, 0u);
  assert(imu_pipeline_coordinator_transaction_begin(
      &transaction, &coordinator, &new_meaning, &input));
  assert(transaction.prepared_result ==
         IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT);
  assert(transaction.coordinator_candidate.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
  assert(transaction.coordinator_candidate
             .calibration_generation == 9u);
  assert(imu_pipeline_coordinator_transaction_step(
             &transaction) ==
         IMU_PIPELINE_TRANSACTION_STEP_READY);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT);
  assert(output.calibration_generation == 9u);
  assert((output.latched_faults &
          (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL)) ==
         (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL));
  assert(coordinator.calibration_generation == 9u);
  assert(coordinator.transition_rejection_count == 1u);
  assert(!pipeline.calibration_boundary_pending);
}

static void test_staged_cached_candidate_lifecycle(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_coordinator_transaction_t transaction;
  imu_pipeline_calibration_meaning_t meaning =
      default_meaning();
  imu_pipeline_input_t input;
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &meaning, 1u));

  memset(&transaction, 0xA5, sizeof(transaction));
  imu_pipeline_coordinator_transaction_init(NULL);
  imu_pipeline_coordinator_transaction_init(&transaction);
  assert(!transaction.active);
  assert(transaction.coordinator_candidate.pipeline == NULL);
  assert(transaction.pipeline_transaction.private_cache_magic != 0u);
  assert(!transaction.pipeline_transaction.private_cache_valid);

  input = stationary_input(0u, 1000u, 0u);
  assert(imu_pipeline_coordinator_transaction_begin_cached(
      &transaction, &coordinator, &meaning, &input));
  assert(transaction.pipeline_transaction.private_cache_miss_count == 1u);
  assert(transaction.pipeline_transaction.private_cache_hit_count == 0u);
  step_transaction_until_ready(&transaction);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);
  assert(transaction.pipeline_transaction.private_cache_valid);

  input = stationary_input(1u, 2000u, 0u);
  assert(imu_pipeline_coordinator_transaction_begin_cached(
      &transaction, &coordinator, &meaning, &input));
  assert(transaction.pipeline_transaction.private_cache_miss_count == 1u);
  assert(transaction.pipeline_transaction.private_cache_hit_count == 1u);
  assert(transaction.coordinator_candidate.pipeline == NULL);
  step_transaction_until_ready(&transaction);
  assert(imu_pipeline_coordinator_transaction_pipeline_candidate(
             &transaction) ==
         &transaction.pipeline_transaction.private_candidate);
  assert(transaction.pipeline_transaction.private_work
             .private_settings_unchanged);
  assert(imu_pipeline_coordinator_transaction_commit(
             &transaction, &coordinator, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(output.sequence == 0u);
  assert(output.calibration_generation == 1u);
  assert(coordinator.input_count == 2u);
  assert(coordinator.pipeline_push_count == 2u);
  assert(coordinator.pipeline_take_count == 1u);
}

static void test_calibration_vectors_compare_stored_bits(void)
{
  /* A change of zero sign counts, identical NaN payloads do not. Exercise
   * each lane and both synchronous and transactional coordinators. */
  for (unsigned int mode = 0u; mode < 2u; ++mode) {
    for (unsigned int axis = 0u; axis < 3u; ++axis) {
      imu_pipeline_t pipeline;
      imu_pipeline_coordinator_t coordinator;
      imu_pipeline_calibration_meaning_t meaning = default_meaning();
      imu_pipeline_input_t input;
      imu_pipeline_output_t output;

      init_pipeline(&pipeline, 1000u);
      meaning.accel_scale[axis] = NAN;
      assert(imu_pipeline_coordinator_init(&coordinator, &pipeline, &meaning, 1u));
      for (unsigned int step = 0u; step < 3u; ++step) {
        input = stationary_input(step, (step + 1u) * 1000u, 0u);
        if (step == 1u) {
          meaning.gyro_bias_body_rad_s[axis] = -0.0f;
          meaning.accel_bias_g[axis] = -0.0f;
        } else if (step == 2u) {
          meaning.accel_scale[axis] = 1.0f;
        }
        imu_pipeline_coordinator_result_t result = mode == 0u ?
            imu_pipeline_coordinator_process(&coordinator, &meaning, &input, &output) :
            staged_process(&coordinator, &meaning, &input, &output, true);
        assert(result == (step == 0u ? IMU_PIPELINE_COORDINATOR_NO_OUTPUT :
                                      IMU_PIPELINE_COORDINATOR_OUTPUT));
        assert(coordinator.last_gyro_meaning_changed == (step == 1u));
        assert(coordinator.last_accel_meaning_changed == (step != 0u));
        assert(coordinator.calibration_generation == step + 1u);
      }
    }
  }
}

static void test_validity_bits_are_calibration_meaning(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t old_meaning =
      default_meaning();
  imu_pipeline_calibration_meaning_t new_meaning =
      old_meaning;
  imu_pipeline_input_t input =
      stationary_input(0u, 1000u, 0u);
  imu_pipeline_output_t output;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(
      &coordinator, &pipeline, &old_meaning, 1u));
  assert(imu_pipeline_coordinator_process(
             &coordinator, &old_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);

  new_meaning.gyro_valid = false;
  new_meaning.accel_valid = false;
  input = stationary_input(1u, 2000u, 0u);
  assert(imu_pipeline_coordinator_process(
             &coordinator, &new_meaning, &input, &output) ==
         IMU_PIPELINE_COORDINATOR_OUTPUT);
  assert(coordinator.last_gyro_meaning_changed);
  assert(coordinator.last_accel_meaning_changed);
  assert(coordinator.last_transition ==
         IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
  assert(coordinator.calibration_generation == 2u);
  assert(output.calibration_generation == 2u);
}

static void test_application_sample_drop_requires_explicit_fifo_boundary(void)
{
  imu_pipeline_t pipeline;
  imu_pipeline_coordinator_t coordinator;
  imu_pipeline_calibration_meaning_t meaning = default_meaning();
  imu_pipeline_output_t output;
  imu_pipeline_fault_event_t event = {
      .mcu_time_us = 3500u,
      .reset_generation = 0u,
      .faults = IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP
  };
  imu_pipeline_input_t input;

  init_pipeline(&pipeline, 1000u);
  assert(imu_pipeline_coordinator_init(&coordinator, &pipeline, &meaning, 1u));
  for (uint32_t sequence = 0u; sequence < 2u; sequence++) {
    input = stationary_input(sequence, (sequence + 1u) * 1000u, 0u);
    (void)staged_process(&coordinator, &meaning, &input, &output, false);
  }
  /* The application discarded sample/batch 2 after a freshness deadline. */
  assert(imu_pipeline_report_fault_event(&pipeline, &event));
  assert(imu_pipeline_take_output(&pipeline, &output));
  assert((output.latched_faults & IMU_FAULT_FIFO_GAP) != 0u);

  /* Reproduce FW58: a clean driver counter cannot disclose the app's loss. */
  input = stationary_input(3u, 4000u, 0u);
  (void)staged_process(&coordinator, &meaning, &input, &output, false);
  assert(pipeline.fifo_batch.state == IMU_FIFO_BATCH_STATE_FAULTED);
  input = stationary_input(4u, 5000u, 0u);
  assert(staged_process(&coordinator, &meaning, &input, &output, false) ==
         IMU_PIPELINE_COORDINATOR_NO_OUTPUT);

  /* The service carries its known loss to a validated, fresh batch start. */
  input = stationary_input(5u, 6000u, 0u);
  assert(imu_service_fifo_gap_action(true, 0u, 1u) ==
         IMU_SERVICE_FIFO_RESYNC_AT_START);
  input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
  assert(imu_pipeline_coordinator_result_has_output(
      staged_process(&coordinator, &meaning, &input, &output, false)));
  assert(imu_fifo_batch_result_is_accepted(pipeline.last_fifo_result));
  assert(pipeline.fifo_batch.resync_count == 1u);
  assert((output.active_faults & IMU_FAULT_FIFO_GAP) != 0u);
  assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
  const uint32_t boundary_sequence = output.sequence;
  for (uint32_t sequence = 6u; sequence < 12u; sequence++) {
    input = stationary_input(sequence, (sequence + 1u) * 1000u, 0u);
    (void)staged_process(&coordinator, &meaning, &input, &output, false);
  }
  assert(output.sequence > boundary_sequence);
  assert(pipeline.fifo_batch.resync_count == 1u);
  assert((output.latched_faults & IMU_FAULT_FIFO_GAP) != 0u);

  /* Resynchronizing transport is not permission to revive terminal health. */
  pipeline.health.state = IMU_HEALTH_FAILED;
  input = stationary_input(12u, 13000u, 0u);
  input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
  assert(imu_pipeline_coordinator_result_has_output(
      staged_process(&coordinator, &meaning, &input, &output, false)));
  assert(pipeline.health.state == IMU_HEALTH_FAILED);
  assert(output.validity == 0u);
  assert(output.reset_generation == 0u);
}

static void test_fifo_gap_policy_preserves_strict_metadata_and_batch_boundaries(void)
{
  assert(imu_service_fifo_gap_action(false, 1u, 3u) == IMU_SERVICE_FIFO_PROCESS);
  assert(imu_service_fifo_gap_action(true, 1u, 3u) == IMU_SERVICE_FIFO_DISCARD_REMAINDER);
  assert(imu_service_fifo_gap_action(true, 2u, 3u) == IMU_SERVICE_FIFO_DISCARD_REMAINDER);
  assert(imu_service_fifo_gap_action(true, 0u, 3u) == IMU_SERVICE_FIFO_RESYNC_AT_START);
  assert(imu_service_fifo_gap_action(true, 0u, 0u) == IMU_SERVICE_FIFO_PROCESS);
  assert(imu_service_fifo_gap_action(true, 3u, 3u) == IMU_SERVICE_FIFO_PROCESS);
  assert(imu_service_fifo_gap_action(true, 0u, 33u) == IMU_SERVICE_FIFO_PROCESS);
}

int main(void)
{
  test_application_sample_drop_requires_explicit_fifo_boundary();
  test_fifo_gap_policy_preserves_strict_metadata_and_batch_boundaries();
  test_initial_adoption_and_no_change();
  test_clean_gyro_rebase_matches_direct_pipeline();
  test_partial_gyro_change_resets_and_matches_direct();
  test_accel_change_resets_and_matches_direct();
  test_rejected_transition_never_commits();
  test_accepted_transition_failure_coalescing();
  test_runtime_configuration_fault_is_not_a_coordinator_error();
  test_argument_and_initialization_guards();
  test_preexisting_output_is_rejected_without_consumption();
  test_staged_matches_synchronous_and_commits_once();
  test_staged_calibration_transition_is_private();
  test_stale_staged_commit_changes_nothing();
  test_staged_transaction_dirty_storage_reuse();
  test_staged_rejection_result_is_not_reused();
  test_staged_public_api_guards_and_phases();
  test_staged_initial_adoption_and_transition_rejection();
  test_staged_cached_candidate_lifecycle();
  test_calibration_vectors_compare_stored_bits();
  test_validity_bits_are_calibration_meaning();
  puts("imu pipeline coordinator tests passed");
  return 0;
}
