/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Application-level calibration transaction coordinator for the production
 * IMU pipeline.
 */

#ifndef IMU_PIPELINE_COORDINATOR_H
#define IMU_PIPELINE_COORDINATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_pipeline.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  bool gyro_valid;
  bool accel_valid;
  float gyro_bias_body_rad_s[3];
  float accel_bias_g[3];
  float accel_scale[3];
} imu_pipeline_calibration_meaning_t;

typedef enum {
  IMU_PIPELINE_COORDINATOR_INVALID = 0,
  IMU_PIPELINE_COORDINATOR_NO_OUTPUT,
  IMU_PIPELINE_COORDINATOR_OUTPUT,
  IMU_PIPELINE_COORDINATOR_TRANSITION_REJECTED_OUTPUT,
  IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR,
} imu_pipeline_coordinator_result_t;

typedef struct {
  imu_pipeline_t *pipeline;
  imu_pipeline_calibration_meaning_t calibration_meaning;
  uint32_t calibration_generation;
  uint32_t input_count;
  uint32_t pipeline_push_count;
  uint32_t pipeline_take_count;
  uint32_t output_count;
  uint32_t transition_attempt_count;
  uint32_t transition_commit_count;
  uint32_t transition_rejection_count;
  uint32_t fault_event_count;
  uint32_t invariant_failure_count;
  uint32_t last_input_sequence;
  uint32_t last_input_reset_generation;
  uint32_t last_input_irq_timestamp_us;
  imu_pipeline_input_flags_t last_input_flags;
  uint32_t last_output_sequence;
  uint32_t last_output_calibration_generation;
  imu_pipeline_calibration_transition_t last_transition;
  bool have_calibration_meaning;
  bool last_gyro_meaning_changed;
  bool last_accel_meaning_changed;
  bool last_calibration_committed;
  bool initialized;
} imu_pipeline_coordinator_t;

/*
 * Caller-owned fixed-allocation transaction for one coordinator input.
 *
 * Both the pipeline and coordinator candidates remain private until commit.
 * This is important when a sample completes a calibration: the calibration
 * generation, transition counters, estimator reset/rebase, and output must
 * become visible as one foreground commit, never across scheduler slices.
 */
typedef struct {
  imu_pipeline_transaction_t pipeline_transaction;
  imu_pipeline_coordinator_t coordinator_candidate;
  imu_pipeline_coordinator_result_t prepared_result;
  bool active;
} imu_pipeline_coordinator_transaction_t;

/*
 * Bind a freshly initialized production pipeline to its application-level
 * calibration provenance. The initial meaning may be NULL; in that case the
 * first processed sample adopts its meaning without declaring a transition.
 */
bool imu_pipeline_coordinator_init(
    imu_pipeline_coordinator_t *coordinator,
    imu_pipeline_t *pipeline,
    const imu_pipeline_calibration_meaning_t *initial_meaning,
    uint32_t initial_calibration_generation);

/*
 * Process one decoded physical sample. The coordinator owns the generation
 * field in the copied pipeline input and performs, in order:
 *
 *   transition declaration -> meaning/generation commit -> one push
 *   -> at most one take.
 *
 * A rejected calibration transition is fail-closed: the sample is not pushed,
 * the old meaning/generation remain active, and one explicit fault output is
 * taken when the pipeline accepts the fault event.
 */
imu_pipeline_coordinator_result_t imu_pipeline_coordinator_process(
    imu_pipeline_coordinator_t *coordinator,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input,
    imu_pipeline_output_t *output);

/*
 * Begin prepares calibration provenance and any calibration transition on a
 * private pipeline candidate. Each step advances at most one bounded pipeline
 * phase. Commit atomically installs the pipeline/coordinator candidates and
 * consumes at most one pipeline output into output.
 */
bool imu_pipeline_coordinator_transaction_begin(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_coordinator_t *committed,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input);
void imu_pipeline_coordinator_transaction_init(
    imu_pipeline_coordinator_transaction_t *transaction);
bool imu_pipeline_coordinator_transaction_begin_cached(
    imu_pipeline_coordinator_transaction_t *transaction,
    const imu_pipeline_coordinator_t *committed,
    const imu_pipeline_calibration_meaning_t *current_meaning,
    const imu_pipeline_input_t *input);
imu_pipeline_transaction_step_result_t
imu_pipeline_coordinator_transaction_step(
    imu_pipeline_coordinator_transaction_t *transaction);
imu_pipeline_transaction_phase_t
imu_pipeline_coordinator_transaction_phase(
    const imu_pipeline_coordinator_transaction_t *transaction);
/*
 * Read-only prepared pipeline candidate for same-sample auxiliary evidence.
 * Available only after all bounded phases complete and before commit. The
 * pointer becomes invalid when the transaction commits or is cancelled.
 */
const imu_pipeline_t *
imu_pipeline_coordinator_transaction_pipeline_candidate(
    const imu_pipeline_coordinator_transaction_t *transaction);
imu_pipeline_coordinator_result_t
imu_pipeline_coordinator_transaction_commit(
    imu_pipeline_coordinator_transaction_t *transaction,
    imu_pipeline_coordinator_t *committed,
    imu_pipeline_output_t *output);
void imu_pipeline_coordinator_transaction_cancel(
    imu_pipeline_coordinator_transaction_t *transaction);

bool imu_pipeline_coordinator_result_has_output(
    imu_pipeline_coordinator_result_t result);

#ifdef __cplusplus
}
#endif

#endif
