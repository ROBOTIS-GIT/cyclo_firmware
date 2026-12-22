/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_SAMPLE_EVIDENCE_H
#define ICM_SAMPLE_EVIDENCE_H

#include "icm42670p.h"
#include "imu_calibration_admission.h"
#include "imu_pipeline.h"

/* Edges are relative to the last consumed sample, never to the last poll.
 * This state belongs to one device and stays unchanged while a job runs. */
typedef struct {
  uint32_t bad_transfer_count;
  uint32_t config_error_count;
  uint32_t fifo_overflow_count;
  uint32_t fifo_reset_count;
  uint32_t fifo_invalid_timestamp_count;
  uint32_t fifo_skipped_sample_count;
  bool have_sample;
} icm_sample_history_t;

void icm_sample_history_init(icm_sample_history_t *history,
                             const icm42670p_t *device);
void icm_sample_history_commit(icm_sample_history_t *history,
                               const icm42670p_sample_t *sample);

/* The queued path only uses data captured with this sample. A stale
 * publication has no sample and instead uses current driver evidence. */
imu_pipeline_input_flags_t icm_sample_input_flags(
    const icm_sample_history_t *history, const icm42670p_sample_t *sample,
    imu_calibration_reject_flags_t rejected, bool gap_pending);
imu_faults_t icm_stale_faults(
    const icm_sample_history_t *history, const icm42670p_t *device,
    const icm42670p_self_test_status_t *self_test);

#endif
