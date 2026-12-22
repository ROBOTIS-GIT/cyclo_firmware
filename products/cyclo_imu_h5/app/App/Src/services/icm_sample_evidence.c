/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_evidence.h"
#include "imu_service_policy.h"

void icm_sample_history_init(icm_sample_history_t *history,
                             const icm42670p_t *device)
{
  history->bad_transfer_count = device->bad_transfer_count;
  history->config_error_count = device->config_error_count;
  history->fifo_overflow_count = device->fifo_overflow_count;
  history->fifo_reset_count = device->fifo_reset_count;
  history->fifo_invalid_timestamp_count = device->fifo_invalid_timestamp_count;
  history->fifo_skipped_sample_count = device->fifo_skipped_sample_count;
  history->have_sample = false;
}

void icm_sample_history_commit(icm_sample_history_t *history,
                               const icm42670p_sample_t *sample)
{
  history->bad_transfer_count = sample->bad_transfer_count;
  history->config_error_count = sample->config_error_count;
  history->fifo_overflow_count = sample->fifo_overflow_count;
  history->fifo_reset_count = sample->fifo_reset_count;
  history->fifo_invalid_timestamp_count = sample->fifo_invalid_timestamp_count;
  history->fifo_skipped_sample_count = sample->fifo_skipped_sample_count;
  history->have_sample = true;
}

static imu_pipeline_input_flags_t sample_health(
    const icm_sample_history_t *history, const icm42670p_sample_t *sample,
    imu_calibration_reject_flags_t rejected)
{
  const bool current_test =
      sample->self_test_reset_generation == sample->reset_generation;
  const imu_service_driver_fault_observation_t observation = {
    .accepted_sample_seen = history->have_sample,
    .identity_error = sample->chip != ICM42670P_CHIP_42688P,
    .self_test_failed = sample->driver_state == ICM42670P_STATE_SELF_TEST_FAILED ||
        (current_test && sample->self_test_complete && !sample->self_test_passed),
    .configuration_error = (rejected & IMU_CALIBRATION_REJECT_CONFIG) != 0u ||
        (sample->status & ICM42670P_STATUS_CFG_ERROR) != 0u ||
        sample->config_error_count != history->config_error_count,
    .driver_error = sample->driver_state == ICM42670P_STATE_ERROR ||
        sample->spi_recovery_failed,
    .recovery_attempt_count = sample->recovery_attempt_count,
    .maximum_recovery_attempts = ICM42688_MAX_RECOVERY_ATTEMPTS,
  };
  const imu_service_driver_fault_policy_t policy =
      imu_service_classify_driver_fault(&observation);
  imu_pipeline_input_flags_t flags = 0u;

  if (current_test) {
    if (sample->self_test_started) {
      flags |= IMU_PIPELINE_INPUT_SELF_TEST_STARTED;
    }
    if (sample->self_test_complete) {
      flags |= IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE;
    }
    if (sample->self_test_passed) {
      flags |= IMU_PIPELINE_INPUT_SELF_TEST_PASSED;
    }
  }
  if ((policy & IMU_SERVICE_DRIVER_FAULT_STARTUP_FATAL) != 0u) {
    flags |= IMU_PIPELINE_INPUT_CONFIG_ERROR;
  }
  if ((policy & (IMU_SERVICE_DRIVER_FAULT_STARTUP_CONFIGURATION |
                 IMU_SERVICE_DRIVER_FAULT_RUNTIME_CONFIGURATION)) != 0u) {
    flags |= IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR;
  }
  if ((policy & IMU_SERVICE_DRIVER_FAULT_RECOVERY_EXHAUSTED) != 0u) {
    flags |= IMU_PIPELINE_INPUT_RECOVERY_EXHAUSTED;
  }
  return flags;
}

imu_pipeline_input_flags_t icm_sample_input_flags(
    const icm_sample_history_t *history, const icm42670p_sample_t *sample,
    imu_calibration_reject_flags_t rejected, bool gap_pending)
{
  imu_pipeline_input_flags_t flags = sample_health(history, sample, rejected);
  if ((sample->status & ICM42670P_STATUS_ONLINE) != 0u) {
    flags |= IMU_PIPELINE_INPUT_ONLINE | IMU_PIPELINE_INPUT_TEMPERATURE_VALID;
  }
  if (sample->irq_timestamp_sensor_edge) {
    flags |= IMU_PIPELINE_INPUT_SENSOR_EDGE_ANCHOR;
  }
  if ((sample->clip_flags & ICM42670P_CLIP_GYRO_MASK) != 0u ||
      (rejected & IMU_CALIBRATION_REJECT_GYRO_CLIPPED) != 0u) {
    flags |= IMU_PIPELINE_INPUT_GYRO_CLIPPED;
  }
  if ((sample->clip_flags & ICM42670P_CLIP_ACCEL_MASK) != 0u ||
      (rejected & IMU_CALIBRATION_REJECT_ACCEL_CLIPPED) != 0u) {
    flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
  }
  if ((rejected & IMU_CALIBRATION_REJECT_TRANSFER) != 0u ||
      (sample->status & ICM42670P_STATUS_XFER_ERROR) != 0u ||
      sample->bad_transfer_count != history->bad_transfer_count) {
    flags |= IMU_PIPELINE_INPUT_TRANSFER_ERROR;
  }
  if ((rejected & IMU_CALIBRATION_REJECT_FIFO_OVERFLOW) != 0u ||
      sample->fifo_overflow_count != history->fifo_overflow_count) {
    flags |= IMU_PIPELINE_INPUT_FIFO_OVERFLOW;
  }
  /* A reset before the first accepted sample has no prior interval to lose. */
  if ((rejected & (IMU_CALIBRATION_REJECT_FIFO |
                   IMU_CALIBRATION_REJECT_FIFO_GAP)) != 0u ||
      (history->have_sample && sample->fifo_reset_count != history->fifo_reset_count) ||
      sample->fifo_skipped_sample_count != history->fifo_skipped_sample_count ||
      imu_service_fifo_gap_action(gap_pending, sample->fifo_batch_index,
                                  sample->fifo_batch_count) ==
          IMU_SERVICE_FIFO_RESYNC_AT_START) {
    flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
  }
  if ((rejected & IMU_CALIBRATION_REJECT_TIMESTAMP) != 0u ||
      sample->fifo_invalid_timestamp_count != history->fifo_invalid_timestamp_count ||
      (sample->fifo_timing_status & (ICM42670P_TIMING_STATUS_FALLBACK_PERIOD |
                                     ICM42670P_TIMING_STATUS_MCU_TIME_INVALID)) != 0u ||
      !sample->irq_timestamp_valid || !sample->dma_complete_timestamp_valid) {
    flags |= IMU_PIPELINE_INPUT_TIMESTAMP_ERROR;
  }
  return flags;
}

imu_faults_t icm_stale_faults(
    const icm_sample_history_t *history, const icm42670p_t *device,
    const icm42670p_self_test_status_t *self_test)
{
  /* Unknown identity is normal before discovery, unlike a queued sample. */
  const imu_service_driver_fault_observation_t observation = {
    .accepted_sample_seen = history->have_sample,
    .identity_error = (device->who_am_i != 0u && device->who_am_i != ICM42688P_WHOAMI) ||
        (device->chip != ICM42670P_CHIP_UNKNOWN && device->chip != ICM42670P_CHIP_42688P),
    .self_test_failed = device->state == ICM42670P_STATE_SELF_TEST_FAILED ||
        (self_test->reset_generation == device->reset_count &&
         self_test->complete && !self_test->passed),
    .configuration_error = (device->status & ICM42670P_STATUS_CFG_ERROR) != 0u ||
        device->config_error_count != history->config_error_count,
    .driver_error = device->state == ICM42670P_STATE_ERROR ||
        device->spi_recovery_failed,
    .recovery_attempt_count = device->recovery_attempt_count,
    .maximum_recovery_attempts = ICM42688_MAX_RECOVERY_ATTEMPTS,
  };
  imu_faults_t faults = IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
                        IMU_FAULT_TIMESTAMP | IMU_FAULT_DATA_INVALID;
  faults |= imu_service_driver_policy_faults(
      imu_service_classify_driver_fault(&observation));
  if (device->fifo_overflow_count != history->fifo_overflow_count) {
    faults |= IMU_FAULT_FIFO_OVERFLOW;
  }
  return faults;
}
