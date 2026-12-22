/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_evidence.h"

#include <assert.h>
#include <stdio.h>

static icm42670p_sample_t nominal(void)
{
  return (icm42670p_sample_t) {
    .chip = ICM42670P_CHIP_42688P,
    .irq_timestamp_valid = true,
    .dma_complete_timestamp_valid = true,
    .fifo_batch_count = 1u,
    .status = ICM42670P_STATUS_ONLINE,
  };
}

static const imu_pipeline_input_flags_t online =
    IMU_PIPELINE_INPUT_ONLINE | IMU_PIPELINE_INPUT_TEMPERATURE_VALID;

static void test_counter_edges(void)
{
  icm42670p_t device = { .bad_transfer_count = UINT32_MAX };
  icm_sample_history_t history;
  icm42670p_sample_t sample = nominal();
  icm_sample_history_init(&history, &device);
  sample.fifo_reset_count = 1u;

  /* No previous interval exists. A wrap is still a transfer error. */
  assert(icm_sample_input_flags(&history, &sample, 0u, false) ==
         (online | IMU_PIPELINE_INPUT_TRANSFER_ERROR));
  assert(!history.have_sample && history.bad_transfer_count == UINT32_MAX);
  icm_sample_history_commit(&history, &sample);
  assert(icm_sample_input_flags(&history, &sample, 0u, false) == online);

  ++sample.fifo_reset_count;
  ++sample.fifo_overflow_count;
  ++sample.fifo_invalid_timestamp_count;
  ++sample.config_error_count;
  /* A cancelled attempt leaves the same evidence for the next one. */
  for (int i = 0; i < 2; ++i) {
    assert(icm_sample_input_flags(&history, &sample, 0u, false) ==
           (online | IMU_PIPELINE_INPUT_FIFO_GAP | IMU_PIPELINE_INPUT_FIFO_OVERFLOW |
            IMU_PIPELINE_INPUT_TIMESTAMP_ERROR | IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR));
  }
  icm_sample_history_commit(&history, &sample);
  assert(icm_sample_input_flags(&history, &sample, 0u, false) == online);
  assert(icm_sample_input_flags(&history, &sample, 0u, true) ==
         (online | IMU_PIPELINE_INPUT_FIFO_GAP));
  sample.fifo_batch_count = 2u;
  sample.fifo_batch_index = 1u;
  assert(icm_sample_input_flags(&history, &sample, 0u, true) == online);
}

static void test_sample_and_stale_sources(void)
{
  icm42670p_t device = {0};
  icm_sample_history_t history;
  icm42670p_self_test_status_t test = {0};
  const imu_faults_t stale = IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
                             IMU_FAULT_TIMESTAMP | IMU_FAULT_DATA_INVALID;
  icm42670p_sample_t sample = nominal();
  icm_sample_history_init(&history, &device);
  assert(icm_stale_faults(&history, &device, &test) == stale);
  sample.chip = ICM42670P_CHIP_UNKNOWN;
  assert(icm_sample_input_flags(&history, &sample, 0u, false) ==
         (online | IMU_PIPELINE_INPUT_CONFIG_ERROR));

  sample = nominal();
  sample.self_test_complete = test.complete = true;
  sample.reset_generation = device.reset_count = 7u;
  sample.self_test_reset_generation = test.reset_generation = 6u;
  assert(icm_sample_input_flags(&history, &sample, 0u, false) == online);
  assert(icm_stale_faults(&history, &device, &test) == stale);

  test.reset_generation = 7u;
  device.config_error_count++;
  device.fifo_overflow_count++;
  device.spi_recovery_failed = true;
  device.recovery_attempt_count = ICM42688_MAX_RECOVERY_ATTEMPTS;
  assert(icm_stale_faults(&history, &device, &test) ==
         (stale | IMU_FAULT_CONFIGURATION | IMU_FAULT_FIFO_OVERFLOW |
          IMU_FAULT_SELF_TEST | IMU_FAULT_RECOVERY_TIMEOUT));
  assert(icm_sample_input_flags(&history, &sample, 0u, false) == online);
  sample.self_test_reset_generation = 7u;
  sample.clip_flags = ICM42670P_CLIP_GYRO_MASK;
  assert(icm_sample_input_flags(&history, &sample,
                                IMU_CALIBRATION_REJECT_ACCEL_CLIPPED, false) ==
         (online | IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE |
          IMU_PIPELINE_INPUT_CONFIG_ERROR | IMU_PIPELINE_INPUT_GYRO_CLIPPED |
          IMU_PIPELINE_INPUT_ACCEL_CLIPPED));
}

int main(void)
{
  test_counter_edges();
  test_sample_and_stale_sources();
  puts("ICM sample evidence tests passed");
  return 0;
}
