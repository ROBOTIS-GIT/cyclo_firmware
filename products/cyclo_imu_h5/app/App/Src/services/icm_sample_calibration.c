/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_sample_calibration.h"
#include "icm_dxl_ct.h"

void icm_sample_calibration_admit(icm_sample_calibration_t *cal,
                                  const icm42670p_sample_t *sample)
{
  const imu_calibration_integrity_observation_t observation = {
    .online = (sample->status & ICM42670P_STATUS_ONLINE) != 0u,
    .expected_chip = sample->chip == ICM42670P_CHIP_42688P,
    .transfer_error = (sample->status & ICM42670P_STATUS_XFER_ERROR) != 0u,
    .config_error = (sample->status & ICM42670P_STATUS_CFG_ERROR) != 0u,
    .fifo_error = (sample->status & ICM42670P_STATUS_FIFO_ERROR) != 0u,
    .timestamp_fallback = (sample->fifo_timing_status & ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) != 0u,
    .irq_timestamp_valid = sample->irq_timestamp_valid,
    .dma_complete_timestamp_valid = sample->dma_complete_timestamp_valid,
    .gyro_clipped = (sample->clip_flags & ICM42670P_CLIP_GYRO_MASK) != 0u,
    .accel_clipped = (sample->clip_flags & ICM42670P_CLIP_ACCEL_MASK) != 0u,
    .bad_transfer_count = sample->bad_transfer_count,
    .config_error_count = sample->config_error_count,
    .fifo_overflow_count = sample->fifo_overflow_count,
    .fifo_reset_count = sample->fifo_reset_count,
    .fifo_invalid_timestamp_count = sample->fifo_invalid_timestamp_count,
    .fifo_skipped_sample_count = sample->fifo_skipped_sample_count,
    .reset_generation = sample->reset_generation,
  };
  cal->decision = imu_calibration_admission_observe(&cal->admission, &observation);
  if (cal->decision.reset_gyro_evidence) imu_gyro_calibration_reset_evidence(&cal->gyro);
  if (cal->decision.reset_accel_evidence) imu_accel_calibration_reset_evidence(&cal->accel);
  cal->saturated = sample->clip_flags != 0u;
}

void icm_sample_calibration_gyro(icm_sample_calibration_t *cal,
                                 const icm42670p_sample_t *sample)
{
  /* Only a running calibration can establish a new bias. The result below
   * still validates the bias before use, including persisted calibration. */
  const bool may_complete =
      (imu_gyro_calibration_get_status(&cal->gyro) & IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u &&
      !imu_gyro_calibration_bias_valid(&cal->gyro);
  const bool online = (sample->status & ICM42670P_STATUS_ONLINE) != 0u;
  const float *gyro = sample->gyro_rad_s;
  const float *accel = sample->accel_g;
  uint8_t status;

  if (cal->decision.reject_flags == 0u && online) {
    status = imu_gyro_calibration_update(&cal->gyro, gyro[0], gyro[1], gyro[2],
                                         accel[0], accel[1], accel[2],
                                         cal->saturated, sample->timestamp_us);
  } else {
    if (cal->decision.reject_flags != 0u) imu_gyro_calibration_reset_evidence(&cal->gyro);
    status = imu_gyro_calibration_get_status(&cal->gyro);
  }
  if (!online) status |= IMU_GYRO_CAL_STATUS_IMU_OFFLINE;
  if (cal->saturated) status |= IMU_GYRO_CAL_STATUS_SATURATED;

  bool valid = imu_gyro_calibration_bias_valid(&cal->gyro);
  if (may_complete && valid) {
    if (!imu_calibration_admission_complete_gyro(&cal->admission)) {
      /* Never expose a new bias collected across a gap in the source. */
      imu_gyro_calibration_clear_bias(&cal->gyro);
      cal->gyro_save_error = true;
      valid = false;
      status = imu_gyro_calibration_get_status(&cal->gyro);
    } else {
      cal->gyro_eeprom_saved = false;
    }
  }

  float bx, by, bz;
  imu_gyro_calibration_get_bias(&cal->gyro, &bx, &by, &bz);
  cal->corrected_gyro_rad_s[0] = gyro[0] - (valid ? bx : 0.0f);
  cal->corrected_gyro_rad_s[1] = gyro[1] - (valid ? by : 0.0f);
  cal->corrected_gyro_rad_s[2] = gyro[2] - (valid ? bz : 0.0f);
  if (cal->gyro_eeprom_saved && valid) status |= ICM_GYRO_CAL_STATUS_EEP_SAVED;
  if (cal->gyro_save_error) status |= ICM_GYRO_CAL_STATUS_SAVE_ERROR;
  cal->gyro_status = status;
}

void icm_sample_calibration_accel(icm_sample_calibration_t *cal,
                                  const icm42670p_sample_t *sample)
{
  const bool online = (sample->status & ICM42670P_STATUS_ONLINE) != 0u;
  if (cal->decision.reject_flags == 0u) {
    const float *accel = sample->accel_g;
    const float *gyro = cal->corrected_gyro_rad_s;
    (void)imu_accel_calibration_update(&cal->accel, accel[0], accel[1], accel[2],
                                       gyro[0], gyro[1], gyro[2],
                                       cal->saturated, online, sample->timestamp_us);
  } else {
    (void)imu_accel_calibration_reject_sample(&cal->accel, cal->saturated, online);
  }
  /* The frontend applies the updated calibration once, in the sensor frame. */
  cal->accel_update_count++;
}
