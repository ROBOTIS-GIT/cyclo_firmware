/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ICM_SAMPLE_CALIBRATION_H
#define ICM_SAMPLE_CALIBRATION_H

#include "icm42670p.h"
#include "imu_accel_calibration.h"
#include "imu_calibration_admission.h"
#include "imu_gyro_calibration.h"

/* One job owns this candidate. The scheduler can service DXL or cancel
 * between steps. Only its commit may update the live calibration domain. */
typedef struct {
  imu_calibration_admission_result_t decision;
  imu_calibration_admission_t admission;
  imu_gyro_calibration_t gyro;
  imu_accel_calibration_t accel;
  float corrected_gyro_rad_s[3];
  uint32_t accel_update_count;
  uint8_t gyro_status;
  bool gyro_eeprom_saved;
  bool gyro_save_error;
  bool saturated;
} icm_sample_calibration_t;

/* Run these three steps in order on the same non-null candidate and sample. */
void icm_sample_calibration_admit(icm_sample_calibration_t *cal,
                                  const icm42670p_sample_t *sample);
void icm_sample_calibration_gyro(icm_sample_calibration_t *cal,
                                 const icm42670p_sample_t *sample);
void icm_sample_calibration_accel(icm_sample_calibration_t *cal,
                                  const icm42670p_sample_t *sample);

#endif
