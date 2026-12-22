/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Testable translation from internal IMU state to the stable v47 interface.
 */

#ifndef ICM_IMU_PUBLIC_CONTRACT_H
#define ICM_IMU_PUBLIC_CONTRACT_H

#include <stdint.h>

#include "imu_pipeline.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t icm_imu_public_validity_flags(
    imu_pipeline_validity_t validity);
uint32_t icm_imu_public_fault_flags(imu_faults_t faults);
uint8_t icm_imu_public_orientation_status(
    const imu_pipeline_output_t *output);
/* Current pipeline faults only; historical faults remain at CT304. */
uint8_t icm_imu_public_hardware_error(imu_faults_t active_faults);

/* Round to signed Q20, saturate finite overflow, and encode nonfinite as zero. */
int32_t icm_imu_public_float_to_q20(float value);
/* Same defined conversion contract for public delta-angle and delta-velocity. */
int32_t icm_imu_public_float_to_q30(float value);
int32_t icm_imu_public_float_to_q24(float value);

#ifdef __cplusplus
}
#endif

#endif
