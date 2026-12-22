#ifndef IMU_CALIBRATION_PERSISTENCE_POLICY_H
#define IMU_CALIBRATION_PERSISTENCE_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#include "icm_persist.h"

#ifdef __cplusplus
extern "C" {
#endif

uint8_t imu_calibration_persist_gyro_result_to_public(
    icm_persist_calibration_save_result_t result);
uint8_t imu_calibration_persist_accel_result_to_public(
    icm_persist_calibration_save_result_t result);
uint8_t imu_calibration_persist_mount_result_to_public(
    icm_persist_calibration_save_result_t result);

bool imu_calibration_persist_result_quarantines_key(
    icm_persist_calibration_save_result_t result);
bool imu_calibration_persist_result_is_storage_failure(
    icm_persist_calibration_save_result_t result);

#ifdef __cplusplus
}
#endif

#endif
