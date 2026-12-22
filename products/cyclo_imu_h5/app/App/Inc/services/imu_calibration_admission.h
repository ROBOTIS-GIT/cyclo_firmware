/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Calibration input-integrity supervision for the production IMU application.
 */

#ifndef IMU_CALIBRATION_ADMISSION_H
#define IMU_CALIBRATION_ADMISSION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t imu_calibration_reject_flags_t;

#define IMU_CALIBRATION_REJECT_OFFLINE       (UINT32_C(1) << 0)
#define IMU_CALIBRATION_REJECT_TRANSFER      (UINT32_C(1) << 1)
#define IMU_CALIBRATION_REJECT_CONFIG        (UINT32_C(1) << 2)
#define IMU_CALIBRATION_REJECT_FIFO          (UINT32_C(1) << 3)
#define IMU_CALIBRATION_REJECT_FIFO_OVERFLOW (UINT32_C(1) << 4)
#define IMU_CALIBRATION_REJECT_FIFO_GAP      (UINT32_C(1) << 5)
#define IMU_CALIBRATION_REJECT_TIMESTAMP     (UINT32_C(1) << 6)
#define IMU_CALIBRATION_REJECT_GYRO_CLIPPED  (UINT32_C(1) << 7)
#define IMU_CALIBRATION_REJECT_ACCEL_CLIPPED (UINT32_C(1) << 8)

#define IMU_CALIBRATION_REJECT_SOURCE_MASK \
    (IMU_CALIBRATION_REJECT_OFFLINE | \
     IMU_CALIBRATION_REJECT_TRANSFER | \
     IMU_CALIBRATION_REJECT_CONFIG | \
     IMU_CALIBRATION_REJECT_FIFO | \
     IMU_CALIBRATION_REJECT_FIFO_OVERFLOW | \
     IMU_CALIBRATION_REJECT_FIFO_GAP | \
     IMU_CALIBRATION_REJECT_TIMESTAMP)

#define IMU_CALIBRATION_REJECT_SAMPLE_MASK \
    (IMU_CALIBRATION_REJECT_SOURCE_MASK | \
     IMU_CALIBRATION_REJECT_GYRO_CLIPPED | \
     IMU_CALIBRATION_REJECT_ACCEL_CLIPPED)

typedef struct {
    bool online;
    bool expected_chip;
    bool transfer_error;
    bool config_error;
    bool fifo_error;
    bool timestamp_fallback;
    bool irq_timestamp_valid;
    bool dma_complete_timestamp_valid;
    bool gyro_clipped;
    bool accel_clipped;
    uint32_t bad_transfer_count;
    uint32_t config_error_count;
    uint32_t fifo_overflow_count;
    uint32_t fifo_reset_count;
    uint32_t fifo_invalid_timestamp_count;
    uint32_t fifo_skipped_sample_count;
    uint32_t reset_generation;
} imu_calibration_integrity_observation_t;

typedef struct {
    imu_calibration_reject_flags_t reject_flags;
    uint32_t integrity_generation;
    uint32_t reset_generation;
    bool reset_gyro_evidence;
    bool reset_accel_evidence;
} imu_calibration_admission_result_t;

typedef struct {
    uint32_t start_integrity_generation;
    uint32_t start_reset_generation;
    uint32_t completion_integrity_generation;
    uint32_t completion_reset_generation;
    imu_calibration_reject_flags_t reject_flags_latched;
    uint32_t rejected_sample_count;
    bool active;
    bool source_bound;
    bool dirty;
    bool complete;
} imu_calibration_transaction_t;

typedef struct {
    uint32_t integrity_generation;
    uint32_t reset_generation;
    uint32_t bad_transfer_count;
    uint32_t config_error_count;
    uint32_t fifo_overflow_count;
    uint32_t fifo_reset_count;
    uint32_t fifo_invalid_timestamp_count;
    uint32_t fifo_skipped_sample_count;
    uint32_t rejected_sample_count;
    imu_calibration_reject_flags_t last_reject_flags;
    imu_calibration_transaction_t gyro;
    imu_calibration_transaction_t accel;
    bool observation_initialized;
    bool rejection_episode_active;
    bool generation_exhausted;
} imu_calibration_admission_t;

void imu_calibration_admission_init(
    imu_calibration_admission_t *admission);

imu_calibration_admission_result_t
imu_calibration_admission_observe(
    imu_calibration_admission_t *admission,
    const imu_calibration_integrity_observation_t *observation);

imu_calibration_admission_result_t
imu_calibration_admission_reject(
    imu_calibration_admission_t *admission,
    imu_calibration_reject_flags_t reject_flags);

void imu_calibration_admission_start_gyro(
    imu_calibration_admission_t *admission);
void imu_calibration_admission_cancel_gyro(
    imu_calibration_admission_t *admission);
bool imu_calibration_admission_complete_gyro(
    imu_calibration_admission_t *admission);
bool imu_calibration_admission_gyro_save_allowed(
    const imu_calibration_admission_t *admission);

/*
 * A six-face accelerometer transaction spans all capture commands until solve.
 * existing_pose_evidence must be false when beginning a new transaction;
 * otherwise the transaction is deliberately dirty because the existing faces
 * have no provenance in the new integrity generation.
 */
void imu_calibration_admission_start_accel(
    imu_calibration_admission_t *admission,
    bool existing_pose_evidence);
void imu_calibration_admission_cancel_accel(
    imu_calibration_admission_t *admission);
bool imu_calibration_admission_accel_completion_allowed(
    const imu_calibration_admission_t *admission);
bool imu_calibration_admission_complete_accel(
    imu_calibration_admission_t *admission);
bool imu_calibration_admission_accel_save_allowed(
    const imu_calibration_admission_t *admission);

#ifdef __cplusplus
}
#endif

#endif
