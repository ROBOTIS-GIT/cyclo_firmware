/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Independent, fixed-allocation stationary detector.
 */

#ifndef IMU_CORE_STATIONARY_H
#define IMU_CORE_STATIONARY_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 256 samples preserves the production 32 ms qualification window when the
 * raw characterization profile runs at 8 kHz. The detector uses streaming
 * Welford accumulators, so this bound does not allocate a sample buffer.
 */
#define IMU_STATIONARY_MAX_WINDOW_SAMPLES UINT32_C(256)

typedef struct {
    uint32_t window_sample_count;
    uint32_t maximum_dt_us;
    uint32_t enter_dwell_us;
    uint32_t exit_dwell_us;

    float gravity_m_s2;
    float maximum_gyro_norm_rad_s;
    float maximum_accel_norm_m_s2;

    float gyro_mean_enter_rad_s;
    float gyro_mean_exit_rad_s;
    float gyro_vibration_enter_rad_s;
    float gyro_vibration_exit_rad_s;
    float accel_norm_error_enter_m_s2;
    float accel_norm_error_exit_m_s2;
    float accel_vibration_enter_m_s2;
    float accel_vibration_exit_m_s2;
} imu_stationary_config_t;

typedef enum {
    IMU_STATIONARY_UPDATE_INVALID = 0,
    IMU_STATIONARY_UPDATE_ACCUMULATING,
    IMU_STATIONARY_UPDATE_MOVING,
    IMU_STATIONARY_UPDATE_STATIONARY,
    IMU_STATIONARY_UPDATE_ENTERED,
    IMU_STATIONARY_UPDATE_EXITED
} imu_stationary_update_t;

typedef struct {
    imu_stationary_config_t config;

    imu_vec3f_t gyro_mean;
    imu_vec3f_t gyro_m2;
    imu_vec3f_t accel_mean;
    imu_vec3f_t accel_m2;
    imu_vec3f_t previous_accel;
    float jerk_square_sum;

    float last_gyro_mean_norm_rad_s;
    float last_gyro_vibration_rad_s;
    float last_accel_norm_error_m_s2;
    float last_accel_vibration_m_s2;
    float last_jerk_rms_m_s3;

    uint32_t window_sample_count;
    uint32_t window_jerk_count;
    uint32_t window_elapsed_us;
    uint32_t stationary_evidence_us;
    uint32_t moving_evidence_us;
    uint32_t accepted_sample_count;
    uint32_t rejected_sample_count;
    uint32_t completed_window_count;
    uint32_t transition_count;

    bool have_previous_accel;
    bool stationary;
    bool initialized;
} imu_stationary_detector_t;

/*
 * Thresholds use enter/exit hysteresis: every exit threshold must be greater
 * than or equal to its corresponding enter threshold. Dwell is accumulated
 * only from complete windows and uses the actual supplied microsecond dt.
 * Adjacent-sample jerk is reported for characterization only; it is not a
 * stationary decision because its magnitude depends on sample rate, sensor
 * bandwidth, and unmodeled rotational motion.
 */
bool imu_stationary_detector_init(
    imu_stationary_detector_t *detector,
    const imu_stationary_config_t *config);

/*
 * Reset all runtime evidence while retaining configuration and lifetime
 * diagnostics. A reset always makes the detector non-stationary.
 */
void imu_stationary_detector_reset(imu_stationary_detector_t *detector);

/*
 * Feed one calibrated body-frame gyro/specific-force observation. Invalid,
 * non-finite, physically impossible, or out-of-range timing input fails closed,
 * clears all accumulated stationary evidence, and returns INVALID.
 */
imu_stationary_update_t imu_stationary_detector_update(
    imu_stationary_detector_t *detector,
    imu_vec3f_t gyro_rad_s,
    imu_vec3f_t specific_force_m_s2,
    uint32_t dt_us);

/*
 * Explicitly reject a discontinuity, clip, reset, or unavailable observation.
 * This is intentionally immediate: stale rest evidence cannot cross a gap.
 */
void imu_stationary_detector_reject(imu_stationary_detector_t *detector);

bool imu_stationary_detector_is_stationary(
    const imu_stationary_detector_t *detector);

#ifdef __cplusplus
}
#endif

#endif
