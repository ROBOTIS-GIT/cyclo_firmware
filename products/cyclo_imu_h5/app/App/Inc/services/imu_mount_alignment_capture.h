/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bounded, allocation-free mount-alignment candidate capture.
 */

#ifndef IMU_MOUNT_ALIGNMENT_CAPTURE_H
#define IMU_MOUNT_ALIGNMENT_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_mount_alignment.h"
#include "imu_core_stationary.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * These values intentionally match the public v48 mount-alignment source
 * encoding. Candidate presence is reported separately; IDENTITY does not mean
 * that an unstaged service owns a candidate.
 */
typedef enum {
    IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY = 0,
    IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL = 1,
    IMU_MOUNT_ALIGNMENT_SOURCE_MANUAL = 2,
    IMU_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL = 3
} imu_mount_alignment_source_t;

typedef enum {
    IMU_MOUNT_ALIGNMENT_CAPTURE_UNINITIALIZED = 0,
    IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE,
    IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY,
    IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING,
    IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY,
    IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED
} imu_mount_alignment_capture_state_t;

/*
 * Values 0..15 deliberately align with the public v48 result vocabulary where
 * the meanings overlap. Values from 16 are service-local progress/programming
 * results and must not be copied to the control table without translation.
 */
typedef enum {
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE = 0,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK = 1,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION = 2,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_PREREQUISITE = 3,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CANDIDATE = 5,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID = 13,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT = 14,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_EXCESS_TILT = 15,

    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING = 16,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING = 17,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT = 18,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG = 19,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED = 20,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY = 21,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_COLLECTING = 22,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BAD_DT = 23,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NO_CANDIDATE = 24,
    IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_CORE_ERROR = 25
} imu_mount_alignment_capture_result_t;

#define IMU_MOUNT_ALIGNMENT_CAPTURE_MAX_SAMPLES UINT32_C(4096)
#define IMU_MOUNT_ALIGNMENT_CAPTURE_DEFAULT_TIMEOUT_US UINT32_C(10000000)

typedef struct {
    imu_stationary_config_t stationary;
    /*
     * The capture begins only after stationary entry dwell has completed.
     * This count must be a nonzero integer multiple of the detector window,
     * so every accepted sample belongs to a complete, independently qualified
     * stationary window.
     */
    uint32_t capture_sample_count;
    uint32_t timeout_us;
} imu_mount_alignment_capture_config_t;

/*
 * Read-only evidence copied from the production pipeline's stationary
 * detector after it has processed the current source sample.
 *
 * epoch changes whenever the pipeline discards stationary evidence because
 * of a gap, reset, invalid interval, or other hard rejection.  A completed
 * window is usable by level capture only when its counter advances by exactly
 * one and all four retained metrics meet the strict entry thresholds.
 *
 * Norms and vector variances are invariant under the fixed board-to-robot
 * rotation.  The pipeline may therefore evaluate them in robot FLU while
 * level capture averages specific force in the physical board frame.
 */
typedef struct {
    uint32_t epoch;
    uint32_t completed_window_count;
    uint32_t window_sample_count;
    float gyro_mean_norm_rad_s;
    float gyro_vibration_rad_s;
    float accel_norm_error_m_s2;
    float accel_vibration_m_s2;
    bool initialized;
} imu_mount_alignment_stationary_evidence_t;

typedef struct {
    imu_mount_alignment_capture_config_t config;
    imu_mount_alignment_t level_reference;
    imu_mount_alignment_t candidate;
    imu_vec3f_t mean_specific_force_board_m_s2;
    uint32_t elapsed_us;
    uint32_t stationary_evidence_us;
    uint32_t source_window_elapsed_us;
    uint32_t source_window_sample_count;
    uint32_t averaging_sample_count;
    uint32_t accepted_sample_count;
    uint32_t rejected_sample_count;
    uint32_t motion_rejection_count;
    uint32_t averaging_restart_count;
    uint32_t observed_evidence_epoch;
    uint32_t observed_completed_window_count;
    imu_mount_alignment_capture_state_t state;
    imu_mount_alignment_capture_result_t last_result;
    imu_mount_alignment_capture_result_t last_rejection;
    imu_mount_alignment_result_t last_core_result;
    imu_mount_alignment_source_t candidate_source;
    bool evidence_synchronized;
    bool initialized;
} imu_mount_alignment_capture_t;

/*
 * Populate the same conservative stationary detector thresholds used by the
 * production IMU pipeline. The application may instead supply the actual
 * pipeline stationary configuration, which is preferred if it was customized.
 */
void imu_mount_alignment_capture_default_config(
    imu_mount_alignment_capture_config_t *config);

/*
 * Atomically re-express sample-count windows from reference_rate_hz to the
 * actual source_rate_hz while preserving their exact time duration.
 *
 * This is required when the capture consumes raw 2/4/8 kHz observations but
 * inherits the production stationary policy expressed at the 1 kHz estimator
 * rate. Rates must produce exact integer sample counts, and the scaled
 * stationary/capture windows must remain within their declared hard bounds.
 * The configuration is not modified on failure.
 */
bool imu_mount_alignment_capture_config_retime(
    imu_mount_alignment_capture_config_t *config,
    uint32_t source_rate_hz,
    uint32_t reference_rate_hz);

imu_mount_alignment_capture_result_t imu_mount_alignment_capture_init(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_capture_config_t *config);

/*
 * Start asynchronous automatic level capture. yaw_reference is copied and
 * validated before committed state changes. It may be the active persisted
 * alignment or a manual alignment whose intrinsic-ZYX yaw should be retained.
 * Gravity cannot determine yaw, so no implicit yaw fallback is allowed.
 */
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_start_level(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_t *yaw_reference,
    const imu_mount_alignment_stationary_evidence_t
        *stationary_evidence);

/*
 * Feed exactly one calibrated, pre-mount physical-PCB-frame observation plus
 * the post-update production stationary evidence for the same source sample.
 * dt_us is the actual sensor interval, not a nominal loop or communication
 * interval. valid must be false for an offline sensor, transfer/FIFO/timestamp
 * gap, reset, clipping, incomplete sensor calibration, or otherwise unusable
 * observation. A false valid flag or evidence-epoch change clears all
 * accumulated stationary/capture evidence and is counted; the bounded
 * transaction continues until it obtains fresh strict windows or times out.
 */
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_update(
    imu_mount_alignment_capture_t *capture,
    const imu_vec3f_t *specific_force_board_m_s2,
    const imu_mount_alignment_stationary_evidence_t
        *stationary_evidence,
    uint32_t dt_us,
    bool valid);

/*
 * Manual and identity staging are atomic and never alter an active level
 * capture. Manual RPY follows imu_mount_alignment_from_rpy(): right-handed FLU
 * and active intrinsic ZYX in radians.
 */
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_stage_manual_rpy(
    imu_mount_alignment_capture_t *capture,
    float roll_rad,
    float pitch_rad,
    float yaw_rad);
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_stage_identity(
    imu_mount_alignment_capture_t *capture);

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_cancel(
    imu_mount_alignment_capture_t *capture);
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_clear_candidate(
    imu_mount_alignment_capture_t *capture);

imu_mount_alignment_capture_state_t
imu_mount_alignment_capture_get_state(
    const imu_mount_alignment_capture_t *capture);
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_last_result(
    const imu_mount_alignment_capture_t *capture);
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_last_rejection(
    const imu_mount_alignment_capture_t *capture);
imu_mount_alignment_result_t
imu_mount_alignment_capture_get_last_core_result(
    const imu_mount_alignment_capture_t *capture);

bool imu_mount_alignment_capture_has_candidate(
    const imu_mount_alignment_capture_t *capture);
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_candidate(
    const imu_mount_alignment_capture_t *capture,
    imu_mount_alignment_t *candidate,
    imu_mount_alignment_source_t *source);

/*
 * Expose the qualified mean for the precision reversal coordinator. It is
 * available only after the ordinary capture transaction reaches a candidate.
 */
imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_qualified_mean(
    const imu_mount_alignment_capture_t *capture,
    imu_vec3f_t *mean_specific_force_board_m_s2);

#ifdef __cplusplus
}
#endif

#endif
