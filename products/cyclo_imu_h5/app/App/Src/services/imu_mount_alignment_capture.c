/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_mount_alignment_capture.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint32_t saturating_increment(uint32_t value)
{
    return value == UINT32_MAX ? UINT32_MAX : value + 1u;
}

static uint32_t saturating_add(uint32_t first, uint32_t second)
{
    return second > UINT32_MAX - first ? UINT32_MAX : first + second;
}

static bool capture_is_active(
    const imu_mount_alignment_capture_t *capture)
{
    return capture != NULL &&
           (capture->state ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY ||
            capture->state ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING);
}

static bool config_is_valid(
    const imu_mount_alignment_capture_config_t *config)
{
    imu_stationary_detector_t detector;

    return config != NULL &&
           config->capture_sample_count > 0u &&
           config->capture_sample_count <=
               IMU_MOUNT_ALIGNMENT_CAPTURE_MAX_SAMPLES &&
           config->stationary.window_sample_count > 0u &&
           (config->capture_sample_count %
                config->stationary.window_sample_count) == 0u &&
           config->timeout_us > config->stationary.enter_dwell_us &&
           imu_stationary_detector_init(
               &detector, &config->stationary);
}

static bool vector_is_finite(imu_vec3f_t value)
{
    return isfinite(value.x) &&
           isfinite(value.y) &&
           isfinite(value.z);
}

static void clear_average(
    imu_mount_alignment_capture_t *capture)
{
    memset(&capture->mean_specific_force_board_m_s2,
           0, sizeof(capture->mean_specific_force_board_m_s2));
    capture->averaging_sample_count = 0u;
}

static bool update_mean(imu_vec3f_t sample,
                        uint32_t count,
                        imu_vec3f_t *mean)
{
    const float inverse_count = 1.0f / (float)count;

    mean->x += (sample.x - mean->x) * inverse_count;
    mean->y += (sample.y - mean->y) * inverse_count;
    mean->z += (sample.z - mean->z) * inverse_count;
    return vector_is_finite(*mean);
}

static void clear_candidate(
    imu_mount_alignment_capture_t *capture)
{
    imu_mount_alignment_init_identity(&capture->candidate);
    capture->candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
}

static imu_mount_alignment_capture_result_t set_result(
    imu_mount_alignment_capture_t *capture,
    imu_mount_alignment_capture_result_t result)
{
    if (capture != NULL) {
        capture->last_result = result;
    }
    return result;
}

static bool evidence_snapshot_is_valid(
    const imu_mount_alignment_stationary_evidence_t *evidence)
{
    return evidence != NULL && evidence->initialized;
}

static void reset_source_window(
    imu_mount_alignment_capture_t *capture)
{
    capture->source_window_elapsed_us = 0u;
    capture->source_window_sample_count = 0u;
}

static void synchronize_to_evidence(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_stationary_evidence_t *evidence)
{
    capture->observed_evidence_epoch = evidence->epoch;
    capture->observed_completed_window_count =
        evidence->completed_window_count;
    capture->evidence_synchronized =
        evidence->window_sample_count == 0u;
    capture->stationary_evidence_us = 0u;
    reset_source_window(capture);
}

static void restart_stationary_admission(
    imu_mount_alignment_capture_t *capture,
    imu_mount_alignment_capture_result_t rejection,
    const imu_mount_alignment_stationary_evidence_t *evidence,
    bool current_sample_completed_window)
{
    clear_average(capture);
    capture->stationary_evidence_us = 0u;
    reset_source_window(capture);
    if (evidence_snapshot_is_valid(evidence)) {
        capture->observed_evidence_epoch = evidence->epoch;
        capture->observed_completed_window_count =
            evidence->completed_window_count;
        capture->evidence_synchronized =
            current_sample_completed_window ||
            evidence->window_sample_count == 0u;
    } else {
        capture->evidence_synchronized = false;
    }
    capture->state =
        IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY;
    capture->last_rejection = rejection;
    capture->averaging_restart_count =
        saturating_increment(capture->averaging_restart_count);
}

static bool stationary_window_meets_entry_thresholds(
    const imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_stationary_evidence_t *evidence)
{
    return isfinite(evidence->gyro_mean_norm_rad_s) &&
           isfinite(evidence->gyro_vibration_rad_s) &&
           isfinite(evidence->accel_norm_error_m_s2) &&
           isfinite(evidence->accel_vibration_m_s2) &&
           evidence->gyro_mean_norm_rad_s <=
               capture->config.stationary.gyro_mean_enter_rad_s &&
           evidence->gyro_vibration_rad_s <=
               capture->config.stationary
                   .gyro_vibration_enter_rad_s &&
           evidence->accel_norm_error_m_s2 <=
               capture->config.stationary
                   .accel_norm_error_enter_m_s2 &&
           evidence->accel_vibration_m_s2 <=
               capture->config.stationary
                   .accel_vibration_enter_m_s2;
}

static imu_mount_alignment_capture_result_t reject_terminal(
    imu_mount_alignment_capture_t *capture,
    imu_mount_alignment_capture_result_t result)
{
    clear_average(capture);
    capture->stationary_evidence_us = 0u;
    reset_source_window(capture);
    capture->evidence_synchronized = false;
    clear_candidate(capture);
    capture->state = IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED;
    capture->last_rejection = result;
    return set_result(capture, result);
}

static imu_mount_alignment_capture_result_t map_core_result(
    imu_mount_alignment_result_t result)
{
    switch (result) {
    case IMU_MOUNT_ALIGNMENT_OK:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK;
    case IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT:
    case IMU_MOUNT_ALIGNMENT_ERROR_ANTIPARALLEL:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_EXCESS_TILT;
    case IMU_MOUNT_ALIGNMENT_ERROR_SPECIFIC_FORCE_NORM:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_PREREQUISITE;
    case IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE:
    case IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM:
    case IMU_MOUNT_ALIGNMENT_ERROR_YAW_AMBIGUOUS:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CANDIDATE;
    case IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    case IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE:
    default:
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_CORE_ERROR;
    }
}

void imu_mount_alignment_capture_default_config(
    imu_mount_alignment_capture_config_t *config)
{
    if (config == NULL) {
        return;
    }

    memset(config, 0, sizeof(*config));
    /*
     * Keep these values synchronized with imu_pipeline_default_config().
     * Main integration may copy the live pipeline config instead, avoiding
     * any risk of drift when a board profile deliberately customizes it.
     */
    config->stationary.window_sample_count = 32u;
    config->stationary.maximum_dt_us = 10000u;
    config->stationary.enter_dwell_us = 512000u;
    config->stationary.exit_dwell_us = 64000u;
    config->stationary.gravity_m_s2 =
        IMU_CORE_STANDARD_GRAVITY_M_S2;
    config->stationary.maximum_gyro_norm_rad_s = 100.0f;
    config->stationary.maximum_accel_norm_m_s2 = 400.0f;
    config->stationary.gyro_mean_enter_rad_s = 0.05f;
    config->stationary.gyro_mean_exit_rad_s = 0.08f;
    config->stationary.gyro_vibration_enter_rad_s = 0.01f;
    config->stationary.gyro_vibration_exit_rad_s = 0.03f;
    config->stationary.accel_norm_error_enter_m_s2 = 0.15f;
    config->stationary.accel_norm_error_exit_m_s2 = 0.30f;
    config->stationary.accel_vibration_enter_m_s2 = 0.10f;
    config->stationary.accel_vibration_exit_m_s2 = 0.25f;
    config->capture_sample_count =
        config->stationary.window_sample_count;
    config->timeout_us =
        IMU_MOUNT_ALIGNMENT_CAPTURE_DEFAULT_TIMEOUT_US;
}

static bool retimed_sample_count(uint32_t count,
                                 uint32_t source_rate_hz,
                                 uint32_t reference_rate_hz,
                                 uint32_t maximum,
                                 uint32_t *retimed)
{
    uint64_t numerator;
    uint64_t result;

    if (count == 0u || source_rate_hz == 0u ||
        reference_rate_hz == 0u || retimed == NULL) {
        return false;
    }

    numerator = (uint64_t)count * (uint64_t)source_rate_hz;
    if ((numerator % (uint64_t)reference_rate_hz) != 0u) {
        return false;
    }
    result = numerator / (uint64_t)reference_rate_hz;
    if (result == 0u || result > (uint64_t)maximum) {
        return false;
    }

    *retimed = (uint32_t)result;
    return true;
}

bool imu_mount_alignment_capture_config_retime(
    imu_mount_alignment_capture_config_t *config,
    uint32_t source_rate_hz,
    uint32_t reference_rate_hz)
{
    imu_mount_alignment_capture_config_t candidate;
    uint32_t stationary_window;
    uint32_t capture_window;

    if (config == NULL ||
        !retimed_sample_count(
            config->stationary.window_sample_count,
            source_rate_hz,
            reference_rate_hz,
            IMU_STATIONARY_MAX_WINDOW_SAMPLES,
            &stationary_window) ||
        !retimed_sample_count(
            config->capture_sample_count,
            source_rate_hz,
            reference_rate_hz,
            IMU_MOUNT_ALIGNMENT_CAPTURE_MAX_SAMPLES,
            &capture_window) ||
        (capture_window % stationary_window) != 0u) {
        return false;
    }

    candidate = *config;
    candidate.stationary.window_sample_count =
        stationary_window;
    candidate.capture_sample_count = capture_window;
    if (!config_is_valid(&candidate)) {
        return false;
    }

    *config = candidate;
    return true;
}

imu_mount_alignment_capture_result_t imu_mount_alignment_capture_init(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_capture_config_t *config)
{
    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }

    memset(capture, 0, sizeof(*capture));
    if (!config_is_valid(config)) {
        capture->last_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG;
        return capture->last_result;
    }

    capture->config = *config;
    imu_mount_alignment_init_identity(&capture->level_reference);
    clear_candidate(capture);
    capture->state = IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE;
    capture->last_core_result = IMU_MOUNT_ALIGNMENT_OK;
    capture->initialized = true;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_start_level(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_t *yaw_reference,
    const imu_mount_alignment_stationary_evidence_t
        *stationary_evidence)
{
    imu_mount_alignment_t validated_reference;
    imu_mount_alignment_result_t core_result;

    if (capture == NULL || yaw_reference == NULL ||
        !evidence_snapshot_is_valid(stationary_evidence)) {
        return capture == NULL ?
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT :
            set_result(
                capture,
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT);
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (capture_is_active(capture)) {
        return set_result(
            capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY);
    }

    core_result = imu_mount_alignment_set_quaternion(
        &validated_reference,
        &yaw_reference->q_robot_from_board);
    capture->last_core_result = core_result;
    if (core_result != IMU_MOUNT_ALIGNMENT_OK) {
        return set_result(capture, map_core_result(core_result));
    }

    capture->level_reference = validated_reference;
    clear_candidate(capture);
    clear_average(capture);
    synchronize_to_evidence(capture, stationary_evidence);
    capture->elapsed_us = 0u;
    capture->accepted_sample_count = 0u;
    capture->rejected_sample_count = 0u;
    capture->motion_rejection_count = 0u;
    capture->averaging_restart_count = 0u;
    capture->last_rejection =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    capture->state =
        IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING);
}

static imu_mount_alignment_capture_result_t
finish_level_candidate(imu_mount_alignment_capture_t *capture)
{
    imu_mount_alignment_t candidate;
    imu_mount_alignment_result_t core_result;
    imu_mount_alignment_capture_result_t result;

    core_result = imu_mount_alignment_level_candidate(
        &capture->level_reference,
        &capture->mean_specific_force_board_m_s2,
        &candidate);
    capture->last_core_result = core_result;
    result = map_core_result(core_result);
    if (core_result != IMU_MOUNT_ALIGNMENT_OK) {
        return reject_terminal(capture, result);
    }

    capture->candidate = candidate;
    capture->candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    capture->state =
        IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY;
    return set_result(
        capture,
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_update(
    imu_mount_alignment_capture_t *capture,
    const imu_vec3f_t *specific_force_board_m_s2,
    const imu_mount_alignment_stationary_evidence_t
        *stationary_evidence,
    uint32_t dt_us,
    bool valid)
{
    uint32_t completed_window_us;
    bool completed_window = false;
    bool strict_window;
    imu_mount_alignment_capture_result_t progress_result;

    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (!capture_is_active(capture)) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_COLLECTING);
    }
    if (specific_force_board_m_s2 == NULL ||
        stationary_evidence == NULL) {
        return reject_terminal(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT);
    }
    if (dt_us == 0u ||
        dt_us > capture->config.stationary.maximum_dt_us) {
        return reject_terminal(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BAD_DT);
    }

    capture->elapsed_us =
        saturating_add(capture->elapsed_us, dt_us);
    if (!valid ||
        !vector_is_finite(*specific_force_board_m_s2) ||
        !evidence_snapshot_is_valid(stationary_evidence)) {
        capture->rejected_sample_count =
            saturating_increment(capture->rejected_sample_count);
        restart_stationary_admission(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
            stationary_evidence,
            false);
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID;
        goto check_timeout;
    }

    if (stationary_evidence->epoch !=
            capture->observed_evidence_epoch ||
        (stationary_evidence->completed_window_count !=
             capture->observed_completed_window_count &&
         (capture->observed_completed_window_count == UINT32_MAX ||
          stationary_evidence->completed_window_count !=
              capture->observed_completed_window_count + 1u))) {
        capture->rejected_sample_count =
            saturating_increment(capture->rejected_sample_count);
        restart_stationary_admission(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
            stationary_evidence,
            false);
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID;
        goto check_timeout;
    }

    if (stationary_evidence->completed_window_count !=
        capture->observed_completed_window_count) {
        completed_window = true;
        capture->observed_completed_window_count =
            stationary_evidence->completed_window_count;
    }
    capture->accepted_sample_count =
        saturating_increment(capture->accepted_sample_count);

    /*
     * A command can arrive in the middle of the pipeline detector's current
     * window. Ignore that partial window completely, then begin fresh dwell
     * at its next observed boundary. A boundary snapshot at command time can
     * begin immediately.
     */
    if (!capture->evidence_synchronized) {
        if (completed_window) {
            capture->evidence_synchronized = true;
            capture->stationary_evidence_us = 0u;
            reset_source_window(capture);
        }
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING;
        goto check_timeout;
    }

    capture->source_window_sample_count =
        saturating_increment(
            capture->source_window_sample_count);
    capture->source_window_elapsed_us =
        saturating_add(
            capture->source_window_elapsed_us, dt_us);
    if (capture->source_window_sample_count >
        capture->config.stationary.window_sample_count) {
        capture->rejected_sample_count =
            saturating_increment(capture->rejected_sample_count);
        restart_stationary_admission(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
            stationary_evidence,
            completed_window);
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID;
        goto check_timeout;
    }

    if (capture->state ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING) {
        capture->averaging_sample_count++;
        if (!update_mean(
            *specific_force_board_m_s2,
            capture->averaging_sample_count,
            &capture->mean_specific_force_board_m_s2)) {
            capture->rejected_sample_count =
                saturating_increment(
                    capture->rejected_sample_count);
            restart_stationary_admission(
                capture,
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
                stationary_evidence,
                completed_window);
            progress_result =
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID;
            goto check_timeout;
        }
    }

    if (!completed_window) {
        if (capture->state ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING &&
            capture->averaging_sample_count >=
                capture->config.capture_sample_count) {
            return reject_terminal(
                capture,
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_CORE_ERROR);
        }
        progress_result =
            capture->state ==
                    IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING ?
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING :
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING;
        goto check_timeout;
    }

    if (capture->source_window_sample_count !=
        capture->config.stationary.window_sample_count) {
        capture->rejected_sample_count =
            saturating_increment(capture->rejected_sample_count);
        restart_stationary_admission(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
            stationary_evidence,
            true);
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID;
        goto check_timeout;
    }

    completed_window_us =
        capture->source_window_elapsed_us;
    reset_source_window(capture);
    strict_window =
        stationary_window_meets_entry_thresholds(
            capture, stationary_evidence);

    if (capture->state ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY) {
        if (strict_window) {
            capture->stationary_evidence_us =
                saturating_add(
                    capture->stationary_evidence_us,
                    completed_window_us);
        } else {
            capture->stationary_evidence_us = 0u;
        }
        if (capture->stationary_evidence_us >=
            capture->config.stationary.enter_dwell_us) {
            clear_average(capture);
            capture->state =
                IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING;
            progress_result =
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING;
        } else {
            progress_result =
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING;
        }
        goto check_timeout;
    }

    /*
     * Every averaging window must independently meet the strict entry
     * thresholds. Pipeline detector exit hysteresis is intentionally not an
     * authorization signal for calibration.
     */
    if (!strict_window) {
        capture->motion_rejection_count =
            saturating_increment(
                capture->motion_rejection_count);
        restart_stationary_admission(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION,
            stationary_evidence,
            true);
        progress_result =
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION;
        goto check_timeout;
    }
    if (capture->averaging_sample_count >=
        capture->config.capture_sample_count) {
        return finish_level_candidate(capture);
    }
    progress_result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING;

check_timeout:
    if (capture->elapsed_us >= capture->config.timeout_us) {
        return reject_terminal(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT);
    }
    return set_result(capture, progress_result);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_stage_manual_rpy(
    imu_mount_alignment_capture_t *capture,
    float roll_rad,
    float pitch_rad,
    float yaw_rad)
{
    imu_mount_alignment_t candidate;
    imu_mount_alignment_result_t core_result;

    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (capture_is_active(capture)) {
        return set_result(
            capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY);
    }

    core_result = imu_mount_alignment_from_rpy(
        roll_rad, pitch_rad, yaw_rad, &candidate);
    capture->last_core_result = core_result;
    if (core_result != IMU_MOUNT_ALIGNMENT_OK) {
        return set_result(capture, map_core_result(core_result));
    }

    capture->candidate = candidate;
    capture->candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    capture->state =
        IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY;
    capture->last_rejection =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_stage_identity(
    imu_mount_alignment_capture_t *capture)
{
    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (capture_is_active(capture)) {
        return set_result(
            capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY);
    }

    imu_mount_alignment_init_identity(&capture->candidate);
    capture->candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
    capture->state =
        IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY;
    capture->last_core_result = IMU_MOUNT_ALIGNMENT_OK;
    capture->last_rejection =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_cancel(
    imu_mount_alignment_capture_t *capture)
{
    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (!capture_is_active(capture)) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_COLLECTING);
    }

    clear_average(capture);
    capture->stationary_evidence_us = 0u;
    reset_source_window(capture);
    capture->evidence_synchronized = false;
    clear_candidate(capture);
    capture->state = IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE;
    capture->last_rejection =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_clear_candidate(
    imu_mount_alignment_capture_t *capture)
{
    if (capture == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return set_result(
            capture,
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED);
    }
    if (capture_is_active(capture)) {
        return set_result(
            capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY);
    }

    clear_candidate(capture);
    clear_average(capture);
    capture->state = IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE;
    capture->last_rejection =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    return set_result(
        capture, IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
}

imu_mount_alignment_capture_state_t
imu_mount_alignment_capture_get_state(
    const imu_mount_alignment_capture_t *capture)
{
    return capture != NULL ?
        capture->state :
        IMU_MOUNT_ALIGNMENT_CAPTURE_UNINITIALIZED;
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_last_result(
    const imu_mount_alignment_capture_t *capture)
{
    return capture != NULL ?
        capture->last_result :
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_last_rejection(
    const imu_mount_alignment_capture_t *capture)
{
    return capture != NULL ?
        capture->last_rejection :
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
}

imu_mount_alignment_result_t
imu_mount_alignment_capture_get_last_core_result(
    const imu_mount_alignment_capture_t *capture)
{
    return capture != NULL ?
        capture->last_core_result :
        IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
}

bool imu_mount_alignment_capture_has_candidate(
    const imu_mount_alignment_capture_t *capture)
{
    /*
     * CANDIDATE_READY is entered only after the core validated a level,
     * manual, or identity candidate. Durable-save and RPY publication
     * independently validate at their own trust boundaries.
     */
    return capture != NULL &&
           capture->initialized &&
           capture->state ==
               IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY;
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_candidate(
    const imu_mount_alignment_capture_t *capture,
    imu_mount_alignment_t *candidate,
    imu_mount_alignment_source_t *source)
{
    if (capture == NULL || candidate == NULL || source == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED;
    }
    if (!imu_mount_alignment_capture_has_candidate(capture)) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NO_CANDIDATE;
    }

    *candidate = capture->candidate;
    *source = capture->candidate_source;
    return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK;
}

imu_mount_alignment_capture_result_t
imu_mount_alignment_capture_get_qualified_mean(
    const imu_mount_alignment_capture_t *capture,
    imu_vec3f_t *mean_specific_force_board_m_s2)
{
    if (capture == NULL || mean_specific_force_board_m_s2 == NULL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT;
    }
    if (!capture->initialized) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_INITIALIZED;
    }
    if (!imu_mount_alignment_capture_has_candidate(capture) ||
        capture->candidate_source !=
            IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL) {
        return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NO_CANDIDATE;
    }
    *mean_specific_force_board_m_s2 =
        capture->mean_specific_force_board_m_s2;
    return IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK;
}
