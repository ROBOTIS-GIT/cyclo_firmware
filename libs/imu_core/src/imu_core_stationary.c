/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_stationary.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint32_t saturating_increment(uint32_t value)
{
    return (value == UINT32_MAX) ? value : value + 1u;
}

static uint32_t saturating_add(uint32_t first, uint32_t second)
{
    return (second > UINT32_MAX - first) ? UINT32_MAX : first + second;
}

static float vector_norm(imu_vec3f_t value)
{
    return sqrtf(value.x * value.x +
                 value.y * value.y +
                 value.z * value.z);
}

static bool vector_is_finite(imu_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool ordered_nonnegative(float enter, float exit)
{
    return isfinite(enter) && isfinite(exit) &&
           enter >= 0.0f && exit >= enter;
}

static bool config_is_valid(const imu_stationary_config_t *config)
{
    return config != NULL &&
           config->window_sample_count >= 2u &&
           config->window_sample_count <=
               IMU_STATIONARY_MAX_WINDOW_SAMPLES &&
           config->maximum_dt_us > 0u &&
           config->enter_dwell_us > 0u &&
           config->exit_dwell_us > 0u &&
           isfinite(config->gravity_m_s2) &&
           config->gravity_m_s2 > 0.0f &&
           isfinite(config->maximum_gyro_norm_rad_s) &&
           config->maximum_gyro_norm_rad_s >
               config->gyro_mean_exit_rad_s &&
           isfinite(config->maximum_accel_norm_m_s2) &&
           config->maximum_accel_norm_m_s2 >
               config->gravity_m_s2 +
                   config->accel_norm_error_exit_m_s2 &&
           ordered_nonnegative(config->gyro_mean_enter_rad_s,
                               config->gyro_mean_exit_rad_s) &&
           ordered_nonnegative(config->gyro_vibration_enter_rad_s,
                               config->gyro_vibration_exit_rad_s) &&
           ordered_nonnegative(
               config->accel_norm_error_enter_m_s2,
               config->accel_norm_error_exit_m_s2) &&
           ordered_nonnegative(config->accel_vibration_enter_m_s2,
                               config->accel_vibration_exit_m_s2);
}

static void clear_window(imu_stationary_detector_t *detector,
                         bool clear_previous_accel)
{
    detector->gyro_mean.x = 0.0f;
    detector->gyro_mean.y = 0.0f;
    detector->gyro_mean.z = 0.0f;
    detector->gyro_m2 = detector->gyro_mean;
    detector->accel_mean = detector->gyro_mean;
    detector->accel_m2 = detector->gyro_mean;
    detector->jerk_square_sum = 0.0f;
    detector->window_sample_count = 0u;
    detector->window_jerk_count = 0u;
    detector->window_elapsed_us = 0u;
    if (clear_previous_accel) {
        detector->previous_accel = detector->gyro_mean;
        detector->have_previous_accel = false;
    }
}

static void clear_evidence(imu_stationary_detector_t *detector)
{
    clear_window(detector, true);
    detector->stationary_evidence_us = 0u;
    detector->moving_evidence_us = 0u;
    detector->stationary = false;
}

static bool input_is_valid(const imu_stationary_detector_t *detector,
                           imu_vec3f_t gyro,
                           imu_vec3f_t accel,
                           uint32_t dt_us)
{
    float gyro_norm;
    float accel_norm;

    if (!vector_is_finite(gyro) || !vector_is_finite(accel) ||
        dt_us == 0u || dt_us > detector->config.maximum_dt_us) {
        return false;
    }
    gyro_norm = vector_norm(gyro);
    accel_norm = vector_norm(accel);
    return isfinite(gyro_norm) && isfinite(accel_norm) &&
           gyro_norm <= detector->config.maximum_gyro_norm_rad_s &&
           accel_norm <= detector->config.maximum_accel_norm_m_s2;
}

static bool update_welford(imu_vec3f_t sample,
                           uint32_t count,
                           imu_vec3f_t *mean,
                           imu_vec3f_t *m2)
{
    const float inverse_count = 1.0f / (float)count;
    imu_vec3f_t delta;
    imu_vec3f_t delta2;

    delta.x = sample.x - mean->x;
    delta.y = sample.y - mean->y;
    delta.z = sample.z - mean->z;
    mean->x += delta.x * inverse_count;
    mean->y += delta.y * inverse_count;
    mean->z += delta.z * inverse_count;
    delta2.x = sample.x - mean->x;
    delta2.y = sample.y - mean->y;
    delta2.z = sample.z - mean->z;
    m2->x += delta.x * delta2.x;
    m2->y += delta.y * delta2.y;
    m2->z += delta.z * delta2.z;
    return vector_is_finite(*mean) && vector_is_finite(*m2);
}

static bool finish_window(imu_stationary_detector_t *detector,
                          bool *entry_qualified,
                          bool *exit_qualified)
{
    float gyro_variance;
    float accel_variance;
    float accel_mean_norm;
    float jerk_mean_square = 0.0f;
    const float inverse_count =
        1.0f / (float)detector->window_sample_count;

    gyro_variance =
        (detector->gyro_m2.x + detector->gyro_m2.y +
         detector->gyro_m2.z) * inverse_count;
    accel_variance =
        (detector->accel_m2.x + detector->accel_m2.y +
         detector->accel_m2.z) * inverse_count;
    if (detector->window_jerk_count != 0u) {
        jerk_mean_square =
            detector->jerk_square_sum /
            (float)detector->window_jerk_count;
    }
    if (!isfinite(gyro_variance) || !isfinite(accel_variance) ||
        !isfinite(jerk_mean_square)) {
        return false;
    }

    detector->last_gyro_mean_norm_rad_s =
        vector_norm(detector->gyro_mean);
    detector->last_gyro_vibration_rad_s =
        sqrtf(fmaxf(gyro_variance, 0.0f));
    accel_mean_norm = vector_norm(detector->accel_mean);
    detector->last_accel_norm_error_m_s2 =
        fabsf(accel_mean_norm - detector->config.gravity_m_s2);
    detector->last_accel_vibration_m_s2 =
        sqrtf(fmaxf(accel_variance, 0.0f));
    detector->last_jerk_rms_m_s3 =
        sqrtf(fmaxf(jerk_mean_square, 0.0f));

    if (!isfinite(detector->last_gyro_mean_norm_rad_s) ||
        !isfinite(detector->last_gyro_vibration_rad_s) ||
        !isfinite(detector->last_accel_norm_error_m_s2) ||
        !isfinite(detector->last_accel_vibration_m_s2) ||
        !isfinite(detector->last_jerk_rms_m_s3)) {
        return false;
    }

    *entry_qualified =
        detector->last_gyro_mean_norm_rad_s <=
            detector->config.gyro_mean_enter_rad_s &&
        detector->last_gyro_vibration_rad_s <=
            detector->config.gyro_vibration_enter_rad_s &&
        detector->last_accel_norm_error_m_s2 <=
            detector->config.accel_norm_error_enter_m_s2 &&
        detector->last_accel_vibration_m_s2 <=
            detector->config.accel_vibration_enter_m_s2;
    *exit_qualified =
        detector->last_gyro_mean_norm_rad_s <=
            detector->config.gyro_mean_exit_rad_s &&
        detector->last_gyro_vibration_rad_s <=
            detector->config.gyro_vibration_exit_rad_s &&
        detector->last_accel_norm_error_m_s2 <=
            detector->config.accel_norm_error_exit_m_s2 &&
        detector->last_accel_vibration_m_s2 <=
            detector->config.accel_vibration_exit_m_s2;
    return true;
}

bool imu_stationary_detector_init(
    imu_stationary_detector_t *detector,
    const imu_stationary_config_t *config)
{
    if (detector == NULL) {
        return false;
    }
    (void)memset(detector, 0, sizeof(*detector));
    if (!config_is_valid(config)) {
        return false;
    }
    detector->config = *config;
    detector->initialized = true;
    return true;
}

void imu_stationary_detector_reset(imu_stationary_detector_t *detector)
{
    if (detector == NULL || !detector->initialized) {
        return;
    }
    clear_evidence(detector);
}

void imu_stationary_detector_reject(imu_stationary_detector_t *detector)
{
    if (detector == NULL || !detector->initialized) {
        return;
    }
    clear_evidence(detector);
    detector->rejected_sample_count =
        saturating_increment(detector->rejected_sample_count);
}

imu_stationary_update_t imu_stationary_detector_update(
    imu_stationary_detector_t *detector,
    imu_vec3f_t gyro_rad_s,
    imu_vec3f_t specific_force_m_s2,
    uint32_t dt_us)
{
    imu_vec3f_t jerk_delta;
    float dt_s;
    float jerk_norm;
    bool entry_qualified;
    bool exit_qualified;
    bool was_stationary;
    uint32_t completed_window_us;

    if (detector == NULL || !detector->initialized) {
        return IMU_STATIONARY_UPDATE_INVALID;
    }
    if (!input_is_valid(detector, gyro_rad_s,
                        specific_force_m_s2, dt_us)) {
        imu_stationary_detector_reject(detector);
        return IMU_STATIONARY_UPDATE_INVALID;
    }

    detector->window_sample_count++;
    detector->window_elapsed_us =
        saturating_add(detector->window_elapsed_us, dt_us);
    if (!update_welford(gyro_rad_s, detector->window_sample_count,
                         &detector->gyro_mean, &detector->gyro_m2) ||
        !update_welford(specific_force_m_s2,
                         detector->window_sample_count,
                         &detector->accel_mean, &detector->accel_m2)) {
        imu_stationary_detector_reject(detector);
        return IMU_STATIONARY_UPDATE_INVALID;
    }

    if (detector->have_previous_accel) {
        dt_s = (float)dt_us * 1.0e-6f;
        jerk_delta.x =
            specific_force_m_s2.x - detector->previous_accel.x;
        jerk_delta.y =
            specific_force_m_s2.y - detector->previous_accel.y;
        jerk_delta.z =
            specific_force_m_s2.z - detector->previous_accel.z;
        jerk_norm = vector_norm(jerk_delta) / dt_s;
        if (!isfinite(jerk_norm) ||
            !isfinite(detector->jerk_square_sum +
                      jerk_norm * jerk_norm)) {
            imu_stationary_detector_reject(detector);
            return IMU_STATIONARY_UPDATE_INVALID;
        }
        detector->jerk_square_sum += jerk_norm * jerk_norm;
        detector->window_jerk_count++;
    }
    detector->previous_accel = specific_force_m_s2;
    detector->have_previous_accel = true;
    detector->accepted_sample_count =
        saturating_increment(detector->accepted_sample_count);

    if (detector->window_sample_count <
        detector->config.window_sample_count) {
        return IMU_STATIONARY_UPDATE_ACCUMULATING;
    }

    completed_window_us = detector->window_elapsed_us;
    if (!finish_window(detector, &entry_qualified, &exit_qualified)) {
        imu_stationary_detector_reject(detector);
        return IMU_STATIONARY_UPDATE_INVALID;
    }
    detector->completed_window_count =
        saturating_increment(detector->completed_window_count);
    was_stationary = detector->stationary;

    if (detector->stationary) {
        detector->stationary_evidence_us = 0u;
        if (exit_qualified) {
            detector->moving_evidence_us = 0u;
        } else {
            detector->moving_evidence_us =
                saturating_add(detector->moving_evidence_us,
                               completed_window_us);
            if (detector->moving_evidence_us >=
                detector->config.exit_dwell_us) {
                detector->stationary = false;
                detector->moving_evidence_us = 0u;
            }
        }
    } else {
        detector->moving_evidence_us = 0u;
        if (entry_qualified) {
            detector->stationary_evidence_us =
                saturating_add(detector->stationary_evidence_us,
                               completed_window_us);
            if (detector->stationary_evidence_us >=
                detector->config.enter_dwell_us) {
                detector->stationary = true;
                detector->stationary_evidence_us = 0u;
            }
        } else {
            detector->stationary_evidence_us = 0u;
        }
    }
    clear_window(detector, false);

    if (detector->stationary != was_stationary) {
        detector->transition_count =
            saturating_increment(detector->transition_count);
        return detector->stationary ?
               IMU_STATIONARY_UPDATE_ENTERED :
               IMU_STATIONARY_UPDATE_EXITED;
    }
    return detector->stationary ?
           IMU_STATIONARY_UPDATE_STATIONARY :
           IMU_STATIONARY_UPDATE_MOVING;
}

bool imu_stationary_detector_is_stationary(
    const imu_stationary_detector_t *detector)
{
    return detector != NULL && detector->initialized &&
           detector->stationary;
}
