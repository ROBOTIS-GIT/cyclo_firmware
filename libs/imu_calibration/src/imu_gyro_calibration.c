/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_gyro_calibration.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define IMU_GYRO_CAL_ACCEL_MIN_G          0.85f
#define IMU_GYRO_CAL_ACCEL_MAX_G          1.15f
#define IMU_GYRO_CAL_SAMPLE_COUNT         1024u
#define IMU_GYRO_CAL_STABLE_TIME_US       800000u
#define IMU_GYRO_CAL_TIMEOUT_US           5000000u

static bool finite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

static bool bias_is_acceptable(float x, float y, float z)
{
    const float max_norm = IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S;
    float norm_squared;

    if (!finite3(x, y, z) ||
        fabsf(x) > max_norm ||
        fabsf(y) > max_norm ||
        fabsf(z) > max_norm) {
        return false;
    }

    /*
     * The per-axis checks above make this square sum overflow-safe in float
     * and avoid software-emulated double arithmetic on the target MCU.
     */
    norm_squared = (x * x) + (y * y) + (z * z);
    return isfinite(norm_squared) &&
           norm_squared <= (max_norm * max_norm);
}

static bool canonicalize_restored_bias(float x,
                                       float y,
                                       float z,
                                       float *canonical_x,
                                       float *canonical_y,
                                       float *canonical_z)
{
    const float max_norm = IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S;
    const float restore_max_norm =
        max_norm + IMU_GYRO_CAL_Q20_RESTORE_NORM_TOLERANCE_RAD_S;
    float norm_squared;
    float scale;

    if (canonical_x == NULL || canonical_y == NULL ||
        canonical_z == NULL || !finite3(x, y, z) ||
        fabsf(x) > restore_max_norm ||
        fabsf(y) > restore_max_norm ||
        fabsf(z) > restore_max_norm) {
        return false;
    }

    norm_squared = (x * x) + (y * y) + (z * z);
    if (!isfinite(norm_squared) ||
        norm_squared > (restore_max_norm * restore_max_norm)) {
        return false;
    }

    if (norm_squared > (max_norm * max_norm)) {
        const float original_x = x;
        const float original_y = y;
        const float original_z = z;

        /*
         * This path is only for the rigorously bounded Q20 round-trip error.
         * Walk the scale inward by a bounded number of float steps. Two steps
         * are sufficient for correctly rounded operations; four retain a
         * fail-closed margin for target-library rounding differences.
         */
        scale = max_norm / sqrtf(norm_squared);
        if (!isfinite(scale) || scale <= 0.0f || scale >= 1.0f) {
            return false;
        }
        for (uint8_t attempt = 0u; attempt < 4u; attempt++) {
            scale = nextafterf(scale, 0.0f);
            x = original_x * scale;
            y = original_y * scale;
            z = original_z * scale;
            if (bias_is_acceptable(x, y, z)) {
                break;
            }
        }
    }

    if (!bias_is_acceptable(x, y, z)) {
        return false;
    }
    *canonical_x = x;
    *canonical_y = y;
    *canonical_z = z;
    return true;
}

static void saturating_increment_u32(uint32_t *value)
{
    if (value != NULL && *value != UINT32_MAX) {
        (*value)++;
    }
}

static void clear_accumulator(imu_gyro_calibration_t *cal)
{
    cal->sum_x_rad_s = 0.0f;
    cal->sum_y_rad_s = 0.0f;
    cal->sum_z_rad_s = 0.0f;
    cal->sum_x_compensation_rad_s = 0.0f;
    cal->sum_y_compensation_rad_s = 0.0f;
    cal->sum_z_compensation_rad_s = 0.0f;
    cal->stable_time_us = 0u;
    cal->stable_last_timestamp_us = 0u;
    cal->sample_count = 0u;
    cal->stable_timestamp_initialized = false;
}

static bool timestamp_advance(uint32_t *last_timestamp_us,
                              bool *initialized,
                              uint32_t timestamp_us,
                              uint32_t *delta_us)
{
    uint32_t delta;

    if (last_timestamp_us == NULL || initialized == NULL ||
        delta_us == NULL) {
        return false;
    }
    if (!*initialized) {
        *last_timestamp_us = timestamp_us;
        *initialized = true;
        *delta_us = 0u;
        return true;
    }

    delta = timestamp_us - *last_timestamp_us;
    *last_timestamp_us = timestamp_us;
    *delta_us = 0u;
    if (delta == 0u ||
        delta > IMU_GYRO_CAL_MAX_SAMPLE_INTERVAL_US) {
        return false;
    }
    *delta_us = delta;
    return true;
}

static void accumulate_time(uint32_t *value_us, uint32_t delta_us)
{
    if (value_us == NULL) {
        return;
    }
    if ((UINT32_MAX - *value_us) < delta_us) {
        *value_us = UINT32_MAX;
    } else {
        *value_us += delta_us;
    }
}

static bool checked_time_sum(uint32_t value_us,
                             uint32_t delta_us,
                             uint32_t *result_us)
{
    if (result_us == NULL ||
        (UINT32_MAX - value_us) < delta_us) {
        return false;
    }
    *result_us = value_us + delta_us;
    return true;
}

static bool compensated_add(float sum,
                            float compensation,
                            float value,
                            float *new_sum,
                            float *new_compensation)
{
    float adjusted;
    float result;
    float result_compensation;

    if (new_sum == NULL || new_compensation == NULL ||
        !isfinite(sum) || !isfinite(compensation) ||
        !isfinite(value)) {
        return false;
    }

    adjusted = value - compensation;
    result = sum + adjusted;
    result_compensation = (result - sum) - adjusted;
    if (!isfinite(adjusted) || !isfinite(result) ||
        !isfinite(result_compensation)) {
        return false;
    }

    *new_sum = result;
    *new_compensation = result_compensation;
    return true;
}

static bool sample_is_stable(float gx, float gy, float gz, float ax, float ay, float az)
{
    float accel_norm;

    if (!finite3(gx, gy, gz) || !finite3(ax, ay, az)) {
        return false;
    }

    accel_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));

    return accel_norm >= IMU_GYRO_CAL_ACCEL_MIN_G &&
           accel_norm <= IMU_GYRO_CAL_ACCEL_MAX_G &&
           bias_is_acceptable(gx, gy, gz);
}

static uint8_t reject_calibration_sample(
    imu_gyro_calibration_t *cal,
    uint8_t status)
{
    clear_accumulator(cal);
    status |= IMU_GYRO_CAL_STATUS_MOTION;
    if (cal->elapsed_time_us >= IMU_GYRO_CAL_TIMEOUT_US) {
        status |= IMU_GYRO_CAL_STATUS_TIMEOUT;
    }
    cal->status = status;
    return status;
}

void imu_gyro_calibration_init(imu_gyro_calibration_t *cal)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
}

void imu_gyro_calibration_start(imu_gyro_calibration_t *cal)
{
    if (cal == NULL) {
        return;
    }

    cal->bias_x_rad_s = 0.0f;
    cal->bias_y_rad_s = 0.0f;
    cal->bias_z_rad_s = 0.0f;
    cal->attempt_count = 0u;
    cal->elapsed_time_us = 0u;
    cal->last_timestamp_us = 0u;
    cal->timestamp_initialized = false;
    clear_accumulator(cal);
    cal->status = IMU_GYRO_CAL_STATUS_CALIBRATING;
}

void imu_gyro_calibration_clear_bias(imu_gyro_calibration_t *cal)
{
    if (cal == NULL) {
        return;
    }

    cal->bias_x_rad_s = 0.0f;
    cal->bias_y_rad_s = 0.0f;
    cal->bias_z_rad_s = 0.0f;
    cal->attempt_count = 0u;
    cal->elapsed_time_us = 0u;
    cal->last_timestamp_us = 0u;
    cal->timestamp_initialized = false;
    clear_accumulator(cal);
    cal->status = 0u;
}

void imu_gyro_calibration_reset_evidence(imu_gyro_calibration_t *cal)
{
    if (cal == NULL ||
        (cal->status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u) {
        return;
    }

    clear_accumulator(cal);
    cal->last_timestamp_us = 0u;
    cal->timestamp_initialized = false;
    cal->status |= IMU_GYRO_CAL_STATUS_MOTION;
}

bool imu_gyro_calibration_set_bias(imu_gyro_calibration_t *cal,
                                   float bias_x_rad_s,
                                   float bias_y_rad_s,
                                   float bias_z_rad_s)
{
    float canonical_x;
    float canonical_y;
    float canonical_z;

    if (cal == NULL ||
        !canonicalize_restored_bias(
            bias_x_rad_s, bias_y_rad_s, bias_z_rad_s,
            &canonical_x, &canonical_y, &canonical_z)) {
        return false;
    }

    cal->bias_x_rad_s = canonical_x;
    cal->bias_y_rad_s = canonical_y;
    cal->bias_z_rad_s = canonical_z;
    cal->attempt_count = 0u;
    cal->elapsed_time_us = 0u;
    cal->last_timestamp_us = 0u;
    cal->timestamp_initialized = false;
    clear_accumulator(cal);
    cal->status = IMU_GYRO_CAL_STATUS_VALID;
    return true;
}

uint8_t imu_gyro_calibration_update(imu_gyro_calibration_t *cal,
                                    float gyro_x_rad_s,
                                    float gyro_y_rad_s,
                                    float gyro_z_rad_s,
                                    float accel_x_g,
                                    float accel_y_g,
                                    float accel_z_g,
                                    bool input_saturated,
                                    uint32_t timestamp_us)
{
    uint8_t status;
    uint32_t elapsed_delta_us;
    uint32_t stable_delta_us;
    uint32_t new_stable_time_us;
    uint16_t new_sample_count;
    float new_sum_x;
    float new_sum_y;
    float new_sum_z;
    float new_compensation_x;
    float new_compensation_y;
    float new_compensation_z;

    if (cal == NULL) {
        return 0u;
    }

    status = cal->status;
    status &= (uint8_t)~(IMU_GYRO_CAL_STATUS_MOTION | IMU_GYRO_CAL_STATUS_SATURATED);
    if (input_saturated) {
        status |= IMU_GYRO_CAL_STATUS_SATURATED;
    }

    if ((status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u) {
        cal->status = status;
        return status;
    }

    saturating_increment_u32(&cal->attempt_count);
    if (!timestamp_advance(&cal->last_timestamp_us,
                           &cal->timestamp_initialized,
                           timestamp_us,
                           &elapsed_delta_us)) {
        /*
         * No independent clock is available through this API. Treat an
         * unusable sample clock as a timing failure immediately rather than
         * allowing CALIBRATING to remain silently live forever.
         */
        status |= IMU_GYRO_CAL_STATUS_TIMEOUT;
        return reject_calibration_sample(cal, status);
    }
    accumulate_time(&cal->elapsed_time_us, elapsed_delta_us);

    if (!sample_is_stable(gyro_x_rad_s, gyro_y_rad_s, gyro_z_rad_s,
                          accel_x_g, accel_y_g, accel_z_g) || input_saturated) {
        return reject_calibration_sample(cal, status);
    }

    stable_delta_us =
        cal->stable_timestamp_initialized ? elapsed_delta_us : 0u;
    if (cal->sample_count == UINT16_MAX ||
        !checked_time_sum(cal->stable_time_us,
                          stable_delta_us,
                          &new_stable_time_us) ||
        !compensated_add(cal->sum_x_rad_s,
                         cal->sum_x_compensation_rad_s,
                         gyro_x_rad_s,
                         &new_sum_x,
                         &new_compensation_x) ||
        !compensated_add(cal->sum_y_rad_s,
                         cal->sum_y_compensation_rad_s,
                         gyro_y_rad_s,
                         &new_sum_y,
                         &new_compensation_y) ||
        !compensated_add(cal->sum_z_rad_s,
                         cal->sum_z_compensation_rad_s,
                         gyro_z_rad_s,
                         &new_sum_z,
                         &new_compensation_z)) {
        return reject_calibration_sample(cal, status);
    }

    new_sample_count = (uint16_t)(cal->sample_count + 1u);
    cal->sum_x_rad_s = new_sum_x;
    cal->sum_y_rad_s = new_sum_y;
    cal->sum_z_rad_s = new_sum_z;
    cal->sum_x_compensation_rad_s = new_compensation_x;
    cal->sum_y_compensation_rad_s = new_compensation_y;
    cal->sum_z_compensation_rad_s = new_compensation_z;
    cal->stable_time_us = new_stable_time_us;
    cal->stable_last_timestamp_us = timestamp_us;
    cal->stable_timestamp_initialized = true;
    cal->sample_count = new_sample_count;

    if (cal->sample_count >= IMU_GYRO_CAL_SAMPLE_COUNT &&
        cal->stable_time_us >= IMU_GYRO_CAL_STABLE_TIME_US) {
        const float inv_count = 1.0f / (float)cal->sample_count;
        const float new_bias_x = cal->sum_x_rad_s * inv_count;
        const float new_bias_y = cal->sum_y_rad_s * inv_count;
        const float new_bias_z = cal->sum_z_rad_s * inv_count;

        if (!bias_is_acceptable(
                new_bias_x, new_bias_y, new_bias_z)) {
            return reject_calibration_sample(cal, status);
        }

        cal->bias_x_rad_s = new_bias_x;
        cal->bias_y_rad_s = new_bias_y;
        cal->bias_z_rad_s = new_bias_z;
        clear_accumulator(cal);
        status &= (uint8_t)~(IMU_GYRO_CAL_STATUS_CALIBRATING |
                             IMU_GYRO_CAL_STATUS_MOTION |
                             IMU_GYRO_CAL_STATUS_TIMEOUT);
        status |= IMU_GYRO_CAL_STATUS_VALID;
    } else if (cal->elapsed_time_us >= IMU_GYRO_CAL_TIMEOUT_US) {
        status |= IMU_GYRO_CAL_STATUS_TIMEOUT;
    }

    cal->status = status;
    return status;
}

void imu_gyro_calibration_get_bias(const imu_gyro_calibration_t *cal,
                                   float *bias_x_rad_s,
                                   float *bias_y_rad_s,
                                   float *bias_z_rad_s)
{
    if (bias_x_rad_s != NULL) {
        *bias_x_rad_s = (cal != NULL) ? cal->bias_x_rad_s : 0.0f;
    }
    if (bias_y_rad_s != NULL) {
        *bias_y_rad_s = (cal != NULL) ? cal->bias_y_rad_s : 0.0f;
    }
    if (bias_z_rad_s != NULL) {
        *bias_z_rad_s = (cal != NULL) ? cal->bias_z_rad_s : 0.0f;
    }
}

bool imu_gyro_calibration_bias_valid(const imu_gyro_calibration_t *cal)
{
    return cal != NULL &&
           (cal->status & IMU_GYRO_CAL_STATUS_VALID) != 0u &&
           bias_is_acceptable(cal->bias_x_rad_s,
                              cal->bias_y_rad_s,
                              cal->bias_z_rad_s);
}

uint8_t imu_gyro_calibration_get_status(const imu_gyro_calibration_t *cal)
{
    return (cal != NULL) ? cal->status : 0u;
}

uint16_t imu_gyro_calibration_get_sample_count(const imu_gyro_calibration_t *cal)
{
    return (cal != NULL) ? cal->sample_count : 0u;
}
