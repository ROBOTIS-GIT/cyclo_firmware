/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_accel_calibration.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define IMU_ACCEL_CAL_ACCEL_MIN_G          0.85f
#define IMU_ACCEL_CAL_ACCEL_MAX_G          1.15f
#define IMU_ACCEL_CAL_GYRO_MAX_RAD_S       0.0872664626f
#define IMU_ACCEL_CAL_TARGET_AXIS_MIN_G    0.70f
#define IMU_ACCEL_CAL_AUTO_AXIS_MARGIN_G   0.25f
#define IMU_ACCEL_CAL_SAMPLE_COUNT         1024u
#define IMU_ACCEL_CAL_STABLE_TIME_US       500000u
#define IMU_ACCEL_CAL_TIMEOUT_US           10000000u
#define IMU_ACCEL_CAL_SCALE_MIN            0.50f
#define IMU_ACCEL_CAL_SCALE_MAX            1.50f
#define IMU_ACCEL_CAL_PAIR_DELTA_MIN_G     1.50f
#define IMU_ACCEL_CAL_PAIR_DELTA_MAX_G     2.50f

typedef enum {
    IMU_ACCEL_CAL_TIMESTAMP_FIRST = 0,
    IMU_ACCEL_CAL_TIMESTAMP_ADVANCED,
    IMU_ACCEL_CAL_TIMESTAMP_DUPLICATE,
    IMU_ACCEL_CAL_TIMESTAMP_PATHOLOGICAL
} imu_accel_cal_timestamp_result_t;

static bool finite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

static bool pose_to_axis_sign(uint8_t pose, uint8_t *axis, float *sign)
{
    if (axis == NULL || sign == NULL) {
        return false;
    }

    switch (pose) {
    case IMU_ACCEL_CAL_POSE_POS_X:
        *axis = 0u;
        *sign = 1.0f;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_X:
        *axis = 0u;
        *sign = -1.0f;
        return true;
    case IMU_ACCEL_CAL_POSE_POS_Y:
        *axis = 1u;
        *sign = 1.0f;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_Y:
        *axis = 1u;
        *sign = -1.0f;
        return true;
    case IMU_ACCEL_CAL_POSE_POS_Z:
        *axis = 2u;
        *sign = 1.0f;
        return true;
    case IMU_ACCEL_CAL_POSE_NEG_Z:
        *axis = 2u;
        *sign = -1.0f;
        return true;
    default:
        return false;
    }
}

static uint8_t pose_bit(uint8_t pose)
{
    if (pose < IMU_ACCEL_CAL_POSE_POS_X || pose > IMU_ACCEL_CAL_POSE_NEG_Z) {
        return 0u;
    }
    return (uint8_t)(1u << pose);
}

static uint8_t pose_index(uint8_t pose)
{
    return (uint8_t)(pose - 1u);
}

static void reset_sums(imu_accel_calibration_t *cal)
{
    cal->sum_g[0] = 0.0f;
    cal->sum_g[1] = 0.0f;
    cal->sum_g[2] = 0.0f;
    cal->stable_time_us = 0u;
    cal->stable_last_timestamp_us = 0u;
    cal->sample_count = 0u;
}

static imu_accel_cal_timestamp_result_t timestamp_advance(
    uint32_t *last_timestamp_us,
    bool *initialized,
    uint32_t timestamp_us,
    uint32_t *delta_us)
{
    uint32_t delta;

    if (last_timestamp_us == NULL || initialized == NULL || delta_us == NULL) {
        return IMU_ACCEL_CAL_TIMESTAMP_PATHOLOGICAL;
    }

    *delta_us = 0u;
    if (!*initialized) {
        *last_timestamp_us = timestamp_us;
        *initialized = true;
        return IMU_ACCEL_CAL_TIMESTAMP_FIRST;
    }

    delta = timestamp_us - *last_timestamp_us;
    if (delta == 0u) {
        return IMU_ACCEL_CAL_TIMESTAMP_DUPLICATE;
    }
    /*
     * Modular subtraction admits a normal 32-bit timer rollover.  Any single
     * interval longer than the entire pose timeout cannot be useful to this
     * collection and is indistinguishable from a stale/backward timestamp.
     */
    if (delta > IMU_ACCEL_CAL_TIMEOUT_US) {
        return IMU_ACCEL_CAL_TIMESTAMP_PATHOLOGICAL;
    }

    *last_timestamp_us = timestamp_us;
    *delta_us = delta;
    return IMU_ACCEL_CAL_TIMESTAMP_ADVANCED;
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

static uint32_t saturating_increment_u32(uint32_t value)
{
    return (value < UINT32_MAX) ? value + 1u : UINT32_MAX;
}

static bool sums_can_accept_sample(const imu_accel_calibration_t *cal,
                                   const float sample_g[3],
                                   float next_sum_g[3])
{
    uint32_t next_count;
    float maximum_sum;
    float rounding_margin;

    if (cal == NULL || sample_g == NULL || next_sum_g == NULL ||
        cal->sample_count == UINT16_MAX) {
        return false;
    }

    next_count = (uint32_t)cal->sample_count + 1u;
    maximum_sum = IMU_ACCEL_CAL_ACCEL_MAX_G * (float)next_count;
    /*
     * The margin only covers accumulated float roundoff.  The physical bound
     * remains the already-enforced 1.15 g accepted-sample envelope.
     */
    rounding_margin = maximum_sum * (8.0f * FLT_EPSILON);

    for (uint8_t axis = 0u; axis < 3u; axis++) {
        if (!isfinite(cal->sum_g[axis]) || !isfinite(sample_g[axis])) {
            return false;
        }
        next_sum_g[axis] = cal->sum_g[axis] + sample_g[axis];
        if (!isfinite(next_sum_g[axis]) ||
            fabsf(next_sum_g[axis]) > maximum_sum + rounding_margin) {
            return false;
        }
    }
    return true;
}

static bool sample_is_stable(uint8_t pose,
                             float ax,
                             float ay,
                             float az,
                             float gx,
                             float gy,
                             float gz)
{
    float accel[3] = { ax, ay, az };
    float accel_norm;
    float gyro_norm;
    uint8_t axis;
    float sign;

    if (!finite3(ax, ay, az) || !finite3(gx, gy, gz) ||
        !pose_to_axis_sign(pose, &axis, &sign)) {
        return false;
    }

    accel_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
    gyro_norm = sqrtf((gx * gx) + (gy * gy) + (gz * gz));

    return accel_norm >= IMU_ACCEL_CAL_ACCEL_MIN_G &&
           accel_norm <= IMU_ACCEL_CAL_ACCEL_MAX_G &&
           gyro_norm <= IMU_ACCEL_CAL_GYRO_MAX_RAD_S &&
           (accel[axis] * sign) >= IMU_ACCEL_CAL_TARGET_AXIS_MIN_G;
}

static bool detect_pose_from_sample(float ax,
                                    float ay,
                                    float az,
                                    float gx,
                                    float gy,
                                    float gz,
                                    uint8_t *pose)
{
    float accel[3] = { ax, ay, az };
    float abs_accel[3];
    float accel_norm;
    float gyro_norm;
    uint8_t best_axis = 0u;
    uint8_t second_axis = 1u;

    if (pose == NULL || !finite3(ax, ay, az) || !finite3(gx, gy, gz)) {
        return false;
    }

    accel_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
    gyro_norm = sqrtf((gx * gx) + (gy * gy) + (gz * gz));
    if (accel_norm < IMU_ACCEL_CAL_ACCEL_MIN_G ||
        accel_norm > IMU_ACCEL_CAL_ACCEL_MAX_G ||
        gyro_norm > IMU_ACCEL_CAL_GYRO_MAX_RAD_S) {
        return false;
    }

    abs_accel[0] = fabsf(ax);
    abs_accel[1] = fabsf(ay);
    abs_accel[2] = fabsf(az);
    for (uint8_t axis = 1u; axis < 3u; axis++) {
        if (abs_accel[axis] > abs_accel[best_axis]) {
            second_axis = best_axis;
            best_axis = axis;
        } else if (axis != best_axis && abs_accel[axis] > abs_accel[second_axis]) {
            second_axis = axis;
        }
    }

    if (best_axis == second_axis ||
        abs_accel[best_axis] < IMU_ACCEL_CAL_TARGET_AXIS_MIN_G ||
        (abs_accel[best_axis] - abs_accel[second_axis]) < IMU_ACCEL_CAL_AUTO_AXIS_MARGIN_G) {
        return false;
    }

    switch (best_axis) {
    case 0u:
        *pose = (accel[0] >= 0.0f) ? IMU_ACCEL_CAL_POSE_POS_X : IMU_ACCEL_CAL_POSE_NEG_X;
        return true;
    case 1u:
        *pose = (accel[1] >= 0.0f) ? IMU_ACCEL_CAL_POSE_POS_Y : IMU_ACCEL_CAL_POSE_NEG_Y;
        return true;
    case 2u:
        *pose = (accel[2] >= 0.0f) ? IMU_ACCEL_CAL_POSE_POS_Z : IMU_ACCEL_CAL_POSE_NEG_Z;
        return true;
    default:
        return false;
    }
}

static bool calibration_values_are_valid(const float bias_g[3],
                                         const float scale[3],
                                         uint8_t captured_pose_mask)
{
    if (bias_g == NULL || scale == NULL ||
        captured_pose_mask != IMU_ACCEL_CAL_POSE_MASK_ALL) {
        return false;
    }

    for (uint8_t i = 0u; i < 3u; i++) {
        if (!isfinite(bias_g[i]) || !isfinite(scale[i]) ||
            fabsf(bias_g[i]) > IMU_ACCEL_CAL_MAX_ABS_BIAS_G ||
            scale[i] < IMU_ACCEL_CAL_SCALE_MIN ||
            scale[i] > IMU_ACCEL_CAL_SCALE_MAX) {
            return false;
        }
    }

    return true;
}

void imu_accel_calibration_init(imu_accel_calibration_t *cal)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
    imu_accel_calibration_clear(cal);
}

void imu_accel_calibration_clear(imu_accel_calibration_t *cal)
{
    if (cal == NULL) {
        return;
    }

    memset(cal, 0, sizeof(*cal));
    cal->scale[0] = 1.0f;
    cal->scale[1] = 1.0f;
    cal->scale[2] = 1.0f;
}

bool imu_accel_calibration_start_pose(imu_accel_calibration_t *cal, uint8_t pose)
{
    uint8_t axis;
    float sign;
    bool auto_detect;

    if (cal == NULL) {
        return false;
    }
    auto_detect = pose == IMU_ACCEL_CAL_POSE_NONE;
    if (!auto_detect) {
        if (!pose_to_axis_sign(pose, &axis, &sign)) {
            return false;
        }
        (void)axis;
        (void)sign;
    }

    reset_sums(cal);
    cal->attempt_count = 0u;
    cal->elapsed_time_us = 0u;
    cal->last_timestamp_us = 0u;
    cal->last_timestamp_initialized = false;
    cal->current_pose = pose;
    cal->auto_detect_pose = auto_detect;
    cal->status &= (uint8_t)~(IMU_ACCEL_CAL_STATUS_MOTION |
                              IMU_ACCEL_CAL_STATUS_TIMEOUT |
                              IMU_ACCEL_CAL_STATUS_SATURATED |
                              IMU_ACCEL_CAL_STATUS_IMU_OFFLINE |
                              IMU_ACCEL_CAL_STATUS_SOLVE_ERROR);
    cal->status |= IMU_ACCEL_CAL_STATUS_COLLECTING;
    return true;
}

void imu_accel_calibration_reset_evidence(imu_accel_calibration_t *cal)
{
    if (cal == NULL ||
        (cal->status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u) {
        return;
    }

    reset_sums(cal);
    cal->last_timestamp_us = 0u;
    cal->last_timestamp_initialized = false;
    if (cal->auto_detect_pose) {
        cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
    }
    cal->status |= IMU_ACCEL_CAL_STATUS_MOTION;
}

uint8_t imu_accel_calibration_reject_sample(
    imu_accel_calibration_t *cal,
    bool input_saturated,
    bool imu_online)
{
    uint8_t status;

    if (cal == NULL) {
        return 0u;
    }

    imu_accel_calibration_reset_evidence(cal);
    status = cal->status;
    status &= (uint8_t)~(IMU_ACCEL_CAL_STATUS_SATURATED |
                         IMU_ACCEL_CAL_STATUS_IMU_OFFLINE);
    if (input_saturated) {
        status |= IMU_ACCEL_CAL_STATUS_SATURATED;
    }
    if (!imu_online) {
        status |= IMU_ACCEL_CAL_STATUS_IMU_OFFLINE;
    }
    cal->status = status;
    return status;
}

uint8_t imu_accel_calibration_update(imu_accel_calibration_t *cal,
                                     float accel_x_g,
                                     float accel_y_g,
                                     float accel_z_g,
                                     float gyro_x_rad_s,
                                     float gyro_y_rad_s,
                                     float gyro_z_rad_s,
                                     bool input_saturated,
                                     bool imu_online,
                                     uint32_t timestamp_us)
{
    uint8_t status;
    uint8_t active_pose;
    uint32_t elapsed_delta_us;
    imu_accel_cal_timestamp_result_t timestamp_result;

    if (cal == NULL) {
        return 0u;
    }

    status = cal->status;
    status &= (uint8_t)~(IMU_ACCEL_CAL_STATUS_MOTION |
                         IMU_ACCEL_CAL_STATUS_SATURATED |
                         IMU_ACCEL_CAL_STATUS_IMU_OFFLINE);
    if (input_saturated) {
        status |= IMU_ACCEL_CAL_STATUS_SATURATED;
    }
    if (!imu_online) {
        status |= IMU_ACCEL_CAL_STATUS_IMU_OFFLINE;
    }

    if ((status & IMU_ACCEL_CAL_STATUS_COLLECTING) == 0u) {
        cal->status = status;
        return status;
    }

    cal->attempt_count = saturating_increment_u32(cal->attempt_count);
    timestamp_result = timestamp_advance(&cal->last_timestamp_us,
                                         &cal->last_timestamp_initialized,
                                         timestamp_us,
                                         &elapsed_delta_us);
    if (timestamp_result == IMU_ACCEL_CAL_TIMESTAMP_DUPLICATE ||
        timestamp_result == IMU_ACCEL_CAL_TIMESTAMP_PATHOLOGICAL) {
        reset_sums(cal);
        if (cal->auto_detect_pose) {
            cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
        }
        status |= IMU_ACCEL_CAL_STATUS_MOTION;
        if (timestamp_result == IMU_ACCEL_CAL_TIMESTAMP_PATHOLOGICAL) {
            status |= IMU_ACCEL_CAL_STATUS_TIMEOUT;
            status &= (uint8_t)~IMU_ACCEL_CAL_STATUS_COLLECTING;
            cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
            cal->auto_detect_pose = false;
        }
        cal->status = status;
        return status;
    }

    accumulate_time(&cal->elapsed_time_us, elapsed_delta_us);
    if (cal->elapsed_time_us >= IMU_ACCEL_CAL_TIMEOUT_US) {
        reset_sums(cal);
        cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
        cal->auto_detect_pose = false;
        status |= IMU_ACCEL_CAL_STATUS_TIMEOUT;
        status &= (uint8_t)~IMU_ACCEL_CAL_STATUS_COLLECTING;
        cal->status = status;
        return status;
    }

    active_pose = cal->current_pose;

    if (!imu_online || input_saturated) {
        reset_sums(cal);
        if (cal->auto_detect_pose) {
            cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
        }
        status |= IMU_ACCEL_CAL_STATUS_MOTION;
        cal->status = status;
        return status;
    }

    if (cal->auto_detect_pose) {
        uint8_t detected_pose = IMU_ACCEL_CAL_POSE_NONE;
        if (!detect_pose_from_sample(accel_x_g, accel_y_g, accel_z_g,
                                     gyro_x_rad_s, gyro_y_rad_s, gyro_z_rad_s,
                                     &detected_pose) ||
            (active_pose != IMU_ACCEL_CAL_POSE_NONE && detected_pose != active_pose)) {
            reset_sums(cal);
            cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
            status |= IMU_ACCEL_CAL_STATUS_MOTION;
            cal->status = status;
            return status;
        }

        if (active_pose == IMU_ACCEL_CAL_POSE_NONE) {
            cal->current_pose = detected_pose;
            active_pose = detected_pose;
        }
    } else if (!sample_is_stable(active_pose,
                                 accel_x_g, accel_y_g, accel_z_g,
                                 gyro_x_rad_s, gyro_y_rad_s, gyro_z_rad_s)) {
        reset_sums(cal);
        status |= IMU_ACCEL_CAL_STATUS_MOTION;
        cal->status = status;
        return status;
    }

    {
        const float sample_g[3] = { accel_x_g, accel_y_g, accel_z_g };
        float next_sum_g[3];

        if (!sums_can_accept_sample(cal, sample_g, next_sum_g)) {
            reset_sums(cal);
            if (cal->auto_detect_pose) {
                cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
            }
            status |= IMU_ACCEL_CAL_STATUS_MOTION;
            cal->status = status;
            return status;
        }

        if (cal->sample_count != 0u) {
            accumulate_time(&cal->stable_time_us, elapsed_delta_us);
        }
        cal->stable_last_timestamp_us = timestamp_us;
        cal->sum_g[0] = next_sum_g[0];
        cal->sum_g[1] = next_sum_g[1];
        cal->sum_g[2] = next_sum_g[2];
        cal->sample_count++;
    }

    if (cal->sample_count >= IMU_ACCEL_CAL_SAMPLE_COUNT &&
        cal->stable_time_us >= IMU_ACCEL_CAL_STABLE_TIME_US) {
        const float inv_count = 1.0f / (float)cal->sample_count;
        uint8_t idx = pose_index(active_pose);

        cal->pose_avg_g[idx][0] = cal->sum_g[0] * inv_count;
        cal->pose_avg_g[idx][1] = cal->sum_g[1] * inv_count;
        cal->pose_avg_g[idx][2] = cal->sum_g[2] * inv_count;
        cal->captured_pose_mask |= pose_bit(active_pose);
        reset_sums(cal);
        cal->attempt_count = 0u;
        cal->current_pose = IMU_ACCEL_CAL_POSE_NONE;
        cal->auto_detect_pose = false;
        status &= (uint8_t)~(IMU_ACCEL_CAL_STATUS_COLLECTING |
                             IMU_ACCEL_CAL_STATUS_MOTION |
                             IMU_ACCEL_CAL_STATUS_TIMEOUT);
    }

    cal->status = status;
    return status;
}

bool imu_accel_calibration_solve(imu_accel_calibration_t *cal)
{
    imu_accel_calibration_t candidate;
    float bias_g[3];
    float scale[3];

    if (cal == NULL ||
        cal->captured_pose_mask != IMU_ACCEL_CAL_POSE_MASK_ALL) {
        if (cal != NULL) {
            cal->status |= IMU_ACCEL_CAL_STATUS_SOLVE_ERROR;
        }
        return false;
    }

    for (uint8_t axis = 0u; axis < 3u; axis++) {
        uint8_t pos_idx = axis * 2u;
        uint8_t neg_idx = (uint8_t)(pos_idx + 1u);
        float pos = cal->pose_avg_g[pos_idx][axis];
        float neg = cal->pose_avg_g[neg_idx][axis];
        float delta = pos - neg;

        if (!isfinite(pos) || !isfinite(neg) ||
            delta < IMU_ACCEL_CAL_PAIR_DELTA_MIN_G ||
            delta > IMU_ACCEL_CAL_PAIR_DELTA_MAX_G) {
            cal->status |= IMU_ACCEL_CAL_STATUS_SOLVE_ERROR;
            return false;
        }

        bias_g[axis] = (pos + neg) * 0.5f;
        scale[axis] = 2.0f / delta;
    }

    if (!calibration_values_are_valid(bias_g, scale, cal->captured_pose_mask)) {
        cal->status |= IMU_ACCEL_CAL_STATUS_SOLVE_ERROR;
        return false;
    }

    candidate = *cal;
    for (uint8_t i = 0u; i < 3u; i++) {
        candidate.bias_g[i] = bias_g[i];
        candidate.scale[i] = scale[i];
    }
    candidate.status &= (uint8_t)~(IMU_ACCEL_CAL_STATUS_COLLECTING |
                                    IMU_ACCEL_CAL_STATUS_MOTION |
                                    IMU_ACCEL_CAL_STATUS_TIMEOUT |
                                    IMU_ACCEL_CAL_STATUS_SOLVE_ERROR |
                                    IMU_ACCEL_CAL_STATUS_EEP_SAVED);
    candidate.status |= IMU_ACCEL_CAL_STATUS_VALID;
    *cal = candidate;
    return true;
}

bool imu_accel_calibration_set(imu_accel_calibration_t *cal,
                               const float bias_g[3],
                               const float scale[3],
                               uint8_t captured_pose_mask)
{
    imu_accel_calibration_t candidate;
    float candidate_bias_g[3];
    float candidate_scale[3];

    if (cal == NULL || bias_g == NULL || scale == NULL) {
        return false;
    }
    for (uint8_t i = 0u; i < 3u; i++) {
        candidate_bias_g[i] = bias_g[i];
        candidate_scale[i] = scale[i];
    }
    if (!calibration_values_are_valid(candidate_bias_g,
                                      candidate_scale,
                                      captured_pose_mask)) {
        return false;
    }

    imu_accel_calibration_clear(&candidate);
    for (uint8_t i = 0u; i < 3u; i++) {
        candidate.bias_g[i] = candidate_bias_g[i];
        candidate.scale[i] = candidate_scale[i];
    }
    candidate.captured_pose_mask = captured_pose_mask;
    candidate.status = IMU_ACCEL_CAL_STATUS_VALID;
    *cal = candidate;
    return true;
}

void imu_accel_calibration_correct(const imu_accel_calibration_t *cal,
                                   float accel_x_g,
                                   float accel_y_g,
                                   float accel_z_g,
                                   float *out_x_g,
                                   float *out_y_g,
                                   float *out_z_g)
{
    float raw[3] = { accel_x_g, accel_y_g, accel_z_g };
    float corrected[3];
    bool valid = imu_accel_calibration_valid(cal);

    for (uint8_t i = 0u; i < 3u; i++) {
        corrected[i] = valid ? (raw[i] - cal->bias_g[i]) * cal->scale[i] : raw[i];
    }

    if (out_x_g != NULL) {
        *out_x_g = corrected[0];
    }
    if (out_y_g != NULL) {
        *out_y_g = corrected[1];
    }
    if (out_z_g != NULL) {
        *out_z_g = corrected[2];
    }
}

bool imu_accel_calibration_valid(const imu_accel_calibration_t *cal)
{
    return cal != NULL &&
           (cal->status & IMU_ACCEL_CAL_STATUS_VALID) != 0u &&
           calibration_values_are_valid(cal->bias_g,
                                        cal->scale,
                                        cal->captured_pose_mask);
}

uint8_t imu_accel_calibration_get_status(const imu_accel_calibration_t *cal)
{
    return (cal != NULL) ? cal->status : 0u;
}

uint16_t imu_accel_calibration_get_sample_count(const imu_accel_calibration_t *cal)
{
    return (cal != NULL) ? cal->sample_count : 0u;
}

uint8_t imu_accel_calibration_get_current_pose(const imu_accel_calibration_t *cal)
{
    return (cal != NULL) ? cal->current_pose : IMU_ACCEL_CAL_POSE_NONE;
}

uint8_t imu_accel_calibration_get_captured_pose_mask(const imu_accel_calibration_t *cal)
{
    return (cal != NULL) ? cal->captured_pose_mask : 0u;
}

void imu_accel_calibration_get_bias(const imu_accel_calibration_t *cal,
                                    float *bias_x_g,
                                    float *bias_y_g,
                                    float *bias_z_g)
{
    if (bias_x_g != NULL) {
        *bias_x_g = (cal != NULL) ? cal->bias_g[0] : 0.0f;
    }
    if (bias_y_g != NULL) {
        *bias_y_g = (cal != NULL) ? cal->bias_g[1] : 0.0f;
    }
    if (bias_z_g != NULL) {
        *bias_z_g = (cal != NULL) ? cal->bias_g[2] : 0.0f;
    }
}

void imu_accel_calibration_get_scale(const imu_accel_calibration_t *cal,
                                     float *scale_x,
                                     float *scale_y,
                                     float *scale_z)
{
    if (scale_x != NULL) {
        *scale_x = (cal != NULL) ? cal->scale[0] : 1.0f;
    }
    if (scale_y != NULL) {
        *scale_y = (cal != NULL) ? cal->scale[1] : 1.0f;
    }
    if (scale_z != NULL) {
        *scale_z = (cal != NULL) ? cal->scale[2] : 1.0f;
    }
}
