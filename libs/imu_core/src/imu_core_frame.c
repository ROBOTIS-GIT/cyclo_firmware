/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_frame.h"

#include <math.h>
#include <stddef.h>

#include "imu_math_route.h"

#define IMU_QUAT_MIN_NORM_SQUARED (1.0e-20f)
#define IMU_ROTATION_SMALL_ANGLE_RAD (1.0e-4f)

static float clamp_unit(float value)
{
    if (value > 1.0f) {
        return 1.0f;
    }

    if (value < -1.0f) {
        return -1.0f;
    }

    return value;
}

imu_vec3f_t imu_vec3f(float x, float y, float z)
{
    imu_vec3f_t value = {x, y, z};
    return value;
}

imu_vec3f_t imu_vec3f_add(imu_vec3f_t a, imu_vec3f_t b)
{
    return imu_vec3f(a.x + b.x, a.y + b.y, a.z + b.z);
}

imu_vec3f_t imu_vec3f_subtract(imu_vec3f_t a, imu_vec3f_t b)
{
    return imu_vec3f(a.x - b.x, a.y - b.y, a.z - b.z);
}

imu_vec3f_t imu_vec3f_scale(imu_vec3f_t value, float scale)
{
    return imu_vec3f(value.x * scale, value.y * scale, value.z * scale);
}

float imu_vec3f_dot(imu_vec3f_t a, imu_vec3f_t b)
{
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

imu_vec3f_t imu_vec3f_cross(imu_vec3f_t a, imu_vec3f_t b)
{
    return imu_vec3f((a.y * b.z) - (a.z * b.y),
                     (a.z * b.x) - (a.x * b.z),
                     (a.x * b.y) - (a.y * b.x));
}

float imu_vec3f_norm(imu_vec3f_t value)
{
    return sqrtf(imu_vec3f_dot(value, value));
}

bool imu_vec3f_is_finite(imu_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

imu_quatf_t imu_quatf_identity(void)
{
    const imu_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    return identity;
}

imu_quatf_t imu_quatf_conjugate(imu_quatf_t q)
{
    const imu_quatf_t conjugate = {q.w, -q.x, -q.y, -q.z};
    return conjugate;
}

imu_quatf_t imu_quatf_multiply(imu_quatf_t lhs, imu_quatf_t rhs)
{
    imu_quatf_t product;

    product.w = (lhs.w * rhs.w) - (lhs.x * rhs.x) -
                (lhs.y * rhs.y) - (lhs.z * rhs.z);
    product.x = (lhs.w * rhs.x) + (lhs.x * rhs.w) +
                (lhs.y * rhs.z) - (lhs.z * rhs.y);
    product.y = (lhs.w * rhs.y) - (lhs.x * rhs.z) +
                (lhs.y * rhs.w) + (lhs.z * rhs.x);
    product.z = (lhs.w * rhs.z) + (lhs.x * rhs.y) -
                (lhs.y * rhs.x) + (lhs.z * rhs.w);

    return product;
}

bool imu_quatf_is_finite(imu_quatf_t q)
{
    return isfinite(q.w) && isfinite(q.x) &&
           isfinite(q.y) && isfinite(q.z);
}

bool imu_quatf_normalize(const imu_quatf_t *input, imu_quatf_t *output)
{
    float norm_squared;
    float inverse_norm;
    imu_quatf_t normalized;

    if ((input == NULL) || (output == NULL) || !imu_quatf_is_finite(*input)) {
        return false;
    }

    norm_squared = (input->w * input->w) + (input->x * input->x) +
                   (input->y * input->y) + (input->z * input->z);
    if (!isfinite(norm_squared) ||
        (norm_squared <= IMU_QUAT_MIN_NORM_SQUARED)) {
        return false;
    }

    inverse_norm = 1.0f / sqrtf(norm_squared);
    normalized.w = input->w * inverse_norm;
    normalized.x = input->x * inverse_norm;
    normalized.y = input->y * inverse_norm;
    normalized.z = input->z * inverse_norm;
    *output = normalized;
    return true;
}

bool imu_quatf_inverse(const imu_quatf_t *input, imu_quatf_t *output)
{
    float norm_squared;
    float inverse_norm_squared;
    imu_quatf_t inverse;

    if ((input == NULL) || (output == NULL) || !imu_quatf_is_finite(*input)) {
        return false;
    }

    norm_squared = (input->w * input->w) + (input->x * input->x) +
                   (input->y * input->y) + (input->z * input->z);
    if (!isfinite(norm_squared) ||
        (norm_squared <= IMU_QUAT_MIN_NORM_SQUARED)) {
        return false;
    }

    inverse_norm_squared = 1.0f / norm_squared;
    inverse.w = input->w * inverse_norm_squared;
    inverse.x = -input->x * inverse_norm_squared;
    inverse.y = -input->y * inverse_norm_squared;
    inverse.z = -input->z * inverse_norm_squared;
    *output = inverse;
    return true;
}

bool imu_quatf_rotate(const imu_quatf_t *q_to_from,
                      const imu_vec3f_t *value_from,
                      imu_vec3f_t *value_to)
{
    imu_quatf_t q;
    imu_vec3f_t q_vector;
    imu_vec3f_t twice_cross;
    imu_vec3f_t rotated;

    if ((q_to_from == NULL) || (value_from == NULL) || (value_to == NULL) ||
        !imu_vec3f_is_finite(*value_from) ||
        !imu_quatf_normalize(q_to_from, &q)) {
        return false;
    }

    q_vector = imu_vec3f(q.x, q.y, q.z);
    twice_cross = imu_vec3f_scale(imu_vec3f_cross(q_vector, *value_from), 2.0f);
    rotated = imu_vec3f_add(
        *value_from,
        imu_vec3f_add(imu_vec3f_scale(twice_cross, q.w),
                      imu_vec3f_cross(q_vector, twice_cross)));

    if (!imu_vec3f_is_finite(rotated)) {
        return false;
    }

    *value_to = rotated;
    return true;
}

bool imu_quatf_inverse_rotate(const imu_quatf_t *q_to_from,
                              const imu_vec3f_t *value_to,
                              imu_vec3f_t *value_from)
{
    imu_quatf_t inverse;

    if (!imu_quatf_inverse(q_to_from, &inverse)) {
        return false;
    }

    return imu_quatf_rotate(&inverse, value_to, value_from);
}

bool imu_quatf_from_rotation_vector(imu_vec3f_t delta_angle_rad,
                                    imu_quatf_t *output)
{
    float angle_squared;
    float angle;
    float vector_scale;
    imu_quatf_t result;

    if ((output == NULL) || !imu_vec3f_is_finite(delta_angle_rad)) {
        return false;
    }

    angle_squared = imu_vec3f_dot(delta_angle_rad, delta_angle_rad);
    if (!isfinite(angle_squared)) {
        return false;
    }

    angle = sqrtf(angle_squared);
    if (angle < IMU_ROTATION_SMALL_ANGLE_RAD) {
        /*
         * sin(angle/2)/angle and cos(angle/2), retaining the first
         * non-trivial term so tiny increments do not divide by zero.
         */
        vector_scale = 0.5f - (angle_squared / 48.0f);
        result.w = 1.0f - (angle_squared / 8.0f);
    } else {
        const float half_angle = 0.5f * angle;
        float sine;
        float cosine;

        if (!imu_math_sincos_pi(half_angle, &sine, &cosine)) {
            return false;
        }
        vector_scale = sine / angle;
        result.w = cosine;
    }

    result.x = delta_angle_rad.x * vector_scale;
    result.y = delta_angle_rad.y * vector_scale;
    result.z = delta_angle_rad.z * vector_scale;
    return imu_quatf_normalize(&result, output);
}

bool imu_quatf_apply_body_delta(const imu_quatf_t *q_enu_from_flu,
                                imu_vec3f_t delta_angle_flu_rad,
                                imu_quatf_t *q_next_enu_from_flu)
{
    imu_quatf_t current;
    imu_quatf_t delta;
    imu_quatf_t composed;

    if ((q_next_enu_from_flu == NULL) ||
        !imu_quatf_normalize(q_enu_from_flu, &current) ||
        !imu_quatf_from_rotation_vector(delta_angle_flu_rad, &delta)) {
        return false;
    }

    composed = imu_quatf_multiply(current, delta);
    return imu_quatf_normalize(&composed, q_next_enu_from_flu);
}

bool imu_quatf_enu_from_flu_rpy(float roll_rad,
                                float pitch_rad,
                                float yaw_rad,
                                imu_quatf_t *q_enu_from_flu)
{
    float cr;
    float sr;
    float cp;
    float sp;
    float cy;
    float sy;
    imu_quatf_t q;

    if ((q_enu_from_flu == NULL) ||
        !isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_rad)) {
        return false;
    }

    if (!imu_math_sincos_pi(0.5f * roll_rad, &sr, &cr) ||
        !imu_math_sincos_pi(0.5f * pitch_rad, &sp, &cp) ||
        !imu_math_sincos_pi(0.5f * yaw_rad, &sy, &cy)) {
        return false;
    }

    q.w = (cr * cp * cy) + (sr * sp * sy);
    q.x = (sr * cp * cy) - (cr * sp * sy);
    q.y = (cr * sp * cy) + (sr * cp * sy);
    q.z = (cr * cp * sy) - (sr * sp * cy);
    return imu_quatf_normalize(&q, q_enu_from_flu);
}

bool imu_quatf_enu_from_flu_to_rpy(const imu_quatf_t *q_enu_from_flu,
                                   float *roll_rad,
                                   float *pitch_rad,
                                   float *yaw_rad)
{
    imu_quatf_t q;
    float roll;
    float pitch;
    float yaw;
    float sin_pitch;

    if ((roll_rad == NULL) || (pitch_rad == NULL) || (yaw_rad == NULL) ||
        !imu_quatf_normalize(q_enu_from_flu, &q)) {
        return false;
    }

    if (!imu_math_atan2_finite(
            2.0f * ((q.w * q.x) + (q.y * q.z)),
            1.0f - (2.0f * ((q.x * q.x) + (q.y * q.y))),
            &roll)) {
        return false;
    }
    sin_pitch = 2.0f * ((q.w * q.y) - (q.z * q.x));
    if (!imu_math_asin_unit(clamp_unit(sin_pitch), &pitch) ||
        !imu_math_atan2_finite(
            2.0f * ((q.w * q.z) + (q.x * q.y)),
            1.0f - (2.0f * ((q.y * q.y) + (q.z * q.z))),
            &yaw)) {
        return false;
    }

    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        return false;
    }

    *roll_rad = roll;
    *pitch_rad = pitch;
    *yaw_rad = yaw;
    return true;
}

bool imu_frame_flu_to_enu(const imu_quatf_t *q_enu_from_flu,
                          const imu_vec3f_t *value_flu,
                          imu_vec3f_t *value_enu)
{
    return imu_quatf_rotate(q_enu_from_flu, value_flu, value_enu);
}

bool imu_frame_enu_to_flu(const imu_quatf_t *q_enu_from_flu,
                          const imu_vec3f_t *value_enu,
                          imu_vec3f_t *value_flu)
{
    return imu_quatf_inverse_rotate(q_enu_from_flu, value_enu, value_flu);
}
