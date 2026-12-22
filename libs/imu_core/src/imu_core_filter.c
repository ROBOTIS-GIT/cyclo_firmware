/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_filter.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "imu_core_frame.h"

typedef struct {
    uint32_t sample_rate_hz;
    imu_biquad_coefficients_t section[IMU_ANTIALIAS_SECTION_COUNT];
} filter_profile_t;

/*
 * scipy.signal.butter(4, 400, fs=rate, output="sos"), SciPy 1.15.3.
 * Denominator a0 is normalized to one.
 */
#include "imu_core_filter_coefficients.inc"

static const filter_profile_t *profile_for_rate(uint32_t sample_rate_hz)
{
    size_t index;

    for (index = 0u; index < sizeof(profiles) / sizeof(profiles[0]);
         index++) {
        if (profiles[index].sample_rate_hz == sample_rate_hz) {
            return &profiles[index];
        }
    }
    return NULL;
}

bool imu_antialias_filter_init(imu_antialias_filter_t *filter,
                               uint32_t sample_rate_hz)
{
    const filter_profile_t *profile;

    if (filter == NULL) {
        return false;
    }
    memset(filter, 0, sizeof(*filter));
    filter->sample_rate_hz = sample_rate_hz;
    if (sample_rate_hz == UINT32_C(1000) || sample_rate_hz == UINT32_C(1024)) {
        filter->bypass = true;
        filter->initialized = true;
        return true;
    }
    profile = profile_for_rate(sample_rate_hz);
    if (profile == NULL) {
        return false;
    }
    memcpy(filter->coefficients, profile->section,
           sizeof(filter->coefficients));
    filter->initialized = true;
    return true;
}

void imu_antialias_filter_reset(imu_antialias_filter_t *filter)
{
    if (filter == NULL || !filter->initialized) {
        return;
    }
    memset(filter->z1, 0, sizeof(filter->z1));
    memset(filter->z2, 0, sizeof(filter->z2));
    filter->primed = false;
}

static bool rebase_axis(imu_antialias_filter_t *filter,
                        size_t axis,
                        float input_offset,
                        float *output_offset)
{
    size_t section;
    float section_input_offset = input_offset;

    for (section = 0u; section < IMU_ANTIALIAS_SECTION_COUNT; section++) {
        const imu_biquad_coefficients_t *c =
            &filter->coefficients[section];
        const float denominator = 1.0f + c->a1 + c->a2;
        const float numerator = c->b0 + c->b1 + c->b2;
        float section_output_offset;
        float next_z1;
        float next_z2;

        if (!isfinite(denominator) || denominator == 0.0f ||
            !isfinite(numerator)) {
            return false;
        }
        section_output_offset =
            section_input_offset * numerator / denominator;
        next_z1 = filter->z1[axis][section] +
                  section_output_offset -
                  c->b0 * section_input_offset;
        next_z2 = filter->z2[axis][section] +
                  c->b2 * section_input_offset -
                  c->a2 * section_output_offset;
        if (!isfinite(section_output_offset) ||
            !isfinite(next_z1) || !isfinite(next_z2)) {
            return false;
        }
        if (filter->primed) {
            filter->z1[axis][section] = next_z1;
            filter->z2[axis][section] = next_z2;
        }
        section_input_offset = section_output_offset;
    }
    *output_offset = section_input_offset;
    return true;
}

bool imu_antialias_filter_rebase_input(
    imu_antialias_filter_t *filter,
    imu_vec3f_t input_offset,
    imu_vec3f_t *output_offset)
{
    imu_antialias_filter_t candidate;
    imu_vec3f_t candidate_output;

    if (filter == NULL || output_offset == NULL ||
        !filter->initialized || !imu_vec3f_is_finite(input_offset)) {
        return false;
    }
    if (filter->bypass) {
        *output_offset = input_offset;
        return true;
    }

    candidate = *filter;
    if (!rebase_axis(
            &candidate, 0u, input_offset.x, &candidate_output.x) ||
        !rebase_axis(
            &candidate, 1u, input_offset.y, &candidate_output.y) ||
        !rebase_axis(
            &candidate, 2u, input_offset.z, &candidate_output.z) ||
        !imu_vec3f_is_finite(candidate_output)) {
        return false;
    }
    *filter = candidate;
    *output_offset = candidate_output;
    return true;
}

static void prime_axis(imu_antialias_filter_t *filter,
                       size_t axis,
                       float value)
{
    size_t section;

    for (section = 0u; section < IMU_ANTIALIAS_SECTION_COUNT; section++) {
        const imu_biquad_coefficients_t *c =
            &filter->coefficients[section];
        const float output =
            value * (c->b0 + c->b1 + c->b2) /
            (1.0f + c->a1 + c->a2);
        filter->z1[axis][section] = output - c->b0 * value;
        filter->z2[axis][section] = c->b2 * value - c->a2 * output;
        value = output;
    }
}

static float update_axis(imu_antialias_filter_t *filter,
                         size_t axis,
                         float value)
{
    size_t section;

    for (section = 0u; section < IMU_ANTIALIAS_SECTION_COUNT; section++) {
        const imu_biquad_coefficients_t *c =
            &filter->coefficients[section];
        const float output = c->b0 * value + filter->z1[axis][section];
        filter->z1[axis][section] =
            c->b1 * value - c->a1 * output + filter->z2[axis][section];
        filter->z2[axis][section] = c->b2 * value - c->a2 * output;
        value = output;
    }
    return value;
}

bool imu_antialias_filter_update(imu_antialias_filter_t *filter,
                                 imu_vec3f_t input,
                                 imu_vec3f_t *output)
{
    if (filter == NULL || output == NULL || !filter->initialized ||
        !imu_vec3f_is_finite(input)) {
        return false;
    }
    if (filter->bypass) {
        *output = input;
        return true;
    }
    if (!filter->primed) {
        prime_axis(filter, 0u, input.x);
        prime_axis(filter, 1u, input.y);
        prime_axis(filter, 2u, input.z);
        filter->primed = true;
    }
    output->x = update_axis(filter, 0u, input.x);
    output->y = update_axis(filter, 1u, input.y);
    output->z = update_axis(filter, 2u, input.z);
    return imu_vec3f_is_finite(*output);
}
