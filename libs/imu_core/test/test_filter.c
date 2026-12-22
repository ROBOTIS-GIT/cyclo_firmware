/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_filter.h"
#include "imu_core_frame.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "test_cases.h"
#include "test_support.h"

#define FILTER_TEST_PI 3.14159265358979323846f

static void check_profile(uint32_t sample_rate_hz)
{
    imu_antialias_filter_t filter;
    imu_vec3f_t output = {0.0f, 0.0f, 0.0f};
    double input_energy = 0.0;
    double output_energy = 0.0;
    uint32_t index;

    TEST_CHECK(imu_antialias_filter_init(&filter, sample_rate_hz));
    TEST_CHECK(!filter.bypass);
    TEST_CHECK(imu_antialias_filter_update(
        &filter, imu_vec3f(3.0f, -2.0f, 9.0f), &output));
    TEST_VEC_NEAR(output, imu_vec3f(3.0f, -2.0f, 9.0f), 2.0e-5f);

    imu_antialias_filter_reset(&filter);
    for (index = 0u; index < sample_rate_hz * 2u; index++) {
        const float value =
            sinf(2.0f * FILTER_TEST_PI * 800.0f *
                 (float)index / (float)sample_rate_hz);
        TEST_CHECK(imu_antialias_filter_update(
            &filter, imu_vec3f(value, 0.5f * value, -value), &output));
        if (index >= sample_rate_hz) {
            input_energy += (double)value * (double)value;
            output_energy += (double)output.x * (double)output.x;
        }
    }
    TEST_CHECK(input_energy > 1.0);
    TEST_CHECK(sqrt(output_energy / input_energy) < 0.15);
}

static void check_constant_offset_rebase(uint32_t sample_rate_hz)
{
    imu_antialias_filter_t reference;
    imu_antialias_filter_t rebased;
    imu_antialias_filter_t snapshot;
    const imu_vec3f_t offset = {0.031f, -0.017f, 0.009f};
    imu_vec3f_t output_offset;
    imu_vec3f_t reference_output;
    imu_vec3f_t rebased_output;
    uint32_t index;

    TEST_CHECK(imu_antialias_filter_init(&reference, sample_rate_hz));
    for (index = 0u; index < 97u; index++) {
        const float value =
            sinf(0.071f * (float)index) +
            0.2f * cosf(0.193f * (float)index);
        const imu_vec3f_t input = {
            value, -0.5f * value, 0.25f * value
        };

        TEST_CHECK(imu_antialias_filter_update(
            &reference, input, &reference_output));
    }
    rebased = reference;
    snapshot = rebased;
    TEST_CHECK(!imu_antialias_filter_rebase_input(
        &rebased, imu_vec3f(NAN, 0.0f, 0.0f), &output_offset));
    TEST_CHECK(memcmp(&rebased, &snapshot, sizeof(rebased)) == 0);
    TEST_CHECK(imu_antialias_filter_rebase_input(
        &rebased, offset, &output_offset));

    for (index = 97u; index < 197u; index++) {
        const float value =
            sinf(0.071f * (float)index) +
            0.2f * cosf(0.193f * (float)index);
        const imu_vec3f_t input = {
            value, -0.5f * value, 0.25f * value
        };

        TEST_CHECK(imu_antialias_filter_update(
            &reference, input, &reference_output));
        TEST_CHECK(imu_antialias_filter_update(
            &rebased, imu_vec3f_add(input, offset),
            &rebased_output));
        TEST_VEC_NEAR(
            rebased_output,
            imu_vec3f_add(reference_output, output_offset),
            3.0e-6f);
    }
}

void test_filter(void)
{
    imu_antialias_filter_t filter;
    imu_vec3f_t output = {0.0f, 0.0f, 0.0f};

    TEST_CHECK(!imu_antialias_filter_init(NULL, 1000u));
    TEST_CHECK(!imu_antialias_filter_init(&filter, 1234u));
    TEST_CHECK(!imu_antialias_filter_update(NULL,
                                            imu_vec3f(0.0f, 0.0f, 0.0f),
                                            &output));
    memset(&filter, 0, sizeof(filter));
    TEST_CHECK(!imu_antialias_filter_update(&filter,
                                            imu_vec3f(0.0f, 0.0f, 0.0f),
                                            &output));
    imu_antialias_filter_reset(NULL);
    imu_antialias_filter_reset(&filter);

    TEST_CHECK(imu_antialias_filter_init(&filter, 1000u));
    TEST_CHECK(filter.bypass);
    TEST_CHECK(imu_antialias_filter_update(
        &filter, imu_vec3f(1.0f, -2.0f, 3.0f), &output));
    TEST_VEC_NEAR(output, imu_vec3f(1.0f, -2.0f, 3.0f), 0.0f);
    TEST_CHECK(!imu_antialias_filter_update(
        &filter, imu_vec3f(NAN, 0.0f, 0.0f), &output));
    TEST_CHECK(!imu_antialias_filter_update(
        &filter, imu_vec3f(0.0f, 0.0f, 0.0f), NULL));

    check_profile(2000u);
    check_profile(4000u);
    check_profile(8000u);
    check_constant_offset_rebase(1000u);
    check_constant_offset_rebase(2000u);
    check_constant_offset_rebase(4000u);
    check_constant_offset_rebase(8000u);
}
