/*
 * SPDX-License-Identifier: MIT
 *
 * Focused numerical qualification for the STM32C5 CORDIC integration branch.
 * The ordinary VQF suite remains the untouched pinned-libm oracle.
 */

#include "imu_vqf.h"
#include "stm32_cordic_math.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define TEST_PI_D 3.14159265358979323846264338327950288

static double quaternion_distance(
    const float first[4],
    const double second[4])
{
    double direct = 0.0;
    double negated = 0.0;
    size_t index;

    for (index = 0u; index < 4u; ++index) {
        const double direct_delta =
            (double)first[index] - second[index];
        const double negated_delta =
            (double)first[index] + second[index];

        direct += direct_delta * direct_delta;
        negated += negated_delta * negated_delta;
    }
    return sqrt(fmin(direct, negated));
}

static void expected_axis_angle(
    const float gyro[3],
    float dt_s,
    double quaternion[4])
{
    const double gx = (double)gyro[0];
    const double gy = (double)gyro[1];
    const double gz = (double)gyro[2];
    const double norm = sqrt(gx * gx + gy * gy + gz * gz);
    const double half = 0.5 * norm * (double)dt_s;
    const double scale = norm > 0.0 ? sin(half) / norm : 0.0;

    quaternion[0] = cos(half);
    quaternion[1] = scale * gx;
    quaternion[2] = scale * gy;
    quaternion[3] = scale * gz;
}

static void test_dense_tiny_gyro_steps(void)
{
    imu_vqf_params_t params;
    uint32_t index;
    double maximum_error = 0.0;

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_bias_enabled = false;

    for (index = 1u; index <= 20000u; ++index) {
        imu_vqf_t filter;
        const float rate =
            (float)index *
            (2000.0f * (float)(TEST_PI_D / 180.0)) /
            20000.0f;
        const float gyro[3] = {
            0.26726124f * rate,
            -0.53452248f * rate,
            0.80178373f * rate,
        };
        float actual[4];
        double expected[4];
        double error;
        imu_vqf_status_t status;

        status = imu_vqf_init(
            &filter, &params, 0.001f, 0.001f);
        assert((status & IMU_VQF_STATUS_FAULT_MASK) == 0u);
        status = imu_vqf_update_gyro(&filter, gyro, 0.001f);
        assert((status & IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert(imu_vqf_get_gyro_propagated_quaternion(
            &filter, actual));

        expected_axis_angle(gyro, 0.001f, expected);
        error = quaternion_distance(actual, expected);
        if (error > maximum_error) {
            maximum_error = error;
        }
    }

    (void)printf(
        "VQF CORDIC small-angle max quaternion error: %.9g\n",
        maximum_error);
    assert(maximum_error < 2.0e-7);
}

static void test_small_angle_segmentation_equivalence(void)
{
    imu_vqf_params_t params;
    imu_vqf_t one_khz;
    imu_vqf_t two_khz;
    const float gyro[3] = {0.4f, -0.7f, 1.1f};
    float one_khz_q[4];
    float two_khz_q[4];
    double two_khz_q_double[4];
    uint32_t index;
    double distance;

    imu_vqf_default_params(&params);
    params.motion_bias_enabled = false;
    params.rest_bias_enabled = false;
    assert((imu_vqf_init(&one_khz, &params, 0.001f, 0.001f) &
            IMU_VQF_STATUS_FAULT_MASK) == 0u);
    assert((imu_vqf_init(&two_khz, &params, 0.0005f, 0.0005f) &
            IMU_VQF_STATUS_FAULT_MASK) == 0u);

    for (index = 0u; index < 1000u; ++index) {
        assert((imu_vqf_update_gyro(
                    &one_khz, gyro, 0.001f) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
    }
    for (index = 0u; index < 2000u; ++index) {
        assert((imu_vqf_update_gyro(
                    &two_khz, gyro, 0.0005f) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
    }

    assert(imu_vqf_get_gyro_propagated_quaternion(
        &one_khz, one_khz_q));
    assert(imu_vqf_get_gyro_propagated_quaternion(
        &two_khz, two_khz_q));
    for (index = 0u; index < 4u; ++index) {
        two_khz_q_double[index] = (double)two_khz_q[index];
    }
    distance = quaternion_distance(one_khz_q, two_khz_q_double);
    (void)printf(
        "VQF CORDIC 1/2 kHz segmentation distance: %.9g\n",
        distance);
    /*
     * This is a long-horizon float segmentation check, not a local
     * approximation-error bound. Leave compiler-portable margin above the
     * measured GCC/Clang result (about 9.8e-6) while remaining tight enough
     * to catch a broken small-angle branch.
     */
    assert(distance < 2.0e-5);
}

static void test_fractional_tilt_near_level(void)
{
    const float accel[3] = {-0.0001f * IMU_VQF_GRAVITY_M_S2,
                            0.0f, IMU_VQF_GRAVITY_M_S2};
    imu_vqf_t filter;
    imu_vqf_status_t status = imu_vqf_init_default_1khz_fixed(
        &filter, NULL, 0.001f, 0.001f);
    assert((status & IMU_VQF_STATUS_FAULT_MASK) == 0u);

    status = imu_vqf_update_accel_reliable(
        &filter, accel, 0.001f, 0.5f, false);
    assert((status & IMU_VQF_STATUS_ACCEL_UPDATED) != 0u);
    assert(fabsf(filter.accel_quat[2] - 0.000025f) < 1.0e-8f);
    assert(fabsf(filter.last_accel_correction_rate_rad_s - 0.05f) < 1.0e-5f);
}

static void test_nonfinite_recovery(void)
{
    const float invalid[] = {NAN, INFINITY, -INFINITY};
    const float gyro[3] = {0.1f, 0.2f, -0.3f};
    const float accel[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    imu_vqf_t filter;
    float q[4];

    assert(imu_vqf_init_default_1khz_fixed(&filter, NULL, 0.001f, 0.001f) &
           IMU_VQF_STATUS_CONFIGURED);
    for (size_t n = 0; n < sizeof(invalid) / sizeof(invalid[0]); ++n) {
        for (size_t i = 0; i < 4; ++i) {
            filter.gyro_quat[i] = invalid[n];
            assert(!imu_vqf_get_gyro_propagated_quaternion(&filter, q));
            assert(imu_vqf_update_gyro(&filter, gyro, 0.001f) &
                   IMU_VQF_STATUS_NUMERIC_RECOVERY);
            assert(imu_vqf_get_gyro_propagated_quaternion(&filter, q));
            filter.accel_quat[i] = invalid[n];
            assert(imu_vqf_update_accel(&filter, accel, 0.001f) &
                   IMU_VQF_STATUS_NUMERIC_RECOVERY);
        }
        for (size_t i = 0; i < 9; ++i) {
            filter.bias_covariance[i] = invalid[n];
            assert(imu_vqf_update_gyro(&filter, gyro, 0.001f) &
                   IMU_VQF_STATUS_NUMERIC_RECOVERY);
            assert(isfinite(filter.bias_covariance[i]));
        }
    }
    filter.gyro_quat[3] = FLT_MAX;
    assert(!imu_vqf_get_gyro_propagated_quaternion(&filter, q));
    assert(imu_vqf_update_gyro(&filter, gyro, 0.001f) & IMU_VQF_STATUS_NUMERIC_RECOVERY);
    assert(imu_vqf_get_gyro_propagated_quaternion(&filter, q));
}

static void test_fractional_tilt_preserves_backend_failure(void)
{
    imu_vqf_t filter;
    const float level[3] = {0.0f, 0.0f, IMU_VQF_GRAVITY_M_S2};
    stm32_cordic_math_test_reset();
    imu_vqf_status_t status = imu_vqf_init_default_1khz_fixed(
        &filter, NULL, 0.001f, 0.001f);
    assert((status & IMU_VQF_STATUS_FAULT_MASK) == 0u);
    status = imu_vqf_update_accel_reliable(&filter, level, 0.001f, 0.5f, false);
    assert((status & IMU_VQF_STATUS_MATH_BACKEND_FAILED) != 0u);
    assert((status & IMU_VQF_STATUS_ACCEL_UPDATED) == 0u);
}

static void test_math_backend_failure_is_explicit_and_sticky(void)
{
    imu_vqf_t filter;
    imu_vqf_diagnostics_t diagnostics;
    const float accel[3] = {1.0f, 0.0f, 9.75f};
    imu_vqf_status_t status;

    stm32_cordic_math_test_reset();
    status = imu_vqf_init_default_1khz_fixed(
        &filter, NULL, 0.001f, 0.001f);
    assert((status & IMU_VQF_STATUS_FAULT_MASK) == 0u);

    status = imu_vqf_update_accel(&filter, accel, 0.001f);
    assert((status & IMU_VQF_STATUS_MATH_BACKEND_FAILED) != 0u);
    assert((status & IMU_VQF_STATUS_ACCEL_UPDATED) == 0u);
    assert(imu_vqf_get_diagnostics(&filter, &diagnostics));
    assert((diagnostics.sticky_status &
            IMU_VQF_STATUS_MATH_BACKEND_FAILED) != 0u);
    assert(diagnostics.rejected_accel_count == 1u);
    assert(diagnostics.accel_update_count == 0u);
    assert(stm32_cordic_math_state() ==
           STM32C5_CORDIC_MATH_FAILED);
    assert(stm32_cordic_math_first_fault() ==
           STM32C5_CORDIC_MATH_FAULT_NOT_INITIALIZED);
}

int main(void)
{
    assert(stm32_cordic_math_init());
    test_dense_tiny_gyro_steps();
    test_small_angle_segmentation_equivalence();
    test_fractional_tilt_near_level();
    test_nonfinite_recovery();
    test_fractional_tilt_preserves_backend_failure();
    test_math_backend_failure_is_explicit_and_sticky();
    (void)puts("imu_vqf CORDIC integration tests passed");
    return 0;
}
