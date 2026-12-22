/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_gyro_calibration.h"

#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_EPSILON 0.000001f
#define CAL_SAMPLES 1024u
#define CAL_1600HZ_SAMPLES 1281u
#define SAMPLE_PERIOD_1600HZ_US 625u
#define CAL_8000HZ_SAMPLES 6401u
#define SAMPLE_PERIOD_8000HZ_US 125u
#define TIMEOUT_1600HZ_SAMPLES 8001u

static void require_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void require_near(float actual, float expected, float epsilon, const char *message)
{
    if (fabsf(actual - expected) > epsilon) {
        fprintf(stderr, "FAIL: %s actual=%f expected=%f\n",
                message, (double)actual, (double)expected);
        exit(1);
    }
}

static void require_set_bias_rejected_atomically(
    imu_gyro_calibration_t *cal,
    float bias_x_rad_s,
    float bias_y_rad_s,
    float bias_z_rad_s,
    const char *message)
{
    imu_gyro_calibration_t before = *cal;

    require_true(
        !imu_gyro_calibration_set_bias(
            cal, bias_x_rad_s, bias_y_rad_s, bias_z_rad_s),
        message);
    require_true(memcmp(cal, &before, sizeof(*cal)) == 0, message);
}

static int32_t q20_from_float(float value)
{
    const float scaled = value * 1048576.0f;

    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static float q20_round_trip(float value)
{
    return (float)q20_from_float(value) / 1048576.0f;
}

static float vector_norm(float x, float y, float z)
{
    return sqrtf((x * x) + (y * y) + (z * z));
}

static void test_stable_bias_converges(void)
{
    imu_gyro_calibration_t cal;
    float bx;
    float by;
    float bz;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_1600HZ_SAMPLES; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.010f, -0.020f, 0.030f,
                                             0.0f, 0.0f, 1.0f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_VALID) != 0u, "bias valid after stable window");
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u, "calibration stops after success");
    require_true(imu_gyro_calibration_bias_valid(&cal), "valid helper");
    imu_gyro_calibration_get_bias(&cal, &bx, &by, &bz);
    require_near(bx, 0.010f, TEST_EPSILON, "bias x");
    require_near(by, -0.020f, TEST_EPSILON, "bias y");
    require_near(bz, 0.030f, TEST_EPSILON, "bias z");
}

static void test_boundary_bias_converges(void)
{
    imu_gyro_calibration_t cal;
    float bx;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_1600HZ_SAMPLES; i++) {
        status = imu_gyro_calibration_update(
            &cal,
            IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            false,
            (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) != 0u,
        "stationary boundary bias converges without sum drift");
    imu_gyro_calibration_get_bias(&cal, &bx, NULL, NULL);
    require_near(
        bx, IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, TEST_EPSILON,
        "boundary bias remains inside physical acceptance norm");
}

static void test_motion_prevents_calibration(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_SAMPLES * 2u; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.20f, 0.0f, 0.0f,
                                             0.0f, 0.0f, 1.0f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_VALID) == 0u, "moving gyro does not calibrate");
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u, "still calibrating after motion");
    require_true((status & IMU_GYRO_CAL_STATUS_MOTION) != 0u, "motion status set");
    require_true(imu_gyro_calibration_get_sample_count(&cal) == 0u, "motion clears sample count");
}

static void test_sample_count_alone_does_not_finish(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.010f, -0.020f, 0.030f,
                                             0.0f, 0.0f, 1.0f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_8000HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_VALID) == 0u,
                 "1024 samples at 8 kHz do not finish before stable time");
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u,
                 "still calibrating before stable time");

    for (uint16_t i = CAL_SAMPLES; i < CAL_8000HZ_SAMPLES; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.010f, -0.020f, 0.030f,
                                             0.0f, 0.0f, 1.0f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_8000HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_VALID) != 0u,
                 "8 kHz calibration completes after stable time");
}

static void test_bad_accel_prevents_calibration(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_SAMPLES; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.0f, 0.0f, 0.0f,
                                             0.0f, 0.0f, 1.3f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_VALID) == 0u, "bad accel does not calibrate");
    require_true((status & IMU_GYRO_CAL_STATUS_MOTION) != 0u, "bad accel sets motion status");
}

static void test_timeout(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < TIMEOUT_1600HZ_SAMPLES; i++) {
        status = imu_gyro_calibration_update(&cal,
                                             0.20f, 0.0f, 0.0f,
                                             0.0f, 0.0f, 1.0f,
                                             false,
                                             (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    require_true((status & IMU_GYRO_CAL_STATUS_TIMEOUT) != 0u, "timeout status set");
    require_true((status & IMU_GYRO_CAL_STATUS_VALID) == 0u, "timeout does not mark valid");
}

static void test_clear_and_restart(void)
{
    imu_gyro_calibration_t cal;
    float bx;
    uint8_t status;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_1600HZ_SAMPLES; i++) {
        (void)imu_gyro_calibration_update(&cal,
                                          0.010f, 0.0f, 0.0f,
                                          0.0f, 0.0f, 1.0f,
                                          false,
                                          (uint32_t)(i + 1u) * SAMPLE_PERIOD_1600HZ_US);
    }

    imu_gyro_calibration_clear_bias(&cal);
    status = imu_gyro_calibration_get_status(&cal);
    imu_gyro_calibration_get_bias(&cal, &bx, NULL, NULL);
    require_true(status == 0u, "clear status");
    require_near(bx, 0.0f, TEST_EPSILON, "clear bias");

    imu_gyro_calibration_start(&cal);
    status = imu_gyro_calibration_get_status(&cal);
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u, "restart calibrating");
}

static void test_saturated_input(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    status = imu_gyro_calibration_update(&cal,
                                         0.0f, 0.0f, 0.0f,
                                         0.0f, 0.0f, 1.0f,
                                         true,
                                         SAMPLE_PERIOD_1600HZ_US);

    require_true((status & IMU_GYRO_CAL_STATUS_SATURATED) != 0u, "saturated status");
    require_true((status & IMU_GYRO_CAL_STATUS_VALID) == 0u, "saturated input not accepted");
}

static void test_init_is_idle(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status;

    imu_gyro_calibration_init(&cal);
    status = imu_gyro_calibration_get_status(&cal);
    require_true(status == 0u, "init leaves calibration idle");
    require_true(!imu_gyro_calibration_bias_valid(&cal), "init has no valid bias");
    require_true(imu_gyro_calibration_get_sample_count(&cal) == 0u, "init has no samples");
}

static void test_set_bias_skips_calibration(void)
{
    imu_gyro_calibration_t cal;
    float bx;
    float by;
    float bz;
    uint8_t status;

    imu_gyro_calibration_init(&cal);
    require_true(imu_gyro_calibration_set_bias(&cal, 0.011f, -0.022f, 0.033f),
                 "set stored bias");

    status = imu_gyro_calibration_get_status(&cal);
    require_true((status & IMU_GYRO_CAL_STATUS_VALID) != 0u, "stored bias valid");
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u,
                 "stored bias not calibrating");
    require_true(imu_gyro_calibration_get_sample_count(&cal) == 0u,
                 "stored bias has no startup samples");

    status = imu_gyro_calibration_update(&cal,
                                         0.20f, 0.0f, 0.0f,
                                         0.0f, 0.0f, 1.0f,
                                         false,
                                         SAMPLE_PERIOD_1600HZ_US);
    require_true((status & IMU_GYRO_CAL_STATUS_VALID) != 0u,
                 "stored bias remains valid while moving");
    require_true((status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u,
                 "stored bias does not restart calibration");
    imu_gyro_calibration_get_bias(&cal, &bx, &by, &bz);
    require_near(bx, 0.011f, TEST_EPSILON, "stored bias x");
    require_near(by, -0.022f, TEST_EPSILON, "stored bias y");
    require_near(bz, 0.033f, TEST_EPSILON, "stored bias z");
}

static void test_set_bias_rejects_unphysical_atomically(void)
{
    imu_gyro_calibration_t cal;
    const float vector_component =
        IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S * 0.8f;
    const float restore_reject_norm =
        nextafterf(
            IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S +
                IMU_GYRO_CAL_Q20_RESTORE_NORM_TOLERANCE_RAD_S,
            INFINITY);

    imu_gyro_calibration_init(&cal);
    require_true(
        imu_gyro_calibration_set_bias(
            &cal, IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, 0.0f, 0.0f),
        "set bias accepts the exact physical norm boundary");
    require_true(imu_gyro_calibration_bias_valid(&cal),
                 "boundary restored bias is valid");

    require_set_bias_rejected_atomically(
        &cal,
        restore_reject_norm,
        0.0f, 0.0f,
        "set bias rejects above the Q20 restoration allowance atomically");
    require_set_bias_rejected_atomically(
        &cal, -restore_reject_norm,
        0.0f, 0.0f,
        "set bias rejects below the negative restoration allowance atomically");
    require_set_bias_rejected_atomically(
        &cal, vector_component, vector_component, 0.0f,
        "set bias enforces vector norm rather than per-axis bounds");
    require_set_bias_rejected_atomically(
        &cal, FLT_MAX, 0.0f, 0.0f,
        "set bias rejects maximum finite corruption atomically");
    require_set_bias_rejected_atomically(
        &cal, NAN, 0.0f, 0.0f,
        "set bias rejects NaN x atomically");
    require_set_bias_rejected_atomically(
        &cal, 0.0f, NAN, 0.0f,
        "set bias rejects NaN y atomically");
    require_set_bias_rejected_atomically(
        &cal, 0.0f, 0.0f, NAN,
        "set bias rejects NaN z atomically");
    require_set_bias_rejected_atomically(
        &cal, INFINITY, 0.0f, 0.0f,
        "set bias rejects infinity atomically");
}

static void test_q20_boundary_round_trip_is_canonicalized(void)
{
    imu_gyro_calibration_t cal;
    float stored_x;
    float stored_y;
    float stored_z;
    const float diagonal_component =
        IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S / sqrtf(3.0f);
    const float cases[][3] = {
        {IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, 0.0f, 0.0f},
        {-IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, 0.0f, 0.0f},
        {0.0f, IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, 0.0f},
        {0.0f, 0.0f, -IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S},
        {diagonal_component, diagonal_component, diagonal_component},
        {-diagonal_component, diagonal_component, -diagonal_component}
    };

    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++) {
        const float restored_x = q20_round_trip(cases[i][0]);
        const float restored_y = q20_round_trip(cases[i][1]);
        const float restored_z = q20_round_trip(cases[i][2]);

        imu_gyro_calibration_init(&cal);
        require_true(
            imu_gyro_calibration_set_bias(
                &cal, restored_x, restored_y, restored_z),
            "Q20 boundary round trip is accepted");
        require_true(
            imu_gyro_calibration_bias_valid(&cal),
            "Q20 boundary round trip remains valid after canonicalization");
        imu_gyro_calibration_get_bias(
            &cal, &stored_x, &stored_y, &stored_z);
        require_true(
            vector_norm(stored_x, stored_y, stored_z) <=
                IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S,
            "Q20 boundary round trip is canonicalized inside physical bound");
    }

    /*
     * Exercise component-wise rounding over a deterministic lattice of
     * boundary directions, including directions where all three components
     * round away from zero.
     */
    for (int32_t ix = -5; ix <= 5; ix++) {
        for (int32_t iy = -5; iy <= 5; iy++) {
            for (int32_t iz = -5; iz <= 5; iz++) {
                float direction_norm;
                float restored_x;
                float restored_y;
                float restored_z;

                if (ix == 0 && iy == 0 && iz == 0) {
                    continue;
                }
                direction_norm = sqrtf(
                    ((float)ix * (float)ix) +
                    ((float)iy * (float)iy) +
                    ((float)iz * (float)iz));
                restored_x = q20_round_trip(
                    IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S *
                    (float)ix / direction_norm);
                restored_y = q20_round_trip(
                    IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S *
                    (float)iy / direction_norm);
                restored_z = q20_round_trip(
                    IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S *
                    (float)iz / direction_norm);

                imu_gyro_calibration_init(&cal);
                if (!imu_gyro_calibration_set_bias(
                        &cal, restored_x, restored_y, restored_z)) {
                    fprintf(
                        stderr,
                        "FAIL: Q20 boundary direction (%ld, %ld, %ld) "
                        "is accepted\n",
                        (long)ix, (long)iy, (long)iz);
                    exit(1);
                }
                imu_gyro_calibration_get_bias(
                    &cal, &stored_x, &stored_y, &stored_z);
                require_true(
                    imu_gyro_calibration_bias_valid(&cal) &&
                        vector_norm(stored_x, stored_y, stored_z) <=
                            IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S,
                    "Q20 boundary direction is canonical and valid");
            }
        }
    }
}

static void test_duplicate_and_pathological_timestamps_fail_closed(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;
    uint32_t timestamp_us = 100000u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint32_t i = 0u; i < 70000u; i++) {
        status = imu_gyro_calibration_update(
            &cal,
            0.01f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            false, timestamp_us);
    }
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            (status & IMU_GYRO_CAL_STATUS_MOTION) != 0u &&
            (status & IMU_GYRO_CAL_STATUS_TIMEOUT) != 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "duplicate timestamps cannot accumulate and report timing failure");

    status = imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false,
        timestamp_us + IMU_GYRO_CAL_MAX_SAMPLE_INTERVAL_US + 1u);
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "large forward timestamp gap cannot complete calibration");

    timestamp_us += IMU_GYRO_CAL_MAX_SAMPLE_INTERVAL_US + 1u;
    for (uint16_t i = 0u; i < 16u; i++) {
        timestamp_us += SAMPLE_PERIOD_1600HZ_US;
        (void)imu_gyro_calibration_update(
            &cal,
            0.01f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            false, timestamp_us);
    }
    require_true(
        imu_gyro_calibration_get_sample_count(&cal) == 16u,
        "valid timing can rebuild evidence after a gap");

    status = imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, timestamp_us - 1u);
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            (status & IMU_GYRO_CAL_STATUS_MOTION) != 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "backward timestamp discards stationary evidence");

    timestamp_us -= 1u;
    for (uint16_t i = 0u; i < CAL_1600HZ_SAMPLES; i++) {
        timestamp_us += SAMPLE_PERIOD_1600HZ_US;
        status = imu_gyro_calibration_update(
            &cal,
            0.01f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            false, timestamp_us);
    }
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) != 0u &&
            (status & IMU_GYRO_CAL_STATUS_CALIBRATING) == 0u &&
            (status & IMU_GYRO_CAL_STATUS_TIMEOUT) == 0u,
        "a complete valid window recovers and clears the timing failure");
}

static void test_timestamp_wrap_is_accepted(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;
    uint32_t timestamp_us = UINT32_MAX - 400000u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint16_t i = 0u; i < CAL_1600HZ_SAMPLES; i++) {
        status = imu_gyro_calibration_update(
            &cal,
            0.01f, -0.02f, 0.03f,
            0.0f, 0.0f, 1.0f,
            false, timestamp_us);
        timestamp_us += SAMPLE_PERIOD_1600HZ_US;
    }

    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) != 0u,
        "natural uint32 timestamp wrap preserves calibration");
}

static void test_counter_and_accumulator_overflow_fail_closed(void)
{
    imu_gyro_calibration_t cal;
    uint8_t status = 0u;

    imu_gyro_calibration_init(&cal);
    imu_gyro_calibration_start(&cal);
    for (uint32_t i = 0u; i <= (uint32_t)UINT16_MAX; i++) {
        status = imu_gyro_calibration_update(
            &cal,
            0.01f, 0.0f, 0.0f,
            0.0f, 0.0f, 1.0f,
            false, i);
    }
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            (status & IMU_GYRO_CAL_STATUS_MOTION) != 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "sample counter overflow clears evidence instead of wrapping");
    require_true(cal.sum_x_rad_s == 0.0f &&
                     cal.sum_y_rad_s == 0.0f &&
                     cal.sum_z_rad_s == 0.0f,
                 "counter overflow clears sums");

    imu_gyro_calibration_start(&cal);
    cal.attempt_count = UINT32_MAX;
    (void)imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 1u);
    require_true(cal.attempt_count == UINT32_MAX,
                 "attempt counter saturates");

    cal.stable_time_us = UINT32_MAX;
    status = imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 2u);
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "stable-time overflow cannot fabricate completion");

    imu_gyro_calibration_start(&cal);
    (void)imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 1000u);
    cal.sample_count = 1023u;
    cal.stable_time_us = 800000u;
    cal.sum_x_rad_s = FLT_MAX;
    status = imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 1625u);
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            (status & IMU_GYRO_CAL_STATUS_MOTION) != 0u &&
            cal.bias_x_rad_s == 0.0f &&
            cal.bias_y_rad_s == 0.0f &&
            cal.bias_z_rad_s == 0.0f,
        "out-of-bound accumulator candidate is rejected before bias commit");

    imu_gyro_calibration_start(&cal);
    (void)imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 1000u);
    cal.sum_y_compensation_rad_s = NAN;
    status = imu_gyro_calibration_update(
        &cal,
        0.01f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f,
        false, 1625u);
    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) == 0u &&
            imu_gyro_calibration_get_sample_count(&cal) == 0u,
        "non-finite compensated accumulator fails closed");
}

static void test_bias_valid_checks_invariant(void)
{
    imu_gyro_calibration_t cal;

    imu_gyro_calibration_init(&cal);
    require_true(
        imu_gyro_calibration_set_bias(&cal, 0.01f, 0.0f, 0.0f),
        "validity corruption setup");
    cal.bias_x_rad_s = NAN;
    require_true(!imu_gyro_calibration_bias_valid(&cal),
                 "valid status cannot make NaN bias usable");

    cal.bias_x_rad_s =
        nextafterf(IMU_GYRO_CAL_MAX_BIAS_NORM_RAD_S, INFINITY);
    require_true(!imu_gyro_calibration_bias_valid(&cal),
                 "valid status cannot make out-of-bound bias usable");
}

int main(void)
{
    test_init_is_idle();
    test_stable_bias_converges();
    test_boundary_bias_converges();
    test_sample_count_alone_does_not_finish();
    test_motion_prevents_calibration();
    test_bad_accel_prevents_calibration();
    test_timeout();
    test_clear_and_restart();
    test_saturated_input();
    test_set_bias_skips_calibration();
    test_set_bias_rejects_unphysical_atomically();
    test_q20_boundary_round_trip_is_canonicalized();
    test_duplicate_and_pathological_timestamps_fail_closed();
    test_timestamp_wrap_is_accepted();
    test_counter_and_accumulator_overflow_fail_closed();
    test_bias_valid_checks_invariant();
    printf("imu_gyro_calibration tests passed\n");
    return 0;
}
