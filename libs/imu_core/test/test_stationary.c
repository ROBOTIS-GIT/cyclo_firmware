/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_stationary.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "test_cases.h"
#include "test_support.h"

static imu_stationary_config_t stationary_config(void)
{
    const imu_stationary_config_t config = {
        .window_sample_count = 4u,
        .maximum_dt_us = 2000u,
        .enter_dwell_us = 8000u,
        .exit_dwell_us = 4000u,
        .gravity_m_s2 = IMU_CORE_STANDARD_GRAVITY_M_S2,
        .maximum_gyro_norm_rad_s = 100.0f,
        .maximum_accel_norm_m_s2 = 400.0f,
        .gyro_mean_enter_rad_s = 0.05f,
        .gyro_mean_exit_rad_s = 0.10f,
        .gyro_vibration_enter_rad_s = 0.01f,
        .gyro_vibration_exit_rad_s = 0.03f,
        .accel_norm_error_enter_m_s2 = 0.10f,
        .accel_norm_error_exit_m_s2 = 0.20f,
        .accel_vibration_enter_m_s2 = 0.02f,
        .accel_vibration_exit_m_s2 = 0.05f
    };
    return config;
}

static imu_stationary_update_t push_constant_window(
    imu_stationary_detector_t *detector,
    imu_vec3f_t gyro,
    imu_vec3f_t accel)
{
    imu_stationary_update_t result = IMU_STATIONARY_UPDATE_INVALID;
    uint32_t sample;

    for (sample = 0u; sample < 4u; sample++) {
        result = imu_stationary_detector_update(
            detector, gyro, accel, 1000u);
    }
    return result;
}

static void enter_stationary(imu_stationary_detector_t *detector)
{
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };

    TEST_CHECK(push_constant_window(detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(push_constant_window(detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_ENTERED);
    TEST_CHECK(detector->stationary);
}

static void test_stationary_entry_exit_and_hysteresis(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    const imu_vec3f_t hysteresis_gyro = {0.075f, 0.0f, 0.0f};
    const imu_vec3f_t moving_gyro = {0.2f, 0.0f, 0.0f};

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(!imu_stationary_detector_is_stationary(&detector));
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_ENTERED);
    TEST_CHECK(imu_stationary_detector_is_stationary(&detector));
    TEST_CHECK(detector.transition_count == 1u);

    TEST_CHECK(push_constant_window(
                   &detector, hysteresis_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_STATIONARY);
    TEST_CHECK(imu_stationary_detector_is_stationary(&detector));

    TEST_CHECK(push_constant_window(&detector, moving_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_EXITED);
    TEST_CHECK(!imu_stationary_detector_is_stationary(&detector));
    TEST_CHECK(detector.transition_count == 2u);
}

static void test_vibration_and_jerk_reject_false_rest(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    imu_vec3f_t accel = {0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2};
    imu_stationary_update_t result = IMU_STATIONARY_UPDATE_INVALID;
    uint32_t sample;

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    for (sample = 0u; sample < 8u; sample++) {
        accel.x = (sample & 1u) == 0u ? -0.04f : 0.04f;
        result = imu_stationary_detector_update(
            &detector, zero, accel, 1000u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(!detector.stationary);
    TEST_CHECK(detector.last_accel_vibration_m_s2 >
               config.accel_vibration_enter_m_s2);
    TEST_CHECK(detector.last_jerk_rms_m_s3 > 5.0f);
}

static void test_actual_elapsed_dwell_and_window_metrics(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t gyro = {0.01f, -0.01f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_stationary_update_t result = IMU_STATIONARY_UPDATE_INVALID;
    uint32_t sample;

    config.enter_dwell_us = 12000u;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    for (sample = 0u; sample < 8u; sample++) {
        result = imu_stationary_detector_update(
            &detector, gyro, gravity, 1500u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_ENTERED);
    TEST_CHECK(detector.completed_window_count == 2u);
    TEST_NEAR(detector.last_gyro_mean_norm_rad_s,
              sqrtf(0.0002f), 1.0e-6f);
    TEST_NEAR(detector.last_gyro_vibration_rad_s, 0.0f, 1.0e-7f);
    TEST_NEAR(detector.last_accel_norm_error_m_s2, 0.0f, 1.0e-6f);
}

static void test_invalid_input_and_explicit_reject_fail_closed(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    const imu_vec3f_t nonfinite = {NAN, 0.0f, 0.0f};

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    (void)push_constant_window(&detector, zero, gravity);
    (void)push_constant_window(&detector, zero, gravity);
    TEST_CHECK(detector.stationary);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, nonfinite, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    TEST_CHECK(!detector.stationary);
    TEST_CHECK(detector.rejected_sample_count == 1u);
    TEST_CHECK(detector.window_sample_count == 0u);
    TEST_CHECK(!detector.have_previous_accel);

    (void)push_constant_window(&detector, zero, gravity);
    imu_stationary_detector_reject(&detector);
    TEST_CHECK(detector.stationary_evidence_us == 0u);
    TEST_CHECK(detector.rejected_sample_count == 2u);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 0u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity,
                   config.maximum_dt_us + 1u) ==
               IMU_STATIONARY_UPDATE_INVALID);
}

static void test_input_validation_boundaries(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_vec3f_t input;

    (void)memset(&detector, 0, sizeof(detector));
    TEST_CHECK(imu_stationary_detector_update(
                   NULL, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    input = zero;
    input.y = NAN;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, input, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = zero;
    input.z = INFINITY;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, input, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = gravity;
    input.x = NAN;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = gravity;
    input.y = INFINITY;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = gravity;
    input.z = -INFINITY;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    input = zero;
    input.x = config.maximum_gyro_norm_rad_s + 1.0f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, input, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = zero;
    input.x = config.maximum_accel_norm_m_s2 + 1.0f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    config.maximum_gyro_norm_rad_s = FLT_MAX;
    config.maximum_accel_norm_m_s2 = FLT_MAX;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    input = zero;
    input.x = 1.0e30f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, input, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    input = zero;
    input.x = 1.0e30f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    config = stationary_config();
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    input = zero;
    input.x = config.maximum_gyro_norm_rad_s;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, input, gravity,
                   config.maximum_dt_us) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    imu_stationary_detector_reject(&detector);
    input = zero;
    input.x = config.maximum_accel_norm_m_s2;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, input,
                   config.maximum_dt_us) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
}

static void test_entry_and_exit_evidence_interruptions(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    const imu_vec3f_t hysteresis_gyro = {0.075f, 0.0f, 0.0f};
    const imu_vec3f_t moving_gyro = {0.2f, 0.0f, 0.0f};

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(detector.stationary_evidence_us == 4000u);
    TEST_CHECK(push_constant_window(
                   &detector, hysteresis_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(detector.stationary_evidence_us == 0u);
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_ENTERED);

    config.exit_dwell_us = 8000u;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, moving_gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    TEST_CHECK(detector.stationary);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, moving_gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, moving_gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, moving_gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_STATIONARY);
    TEST_CHECK(detector.moving_evidence_us == 4000u);

    TEST_CHECK(push_constant_window(
                   &detector, hysteresis_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_STATIONARY);
    TEST_CHECK(detector.moving_evidence_us == 0u);
    TEST_CHECK(push_constant_window(
                   &detector, moving_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_STATIONARY);
    TEST_CHECK(detector.moving_evidence_us == 4000u);
    TEST_CHECK(push_constant_window(
                   &detector, moving_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_EXITED);
}

static void test_each_statistical_gate(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_vec3f_t gyro = zero;
    imu_vec3f_t accel = gravity;
    imu_stationary_update_t result = IMU_STATIONARY_UPDATE_INVALID;
    uint32_t sample;

    config.enter_dwell_us = 4000u;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    for (sample = 0u; sample < 4u; sample++) {
        gyro.x = (sample & 1u) == 0u ? -0.02f : 0.02f;
        result = imu_stationary_detector_update(
            &detector, gyro, gravity, 1000u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(detector.last_gyro_vibration_rad_s >
               config.gyro_vibration_enter_rad_s);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    accel = gravity;
    accel.z += 0.15f;
    TEST_CHECK(push_constant_window(&detector, zero, accel) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(detector.last_accel_norm_error_m_s2 >
               config.accel_norm_error_enter_m_s2);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    for (sample = 0u; sample < 4u; sample++) {
        accel = gravity;
        accel.x = (sample & 1u) == 0u ? -0.004f : 0.004f;
        result = imu_stationary_detector_update(
            &detector, zero, accel, 1000u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_ENTERED);
    TEST_CHECK(detector.last_accel_vibration_m_s2 <=
               config.accel_vibration_enter_m_s2);
    TEST_CHECK(detector.last_jerk_rms_m_s3 > 5.0f);

    config = stationary_config();
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    for (sample = 0u; sample < 4u; sample++) {
        gyro.x = (sample & 1u) == 0u ? -0.04f : 0.04f;
        result = imu_stationary_detector_update(
            &detector, gyro, gravity, 1000u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_EXITED);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    accel = gravity;
    accel.z += 0.30f;
    TEST_CHECK(push_constant_window(&detector, zero, accel) ==
               IMU_STATIONARY_UPDATE_EXITED);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    for (sample = 0u; sample < 4u; sample++) {
        accel = gravity;
        accel.x = (sample & 1u) == 0u ? -0.08f : 0.08f;
        result = imu_stationary_detector_update(
            &detector, zero, accel, 1000u);
    }
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_EXITED);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    for (sample = 0u; sample < 4u; sample++) {
        accel = gravity;
        accel.x = (sample & 1u) == 0u ? -0.015f : 0.015f;
        result = imu_stationary_detector_update(
            &detector, zero, accel, 1000u);
    }
    TEST_CHECK(detector.last_accel_vibration_m_s2 <=
               config.accel_vibration_exit_m_s2);
    TEST_CHECK(detector.last_jerk_rms_m_s3 > 20.0f);
    TEST_CHECK(result == IMU_STATIONARY_UPDATE_STATIONARY);
}

static void test_numeric_fail_closed_paths(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    const float welford_overflow_value = 1.31e19f;
    imu_vec3f_t gyro = zero;
    imu_vec3f_t accel = gravity;

    config.window_sample_count = 2u;
    config.maximum_dt_us = UINT32_MAX;
    config.maximum_gyro_norm_rad_s = FLT_MAX;
    config.maximum_accel_norm_m_s2 = FLT_MAX;

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    gyro.x = welford_overflow_value;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    gyro.x = -welford_overflow_value;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, gyro, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
    TEST_CHECK(detector.rejected_sample_count == 1u);
    TEST_CHECK(detector.window_sample_count == 0u);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    accel = zero;
    accel.x = welford_overflow_value;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, accel, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    accel.x = -welford_overflow_value;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, accel, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, zero, 1u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    accel = zero;
    accel.x = 2.0e13f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, accel, 1u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    detector.previous_accel.x = -FLT_MAX;
    detector.previous_accel.y = 0.0f;
    detector.previous_accel.z = 0.0f;
    accel = zero;
    accel.x = 1.0e19f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, accel, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    detector.gyro_m2.x = FLT_MAX;
    detector.gyro_m2.y = FLT_MAX;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    detector.accel_m2.x = FLT_MAX;
    detector.accel_m2.y = FLT_MAX;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    detector.have_previous_accel = false;
    detector.jerk_square_sum = INFINITY;
    detector.window_jerk_count = 1u;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    detector.have_previous_accel = false;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_MOVING);
    TEST_CHECK(detector.window_jerk_count == 0u);
    TEST_NEAR(detector.last_jerk_rms_m_s3, 0.0f, 0.0f);

    /*
     * Corrupt-but-finite means and compensating M2 values exercise the final
     * derived-metric guards without being caught by the earlier finite-state
     * checks. The vector norm itself must overflow and fail closed.
     */
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    detector.window_sample_count = 1u;
    detector.gyro_mean.x = 2.2e19f;
    detector.gyro_mean.y = 2.2e19f;
    detector.gyro_mean.z = 2.2e19f;
    detector.gyro_m2.x = -2.42e38f;
    detector.gyro_m2.y = -2.42e38f;
    detector.gyro_m2.z = -2.42e38f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);

    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    detector.window_sample_count = 1u;
    detector.accel_mean.x = 2.2e19f;
    detector.accel_mean.y = 2.2e19f;
    detector.accel_mean.z = 2.2e19f;
    detector.accel_m2.x = -2.42e38f;
    detector.accel_m2.y = -2.42e38f;
    detector.accel_m2.z = -2.42e38f;
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, zero, 1000u) ==
               IMU_STATIONARY_UPDATE_INVALID);
}

static void test_saturating_time_evidence(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    const imu_vec3f_t moving_gyro = {0.2f, 0.0f, 0.0f};

    config.window_sample_count = 2u;
    config.maximum_dt_us = UINT32_MAX;
    config.enter_dwell_us = UINT32_MAX;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, UINT32_MAX) ==
               IMU_STATIONARY_UPDATE_ACCUMULATING);
    TEST_CHECK(imu_stationary_detector_update(
                   &detector, zero, gravity, 1u) ==
               IMU_STATIONARY_UPDATE_ENTERED);
    TEST_CHECK(detector.stationary);

    config = stationary_config();
    config.enter_dwell_us = UINT32_MAX;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    detector.stationary_evidence_us = UINT32_MAX - 1u;
    TEST_CHECK(push_constant_window(&detector, zero, gravity) ==
               IMU_STATIONARY_UPDATE_ENTERED);

    config = stationary_config();
    config.exit_dwell_us = UINT32_MAX;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    enter_stationary(&detector);
    detector.moving_evidence_us = UINT32_MAX - 1u;
    TEST_CHECK(push_constant_window(
                   &detector, moving_gyro, gravity) ==
               IMU_STATIONARY_UPDATE_EXITED);
}

static void test_config_guards_reset_and_saturation(void)
{
    imu_stationary_detector_t detector;
    imu_stationary_config_t config = stationary_config();
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };

    TEST_CHECK(!imu_stationary_detector_init(NULL, &config));
    TEST_CHECK(!imu_stationary_detector_init(&detector, NULL));
    config.window_sample_count = 1u;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.window_sample_count = IMU_STATIONARY_MAX_WINDOW_SAMPLES + 1u;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.maximum_dt_us = 0u;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.enter_dwell_us = 0u;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.exit_dwell_us = 0u;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gravity_m_s2 = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gravity_m_s2 = 0.0f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.maximum_gyro_norm_rad_s = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.maximum_gyro_norm_rad_s = config.gyro_mean_exit_rad_s;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.maximum_accel_norm_m_s2 = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.maximum_accel_norm_m_s2 =
        config.gravity_m_s2 + config.accel_norm_error_exit_m_s2;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));

    config = stationary_config();
    config.gyro_mean_enter_rad_s = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gyro_mean_exit_rad_s = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gyro_mean_enter_rad_s = -0.01f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gyro_mean_exit_rad_s = config.gyro_mean_enter_rad_s - 0.01f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gyro_vibration_exit_rad_s =
        config.gyro_vibration_enter_rad_s - 0.001f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.gyro_vibration_exit_rad_s = NAN;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.accel_norm_error_exit_m_s2 =
        config.accel_norm_error_enter_m_s2 - 0.01f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    config = stationary_config();
    config.accel_vibration_exit_m_s2 =
        config.accel_vibration_enter_m_s2 - 0.001f;
    TEST_CHECK(!imu_stationary_detector_init(&detector, &config));
    /* Equality is the documented minimum hysteresis boundary. */
    config = stationary_config();
    config.gyro_mean_exit_rad_s = config.gyro_mean_enter_rad_s;
    config.gyro_vibration_exit_rad_s =
        config.gyro_vibration_enter_rad_s;
    config.accel_norm_error_exit_m_s2 =
        config.accel_norm_error_enter_m_s2;
    config.accel_vibration_exit_m_s2 =
        config.accel_vibration_enter_m_s2;
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));

    config = stationary_config();
    TEST_CHECK(imu_stationary_detector_init(&detector, &config));
    detector.accepted_sample_count = UINT32_MAX;
    detector.completed_window_count = UINT32_MAX;
    detector.transition_count = UINT32_MAX;
    detector.rejected_sample_count = UINT32_MAX;
    (void)push_constant_window(&detector, zero, gravity);
    (void)push_constant_window(&detector, zero, gravity);
    TEST_CHECK(detector.accepted_sample_count == UINT32_MAX);
    TEST_CHECK(detector.completed_window_count == UINT32_MAX);
    TEST_CHECK(detector.transition_count == UINT32_MAX);
    imu_stationary_detector_reject(&detector);
    TEST_CHECK(detector.rejected_sample_count == UINT32_MAX);

    imu_stationary_detector_reset(&detector);
    TEST_CHECK(!detector.stationary);
    TEST_CHECK(detector.accepted_sample_count == UINT32_MAX);
    imu_stationary_detector_reset(NULL);
    (void)memset(&detector, 0, sizeof(detector));
    imu_stationary_detector_reset(&detector);
    imu_stationary_detector_reject(NULL);
    imu_stationary_detector_reject(&detector);
    TEST_CHECK(!imu_stationary_detector_is_stationary(NULL));
    TEST_CHECK(!imu_stationary_detector_is_stationary(&detector));
}

void test_stationary(void)
{
    test_stationary_entry_exit_and_hysteresis();
    test_vibration_and_jerk_reject_false_rest();
    test_actual_elapsed_dwell_and_window_metrics();
    test_invalid_input_and_explicit_reject_fail_closed();
    test_input_validation_boundaries();
    test_entry_and_exit_evidence_interruptions();
    test_each_statistical_gate();
    test_numeric_fail_closed_paths();
    test_saturating_time_evidence();
    test_config_guards_reset_and_saturation();
}
