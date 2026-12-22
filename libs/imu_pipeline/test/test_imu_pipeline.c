/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_pipeline.h"

#include <assert.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifndef IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
#define IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ 0
#endif

static imu_vqf_status_t init_native_vqf_reference(
    imu_vqf_t *vqf,
    const imu_vqf_params_t *params)
{
#if IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
    return imu_vqf_init_default_1khz_fixed(
        vqf, params, 0.001f, 0.001f);
#else
    return imu_vqf_init(vqf, params, 0.001f, 0.001f);
#endif
}

static imu_pipeline_input_t stationary_input(uint32_t sequence,
                                             uint32_t timestamp_us,
                                             uint32_t reset_generation)
{
    imu_pipeline_input_t input;

    memset(&input, 0, sizeof(input));
    input.sequence = sequence;
    input.sensor_timestamp_us = timestamp_us;
    input.irq_timestamp_us = timestamp_us + 100u;
    input.dma_complete_timestamp_us = timestamp_us + 120u;
    input.irq_timestamp_valid = true;
    input.dma_complete_timestamp_valid = true;
    input.reset_generation = reset_generation;
    input.calibration_generation = 7u;
    input.fifo_batch_sequence = sequence;
    input.fifo_batch_count = 1u;
    input.gyro_flu_rad_s = imu_vec3f(0.0f, 0.0f, 0.0f);
    input.specific_force_flu_m_s2 =
        imu_vec3f(0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2);
    input.temperature_c = 25.0f;
    input.flags = IMU_PIPELINE_INPUT_ONLINE |
                  IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                  IMU_PIPELINE_INPUT_ACCEL_CALIBRATED |
                  IMU_PIPELINE_INPUT_TEMPERATURE_VALID |
                  IMU_PIPELINE_INPUT_SELF_TEST_STARTED |
                  IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE |
                  IMU_PIPELINE_INPUT_SELF_TEST_PASSED;
    return input;
}

static float output_gravity_innovation(
    const imu_pipeline_output_t *output,
    imu_vec3f_t specific_force)
{
    const imu_vec3f_t world_up = imu_vec3f(0.0f, 0.0f, 1.0f);
    imu_vec3f_t predicted_up_body;
    float norm = imu_vec3f_norm(specific_force);
    float dot;

    assert(output != NULL);
    assert(norm > 0.0f);
    assert(imu_frame_enu_to_flu(&output->q_wb, &world_up,
                                &predicted_up_body));
    specific_force = imu_vec3f_scale(specific_force, 1.0f / norm);
    dot = imu_vec3f_dot(predicted_up_body, specific_force);
    if (dot < -1.0f) {
        dot = -1.0f;
    } else if (dot > 1.0f) {
        dot = 1.0f;
    }
    return acosf(dot);
}

static void configure_fast_stationary_detector(
    imu_pipeline_config_t *config,
    uint32_t enter_dwell_us)
{
    assert(config != NULL);
    config->stationary.window_sample_count = 2u;
    config->stationary.enter_dwell_us = enter_dwell_us;
    config->stationary.exit_dwell_us = 2000u;
}

static void test_stationary_tilt_bootstrap_and_moving_startup(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;
    const imu_vec3f_t tilted_specific_force =
        {0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2, 0.0f};

    imu_pipeline_default_config(&config, 1000u, 0u);
    configure_fast_stationary_detector(&config, 4000u);
    config.confidence.moving_rise_rate_per_s = 1000.0f;
    config.confidence.stationary_rise_rate_per_s = 1000.0f;
    assert(imu_pipeline_init(&pipeline, &config));
    assert(pipeline.stationary_bootstrap_active);

    /*
     * Native VQF continues to consume valid inertial observations during a
     * moving startup, but the pipeline does not qualify or publish its
     * attitude until an explicit stationary bootstrap completes.
     */
    for (uint32_t index = 0u; index < 8u; index++) {
        input = stationary_input(index, 1000u + index * 1000u, 0u);
        input.gyro_flu_rad_s.z = 0.2f;
        if (imu_pipeline_push(&pipeline, &input)) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert((output.validity &
                    IMU_PIPELINE_VALID_ATTITUDE) == 0u);
            assert(output.estimator_state ==
                   IMU_PIPELINE_ESTIMATOR_ALIGNING);
            assert(output.correction_age_us == UINT32_MAX);
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_BOOTSTRAP_MOTION) != 0u);
        }
    }
    assert(pipeline.vqf.accel_update_count == 7u);
    assert(pipeline.trusted_accel_update_count == 0u);
    assert(pipeline.stationary_bootstrap_active);
    assert(pipeline.vqf.have_accel);
    assert(pipeline.stationary_bootstrap_elapsed_us == 0u);

    /*
     * The production detector classifies complete statistical windows, then
     * applies independent entry/exit dwell. No single quiet sample can assert
     * rest.
     */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 0u);

    input = stationary_input(2u, 3000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 2000u);

    input = stationary_input(3u, 4000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 2000u);

    input = stationary_input(4u, 5000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 4000u);

    input = stationary_input(5u, 6000u, 0u);
    input.gyro_flu_rad_s.x = 0.2f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.stationary_detected);
    input = stationary_input(6u, 7000u, 0u);
    input.gyro_flu_rad_s.x = 0.2f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 0u);
    input = stationary_input(7u, 8000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 0u);
    assert(pipeline.stationary_detector.rejected_sample_count == 1u);

    /*
     * A constant apparent-force vector with norm g is indistinguishable from
     * static tilt to a six-axis IMU. Native VQF processes it immediately, but
     * the bounded public guarantee is that attitude remains unqualified before
     * the configured dwell expires. After that persistence limit, the exact
     * same data must be treated as a possible static tilt.
     */
    imu_pipeline_default_config(&config, 1000u, 0u);
    configure_fast_stationary_detector(&config, 20000u);
    config.confidence.moving_rise_rate_per_s = 0.25f;
    config.confidence.stationary_rise_rate_per_s = 900.0f;
    assert(imu_pipeline_init(&pipeline, &config));
    pipeline.health.state = IMU_HEALTH_RUNNING;
    for (uint32_t index = 0u; index < 20u; index++) {
        input = stationary_input(index, 1000u + index * 1000u, 0u);
        input.specific_force_flu_m_s2 = tilted_specific_force;
        if (imu_pipeline_push(&pipeline, &input)) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert(pipeline.vqf.accel_update_count == index);
            assert((output.validity &
                    IMU_PIPELINE_VALID_ATTITUDE) == 0u);
            assert((output.accel_reject_flags &
                    (IMU_ACCEL_REJECT_BOOTSTRAP_DWELL |
                     IMU_ACCEL_REJECT_BOOTSTRAP_MOTION)) != 0u);
        }
    }
    assert(pipeline.stationary_bootstrap_elapsed_us == 18000u);

    input = stationary_input(20u, 21000u, 0u);
    input.specific_force_flu_m_s2 = tilted_specific_force;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.vqf.accel_update_count == 20u);
    assert(!pipeline.stationary_bootstrap_active);
    assert((output.validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u);
    assert((output.accel_reject_flags &
            IMU_ACCEL_REJECT_INNOVATION) == 0u);
    assert(output_gravity_innovation(&output, tilted_specific_force) <=
           config.confidence.innovation_full_trust_rad + 1.0e-6f);
    assert((output.validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_GRAVITY_AIDED) != 0u);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(!diagnostics.stationary_bootstrap_active);
    assert(diagnostics.stationary_detected);
    assert(diagnostics.stationary_bootstrap_elapsed_us ==
           config.stationary.enter_dwell_us);
    assert(diagnostics.stationary_completed_window_count >= 10u);
    assert(diagnostics.stationary_transition_count >= 1u);
}

static void test_stationary_alignment_and_clock(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output = {
        .health_state = IMU_HEALTH_FAILED,
        .latched_faults = IMU_FAULT_INTERNAL,
    };
    uint32_t published = 0u;

    imu_pipeline_default_config(&config, 1000u, 0u);
    config.confidence.stationary_rise_rate_per_s = 1000.0f;
    assert(imu_pipeline_init(&pipeline, &config));

    for (uint32_t index = 0u; index < 3100u; index++) {
        input = stationary_input(index, 100000u + index * 1000u, 1u);
        if (imu_pipeline_push(&pipeline, &input)) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            published++;
        }
    }
    assert(published == 3099u);
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_velocity_flu_m_s.z -
                 IMU_CORE_STANDARD_GRAVITY_M_S2 * 0.001f) < 1.0e-5f);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_DELTA_VELOCITY) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_GRAVITY_AIDED) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_ATTITUDE_COASTING) == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_YAW_RELATIVE) != 0u);
    assert(output.q_wb.w > 0.999f);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
    assert(output.correction_age_us == 0u);
    assert(output.health_state == IMU_HEALTH_RUNNING);
    assert(output.latched_faults == 0u);
}

static void test_adjacent_jerk_is_diagnostic_only(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    bool attitude_valid = false;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));

    /*
     * Two-sample blocks of 90 mm/s^2 transverse noise produce approximately
     * 90 m/s^3 jerk after the pipeline's interval averaging while remaining
     * inside the independent acceleration-vibration limit. This deliberately
     * exceeds the old full-trust jerk gate and proves that the rate-dependent
     * derivative is diagnostic only.
     */
    for (uint32_t index = 0u; index < 2000u; index++) {
        input = stationary_input(index, 1000u + index * 1000u, 0u);
        input.specific_force_flu_m_s2.x =
            ((index / 2u) & 1u) != 0u ? 0.09f : -0.09f;
        if (imu_pipeline_push(&pipeline, &input)) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            if ((output.validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u) {
                attitude_valid = true;
                break;
            }
        }
    }

    assert(attitude_valid);
    assert(pipeline.stationary_detected);
    assert(pipeline.stationary_detector.last_jerk_rms_m_s3 > 80.0f);
    assert((output.validity &
            IMU_PIPELINE_VALID_GRAVITY_AIDED) != 0u);
}

static void test_normal_pipeline_is_native_vqf_transparent(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_vqf_t reference;
    bool observed_soft_reject = false;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
    assert((init_native_vqf_reference(&reference, &config.vqf) &
            IMU_VQF_STATUS_FAULT_MASK) == 0u);

    for (uint32_t index = 0u; index < 4000u; ++index) {
        const float time_s = (float)index * 0.001f;

        input = stationary_input(
            index, 1000u + index * 1000u, 0u);
        input.gyro_flu_rad_s = imu_vec3f(
            0.35f * sinf(1.7f * time_s),
            -0.22f * cosf(0.9f * time_s),
            0.45f + 0.08f * sinf(0.3f * time_s));
        input.specific_force_flu_m_s2 = imu_vec3f(
            3.0f * sinf(2.1f * time_s),
            1.5f * cosf(1.3f * time_s),
            IMU_CORE_STANDARD_GRAVITY_M_S2 +
                0.8f * sinf(0.7f * time_s));

        if (imu_pipeline_push(&pipeline, &input)) {
            float gyro[3];
            float accel[3];
            float dt_s;
            imu_vec3f_t reference_gyro;
            imu_vec3f_t reference_accel;

            assert(imu_pipeline_take_output(&pipeline, &output));
            dt_s = pipeline.vqf.last_gyro_dt_s;
            assert(dt_s > 0.0f);
            reference_gyro = imu_vec3f_scale(
                output.delta_angle_flu_rad, 1.0f / dt_s);
            reference_accel = imu_vec3f_scale(
                output.delta_velocity_flu_m_s, 1.0f / dt_s);
            gyro[0] = reference_gyro.x;
            gyro[1] = reference_gyro.y;
            gyro[2] = reference_gyro.z;
            accel[0] = reference_accel.x;
            accel[1] = reference_accel.y;
            accel[2] = reference_accel.z;

            assert((imu_vqf_update_gyro(&reference, gyro, dt_s) &
                    IMU_VQF_STATUS_FAULT_MASK) == 0u);
            assert((imu_vqf_update_accel(&reference, accel, dt_s) &
                    IMU_VQF_STATUS_FAULT_MASK) == 0u);
            assert(memcmp(&pipeline.vqf, &reference,
                          sizeof(reference)) == 0);

            if ((output.accel_reject_flags &
                 (IMU_ACCEL_REJECT_NORM |
                  IMU_ACCEL_REJECT_INNOVATION |
                  IMU_ACCEL_REJECT_BOOTSTRAP_MASK)) != 0u) {
                observed_soft_reject = true;
            }
        }
    }

    assert(observed_soft_reject);
    assert(pipeline.vqf.accel_update_count == 3999u);
}

typedef struct {
    double xy_variance;
    double rotation_cosine_sum;
    double rotation_sine_sum;
    uint32_t accepted_accel_count;
} variable_dt_yaw_covariance_oracle_t;

static void variable_dt_yaw_covariance_oracle_init(
    variable_dt_yaw_covariance_oracle_t *oracle,
    const imu_vqf_t *vqf)
{
    assert(oracle != NULL);
    assert(vqf != NULL);

    memset(oracle, 0, sizeof(*oracle));
    oracle->xy_variance = (double)vqf->bias_p0;
}

static void variable_dt_yaw_covariance_oracle_update(
    variable_dt_yaw_covariance_oracle_t *oracle,
    const imu_vqf_t *vqf,
    double yaw_rad,
    double accel_dt_s)
{
    double filtered_cosine;
    double filtered_sine;
    double rotation_norm_squared;
    double innovation_variance;

    assert(oracle != NULL);
    assert(vqf != NULL);
    assert(isfinite(yaw_rad));
    assert(isfinite(accel_dt_s));
    assert(accel_dt_s > 0.0);

    /*
     * This trace ends before VQF's three-second inclination-filter
     * initialization completes. During that phase, the pinned algorithm uses
     * the arithmetic mean of every accepted body-to-world rotation. For a
     * pure yaw, its observable xy block is
     *
     *     [ mean(cos yaw)  -mean(sin yaw) ]
     *     [ mean(sin yaw)   mean(cos yaw) ]
     *
     * and an initially isotropic xy bias covariance remains isotropic.
     * Propagating that one scalar in double precision is independent of the
     * production matrix implementation while retaining the exact Kalman
     * model and elapsed-time process noise.
     */
    oracle->rotation_cosine_sum += cos(yaw_rad);
    oracle->rotation_sine_sum += sin(yaw_rad);
    oracle->accepted_accel_count++;
    filtered_cosine =
        oracle->rotation_cosine_sum /
        (double)oracle->accepted_accel_count;
    filtered_sine =
        oracle->rotation_sine_sum /
        (double)oracle->accepted_accel_count;
    rotation_norm_squared =
        filtered_cosine * filtered_cosine +
        filtered_sine * filtered_sine;

    if (oracle->xy_variance < (double)vqf->bias_p0) {
        oracle->xy_variance +=
            (double)vqf->bias_v *
            (accel_dt_s / (double)vqf->nominal_accel_dt_s);
    }
    innovation_variance =
        oracle->xy_variance * rotation_norm_squared +
        (double)vqf->bias_motion_w;
    assert(isfinite(innovation_variance));
    assert(innovation_variance > 0.0);
    oracle->xy_variance -=
        oracle->xy_variance * oracle->xy_variance *
        rotation_norm_squared / innovation_variance;
    assert(isfinite(oracle->xy_variance));
    assert(oracle->xy_variance > 0.0);
}

static void assert_variable_dt_pure_yaw_state(
    const imu_pipeline_t *pipeline,
    const imu_pipeline_output_t *output,
    const variable_dt_yaw_covariance_oracle_t *covariance_oracle,
    double expected_yaw_rad,
    double expected_rest_time_s)
{
    const double expected_w = cos(0.5 * expected_yaw_rad);
    const double expected_z = sin(0.5 * expected_yaw_rad);
    const double quaternion_dot =
        (double)output->q_wb.w * expected_w +
        (double)output->q_wb.z * expected_z;
    const double quaternion_sign = quaternion_dot < 0.0 ? -1.0 : 1.0;
    const double covariance_tolerance = 5.0e-2;
    const float *covariance;
    size_t index;

    assert(pipeline != NULL);
    assert(output != NULL);
    assert(covariance_oracle != NULL);

    assert(fabs(quaternion_sign * (double)output->q_wb.w -
                expected_w) < 5.0e-5);
    assert(fabs((double)output->q_wb.x) < 2.0e-6);
    assert(fabs((double)output->q_wb.y) < 2.0e-6);
    assert(fabs(quaternion_sign * (double)output->q_wb.z -
                expected_z) < 5.0e-5);

    for (index = 0u; index < 3u; index++) {
        assert(isfinite(pipeline->vqf.gyro_bias_rad_s[index]));
        assert(fabsf(pipeline->vqf.gyro_bias_rad_s[index]) <
               2.0e-7f);
    }
    assert(!pipeline->vqf.rest_detected);
    assert(fabs((double)pipeline->vqf.rest_time_s -
                expected_rest_time_s) < 3.0e-9);
    assert(pipeline->vqf.last_accel_correction_rate_rad_s == 0.0f);

    covariance = pipeline->vqf.bias_covariance;
    for (index = 0u; index < 9u; index++) {
        assert(isfinite(covariance[index]));
    }
    assert(fabs((double)covariance[0] -
                covariance_oracle->xy_variance) <
           covariance_tolerance);
    assert(fabs((double)covariance[4] -
                covariance_oracle->xy_variance) <
           covariance_tolerance);
    assert(fabs((double)covariance[0] -
                (double)covariance[4]) <
           covariance_tolerance);
    assert(fabs((double)covariance[1]) < covariance_tolerance);
    assert(fabs((double)covariance[2]) < covariance_tolerance);
    assert(fabs((double)covariance[3]) < covariance_tolerance);
    assert(fabs((double)covariance[5]) < covariance_tolerance);
    assert(fabs((double)covariance[6]) < covariance_tolerance);
    assert(fabs((double)covariance[7]) < covariance_tolerance);
    assert(covariance[8] > 0.0f);
}

static void test_variable_dt_vqf_extension_against_analytic_yaw(void)
{
    const float yaw_rate_rad_s = 0.7f;
    const uint32_t interval_count = 1800u;
    const uint32_t freefall_sequence = 800u;
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;
    variable_dt_yaw_covariance_oracle_t covariance_oracle;
    double expected_yaw_rad = 0.0;
    uint32_t expected_accel_updates = 0u;
    uint32_t timestamp_us = 1000u;
    bool observed_999_us = false;
    bool observed_1001_us = false;
    bool observed_freefall_reject = false;
    bool observed_accel_recovery = false;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    variable_dt_yaw_covariance_oracle_init(
        &covariance_oracle, &pipeline.vqf);

    input = stationary_input(0u, timestamp_us, 0u);
    input.gyro_flu_rad_s.z = yaw_rate_rad_s;
    assert(!imu_pipeline_push(&pipeline, &input));

    for (uint32_t sequence = 1u;
         sequence <= interval_count;
         sequence++) {
        const uint32_t interval_us =
            (sequence & 1u) != 0u ? 999u : 1001u;
        const double interval_dt_s =
            (double)interval_us * 1.0e-6;
        const bool accel_hard_rejected =
            sequence == freefall_sequence ||
            sequence == freefall_sequence + 1u;
        double expected_rest_time_s;

        timestamp_us += interval_us;
        input = stationary_input(sequence, timestamp_us, 0u);
        input.gyro_flu_rad_s.z = yaw_rate_rad_s;
        if (sequence == freefall_sequence) {
            /*
             * Trapezoidal integration sees zero specific force on this
             * interval and on the following -g to +g interval. Both are
             * physically present but hard-rejected as freefall. The third
             * interval is accepted at its own fixed-rate observation time;
             * rejected time must not be transferred to it.
             */
            input.specific_force_flu_m_s2.z =
                -IMU_CORE_STANDARD_GRAVITY_M_S2;
        }

        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.integration_dt_ns == interval_us * 1000u);
        assert(output.source_interval_count == 1u);
        assert((output.validity &
                IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
        assert(fabsf(output.delta_angle_flu_rad.x) < 1.0e-8f);
        assert(fabsf(output.delta_angle_flu_rad.y) < 1.0e-8f);
        assert(fabs((double)output.delta_angle_flu_rad.z -
                    (double)yaw_rate_rad_s * interval_dt_s) <
               2.0e-7);

        observed_999_us |= interval_us == 999u;
        observed_1001_us |= interval_us == 1001u;
        expected_yaw_rad +=
            (double)yaw_rate_rad_s * interval_dt_s;

        if (accel_hard_rejected) {
            expected_rest_time_s = 0.0;
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_FREEFALL) != 0u);
            assert(pipeline.accel_elapsed_known);
            observed_freefall_reject = true;
        } else {
            expected_rest_time_s = interval_dt_s;
            variable_dt_yaw_covariance_oracle_update(
                &covariance_oracle, &pipeline.vqf,
                expected_yaw_rad, interval_dt_s);
            expected_accel_updates++;
            if (sequence == freefall_sequence + 2u) {
                assert(fabs(interval_dt_s - 0.001001) < 1.0e-12);
                observed_accel_recovery = true;
            }
        }

        assert(imu_pipeline_get_diagnostics(
            &pipeline, &diagnostics));
        assert(diagnostics.estimator.gyro_update_count == sequence);
        assert(diagnostics.estimator.accel_update_count ==
               expected_accel_updates);
        assert(diagnostics.estimator.rejected_gyro_count == 0u);
        assert(diagnostics.estimator.rejected_accel_count == 0u);
        assert(diagnostics.estimator.invalid_dt_count == 0u);
        assert(diagnostics.estimator.numeric_recovery_count == 0u);
        assert(diagnostics.estimator.covariance_singular_count == 0u);
        assert((diagnostics.estimator.status &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert(fabs((double)diagnostics.estimator.last_gyro_dt_s -
                    interval_dt_s) < 2.0e-9);
        if (!accel_hard_rejected) {
            assert(fabs(
                       (double)diagnostics.estimator.last_accel_dt_s -
                       interval_dt_s) < 3.0e-9);
        }
        if (sequence == freefall_sequence + 2u) {
            assert((diagnostics.estimator.status &
                    IMU_VQF_STATUS_DT_DEVIATION) == 0u);
            assert((diagnostics.estimator.sticky_status &
                    IMU_VQF_STATUS_DT_DEVIATION) == 0u);
            assert(pipeline.accel_elapsed_known);
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_HARD_MASK) == 0u);
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_RECOVERY) != 0u);
        }
        assert_variable_dt_pure_yaw_state(
            &pipeline, &output, &covariance_oracle,
            expected_yaw_rad, expected_rest_time_s);
    }

    assert(observed_999_us);
    assert(observed_1001_us);
    assert(observed_freefall_reject);
    assert(observed_accel_recovery);
    assert(covariance_oracle.accepted_accel_count ==
           interval_count - 2u);
    assert(pipeline.vqf.gyro_update_count == interval_count);
    assert(pipeline.vqf.accel_update_count == interval_count - 2u);
}

static void test_four_khz_exact_window(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 4000u, 2u);
    assert(imu_pipeline_init(&pipeline, &config));
    for (uint32_t index = 0u; index < 5u; index++) {
        input = stationary_input(index, 1000u + index * 250u, 0u);
        input.fifo_batch_count = 4u;
        input.fifo_batch_index = (uint8_t)(index % 4u);
        input.fifo_batch_sequence = index / 4u;
        input.irq_timestamp_us = 2100u + (index / 4u) * 1000u;
        input.dma_complete_timestamp_us =
            input.irq_timestamp_us + 20u;
        assert(imu_pipeline_push(&pipeline, &input) == (index == 4u));
    }
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.profile_id == 2u);
    assert(output.calibration_generation == 7u);
    assert(output.source_interval_count == 4u);
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_velocity_flu_m_s.z -
                 IMU_CORE_STANDARD_GRAVITY_M_S2 * 0.001f) < 1.0e-5f);
}

static void test_multirate_window_fault_accumulation(void)
{
    const uint32_t rates[] = {2000u, 4000u, 8000u};
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    for (size_t rate_index = 0u;
         rate_index < sizeof(rates) / sizeof(rates[0]);
         ++rate_index) {
        const uint32_t rate_hz = rates[rate_index];
        const uint32_t samples_per_output = rate_hz / 1000u;
        const uint32_t sample_period_us = 1000000u / rate_hz;

        /*
         * Exercise every endpoint phase of the first output window. This
         * includes the priming sample, all intermediate samples, and the
         * sample that closes the 1 kHz interval.
         */
        for (uint32_t phase = 0u; phase <= samples_per_output; ++phase) {
            imu_pipeline_default_config(
                &config, rate_hz, (uint16_t)rate_hz);
            assert(imu_pipeline_init(&pipeline, &config));
            for (uint32_t index = 0u;
                 index <= phase;
                 ++index) {
                input = stationary_input(
                    index, 1000u + index * sample_period_us, 0u);
                if (index == phase) {
                    input.flags |= IMU_PIPELINE_INPUT_GYRO_CLIPPED;
                }
                assert(imu_pipeline_push(&pipeline, &input) ==
                       (index == phase));
            }
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert((output.active_faults &
                    IMU_FAULT_GYRO_SATURATED) != 0u);
            assert((output.latched_faults &
                    IMU_FAULT_GYRO_SATURATED) != 0u);
            assert((output.validity &
                    IMU_PIPELINE_VALID_INCREMENTS) == 0u);
            assert(pipeline.pending_faults == 0u);

            imu_pipeline_default_config(
                &config, rate_hz, (uint16_t)rate_hz);
            assert(imu_pipeline_init(&pipeline, &config));
            for (uint32_t index = 0u;
                 index <= phase;
                 ++index) {
                input = stationary_input(
                    index, 1000u + index * sample_period_us, 0u);
                if (index == phase) {
                    input.flags |= IMU_PIPELINE_INPUT_TRANSFER_ERROR;
                }
                assert(imu_pipeline_push(&pipeline, &input) ==
                       (index == phase));
            }
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert((output.active_faults &
                    IMU_FAULT_COMMUNICATION) != 0u);
            assert((output.latched_faults &
                    IMU_FAULT_COMMUNICATION) != 0u);
            assert((output.validity &
                    (IMU_PIPELINE_VALID_RAW |
                     IMU_PIPELINE_VALID_INCREMENTS |
                     IMU_PIPELINE_VALID_ATTITUDE)) == 0u);
            assert(pipeline.pending_faults == 0u);

            imu_pipeline_default_config(
                &config, rate_hz, (uint16_t)rate_hz);
            assert(imu_pipeline_init(&pipeline, &config));
            for (uint32_t index = 0u;
                 index <= phase;
                 ++index) {
                input = stationary_input(
                    index, 1000u + index * sample_period_us, 0u);
                if (index == phase) {
                    input.flags |= IMU_PIPELINE_INPUT_CONFIG_ERROR;
                }
                assert(imu_pipeline_push(&pipeline, &input) ==
                       (index == phase));
            }
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert((output.active_faults & IMU_FAULT_SELF_TEST) != 0u);
            assert((output.latched_faults & IMU_FAULT_SELF_TEST) != 0u);
            assert((output.validity &
                    (IMU_PIPELINE_VALID_RAW |
                     IMU_PIPELINE_VALID_INCREMENTS |
                     IMU_PIPELINE_VALID_ATTITUDE)) == 0u);
            assert(output.health_state == IMU_HEALTH_FAILED);
            assert(pipeline.pending_faults == 0u);

            imu_pipeline_default_config(
                &config, rate_hz, (uint16_t)rate_hz);
            assert(imu_pipeline_init(&pipeline, &config));
            for (uint32_t index = 0u;
                 index <= samples_per_output;
                 ++index) {
                input = stationary_input(
                    index, 1000u + index * sample_period_us, 0u);
                if (index == phase) {
                    input.flags &=
                        ~IMU_PIPELINE_INPUT_ACCEL_CALIBRATED;
                }
                assert(imu_pipeline_push(&pipeline, &input) ==
                       (index == samples_per_output));
            }
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert((output.active_faults &
                    IMU_FAULT_CALIBRATION) != 0u);
            assert((output.validity &
                    (IMU_PIPELINE_VALID_CALIBRATED |
                     IMU_PIPELINE_VALID_INCREMENTS |
                     IMU_PIPELINE_VALID_ATTITUDE)) == 0u);
            assert(pipeline.pending_faults == 0u);
        }
    }
}

static void test_gap_clipping_and_calibration_latch(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(2u, 3000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP |
                   IMU_PIPELINE_INPUT_GYRO_CLIPPED;
    input.flags &= ~IMU_PIPELINE_INPUT_ACCEL_CALIBRATED;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_CALIBRATED) == 0u);
    assert((output.latched_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert((output.latched_faults & IMU_FAULT_GYRO_SATURATED) != 0u);
    assert((output.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
}

static void test_explicit_fault_event_publication(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;
    imu_pipeline_fault_event_t zero_event;
    imu_quatf_t preserved_q = {0.5f, -0.5f, 0.5f, -0.5f};
    uint32_t irq_accept_count;

    imu_pipeline_default_config(&config, 4000u, 2u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 3u);
    input.flags &= ~IMU_PIPELINE_INPUT_ACCEL_CALIBRATED;
    assert(!imu_pipeline_push(&pipeline, &input));
    assert((pipeline.pending_faults &
            IMU_FAULT_CALIBRATION) != 0u);
    assert(pipeline.preintegrator.has_previous);
    pipeline.output.q_wb = preserved_q;
    pipeline.calibration_generation = 42u;

    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 2100u;
    event.reset_generation = 4u;
    event.faults = IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    irq_accept_count = pipeline.irq_time.accepted_count;
    assert(!imu_pipeline_report_fault_event(&pipeline, &event));
    assert(pipeline.irq_time.accepted_count == irq_accept_count);
    assert(imu_pipeline_take_output(&pipeline, &output));

    assert(output.sequence == 0u);
    assert(output.interval_end_time_us == 2100u);
    assert(output.irq_time_us == 2100u);
    assert(output.sensor_end_time_us == 0u);
    assert(output.dma_complete_time_us == 0u);
    assert(output.integration_dt_ns == 0u);
    assert(output.source_interval_count == 0u);
    assert(output.delta_angle_flu_rad.x == 0.0f);
    assert(output.delta_angle_flu_rad.y == 0.0f);
    assert(output.delta_angle_flu_rad.z == 0.0f);
    assert(output.delta_velocity_flu_m_s.x == 0.0f);
    assert(output.delta_velocity_flu_m_s.y == 0.0f);
    assert(output.delta_velocity_flu_m_s.z == 0.0f);
    assert(output.q_wb.w == preserved_q.w);
    assert(output.q_wb.x == preserved_q.x);
    assert(output.q_wb.y == preserved_q.y);
    assert(output.q_wb.z == preserved_q.z);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE)) == 0u);
    assert((output.active_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.active_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert((output.active_faults & IMU_FAULT_CALIBRATION) != 0u);
    assert((output.active_faults & IMU_FAULT_DATA_INVALID) != 0u);
    assert((output.latched_faults & output.active_faults) ==
           output.active_faults);
    assert(output.calibration_generation == 42u);
    assert(output.reset_generation == 4u);
    assert(output.profile_id == 2u);
    assert(pipeline.pending_faults == 0u);
    assert(!pipeline.preintegrator.has_previous);
    assert(!pipeline.have_input_sequence);
    assert(pipeline.fifo_batch.state == IMU_FIFO_BATCH_STATE_READY);

    memset(&zero_event, 0, sizeof(zero_event));
    assert(!imu_pipeline_report_fault_event(NULL, &event));
    assert(!imu_pipeline_report_fault_event(&pipeline, NULL));
    assert(!imu_pipeline_report_fault_event(&pipeline, &zero_event));
    zero_event.faults = UINT32_C(1) << 14;
    assert(!imu_pipeline_report_fault_event(&pipeline, &zero_event));
    zero_event.faults = UINT32_C(1) << 31;
    assert(!imu_pipeline_report_fault_event(&pipeline, &zero_event));

    /* The next physical sample only primes a new interval after the event. */
    input = stationary_input(100u, 5000u, 4u);
    input.calibration_generation = 42u;
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(pipeline.preintegrator.has_previous);
}

static void test_fault_event_mcu_time_wrap(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
    event.mcu_time_us = UINT32_MAX - 5u;
    event.reset_generation = 1u;
    event.faults = IMU_FAULT_COMMUNICATION;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us == (uint64_t)UINT32_MAX - 5u);

    event.mcu_time_us = 4u;
    event.faults = IMU_FAULT_FIFO_GAP;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(5));
    assert(output.irq_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(5));
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
}

static void test_reset_and_timestamp_wrap(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, UINT32_MAX - 500u, 2u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 499u, 2u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.integration_dt_ns == 1000000u);

    input = stationary_input(2u, 1499u, 3u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert((output.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert(output.irq_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(1600));
    assert(output.dma_complete_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(1620));
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
    input = stationary_input(3u, 2499u, 3u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert(output.irq_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(2600));
    assert(output.dma_complete_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(2620));
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
}

static void test_invalid_api_and_output_backpressure(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_t uninitialized;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;
    imu_pipeline_runtime_diagnostics_t runtime_diagnostics;
    imu_pipeline_fault_event_t event;

    memset(&uninitialized, 0, sizeof(uninitialized));
    memset(&input, 0, sizeof(input));
    memset(&event, 0, sizeof(event));
    event.faults = IMU_FAULT_COMMUNICATION;
    imu_pipeline_default_config(NULL, 1000u, 0u);
    assert(!imu_pipeline_init(&pipeline, NULL));
    imu_pipeline_default_config(&config, 1234u, 0u);
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(!imu_pipeline_init(NULL, &config));
    assert(!imu_pipeline_get_diagnostics(NULL, &diagnostics));
    assert(!imu_pipeline_get_diagnostics(&uninitialized, &diagnostics));
    assert(!imu_pipeline_get_runtime_diagnostics(
        NULL, &runtime_diagnostics));
    assert(!imu_pipeline_get_runtime_diagnostics(
        &uninitialized, &runtime_diagnostics));
    assert(!imu_pipeline_push(&uninitialized, &input));
    assert(!imu_pipeline_report_fault_event(&uninitialized, &event));
    assert(!imu_pipeline_take_output(NULL, &output));
    assert(!imu_pipeline_take_output(&uninitialized, &output));
    assert(imu_pipeline_init(&pipeline, &config));
    assert(!imu_pipeline_get_diagnostics(&pipeline, NULL));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(!imu_pipeline_get_runtime_diagnostics(&pipeline, NULL));
    assert(imu_pipeline_get_runtime_diagnostics(
        &pipeline, &runtime_diagnostics));
    assert(diagnostics.schema_version == IMU_PIPELINE_SCHEMA_VERSION);
    assert(diagnostics.profile_id == 0u);
    assert(runtime_diagnostics.schema_version ==
           diagnostics.schema_version);
    assert(runtime_diagnostics.profile_id == diagnostics.profile_id);
    assert((isnan(runtime_diagnostics.clock_us_per_tick) &&
            isnan(diagnostics.clock_us_per_tick)) ||
           runtime_diagnostics.clock_us_per_tick ==
               diagnostics.clock_us_per_tick);
    assert((isnan(runtime_diagnostics.clock_rate_ppm) &&
            isnan(diagnostics.clock_rate_ppm)) ||
           runtime_diagnostics.clock_rate_ppm ==
               diagnostics.clock_rate_ppm);
    assert((isnan(runtime_diagnostics.clock_last_residual_us) &&
            isnan(diagnostics.clock_last_residual_us)) ||
           runtime_diagnostics.clock_last_residual_us ==
               diagnostics.clock_last_residual_us);
    assert(runtime_diagnostics.clock_accepted_anchor_count ==
           diagnostics.clock_accepted_anchor_count);
    assert(runtime_diagnostics.clock_rejected_anchor_count ==
           diagnostics.clock_rejected_anchor_count);
    assert(runtime_diagnostics.sensor_timestamp_accepted_count ==
           diagnostics.sensor_timestamp_accepted_count);
    assert(runtime_diagnostics.sensor_timestamp_duplicate_count ==
           diagnostics.sensor_timestamp_duplicate_count);
    assert(runtime_diagnostics.sensor_timestamp_rejected_count ==
           diagnostics.sensor_timestamp_rejected_count);
    assert(runtime_diagnostics.health_transition_count ==
           diagnostics.health_transition_count);
    assert(runtime_diagnostics.health_recovery_attempts ==
           diagnostics.health_recovery_attempts);
    assert(runtime_diagnostics.trusted_accel_update_count ==
           diagnostics.trusted_accel_update_count);
    assert(runtime_diagnostics.stationary_bootstrap_elapsed_us ==
           diagnostics.stationary_bootstrap_elapsed_us);
    assert(runtime_diagnostics.stationary_accepted_sample_count ==
           diagnostics.stationary_accepted_sample_count);
    assert(runtime_diagnostics.stationary_rejected_sample_count ==
           diagnostics.stationary_rejected_sample_count);
    assert(runtime_diagnostics.stationary_completed_window_count ==
           diagnostics.stationary_completed_window_count);
    assert(runtime_diagnostics.stationary_transition_count ==
           diagnostics.stationary_transition_count);
    assert(runtime_diagnostics.estimator_generation ==
           diagnostics.estimator_generation);
    assert(runtime_diagnostics.correction_age_us ==
           diagnostics.correction_age_us);
    assert(runtime_diagnostics.reset_generation ==
           diagnostics.reset_generation);
    assert(runtime_diagnostics.accel_confidence ==
           diagnostics.accel_confidence);
    assert(runtime_diagnostics.stationary_gyro_mean_norm_rad_s ==
           diagnostics.stationary_gyro_mean_norm_rad_s);
    assert(runtime_diagnostics.stationary_gyro_vibration_rad_s ==
           diagnostics.stationary_gyro_vibration_rad_s);
    assert(runtime_diagnostics.stationary_accel_norm_error_m_s2 ==
           diagnostics.stationary_accel_norm_error_m_s2);
    assert(runtime_diagnostics.stationary_accel_vibration_m_s2 ==
           diagnostics.stationary_accel_vibration_m_s2);
    assert(runtime_diagnostics.stationary_jerk_rms_m_s3 ==
           diagnostics.stationary_jerk_rms_m_s3);
    assert(runtime_diagnostics.accel_reject_flags ==
           diagnostics.accel_reject_flags);
    assert(runtime_diagnostics.estimator_status ==
           diagnostics.estimator.status);
    assert(runtime_diagnostics.estimator_sticky_status ==
           diagnostics.estimator.sticky_status);
    assert(runtime_diagnostics.estimator_gyro_update_count ==
           diagnostics.estimator.gyro_update_count);
    assert(runtime_diagnostics.estimator_accel_update_count ==
           diagnostics.estimator.accel_update_count);
    assert(runtime_diagnostics.estimator_rejected_gyro_count ==
           diagnostics.estimator.rejected_gyro_count);
    assert(runtime_diagnostics.estimator_rejected_accel_count ==
           diagnostics.estimator.rejected_accel_count);
    assert(runtime_diagnostics.estimator_numeric_recovery_count ==
           diagnostics.estimator.numeric_recovery_count);
    assert(runtime_diagnostics.estimator_state ==
           diagnostics.estimator_state);
    assert(runtime_diagnostics.stationary_detected ==
           diagnostics.stationary_detected);
    assert(runtime_diagnostics.stationary_bootstrap_active ==
           diagnostics.stationary_bootstrap_active);
    assert(!imu_pipeline_push(NULL, NULL));
    assert(!imu_pipeline_push(&pipeline, NULL));
    assert(!imu_pipeline_take_output(&pipeline, &output));

    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(!imu_pipeline_take_output(&pipeline, NULL));
    assert(imu_pipeline_take_output(&pipeline, &output));
    pipeline.vqf.magic = 0u;
    assert(!imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    memset(&runtime_diagnostics, 0xa5, sizeof(runtime_diagnostics));
    assert(!imu_pipeline_get_runtime_diagnostics(
        &pipeline, &runtime_diagnostics));
    {
        const imu_pipeline_runtime_diagnostics_t zero_diagnostics = {0};
        assert(memcmp(&runtime_diagnostics,
                      &zero_diagnostics,
                      sizeof(runtime_diagnostics)) == 0);
    }
    imu_pipeline_reset(&pipeline, false);
    assert(pipeline.initialized);
    assert(pipeline.pending_faults == 0u);
    imu_pipeline_reset(NULL, true);
}

static imu_pipeline_output_t push_one_interval(imu_pipeline_t *pipeline,
                                               uint32_t first_sequence,
                                               uint32_t first_timestamp,
                                               imu_pipeline_input_flags_t flags)
{
    imu_pipeline_input_t input =
        stationary_input(first_sequence, first_timestamp, 0u);
    imu_pipeline_output_t output;

    input.flags = flags;
    if (imu_pipeline_push(pipeline, &input)) {
        assert(imu_pipeline_take_output(pipeline, &output));
        return output;
    }
    input = stationary_input(first_sequence + 1u, first_timestamp + 1000u, 0u);
    input.flags = flags;
    assert(imu_pipeline_push(pipeline, &input));
    assert(imu_pipeline_take_output(pipeline, &output));
    return output;
}

static void test_input_fault_mapping_and_invalid_samples(void)
{
    const imu_pipeline_input_flags_t good =
        IMU_PIPELINE_INPUT_ONLINE |
        IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
        IMU_PIPELINE_INPUT_ACCEL_CALIBRATED |
        IMU_PIPELINE_INPUT_TEMPERATURE_VALID |
        IMU_PIPELINE_INPUT_SELF_TEST_STARTED |
        IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE |
        IMU_PIPELINE_INPUT_SELF_TEST_PASSED;
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_output_t output;
    imu_pipeline_input_t input;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               good & ~IMU_PIPELINE_INPUT_ONLINE);
    assert((output.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_RAW) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               good | IMU_PIPELINE_INPUT_TRANSFER_ERROR);
    assert((output.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE)) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               good & ~IMU_PIPELINE_INPUT_GYRO_CALIBRATED);
    assert((output.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_CALIBRATED) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               good | IMU_PIPELINE_INPUT_GYRO_CLIPPED |
                               IMU_PIPELINE_INPUT_ACCEL_CLIPPED);
    assert((output.latched_faults & IMU_FAULT_GYRO_SATURATED) != 0u);
    assert((output.latched_faults & IMU_FAULT_ACCEL_SATURATED) != 0u);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE)) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               good | IMU_PIPELINE_INPUT_ACCEL_CLIPPED);
    assert((output.latched_faults & IMU_FAULT_ACCEL_SATURATED) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);

    /*
     * An accelerometer-only failure invalidates the public interval and
     * gravity correction, but the independent valid gyro channel still
     * propagates the internal relative attitude.
     */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.flags = good | IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
    input.gyro_flu_rad_s.z = 1.0f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    input = stationary_input(1u, 2000u, 0u);
    input.flags = good | IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
    input.gyro_flu_rad_s.z = 1.0f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(fabsf(output.q_wb.z) > 1.0e-4f);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE)) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.flags = good | IMU_PIPELINE_INPUT_FIFO_OVERFLOW |
                  IMU_PIPELINE_INPUT_TIMESTAMP_ERROR;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_FIFO_OVERFLOW) != 0u);
    assert((output.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.gyro_flu_rad_s.x = NAN;
    input.specific_force_flu_m_s2.y = NAN;
    input.temperature_c = NAN;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_DATA_INVALID) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_RAW) == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_TEMPERATURE) == 0u);
}

static void test_reset_batch_clock_and_window_full_paths(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 4000u, 4u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 9u);
    input.fifo_batch_sequence = 88u;
    input.fifo_batch_count = 4u;
    input.fifo_batch_index = 0u;
    input.irq_timestamp_us = 0u;
    input.dma_complete_timestamp_us = 0u;
    input.irq_timestamp_valid = false;
    input.dma_complete_timestamp_valid = false;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 1250u, 9u);
    input.fifo_batch_sequence = 88u;
    input.fifo_batch_count = 4u;
    input.fifo_batch_index = 1u;
    input.irq_timestamp_us = 2200u;
    input.dma_complete_timestamp_us = 2220u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.validity == 0u);
    assert((output.latched_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert((output.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);
    assert(pipeline.fifo_batch.state ==
           IMU_FIFO_BATCH_STATE_FAULTED);
    input = stationary_input(2u, 1500u, 10u);
    input.fifo_batch_sequence = 89u;
    input.fifo_batch_count = 1u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);

    imu_pipeline_default_config(&config, 4000u, 4u);
    assert(imu_pipeline_init(&pipeline, &config));
    pipeline.preintegrator.config.max_intervals = 1u;
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 1250u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(2u, 1500u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    assert(output.source_interval_count == 1u);
    assert(pipeline.preintegrator.has_previous);
}

static void test_profile_configuration_and_fatal_config(void)
{
    const uint32_t rates[] = {1000u, 2000u, 4000u, 8000u};
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_output_t output;

    for (size_t index = 0u; index < sizeof(rates) / sizeof(rates[0]); index++) {
        imu_pipeline_default_config(&config, rates[index], (uint16_t)rates[index]);
        assert(imu_pipeline_init(&pipeline, &config));
        assert(pipeline.gyro_antialias.sample_rate_hz == rates[index]);
    }
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.schema_version++;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.output_hz = 500u;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.clock.nominal_us_per_tick = 0.0;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.stationary.enter_dwell_us = 0u;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.stationary.maximum_dt_us = 0u;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.stationary.gyro_mean_exit_rad_s =
        config.stationary.gyro_mean_enter_rad_s - 0.001f;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.stationary.accel_vibration_enter_m_s2 = NAN;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.estimator.max_gravity_correction_age_us = 0u;
    assert(!imu_pipeline_init(&pipeline, &config));
    imu_pipeline_default_config(&config, 1000u, 1u);
    config.estimator.max_gravity_correction_age_us = 2000u;
    config.estimator.max_coast_age_us = 1000u;
    assert(!imu_pipeline_init(&pipeline, &config));

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               IMU_PIPELINE_INPUT_ONLINE |
                               IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                               IMU_PIPELINE_INPUT_ACCEL_CALIBRATED |
                               IMU_PIPELINE_INPUT_CONFIG_ERROR);
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert((output.latched_faults & IMU_FAULT_SELF_TEST) != 0u);
}

static void test_explicit_self_test_states(void)
{
    const imu_pipeline_input_flags_t baseline =
        IMU_PIPELINE_INPUT_ONLINE |
        IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
        IMU_PIPELINE_INPUT_ACCEL_CALIBRATED |
        IMU_PIPELINE_INPUT_TEMPERATURE_VALID;
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u, baseline);
    assert(output.health_state == IMU_HEALTH_SELF_TEST);
    assert((output.latched_faults & IMU_FAULT_SELF_TEST) == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               baseline |
                               IMU_PIPELINE_INPUT_SELF_TEST_STARTED |
                               IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE);
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert((output.latched_faults & IMU_FAULT_SELF_TEST) != 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    output = push_one_interval(&pipeline, 0u, 1000u,
                               baseline | IMU_PIPELINE_INPUT_SELF_TEST_PASSED);
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
}

static void test_moving_startup_rejects_uncalibrated_gyro(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.flags &= ~(IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                     IMU_PIPELINE_INPUT_ACCEL_CALIBRATED);
    input.gyro_flu_rad_s.z = 1.0f;
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(1u, 2000u, 0u);
    input.flags &= ~(IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                     IMU_PIPELINE_INPUT_ACCEL_CALIBRATED);
    input.gyro_flu_rad_s.z = 1.0f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.q_wb.w == 1.0f);
    assert(output.q_wb.x == 0.0f);
    assert(output.q_wb.y == 0.0f);
    assert(output.q_wb.z == 0.0f);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_ATTITUDE) == 0u);
    assert((output.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(output.estimator_generation == 1u);
    assert(output.health_state == IMU_HEALTH_SELF_TEST);
}

static void test_uncalibrated_startup_does_not_consume_alignment_budget(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    bool output_seen = false;

    imu_pipeline_default_config(&config, 1000u, 0u);
    config.health.alignment_timeout_us = 2000u;
    assert(imu_pipeline_init(&pipeline, &config));

    /*
     * Keep feeding structurally valid stationary samples for five times the
     * nominal alignment deadline while both calibration prerequisites are
     * explicitly unavailable.
     */
    for (uint32_t index = 0u; index < 12u; index++) {
        input = stationary_input(index, 1000u + index * 1000u, 0u);
        input.flags &= ~(IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                         IMU_PIPELINE_INPUT_ACCEL_CALIBRATED);
        if (imu_pipeline_push(&pipeline, &input)) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            output_seen = true;
            assert(output.health_state != IMU_HEALTH_DEGRADED);
            assert(output.health_state != IMU_HEALTH_FAILED);
            assert((output.latched_faults &
                    IMU_FAULT_ALIGNMENT_TIMEOUT) == 0u);
        }
    }

    assert(output_seen);
    assert(output.health_state == IMU_HEALTH_ALIGNING);
    assert((output.active_faults & IMU_FAULT_CALIBRATION) != 0u);
    assert((output.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_ALIGNMENT_TIMEOUT) == 0u);
}

static void test_defensive_boundary_paths(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    const float zero_bias[3] = {0.0f, 0.0f, 0.0f};
    const float changed_bias[3] = {0.001f, 0.0f, 0.0f};

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.specific_force_flu_m_s2.z = NAN;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_DATA_INVALID) != 0u);

    /* Finite zero specific force takes the gravity-innovation/freefall path. */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.specific_force_flu_m_s2 = imu_vec3f(0.0f, 0.0f, 0.0f);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.specific_force_flu_m_s2 = imu_vec3f(0.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.accel_reject_flags & IMU_ACCEL_REJECT_FREEFALL) != 0u);

    /* A repeated IRQ/DMA time on a new batch must be rejected, not reused. */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 1u;
    input.irq_timestamp_us = 1100u;
    input.dma_complete_timestamp_us = 1120u;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.irq_timestamp_us = 1100u;
    input.dma_complete_timestamp_us = 1120u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.irq_time_us == 0u);
    assert(output.dma_complete_time_us == 0u);

    /*
     * Exercise both bounded WINDOW_FULL failure exits using corrupted state.
     * A consumed FIFO/timestamp observation must replace the prior valid
     * public sample with one explicit fatal result, never return as ordinary
     * "no cadence output".
     */
    imu_pipeline_default_config(&config, 4000u, 4u);
    assert(imu_pipeline_init(&pipeline, &config));
    for (uint32_t index = 0u; index <= 4u; index++) {
        input = stationary_input(index, 1000u + index * 250u, 0u);
        assert(imu_pipeline_push(&pipeline, &input) == (index == 4u));
    }
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) != 0u);
    pipeline.preintegrator.config.max_intervals = 0u;
    input = stationary_input(5u, 2250u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 1u);
    assert(output.validity == 0u);
    assert((output.active_faults &
            (IMU_FAULT_INTERNAL | IMU_FAULT_DATA_INVALID)) ==
           (IMU_FAULT_INTERNAL | IMU_FAULT_DATA_INVALID));
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert(pipeline.irq_time.accepted_count == 6u);

    assert(imu_pipeline_init(&pipeline, &config));
    for (uint32_t index = 0u; index <= 5u; index++) {
        input = stationary_input(index, 1000u + index * 250u, 0u);
        assert(imu_pipeline_push(&pipeline, &input) == (index == 4u));
        if (index == 4u) {
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert(output.sequence == 0u);
        }
    }
    pipeline.preintegrator.config.max_intervals = 0u;
    input = stationary_input(6u, 2500u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 1u);
    assert(output.validity == 0u);
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
    assert(output.health_state == IMU_HEALTH_FAILED);

    /* The same failure must retire a pending calibration boundary exactly once. */
    assert(imu_pipeline_init(&pipeline, &config));
    for (uint32_t index = 0u; index <= 4u; index++) {
        input = stationary_input(index, 1000u + index * 250u, 0u);
        assert(imu_pipeline_push(&pipeline, &input) == (index == 4u));
    }
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 0u);
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, changed_bias,
               true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    pipeline.preintegrator.config.max_intervals = 0u;
    input = stationary_input(5u, 2250u, 0u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 1u);
    assert(output.validity == 0u);
    assert(output.calibration_generation == 8u);
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    assert(!pipeline.calibration_boundary_pending);
    assert(!pipeline.calibration_reset_pending);

    imu_pipeline_reset(&pipeline, true);
    assert(pipeline.health.latched_faults == 0u);
    assert(pipeline.pending_faults == 0u);
    pipeline.initialized = false;
    imu_pipeline_reset(&pipeline, true);

    assert(imu_pipeline_transition_calibration(
               NULL, zero_bias, changed_bias,
               true, false, 1u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(imu_pipeline_init(&pipeline, &config));
    pipeline.trusted_accel_update_count = 3u;
    pipeline.stationary_detected = true;
    pipeline.stationary_bootstrap_elapsed_us = 2000u;
    pipeline.pending_faults = IMU_FAULT_COMMUNICATION;
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, changed_bias,
               true, false, 1u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    assert(pipeline.trusted_accel_update_count == 3u);
    assert(!pipeline.stationary_detected);
    assert(pipeline.stationary_bootstrap_elapsed_us == 0u);
    assert(pipeline.calibration_generation == 1u);
    /* A provenance boundary drops samples, never the faults they observed. */
    assert(pipeline.pending_faults == IMU_FAULT_COMMUNICATION);
    pipeline.initialized = false;
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, changed_bias,
               true, false, 2u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);

    /* A corrupted VQF instance must be contained by the numeric-fault reset. */
    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    pipeline.vqf.magic = 0u;
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.latched_faults & IMU_FAULT_ESTIMATOR) != 0u);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(output.estimator_generation == 1u);
    assert((output.estimator_status &
            IMU_VQF_STATUS_CONFIGURED) != 0u);
    assert((output.estimator_status &
            IMU_VQF_STATUS_FAULT_MASK) == 0u);
}

static void init_fast_aligned_pipeline(
    imu_pipeline_t *pipeline,
    imu_pipeline_config_t *config,
    imu_pipeline_output_t *output)
{
    imu_pipeline_input_t input;

    imu_pipeline_default_config(config, 1000u, 1u);
    configure_fast_stationary_detector(config, 2000u);
    config->confidence.stationary_rise_rate_per_s = 1000.0f;
    assert(imu_pipeline_init(pipeline, config));
    pipeline->health.state = IMU_HEALTH_RUNNING;

    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(pipeline, &input));
    assert(imu_pipeline_take_output(pipeline, output));
    assert(output->estimator_state ==
           IMU_PIPELINE_ESTIMATOR_ALIGNING);
    input = stationary_input(2u, 3000u, 0u);
    assert(imu_pipeline_push(pipeline, &input));
    assert(imu_pipeline_take_output(pipeline, output));
    assert(output->estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
    assert((output->validity &
            IMU_PIPELINE_VALID_ATTITUDE) != 0u);
    /* This helper bypasses the full startup dwell to start runtime tests. */
    pipeline->health.state = IMU_HEALTH_RUNNING;
    pipeline->health.consecutive_good_updates = 0u;
    pipeline->health.consecutive_bad_updates = 0u;
    output->health_state = IMU_HEALTH_RUNNING;
}

static void test_recovering_health_keeps_valid_attitude_available(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    pipeline.health.state = IMU_HEALTH_RECOVERING;
    pipeline.health.consecutive_good_updates = 0u;
    input = stationary_input(3u, 4000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_RECOVERING);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_GRAVITY_AIDED)) ==
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_GRAVITY_AIDED));
}

static void test_failed_health_invalidates_every_public_output(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    pipeline.health.state = IMU_HEALTH_RECOVERING;
    pipeline.health.state_entered_us = 0u;
    pipeline.health.config.recovering_timeout_us = 1u;

    input = stationary_input(3u, 4000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert((output.active_faults &
            IMU_FAULT_RECOVERY_TIMEOUT) != 0u);
    assert(output.validity == 0u);

    /*
     * FAILED is terminal. Later healthy samples may remain observable for
     * diagnostics, but none can reacquire public validity without reset.
     */
    input = stationary_input(4u, 5000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert(output.validity == 0u);
}

static void test_runtime_configuration_recovery_and_exhaustion(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;
    bool saw_recovering = false;
    bool saw_running = false;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 1000u;
    event.reset_generation = 0u;
    event.faults = IMU_FAULT_CONFIGURATION;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_SELF_TEST);
    assert(output.validity == 0u);
    assert((output.latched_faults &
            IMU_FAULT_CONFIGURATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_SELF_TEST) == 0u);
    /*
     * The real driver increments reset_generation while recovering the
     * pre-first-sample configuration fault. The reset discontinuity must remain
    * visible without being reclassified as a failed physical self-test.
     */
    input = stationary_input(0u, 2000u, 1u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_ALIGNING);
    assert(output.reset_generation == 1u);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_TIME_SYNC |
             IMU_PIPELINE_VALID_TEMPERATURE)) == 0u);
    assert((output.active_faults &
            IMU_FAULT_CONFIGURATION) == 0u);
    assert((output.active_faults &
            IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_CONFIGURATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_COMMUNICATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_SELF_TEST) == 0u);
    input = stationary_input(1u, 3000u, 1u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state != IMU_HEALTH_FAILED);
    assert((output.active_faults &
            IMU_FAULT_CONFIGURATION) == 0u);
    assert((output.latched_faults &
            IMU_FAULT_CONFIGURATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_SELF_TEST) == 0u);

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    pipeline.health.config.good_updates_to_recovering = 1u;
    pipeline.health.config.good_updates_to_running = 1u;

    input = stationary_input(3u, 4000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_DEGRADED);
    assert((output.active_faults &
            IMU_FAULT_CONFIGURATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_CONFIGURATION) != 0u);
    assert((output.latched_faults &
            IMU_FAULT_SELF_TEST) == 0u);
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_TIME_SYNC)) == 0u);

    /*
     * The driver publishes no sample until its own reset/config/readback has
     * completed. Model that boundary with a new sensor reset generation while
     * keeping the independent MCU IRQ/DMA clock monotonic.
     */
    for (uint32_t index = 0u; index < 32u; index++) {
        input = stationary_input(
            4u + index, 1000u + index * 1000u, 1u);
        input.irq_timestamp_us = 5000u + index * 1000u;
        input.dma_complete_timestamp_us =
            input.irq_timestamp_us + 20u;
        if (!imu_pipeline_push(&pipeline, &input)) {
            continue;
        }
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.health_state != IMU_HEALTH_FAILED);
        assert((output.latched_faults &
                IMU_FAULT_CONFIGURATION) != 0u);
        if (output.health_state == IMU_HEALTH_RECOVERING) {
            saw_recovering = true;
        }
        if (output.health_state == IMU_HEALTH_RUNNING) {
            saw_running = true;
            break;
        }
    }
    assert(saw_recovering);
    assert(saw_running);
    assert((output.active_faults &
            IMU_FAULT_CONFIGURATION) == 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_ATTITUDE) != 0u);

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 4000u;
    event.reset_generation = 0u;
    event.faults =
        IMU_FAULT_CONFIGURATION |
        IMU_FAULT_RECOVERY_TIMEOUT;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.health_state == IMU_HEALTH_FAILED);
    assert(output.validity == 0u);
    assert((output.latched_faults &
            (IMU_FAULT_CONFIGURATION |
             IMU_FAULT_RECOVERY_TIMEOUT)) ==
           (IMU_FAULT_CONFIGURATION |
            IMU_FAULT_RECOVERY_TIMEOUT));
}

static void test_atomic_calibration_transitions(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_t snapshot;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_quatf_t q_before;
    float residual_before[3];
    float residual_after[3];
    float sigma;
    const float zero_bias[3] = {0.0f, 0.0f, 0.0f};
    const float new_bias[3] = {0.001f, -0.002f, 0.003f};
    const float impossible_bias[3] = {1.0f, 0.0f, 0.0f};
    float invalid_bias[3] = {NAN, 0.0f, 0.0f};
    uint32_t generation_before;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    input = stationary_input(3u, 4000u, 0u);
    input.gyro_flu_rad_s.z = 0.3f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    q_before = output.q_wb;
    assert(fabsf(q_before.z) > 1.0e-5f);
    assert(imu_vqf_get_gyro_bias(
        &pipeline.vqf, residual_before, &sigma));
    generation_before = pipeline.estimator_generation;

    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, new_bias,
               true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    assert(memcmp(&pipeline.output.q_wb, &q_before,
                  sizeof(q_before)) == 0);
    assert(pipeline.estimator_generation == generation_before);
    assert(pipeline.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
    assert(pipeline.have_trusted_gravity);
    assert(pipeline.preintegrator.has_previous);
    assert(pipeline.calibration_generation == 8u);
    assert(imu_vqf_get_gyro_bias(
        &pipeline.vqf, residual_after, &sigma));
    for (size_t axis = 0u; axis < 3u; axis++) {
        assert(fabsf(
            (residual_before[axis] + zero_bias[axis]) -
            (residual_after[axis] + new_bias[axis])) < 1.0e-7f);
    }

    /* A second transition cannot overtake the pending provenance boundary. */
    snapshot = pipeline;
    assert(imu_pipeline_transition_calibration(
               &pipeline, new_bias, zero_bias,
               true, false, 9u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(memcmp(&pipeline, &snapshot, sizeof(pipeline)) == 0);

    /*
     * At a completed 1 kHz boundary, the first new-generation interval is
     * continuous: no dt or rotation is discarded and no synthetic output is
     * inserted.
     */
    input = stationary_input(4u, 5000u, 0u);
    input.calibration_generation = 8u;
    input.gyro_flu_rad_s.z = 0.3f - new_bias[2];
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.calibration_generation == 8u);
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_angle_flu_rad.z -
                 (0.3f - new_bias[2]) * 0.001f) < 2.0e-7f);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_GRAVITY_AIDED)) ==
           (IMU_PIPELINE_VALID_ATTITUDE |
            IMU_PIPELINE_VALID_GRAVITY_AIDED));
    assert((output.latched_faults &
            (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR)) == 0u);

    /*
     * Invalid transition arguments are atomic, including generation reuse.
     * This compares the complete fixed-allocation state byte-for-byte.
     */
    snapshot = pipeline;
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, invalid_bias,
               true, false, 9u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(memcmp(&pipeline, &snapshot, sizeof(pipeline)) == 0);
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, new_bias,
               true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(memcmp(&pipeline, &snapshot, sizeof(pipeline)) == 0);

    /* Acceleration history cannot cross a calibration-domain boundary. */
    generation_before = pipeline.estimator_generation;
    assert(imu_pipeline_transition_calibration(
               &pipeline, NULL, NULL,
               false, true, 9u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
    assert(pipeline.output.q_wb.w == 1.0f);
    assert(pipeline.output.q_wb.x == 0.0f);
    assert(pipeline.output.q_wb.y == 0.0f);
    assert(pipeline.output.q_wb.z == 0.0f);
    assert(pipeline.estimator_generation == generation_before + 1u);
    assert(pipeline.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(!pipeline.have_trusted_gravity);
    assert(!pipeline.gyro_continuity_intact);
    assert(pipeline.calibration_generation == 9u);
    input = stationary_input(5u, 6000u, 0u);
    input.calibration_generation = 9u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.validity == 0u);
    assert(output.integration_dt_ns == 0u);
    assert(output.calibration_generation == 9u);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(output.health_state == IMU_HEALTH_ALIGNING);

    /*
     * If a bias transfer cannot fit VQF's configured residual range, reset
     * into the new external-calibration domain and publish latched evidence.
     */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, impossible_bias,
               true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_REBASE_RESET);
    assert(pipeline.output.q_wb.w == 1.0f);
    assert(pipeline.estimator_generation == 1u);
    assert((pipeline.pending_faults &
            (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR)) ==
           (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR));
    assert((pipeline.health.latched_faults &
            (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR)) ==
           (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR));
    input = stationary_input(1u, 2000u, 0u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.validity == 0u);
    assert((output.latched_faults &
            (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR)) ==
           (IMU_FAULT_CALIBRATION | IMU_FAULT_ESTIMATOR));

    /* Generation provenance is contiguous and cannot wrap silently. */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    snapshot = pipeline;
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, new_bias,
               true, false, 9u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(memcmp(&pipeline, &snapshot, sizeof(pipeline)) == 0);
    pipeline.calibration_generation = UINT32_MAX;
    snapshot = pipeline;
    assert(imu_pipeline_transition_calibration(
               &pipeline, zero_bias, new_bias,
               true, false, 0u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_INVALID);
    assert(memcmp(&pipeline, &snapshot, sizeof(pipeline)) == 0);

    /* An undeclared generation change is a public fail-closed event. */
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.validity == 0u);
    assert((output.latched_faults &
            (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL)) ==
           (IMU_FAULT_CALIBRATION | IMU_FAULT_INTERNAL));
}

static void test_calibration_transition_rate_phases(void)
{
    const uint32_t rates[] = {1000u, 2000u, 4000u, 8000u};
    const float old_bias[3] = {0.0f, 0.0f, 0.0f};
    const float new_bias[3] = {0.0f, 0.0f, 0.003f};

    for (size_t rate_index = 0u;
         rate_index < sizeof(rates) / sizeof(rates[0]);
         rate_index++) {
        imu_pipeline_t pipeline;
        imu_pipeline_config_t config;
        imu_pipeline_input_t input;
        imu_pipeline_output_t output;
        imu_quatf_t q_before;
        float residual_before[3];
        float residual_after[3];
        float sigma;
        const uint32_t rate_hz = rates[rate_index];
        const uint32_t intervals_per_output = rate_hz / 1000u;
        const uint32_t period_us = 1000000u / rate_hz;

        imu_pipeline_default_config(
            &config, rate_hz, (uint16_t)rate_hz);
        assert(imu_pipeline_init(&pipeline, &config));
        for (uint32_t index = 0u;
             index <= intervals_per_output;
             index++) {
            input = stationary_input(
                index, 1000u + index * period_us, 0u);
            input.gyro_flu_rad_s.z = 0.3f;
            assert(imu_pipeline_push(&pipeline, &input) ==
                   (index == intervals_per_output));
        }
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.sequence == 0u);
        q_before = output.q_wb;
        assert(imu_vqf_get_gyro_bias(
            &pipeline.vqf, residual_before, &sigma));

        assert(imu_pipeline_transition_calibration(
                   &pipeline, old_bias, new_bias,
                   true, false, 8u) ==
               IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
        assert(memcmp(
            &pipeline.output.q_wb, &q_before,
            sizeof(q_before)) == 0);
        assert(imu_vqf_get_gyro_bias(
            &pipeline.vqf, residual_after, &sigma));
        assert(fabsf(
            (0.3f - residual_before[2]) -
            ((0.3f - new_bias[2]) - residual_after[2])) <
            2.0e-7f);

        input = stationary_input(
            intervals_per_output + 1u,
            1000u + (intervals_per_output + 1u) * period_us,
            0u);
        input.calibration_generation = 8u;
        input.gyro_flu_rad_s.z = 0.3f - new_bias[2];
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.sequence == 1u);
        assert(output.calibration_generation == 8u);
        if (rate_hz == 1000u) {
            assert(output.integration_dt_ns == 1000000u);
            assert((output.validity &
                    IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
            assert(fabsf(output.delta_angle_flu_rad.z -
                         (0.3f - new_bias[2]) * 0.001f) <
                   2.0e-7f);
        } else {
            assert(output.validity == 0u);
            assert(output.integration_dt_ns == 0u);
            for (uint32_t offset = 1u;
                 offset < intervals_per_output;
                 offset++) {
                const uint32_t index =
                    intervals_per_output + 1u + offset;

                input = stationary_input(
                    index, 1000u + index * period_us, 0u);
                input.calibration_generation = 8u;
                input.gyro_flu_rad_s.z =
                    0.3f - new_bias[2];
                assert(imu_pipeline_push(&pipeline, &input) ==
                       (offset ==
                        intervals_per_output - 1u));
            }
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert(output.sequence == 2u);
            assert(output.calibration_generation == 8u);
            assert(output.integration_dt_ns == 1000000u);
            assert((output.validity &
                    IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
            assert(fabsf(output.delta_angle_flu_rad.z -
                         (0.3f - new_bias[2]) * 0.001f) <
                   3.0e-7f);
        }

        for (uint32_t phase = 1u;
             phase < intervals_per_output;
             phase++) {
            uint32_t generation_before;

            assert(imu_pipeline_init(&pipeline, &config));
            for (uint32_t index = 0u; index <= phase; index++) {
                input = stationary_input(
                    index, 1000u + index * period_us, 0u);
                input.gyro_flu_rad_s.z = 0.3f;
                assert(!imu_pipeline_push(&pipeline, &input));
            }
            generation_before = pipeline.estimator_generation;
            assert(imu_pipeline_transition_calibration(
                       &pipeline, old_bias, new_bias,
                       true, false, 8u) ==
                   IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_RESET);
            assert(pipeline.estimator_generation ==
                   generation_before + 1u);
            input = stationary_input(
                phase + 1u,
                1000u + (phase + 1u) * period_us, 0u);
            input.calibration_generation = 8u;
            input.gyro_flu_rad_s.z = 0.3f - new_bias[2];
            assert(imu_pipeline_push(&pipeline, &input));
            assert(imu_pipeline_take_output(&pipeline, &output));
            assert(output.sequence == 0u);
            assert(output.calibration_generation == 8u);
            assert(output.validity == 0u);
            assert(output.integration_dt_ns == 0u);
            assert(output.estimator_generation ==
                   generation_before + 1u);
        }
    }
}

static void test_consumed_invalid_sample_is_published_once(void)
{
    const uint32_t rates[] = {1000u, 4000u};

    for (size_t rate_index = 0u;
         rate_index < sizeof(rates) / sizeof(rates[0]);
         rate_index++) {
        imu_pipeline_t pipeline;
        imu_pipeline_config_t config;
        imu_pipeline_input_t input;
        imu_pipeline_output_t output;

        imu_pipeline_default_config(
            &config, rates[rate_index],
            (uint16_t)rates[rate_index]);
        assert(imu_pipeline_init(&pipeline, &config));
        input = stationary_input(0u, 1000u, 0u);
        input.gyro_flu_rad_s = imu_vec3f(NAN, NAN, NAN);
        input.specific_force_flu_m_s2 =
            imu_vec3f(NAN, NAN, NAN);
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert((output.active_faults &
                IMU_FAULT_DATA_INVALID) != 0u);
        assert((output.active_faults &
                IMU_FAULT_TIMESTAMP) == 0u);
        assert(pipeline.irq_time.accepted_count == 1u);
        assert(pipeline.irq_time.duplicate_count == 0u);

        assert(imu_pipeline_init(&pipeline, &config));
        input = stationary_input(0u, 1000u, 0u);
        assert(!imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_transition_calibration(
                   &pipeline, NULL, NULL,
                   false, true, 8u) ==
               IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
        input = stationary_input(1u, 1000u +
                                 1000000u / rates[rate_index], 0u);
        input.calibration_generation = 8u;
        input.gyro_flu_rad_s = imu_vec3f(NAN, NAN, NAN);
        input.specific_force_flu_m_s2 =
            imu_vec3f(NAN, NAN, NAN);
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.calibration_generation == 8u);
        assert(output.validity == 0u);
        assert((output.active_faults &
                IMU_FAULT_DATA_INVALID) != 0u);
        assert((output.active_faults &
                IMU_FAULT_TIMESTAMP) == 0u);
        assert(pipeline.irq_time.accepted_count == 2u);
        assert(pipeline.irq_time.duplicate_count == 0u);
    }
}

static void test_calibration_reset_coalesces_with_sensor_gap(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    const uint32_t estimator_generation_before = 0u;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));

    assert(imu_pipeline_transition_calibration(
               &pipeline, NULL, NULL, false, true, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_ACCEL_RESET);
    assert(pipeline.estimator_generation ==
           estimator_generation_before + 1u);

    input = stationary_input(1u, 2000u, 1u);
    input.calibration_generation = 8u;
    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 0u);
    assert(output.calibration_generation == 8u);
    assert(output.reset_generation == 1u);
    assert(output.estimator_generation ==
           estimator_generation_before + 1u);
    assert(output.validity == 0u);
    assert(output.integration_dt_ns == 0u);
    assert((output.active_faults &
            (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
             IMU_FAULT_DATA_INVALID)) ==
           (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
            IMU_FAULT_DATA_INVALID));
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
    assert(!pipeline.calibration_boundary_pending);
    assert(!pipeline.calibration_reset_pending);

    input = stationary_input(2u, 3000u, 1u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 1u);
    assert(output.calibration_generation == 8u);
    assert(output.reset_generation == 1u);
    assert(output.integration_dt_ns == 1000000u);
    assert((output.validity &
            IMU_PIPELINE_VALID_INCREMENTS) != 0u);
    assert(output.estimator_generation ==
           estimator_generation_before + 1u);
}

static void test_clean_rebase_coalesces_with_reset_gap_multirate(void)
{
    const uint32_t rates[] = {1000u, 2000u, 4000u, 8000u};
    const float old_bias[3] = {0.0f, 0.0f, 0.0f};
    const float new_bias[3] = {0.001f, -0.002f, 0.003f};

    for (size_t rate_index = 0u;
         rate_index < sizeof(rates) / sizeof(rates[0]);
         rate_index++) {
        imu_pipeline_t pipeline;
        imu_pipeline_config_t config;
        imu_pipeline_input_t input;
        imu_pipeline_output_t output;
        const uint32_t rate_hz = rates[rate_index];
        const uint32_t intervals = rate_hz / 1000u;
        const uint32_t period_us = 1000000u / rate_hz;
        const uint32_t base_irq =
            UINT32_MAX - intervals * period_us - 100u;
        uint32_t estimator_generation_before;

        imu_pipeline_default_config(
            &config, rate_hz, (uint16_t)rate_hz);
        assert(imu_pipeline_init(&pipeline, &config));
        for (uint32_t index = 0u; index <= intervals; index++) {
            input = stationary_input(
                index, 1000u + index * period_us, 0u);
            input.irq_timestamp_us =
                (uint32_t)((uint64_t)base_irq +
                           (uint64_t)index * period_us);
            input.dma_complete_timestamp_us =
                input.irq_timestamp_us + 20u;
            assert(imu_pipeline_push(&pipeline, &input) ==
                   (index == intervals));
        }
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.sequence == 0u);
        estimator_generation_before =
            pipeline.estimator_generation;

        assert(imu_pipeline_transition_calibration(
                   &pipeline, old_bias, new_bias,
                   true, false, 8u) ==
               IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);

        input = stationary_input(
            intervals + 1u, 1000u, 1u);
        input.calibration_generation = 8u;
        input.irq_timestamp_us =
            (uint32_t)((uint64_t)base_irq +
                       (uint64_t)(intervals + 1u) * period_us);
        input.dma_complete_timestamp_us =
            input.irq_timestamp_us + 20u;
        input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.sequence == 1u);
        assert(output.calibration_generation == 8u);
        assert(output.reset_generation == 1u);
        assert(output.validity == 0u);
        assert(output.integration_dt_ns == 0u);
        assert(output.irq_time_us > (uint64_t)UINT32_MAX);
        assert(output.dma_complete_time_us > (uint64_t)UINT32_MAX);
        assert((output.active_faults &
                (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
                 IMU_FAULT_DATA_INVALID)) ==
               (IMU_FAULT_COMMUNICATION | IMU_FAULT_FIFO_GAP |
                IMU_FAULT_DATA_INVALID));
        assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
        assert(output.estimator_generation ==
               estimator_generation_before + 1u);
        assert(!pipeline.calibration_boundary_pending);
        assert(!pipeline.calibration_reset_pending);

        for (uint32_t offset = 1u; offset <= intervals; offset++) {
            input = stationary_input(
                intervals + 1u + offset,
                1000u + offset * period_us, 1u);
            input.calibration_generation = 8u;
            input.irq_timestamp_us =
                (uint32_t)((uint64_t)base_irq +
                           (uint64_t)(intervals + 1u + offset) *
                               period_us);
            input.dma_complete_timestamp_us =
                input.irq_timestamp_us + 20u;
            assert(imu_pipeline_push(&pipeline, &input) ==
                   (offset == intervals));
        }
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(output.sequence == 2u);
        assert(output.integration_dt_ns == 1000000u);
        assert((output.validity &
                IMU_PIPELINE_VALID_INCREMENTS) != 0u);
        assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
        assert(output.estimator_generation ==
               estimator_generation_before + 1u);
    }
}

static void test_pending_calibration_boundary_fault_paths(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;
    const float old_bias[3] = {0.0f, 0.0f, 0.0f};
    const float new_bias[3] = {0.001f, 0.0f, 0.0f};

    imu_pipeline_default_config(&config, 1000u, 1u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_transition_calibration(
               &pipeline, old_bias, new_bias, true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 2100u;
    event.reset_generation = 0u;
    event.faults = IMU_FAULT_COMMUNICATION;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 0u);
    assert(output.calibration_generation == 8u);
    assert(output.validity == 0u);
    assert((output.active_faults &
            (IMU_FAULT_COMMUNICATION | IMU_FAULT_DATA_INVALID)) ==
           (IMU_FAULT_COMMUNICATION | IMU_FAULT_DATA_INVALID));
    assert(!pipeline.calibration_boundary_pending);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_transition_calibration(
               &pipeline, old_bias, new_bias, true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    input = stationary_input(1u, 2000u, 0u);
    input.calibration_generation = 8u;
    input.fifo_batch_count = 0u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 0u);
    assert(output.calibration_generation == 8u);
    assert(output.validity == 0u);
    assert((output.active_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert(!pipeline.calibration_boundary_pending);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.fifo_batch_count = 0u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(imu_pipeline_transition_calibration(
               &pipeline, old_bias, new_bias, true, false, 8u) ==
           IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_RESET);
    input = stationary_input(2u, 3000u, 0u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sequence == 1u);
    assert(output.calibration_generation == 8u);
    assert(output.validity == 0u);
    assert((output.active_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert(!pipeline.calibration_boundary_pending);
    assert(!pipeline.calibration_reset_pending);
}

static void test_fault_event_reset_preserves_dma_wrap_epoch(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;

    imu_pipeline_default_config(&config, 1000u, 1u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.irq_timestamp_us = UINT32_MAX - 100u;
    input.dma_complete_timestamp_us = UINT32_MAX - 80u;
    assert(!imu_pipeline_push(&pipeline, &input));

    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 99u;
    event.reset_generation = 1u;
    event.faults = IMU_FAULT_COMMUNICATION;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.irq_time_us > (uint64_t)UINT32_MAX);
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);

    input = stationary_input(1u, 1000u, 1u);
    input.irq_timestamp_us = 199u;
    input.dma_complete_timestamp_us = 219u;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(2u, 2000u, 1u);
    input.irq_timestamp_us = 1199u;
    input.dma_complete_timestamp_us = 1219u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.irq_time_us > (uint64_t)UINT32_MAX);
    assert(output.dma_complete_time_us > (uint64_t)UINT32_MAX);
    assert((output.active_faults & IMU_FAULT_TIMESTAMP) == 0u);
}

static void test_native_vqf_advances_while_startup_is_unqualified(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    const float physical_norm =
        IMU_CORE_STANDARD_GRAVITY_M_S2 + 1.0f;

    imu_pipeline_default_config(&config, 1000u, 1u);
    configure_fast_stationary_detector(&config, 2000u);
    config.confidence.moving_rise_rate_per_s = 1000.0f;
    config.confidence.stationary_rise_rate_per_s = 1000.0f;
    assert(imu_pipeline_init(&pipeline, &config));

    input = stationary_input(0u, 1000u, 0u);
    input.gyro_flu_rad_s.z = 0.2f;
    input.specific_force_flu_m_s2.z = physical_norm;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.gyro_flu_rad_s.z = 0.2f;
    input.specific_force_flu_m_s2.z = physical_norm;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));

    assert(pipeline.vqf.accel_update_count == 1u);
    assert(pipeline.trusted_accel_update_count == 0u);
    assert(fabsf(pipeline.vqf.last_accel_norm_m_s2 -
                 physical_norm) < 1.0e-6f);
    assert(pipeline.vqf.last_accel_correction_rate_rad_s == 0.0f);
    assert(pipeline.vqf.have_accel);
    assert((pipeline.vqf.status &
            IMU_VQF_STATUS_ORIENTATION_VALID) != 0u);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_ALIGNING);
    assert(output.correction_age_us == UINT32_MAX);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_GRAVITY_AIDED |
             IMU_PIPELINE_VALID_YAW_RELATIVE)) == 0u);
}

static void test_hard_reject_skips_sample_then_native_vqf_resumes(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_quatf_t quaternion_before;
    uint32_t sequence = 3u;
    uint32_t timestamp_us = 4000u;
    uint32_t accel_updates;
    uint32_t clean_updates = 0u;
    bool native_update_observed = false;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    assert(pipeline.confidence.confidence == 1.0f);
    assert(pipeline.confidence.correction_enabled);
    assert(!pipeline.confidence.hard_reject_recovery);
    quaternion_before = output.q_wb;

    input = stationary_input(sequence++, timestamp_us, 0u);
    timestamp_us += 1000u;
    input.flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.confidence.hard_reject_recovery);
    assert(!pipeline.confidence.correction_enabled);
    assert(!imu_accel_confidence_correction_enabled(
        &pipeline.confidence));
    assert(memcmp(&output.q_wb, &quaternion_before,
                  sizeof(quaternion_before)) == 0);
    assert(pipeline.accel_elapsed_known);
    accel_updates = pipeline.vqf.accel_update_count;

    /*
     * The clipped observation itself is excluded. As soon as a complete
     * clean interval is available again, native VQF must resume even while
     * the diagnostic confidence gate is still in hysteretic recovery.
     */
    while (!native_update_observed) {
        input = stationary_input(sequence++, timestamp_us, 0u);
        timestamp_us += 1000u;
        input.specific_force_flu_m_s2 =
            imu_vec3f(0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2, 0.0f);
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert(!pipeline.confidence.correction_enabled);
        assert(!imu_accel_confidence_correction_enabled(
            &pipeline.confidence));
        if (pipeline.vqf.accel_update_count > accel_updates) {
            assert(pipeline.vqf.accel_update_count ==
                   accel_updates + 1u);
            native_update_observed = true;
            assert(fabsf(pipeline.vqf.last_accel_dt_s - 0.001f) <
                   1.0e-7f);
            assert(pipeline.vqf.last_accel_correction_rate_rad_s > 0.0f);
            assert(memcmp(&output.q_wb, &quaternion_before,
                          sizeof(quaternion_before)) != 0);
        }
        clean_updates++;
        assert(clean_updates < 4u);
    }
    assert(native_update_observed);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_TRACKING);
}

static void test_hard_reject_recovery_does_not_overweight_tilt(void)
{
    const uint32_t timestamps_us[3] = {4001u, 5000u, 6001u};
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_vqf_t fixed_rate_reference;
    imu_vqf_t accumulated_dt_negative_control;
    float skipped_accel_dt_s = 0.0f;
    uint32_t accel_updates_before;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    fixed_rate_reference = pipeline.vqf;
    accumulated_dt_negative_control = pipeline.vqf;
    accel_updates_before = pipeline.vqf.accel_update_count;

    for (uint32_t phase = 0u; phase < 3u; phase++) {
        float gyro[3];
        float accel[3];
        float dt_s;
        imu_vec3f_t average_gyro;

        input = stationary_input(
            3u + phase, timestamps_us[phase], 0u);
        input.gyro_flu_rad_s =
            imu_vec3f(0.4f, -0.3f, 0.05f);
        if (phase == 0u) {
            /*
             * The +g to -g and -g to +g trapezoids are both zero and must be
             * hard-rejected. The following +g-to-tilted interval is the first
             * accepted observation and contains a real roll/pitch transient.
             */
            input.specific_force_flu_m_s2 =
                imu_vec3f(0.0f, 0.0f,
                          -IMU_CORE_STANDARD_GRAVITY_M_S2);
        } else if (phase == 2u) {
            input.specific_force_flu_m_s2 =
                imu_vec3f(4.0f, -3.0f,
                          IMU_CORE_STANDARD_GRAVITY_M_S2);
        }

        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        dt_s = pipeline.vqf.last_gyro_dt_s;
        assert(dt_s > 0.0f);
        average_gyro = imu_vec3f_scale(
            output.delta_angle_flu_rad, 1.0f / dt_s);
        gyro[0] = average_gyro.x;
        gyro[1] = average_gyro.y;
        gyro[2] = average_gyro.z;
        assert((imu_vqf_update_gyro(
                    &fixed_rate_reference, gyro, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert((imu_vqf_update_gyro(
                    &accumulated_dt_negative_control,
                    gyro, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        skipped_accel_dt_s += dt_s;

        if (phase < 2u) {
            assert((imu_vqf_invalidate_rest_evidence(
                        &fixed_rate_reference) &
                    IMU_VQF_STATUS_FAULT_MASK) == 0u);
            assert((imu_vqf_invalidate_rest_evidence(
                        &accumulated_dt_negative_control) &
                    IMU_VQF_STATUS_FAULT_MASK) == 0u);
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_FREEFALL) != 0u);
            assert(pipeline.vqf.accel_update_count ==
                   accel_updates_before);
            continue;
        }

        assert((output.validity &
                IMU_PIPELINE_VALID_DELTA_VELOCITY) != 0u);
        {
            const imu_vec3f_t average_accel = imu_vec3f_scale(
                output.delta_velocity_flu_m_s, 1.0f / dt_s);

            accel[0] = average_accel.x;
            accel[1] = average_accel.y;
            accel[2] = average_accel.z;
        }
        assert((imu_vqf_update_accel(
                    &fixed_rate_reference, accel, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert((imu_vqf_update_accel(
                    &accumulated_dt_negative_control,
                    accel, skipped_accel_dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
    }

    assert(memcmp(&pipeline.vqf, &fixed_rate_reference,
                  sizeof(fixed_rate_reference)) == 0);
    assert(memcmp(&pipeline.vqf, &accumulated_dt_negative_control,
                  sizeof(accumulated_dt_negative_control)) != 0);
    assert(pipeline.vqf.accel_update_count ==
           accel_updates_before + 1u);
    assert(fabsf(pipeline.vqf.last_accel_dt_s - 0.001001f) <
           1.0e-7f);
    /*
     * This tilted, rotating recovery observation is not rest evidence.
     * Its rest timer must therefore remain clear; the quiet-recovery test
     * below separately proves that accepted stationary time advances by
     * exactly the observation's own interval.
     */
    assert(pipeline.vqf.rest_time_s == 0.0f);
    assert(pipeline.vqf.last_accel_correction_rate_rad_s > 0.0f);
    assert(
        pipeline.vqf.last_accel_correction_rate_rad_s >
        2.9f *
            accumulated_dt_negative_control
                .last_accel_correction_rate_rad_s);
    assert(fabsf(
               pipeline.vqf.last_accel_correction_rate_rad_s *
                   pipeline.vqf.last_accel_dt_s -
               accumulated_dt_negative_control
                       .last_accel_correction_rate_rad_s *
                   accumulated_dt_negative_control.last_accel_dt_s) <
           1.0e-5f);
    assert(fabsf(
               accumulated_dt_negative_control.last_accel_dt_s -
               0.003001f) < 1.0e-7f);
    assert(accumulated_dt_negative_control.rest_time_s == 0.0f);
    assert(fabsf(output.q_wb.x) + fabsf(output.q_wb.y) > 1.0e-4f);
    assert((pipeline.vqf.sticky_status &
            IMU_VQF_STATUS_DT_DEVIATION) == 0u);
    assert((accumulated_dt_negative_control.sticky_status &
            IMU_VQF_STATUS_DT_DEVIATION) != 0u);
}

static void test_stationary_rest_restarts_after_hard_reject(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_vqf_t fixed_rate_reference;
    imu_vqf_t stale_rest_negative_control;
    uint32_t sequence = 3u;
    uint32_t timestamp_us = 4000u;
    uint32_t accel_updates_before;
    uint32_t stationary_samples = 0u;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    while (!pipeline.vqf.rest_detected) {
        input = stationary_input(sequence++, timestamp_us, 0u);
        timestamp_us += 1000u;
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        stationary_samples++;
        assert(stationary_samples < 2000u);
    }
    assert(pipeline.vqf.rest_time_s >=
           pipeline.vqf.params.rest_min_time_s);
    fixed_rate_reference = pipeline.vqf;
    stale_rest_negative_control = pipeline.vqf;
    accel_updates_before = pipeline.vqf.accel_update_count;

    for (uint32_t phase = 0u; phase < 3u; phase++) {
        float gyro[3];
        float accel[3];
        float dt_s;
        imu_vec3f_t average_gyro;

        input = stationary_input(sequence++, timestamp_us, 0u);
        timestamp_us += 1000u;
        if (phase == 0u) {
            input.specific_force_flu_m_s2 =
                imu_vec3f(0.0f, 0.0f,
                          -IMU_CORE_STANDARD_GRAVITY_M_S2);
        }
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        dt_s = pipeline.vqf.last_gyro_dt_s;
        average_gyro = imu_vec3f_scale(
            output.delta_angle_flu_rad, 1.0f / dt_s);
        gyro[0] = average_gyro.x;
        gyro[1] = average_gyro.y;
        gyro[2] = average_gyro.z;
        assert((imu_vqf_update_gyro(
                    &fixed_rate_reference, gyro, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert((imu_vqf_update_gyro(
                    &stale_rest_negative_control,
                    gyro, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);

        if (phase < 2u) {
            assert((output.accel_reject_flags &
                    IMU_ACCEL_REJECT_FREEFALL) != 0u);
            assert((imu_vqf_invalidate_rest_evidence(
                        &fixed_rate_reference) &
                    IMU_VQF_STATUS_FAULT_MASK) == 0u);
            assert(!pipeline.vqf.rest_detected);
            assert(pipeline.vqf.rest_time_s == 0.0f);
            assert(pipeline.vqf.accel_update_count ==
                   accel_updates_before);
            continue;
        }

        {
            const imu_vec3f_t average_accel = imu_vec3f_scale(
                output.delta_velocity_flu_m_s, 1.0f / dt_s);

            accel[0] = average_accel.x;
            accel[1] = average_accel.y;
            accel[2] = average_accel.z;
        }
        assert((imu_vqf_update_accel(
                    &fixed_rate_reference, accel, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
        assert((imu_vqf_update_accel(
                    &stale_rest_negative_control, accel, dt_s) &
                IMU_VQF_STATUS_FAULT_MASK) == 0u);
    }

    assert(memcmp(&pipeline.vqf, &fixed_rate_reference,
                  sizeof(fixed_rate_reference)) == 0);
    assert(!pipeline.vqf.rest_detected);
    assert(fabsf(pipeline.vqf.rest_time_s - 0.001f) <
           1.0e-7f);
    assert(pipeline.vqf.accel_update_count ==
           accel_updates_before + 1u);
    assert(stale_rest_negative_control.rest_detected);
    assert(
        stale_rest_negative_control.bias_covariance[0] +
            stale_rest_negative_control.bias_covariance[4] +
            stale_rest_negative_control.bias_covariance[8] <
        pipeline.vqf.bias_covariance[0] +
            pipeline.vqf.bias_covariance[4] +
            pipeline.vqf.bias_covariance[8]);
}

static void test_hard_integrity_rejections_are_fail_closed_once(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    uint32_t accel_updates_before;
    uint32_t detector_rejections_before;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    accel_updates_before = pipeline.vqf.accel_update_count;
    detector_rejections_before =
        pipeline.stationary_detector.rejected_sample_count;

    input = stationary_input(3u, 4000u, 0u);
    /* Trapezoidal interval average of the prior +g and this -g is zero. */
    input.specific_force_flu_m_s2 =
        imu_vec3f(0.0f, 0.0f, -IMU_CORE_STANDARD_GRAVITY_M_S2);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.accel_reject_flags &
            IMU_ACCEL_REJECT_FREEFALL) != 0u);
    assert(pipeline.vqf.accel_update_count == accel_updates_before);
    assert(pipeline.stationary_detector.rejected_sample_count ==
           detector_rejections_before + 1u);

    /*
     * A bounded upstream validator decision must survive the confidence
     * telemetry layer. Force the stationary detector's physical input bound
     * while keeping every scalar finite, then prove that acceleration is not
     * forwarded to VQF.
     */
    init_fast_aligned_pipeline(&pipeline, &config, &output);
    accel_updates_before = pipeline.vqf.accel_update_count;
    detector_rejections_before =
        pipeline.stationary_detector.rejected_sample_count;
    input = stationary_input(3u, 4000u, 0u);
    input.gyro_flu_rad_s = imu_vec3f(1000.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.accel_reject_flags &
            IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);
    assert(pipeline.vqf.accel_update_count == accel_updates_before);
    assert(pipeline.stationary_detector.rejected_sample_count ==
           detector_rejections_before + 1u);
}

static void test_accel_disturbance_coast_and_expiry(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;
    uint32_t trusted_before;
    uint32_t accel_updates_before;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    trusted_before = pipeline.trusted_accel_update_count;
    accel_updates_before = pipeline.vqf.accel_update_count;

    input = stationary_input(3u, 4000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
    input.gyro_flu_rad_s.z = 0.1f;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));

    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_COASTING);
    assert(output.estimator_generation == 0u);
    assert(output.health_state == IMU_HEALTH_RUNNING);
    assert(output.correction_age_us == 1000u);
    assert(pipeline.trusted_accel_update_count == trusted_before);
    assert(pipeline.vqf.accel_update_count == accel_updates_before);
    assert((output.validity &
            IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_DELTA_VELOCITY) == 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_ATTITUDE) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_ATTITUDE_COASTING) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_GRAVITY_AIDED) != 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.estimator_state ==
           output.estimator_state);
    assert(diagnostics.estimator_generation ==
           output.estimator_generation);
    assert(diagnostics.correction_age_us ==
           output.correction_age_us);

    imu_pipeline_default_config(&config, 1000u, 1u);
    configure_fast_stationary_detector(&config, 2000u);
    config.confidence.stationary_rise_rate_per_s = 1000.0f;
    config.estimator.max_gravity_correction_age_us = 1000u;
    config.estimator.max_coast_age_us = 3000u;
    assert(imu_pipeline_init(&pipeline, &config));
    pipeline.health.state = IMU_HEALTH_RUNNING;
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    input = stationary_input(2u, 3000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    trusted_before = pipeline.trusted_accel_update_count;

    for (uint32_t index = 3u; index <= 6u; ++index) {
        input = stationary_input(
            index, 1000u + index * 1000u, 0u);
        input.flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
    }
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(output.estimator_generation == 0u);
    assert(pipeline.trusted_accel_update_count == trusted_before);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_ATTITUDE_COASTING |
             IMU_PIPELINE_VALID_GRAVITY_AIDED |
             IMU_PIPELINE_VALID_YAW_RELATIVE)) == 0u);
}

static void test_gyro_break_generation_and_validity_split(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_quatf_t before;
    bool reacquired = false;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    before = output.q_wb;
    input = stationary_input(3u, 4000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(output.estimator_generation == 1u);
    assert(output.health_state != IMU_HEALTH_RUNNING);
    assert(fabsf(output.q_wb.w - before.w) < 1.0e-6f);
    assert(fabsf(output.q_wb.x - before.x) < 1.0e-6f);
    assert(fabsf(output.q_wb.y - before.y) < 1.0e-6f);
    assert(fabsf(output.q_wb.z - before.z) < 1.0e-6f);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_YAW_RELATIVE)) == 0u);

    input = stationary_input(4u, 5000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.estimator_generation == 1u);
    for (uint32_t index = 5u; index < 120u; ++index) {
        input = stationary_input(
            index, 1000u + index * 1000u, 0u);
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        if (output.estimator_state ==
            IMU_PIPELINE_ESTIMATOR_TRACKING) {
            reacquired = true;
            break;
        }
    }
    assert(reacquired);
    assert(output.estimator_generation == 1u);
    assert((output.validity &
            (IMU_PIPELINE_VALID_ATTITUDE |
             IMU_PIPELINE_VALID_YAW_RELATIVE)) ==
           (IMU_PIPELINE_VALID_ATTITUDE |
            IMU_PIPELINE_VALID_YAW_RELATIVE));

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    input = stationary_input(3u, 4000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_GYRO_CLIPPED;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity &
            IMU_PIPELINE_VALID_DELTA_ANGLE) == 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_DELTA_VELOCITY) != 0u);
    assert((output.validity &
            IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert(output.estimator_generation == 1u);

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    pipeline.estimator_generation = UINT32_MAX;
    pipeline.gyro_continuity_intact = true;
    input = stationary_input(3u, 4000u, 0u);
    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.estimator_generation == UINT32_MAX);
}

static void test_accel_unknown_gap_reprime_never_fakes_dt(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_fault_event_t event;
    uint32_t accel_updates_before;

    init_fast_aligned_pipeline(&pipeline, &config, &output);
    accel_updates_before = pipeline.vqf.accel_update_count;
    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 3500u;
    event.reset_generation = 0u;
    event.faults = IMU_FAULT_ACCEL_SATURATED;
    assert(imu_pipeline_report_fault_event(&pipeline, &event));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(!pipeline.accel_elapsed_known);

    /* Re-establish the preintegrator endpoint after the out-of-band gap. */
    input = stationary_input(3u, 4000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(4u, 5000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.vqf.accel_update_count ==
           accel_updates_before);
    assert(output.estimator_state ==
           IMU_PIPELINE_ESTIMATOR_REACQUIRE);
    assert(pipeline.accel_elapsed_known);

    input = stationary_input(5u, 6000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.vqf.accel_update_count ==
           accel_updates_before + 1u);
    assert(fabsf(pipeline.vqf.last_accel_dt_s - 0.001f) <
           1.0e-7f);
}

static void assert_fifo_rejection(
    imu_pipeline_t *pipeline,
    imu_fifo_batch_result_t expected_result)
{
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;

    assert(imu_pipeline_take_output(pipeline, &output));
    assert(output.validity == 0u);
    assert(output.integration_dt_ns == 0u);
    assert(output.source_interval_count == 0u);
    assert((output.active_faults &
            (IMU_FAULT_FIFO_GAP | IMU_FAULT_DATA_INVALID)) ==
           (IMU_FAULT_FIFO_GAP | IMU_FAULT_DATA_INVALID));
    assert(imu_pipeline_get_diagnostics(pipeline, &diagnostics));
    assert(diagnostics.fifo_state == IMU_FIFO_BATCH_STATE_FAULTED);
    assert(diagnostics.last_fifo_result == expected_result);
    assert(diagnostics.fifo_latched_fault == expected_result);
    assert(diagnostics.fifo_rejected_sample_count == 1u);
}

static void test_fifo_structure_rejection_matrix(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_input_t next;

    imu_pipeline_default_config(&config, 1000u, 9u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 0u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(pipeline.sensor_time.accepted_count == 0u);
    assert(!pipeline.preintegrator.has_previous);
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_COUNT_ERROR);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 33u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_COUNT_ERROR);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 2u;
    input.fifo_batch_index = 1u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_INDEX_ERROR);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 2u;
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(pipeline.sensor_time.accepted_count == 1u);
    next = stationary_input(1u, 2000u, 0u);
    next.fifo_batch_sequence = input.fifo_batch_sequence;
    next.fifo_batch_count = 3u;
    next.fifo_batch_index = 1u;
    assert(imu_pipeline_push(&pipeline, &next));
    assert(pipeline.sensor_time.accepted_count == 1u);
    assert(pipeline.vqf.gyro_update_count == 0u);
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_COUNT_CHANGED);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 3u;
    assert(!imu_pipeline_push(&pipeline, &input));
    next = input;
    next.sequence = 1u;
    next.sensor_timestamp_us = 2000u;
    next.fifo_batch_index = 2u;
    assert(imu_pipeline_push(&pipeline, &next));
    assert(pipeline.sensor_time.accepted_count == 1u);
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_INDEX_ERROR);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 2u;
    assert(!imu_pipeline_push(&pipeline, &input));
    next = stationary_input(1u, 2000u, 0u);
    next.fifo_batch_sequence = input.fifo_batch_sequence;
    next.fifo_batch_count = 2u;
    next.fifo_batch_index = 1u;
    assert(imu_pipeline_push(&pipeline, &next));
    assert(pipeline.sensor_time.accepted_count == 1u);
    assert_fifo_rejection(
        &pipeline, IMU_FIFO_BATCH_TIME_ORDER_ERROR);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_count = 2u;
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_push(&pipeline, &input));
    assert(pipeline.sensor_time.accepted_count == 1u);
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_DUPLICATE);
}

static void test_fifo_fault_stickiness_and_recovery(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;
    uint32_t sensor_accept_count;

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.fifo_batch_sequence = 10u;
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(1u, 2000u, 0u);
    input.fifo_batch_sequence = 12u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_SEQUENCE_GAP);
    sensor_accept_count = pipeline.sensor_time.accepted_count;

    input.fifo_batch_sequence = 11u;
    assert(!imu_pipeline_push(&pipeline, &input));
    assert(!pipeline.output_ready);
    assert(pipeline.sensor_time.accepted_count == sensor_accept_count);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_fifo_result == IMU_FIFO_BATCH_FAULTED);
    assert(diagnostics.fifo_latched_fault ==
           IMU_FIFO_BATCH_SEQUENCE_GAP);
    assert(diagnostics.fifo_rejected_sample_count == 1u);

    input.fifo_batch_sequence = 50u;
    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity &
            (IMU_PIPELINE_VALID_RAW |
             IMU_PIPELINE_VALID_INCREMENTS |
             IMU_PIPELINE_VALID_ATTITUDE)) == 0u);
    assert((output.active_faults & IMU_FAULT_FIFO_GAP) != 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.fifo_state == IMU_FIFO_BATCH_STATE_READY);
    assert(diagnostics.last_fifo_result == IMU_FIFO_BATCH_END);
    assert(diagnostics.fifo_latched_fault == IMU_FIFO_BATCH_NONE);
    assert(diagnostics.fifo_resync_count == 1u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 7u);
    input.fifo_batch_count = 0u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert_fifo_rejection(&pipeline, IMU_FIFO_BATCH_COUNT_ERROR);
    input = stationary_input(1u, 2000u, 8u);
    input.fifo_batch_sequence = 77u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.fifo_state == IMU_FIFO_BATCH_STATE_READY);
    assert(diagnostics.fifo_reset_count == 1u);
    assert((output.active_faults & IMU_FAULT_COMMUNICATION) != 0u);
}

static void test_fifo_wrap_nonnominal_and_time_domains(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(UINT32_MAX, UINT32_MAX - 500u, 0u);
    input.fifo_batch_sequence = UINT32_MAX;
    input.irq_timestamp_us = UINT32_MAX - 100u;
    input.dma_complete_timestamp_us = UINT32_MAX - 80u;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(0u, 499u, 0u);
    input.fifo_batch_sequence = 0u;
    input.irq_timestamp_us = 899u;
    input.dma_complete_timestamp_us = 919u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.sensor_end_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(500));
    assert(output.irq_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(900));
    assert(output.interval_end_time_us ==
           (uint64_t)UINT32_MAX + UINT64_C(900));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.fifo_latched_fault == IMU_FIFO_BATCH_NONE);
    assert(diagnostics.fifo_accepted_sample_count == 2u);

    imu_pipeline_default_config(&config, 4000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    for (uint32_t index = 0u; index < 5u; ++index) {
        input = stationary_input(index, 1000u + index * 250u, 0u);
        assert(imu_pipeline_push(&pipeline, &input) == (index == 4u));
    }
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.source_interval_count == 4u);
    assert(output.integration_dt_ns == 1000000u);
    assert(output.interval_end_time_us == 0u);
    assert(output.sensor_end_time_us == 2000u);
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) != 0u);
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.clock_skipped_anchor_count == 5u);
    assert(diagnostics.clock_accepted_anchor_count == 0u);

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    input.irq_timestamp_us = 0u;
    input.dma_complete_timestamp_us = 0u;
    input.irq_timestamp_valid = false;
    input.dma_complete_timestamp_valid = false;
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.irq_timestamp_us = 0u;
    input.dma_complete_timestamp_us = 0u;
    input.irq_timestamp_valid = false;
    input.dma_complete_timestamp_valid = false;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us == 0u);
    assert(output.sensor_end_time_us == 2000u);
    assert(pipeline.health.last_update_us == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(pipeline.health.last_update_us == 2100u);
    input = stationary_input(2u, 3000u, 0u);
    input.irq_timestamp_us = 0u;
    input.dma_complete_timestamp_us = 10000u;
    input.irq_timestamp_valid = false;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us == 3100u);
    assert(pipeline.health.last_update_us == 10000u);
    input = stationary_input(3u, 4000u, 0u);
    input.irq_timestamp_us = 0u;
    input.dma_complete_timestamp_us = 0u;
    input.irq_timestamp_valid = false;
    input.dma_complete_timestamp_valid = false;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us == 4100u);
    assert(pipeline.health.last_update_us == 10000u);
    assert(pipeline.health.last_update_us != output.sensor_end_time_us);
}

static void test_explicit_sensor_edge_anchors_backlog_batch_end(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));

    for (uint32_t index = 0u; index < 4u; ++index) {
        const uint32_t batch = index / 2u;

        input = stationary_input(
            index, 1000u + index * 1000u, 0u);
        input.fifo_batch_sequence = batch;
        input.fifo_batch_index = (uint8_t)(index % 2u);
        input.fifo_batch_count = 2u;
        input.irq_timestamp_us =
            batch == 0u ? 102000u : 104000u;
        input.dma_complete_timestamp_us =
            input.irq_timestamp_us + 20u;
        input.flags |=
            IMU_PIPELINE_INPUT_SENSOR_EDGE_ANCHOR;

        assert(imu_pipeline_push(&pipeline, &input) ==
               (index != 0u));
        if (index != 0u) {
            assert(imu_pipeline_take_output(
                &pipeline, &output));
        }
    }

    assert(output.interval_end_time_us == 104000u);
    assert((output.validity &
            IMU_PIPELINE_VALID_TIME_SYNC) != 0u);
    assert(imu_pipeline_get_diagnostics(
        &pipeline, &diagnostics));
    assert(diagnostics.clock_accepted_anchor_count == 2u);
    assert(diagnostics.clock_rejected_anchor_count == 0u);
    assert(diagnostics.clock_skipped_anchor_count == 0u);
}

static void test_clock_rate_drives_integration_without_phase_dt(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    uint64_t previous_interval_end_us;

    imu_pipeline_default_config(&config, 1000u, 9u);
    config.clock.rate_gain = 1.0;
    config.clock.min_rate_update_ticks = 2000u;
    assert(imu_pipeline_init(&pipeline, &config));

    input = stationary_input(0u, 1000u, 0u);
    input.irq_timestamp_us = 100000u;
    input.dma_complete_timestamp_us = 100020u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(1u, 2000u, 0u);
    input.irq_timestamp_us = 100992u;
    input.dma_complete_timestamp_us = 101012u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_angle_flu_rad.x - 0.001f) < 1.0e-7f);
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));
    previous_interval_end_us = output.interval_end_time_us;

    input = stationary_input(2u, 3000u, 0u);
    input.irq_timestamp_us = 101984u;
    input.dma_complete_timestamp_us = 102004u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(fabs(pipeline.clock.us_per_tick - 0.992) < 1.0e-12);
    assert(fabsf(pipeline.preintegrator.config.seconds_per_sensor_tick -
                 1.0e-6f) < 1.0e-12f);
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_angle_flu_rad.x - 0.001f) < 1.0e-7f);
    /*
     * The affine phase servo rounds this endpoint 999 us after the previous
     * one. Neither phase nor a slope learned at this endpoint may
     * retrospectively change the completed interval.
     */
    assert(output.interval_end_time_us - previous_interval_end_us == 999u);
    previous_interval_end_us = output.interval_end_time_us;

    input = stationary_input(3u, 4000u, 0u);
    input.irq_timestamp_us = 102976u;
    input.dma_complete_timestamp_us = 102996u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(fabsf(pipeline.preintegrator.config.seconds_per_sensor_tick -
                 0.992e-6f) < 1.0e-12f);
    assert(output.integration_dt_ns == 992000u);
    assert(fabsf(output.delta_angle_flu_rad.x - 0.000992f) < 1.0e-7f);
    assert(output.interval_end_time_us - previous_interval_end_us == 990u);

    input = stationary_input(4u, 5000u, 1u);
    input.irq_timestamp_us = 103968u;
    input.dma_complete_timestamp_us = 103988u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(fabsf(pipeline.preintegrator.config.seconds_per_sensor_tick -
                 1.0e-6f) < 1.0e-12f);

    input = stationary_input(5u, 6000u, 1u);
    input.irq_timestamp_us = 104960u;
    input.dma_complete_timestamp_us = 104980u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.integration_dt_ns == 1000000u);
    assert(fabsf(output.delta_angle_flu_rad.x - 0.001f) < 1.0e-7f);

    input = stationary_input(6u, 7000u, 1u);
    input.irq_timestamp_us = 105952u;
    input.dma_complete_timestamp_us = 105972u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(output.integration_dt_ns == 1000000u);

    pipeline.clock.us_per_tick = 0.5;
    input = stationary_input(7u, 8000u, 1u);
    input.irq_timestamp_us = 106944u;
    input.dma_complete_timestamp_us = 106964u;
    input.gyro_flu_rad_s = imu_vec3f(1.0f, 0.0f, 0.0f);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_INCREMENTS) == 0u);
    assert((output.active_faults & IMU_FAULT_INTERNAL) != 0u);
    assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
}

static void test_clock_rate_activation_across_fifo_batch_rates(void)
{
    const uint32_t rates[] = {1000u, 2000u, 4000u, 8000u};

    for (size_t rate_index = 0u;
         rate_index < sizeof(rates) / sizeof(rates[0]);
         ++rate_index) {
        imu_pipeline_t pipeline;
        imu_pipeline_config_t config;
        imu_pipeline_input_t input;
        imu_pipeline_output_t output;
        const uint32_t rate_hz = rates[rate_index];
        const uint32_t samples_per_batch = rate_hz / 1000u;
        const uint32_t nominal_sample_ticks = 1000000u / rate_hz;
        const uint32_t mixed_dt_us =
            (samples_per_batch - 1u) * nominal_sample_ticks +
            (nominal_sample_ticks * 992u) / 1000u;
        bool saw_mixed_window = false;
        bool saw_steady_window = false;

        imu_pipeline_default_config(
            &config, rate_hz, (uint16_t)rate_hz);
        config.clock.rate_gain = 1.0;
        assert(imu_pipeline_init(&pipeline, &config));

        for (uint32_t index = 0u;
             index <= 3u * samples_per_batch;
             ++index) {
            const uint32_t batch = index / samples_per_batch;

            input = stationary_input(
                index, 1000u + index * nominal_sample_ticks, 0u);
            input.fifo_batch_sequence = batch;
            input.fifo_batch_count = (uint8_t)samples_per_batch;
            input.fifo_batch_index =
                (uint8_t)(index % samples_per_batch);
            input.irq_timestamp_us = 100000u + batch * 992u;
            input.dma_complete_timestamp_us =
                input.irq_timestamp_us + 20u;
            input.gyro_flu_rad_s =
                imu_vec3f(1.0f, 0.0f, 0.0f);

            if (imu_pipeline_push(&pipeline, &input)) {
                assert(imu_pipeline_take_output(&pipeline, &output));
                if (index == 2u * samples_per_batch) {
                    assert(output.integration_dt_ns ==
                           mixed_dt_us * 1000u);
                    saw_mixed_window = true;
                } else if (index == 3u * samples_per_batch) {
                    assert(output.integration_dt_ns == 992000u);
                    saw_steady_window = true;
                }
            }

            if (index == 2u * samples_per_batch - 1u) {
                assert(imu_clock_mapper_is_synchronized(
                    &pipeline.clock));
                assert(fabs(pipeline.clock.us_per_tick - 0.992) <
                       1.0e-12);
                assert(fabsf(
                           pipeline.preintegrator.config
                               .seconds_per_sensor_tick -
                           1.0e-6f) < 1.0e-12f);
            } else if (index == 2u * samples_per_batch) {
                assert(fabsf(
                           pipeline.preintegrator.config
                               .seconds_per_sensor_tick -
                           0.992e-6f) < 1.0e-12f);
            }
        }

        assert(saw_mixed_window);
        assert(saw_steady_window);
    }
}

static void test_clock_clamp_blocks_time_sync_until_clean_rate(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;

    imu_pipeline_default_config(&config, 1000u, 9u);
    config.clock.max_rate_error_ppm = 1000.0;
    config.clock.offset_gain = 0.0;
    config.clock.rate_gain = 1.0;
    config.clock.max_anchor_residual_us = 2000.0;
    config.clock.min_rate_update_ticks = 1000u;
    assert(imu_pipeline_init(&pipeline, &config));

    input = stationary_input(0u, 1000u, 0u);
    input.irq_timestamp_us = 100000u;
    input.dma_complete_timestamp_us = 100020u;
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(1u, 2000u, 0u);
    input.irq_timestamp_us = 101000u;
    input.dma_complete_timestamp_us = 101020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) != 0u);
    assert(imu_clock_mapper_has_trusted_rate(&pipeline.clock));
    assert(imu_clock_mapper_is_synchronized(&pipeline.clock));

    input = stationary_input(2u, 3000u, 0u);
    input.irq_timestamp_us = 103000u;
    input.dma_complete_timestamp_us = 103020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.integration_dt_ns == 1000000u);
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(imu_clock_mapper_has_trusted_rate(&pipeline.clock));
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_RATE_CLAMPED);

    /*
     * Start a non-nominal two-sample batch. No anchor is observed at index
     * zero, so TIME_SYNC must remain false instead of reappearing merely
     * because the previous interval-local rejection latch was cleared.
     */
    input = stationary_input(3u, 4000u, 0u);
    input.fifo_batch_sequence = 3u;
    input.fifo_batch_count = 2u;
    input.fifo_batch_index = 0u;
    input.irq_timestamp_us = 104000u;
    input.dma_complete_timestamp_us = 104020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(output.integration_dt_ns == 1000000u);
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));

    input = stationary_input(4u, 5000u, 0u);
    input.fifo_batch_sequence = 3u;
    input.fifo_batch_count = 2u;
    input.fifo_batch_index = 1u;
    input.irq_timestamp_us = 104000u;
    input.dma_complete_timestamp_us = 104020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.clock_skipped_anchor_count == 1u);
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_RATE_CLAMPED);

    input = stationary_input(5u, 6000u, 0u);
    input.fifo_batch_sequence = 4u;
    input.irq_timestamp_us = 105000u;
    input.dma_complete_timestamp_us = 105020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) != 0u);
    assert(imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_UPDATED);
}

static void test_corrupt_clock_rate_config_fails_closed(void)
{
    for (uint32_t fault_case = 0u; fault_case < 7u; ++fault_case) {
        imu_pipeline_t pipeline;
        imu_pipeline_config_t config;
        imu_pipeline_input_t input;
        imu_pipeline_output_t output;

        imu_pipeline_default_config(&config, 1000u, 9u);
        assert(imu_pipeline_init(&pipeline, &config));
        switch (fault_case) {
        case 0u:
            pipeline.config.clock.nominal_us_per_tick = NAN;
            break;
        case 1u:
            pipeline.config.clock.nominal_us_per_tick = 0.0;
            break;
        case 2u:
            pipeline.config.clock.max_rate_error_ppm = NAN;
            break;
        case 3u:
            pipeline.config.clock.max_rate_error_ppm = -1.0;
            break;
        case 4u:
            pipeline.config.clock.max_rate_error_ppm = 1000000.0;
            break;
        case 5u:
            pipeline.config.clock.nominal_us_per_tick = DBL_MAX;
            break;
        case 6u:
            pipeline.config.clock.nominal_us_per_tick =
                nextafter(0.0, 1.0);
            pipeline.config.clock.max_rate_error_ppm = 999999.0;
            break;
        default:
            assert(false);
        }

        input = stationary_input(0u, 1000u, 0u);
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &output));
        assert((output.validity &
                IMU_PIPELINE_VALID_INCREMENTS) == 0u);
        assert((output.active_faults &
                (IMU_FAULT_TIMESTAMP | IMU_FAULT_INTERNAL)) ==
               (IMU_FAULT_TIMESTAMP | IMU_FAULT_INTERNAL));
        assert((output.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    }
}

static void test_clock_anchor_outcomes_fail_closed(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_diagnostics_t diagnostics;

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) != 0u);
    input = stationary_input(2u, 3000u, 0u);
    input.irq_timestamp_us = 100000u;
    input.dma_complete_timestamp_us = 100020u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert(output.interval_end_time_us == 3100u);
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert((output.validity & IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.clock_anchor_result_valid);
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_OUTLIER);
    assert(diagnostics.clock_accepted_anchor_count == 2u);
    assert(diagnostics.clock_rejected_anchor_count == 1u);

    imu_pipeline_default_config(&config, 1000u, 9u);
    config.clock.max_rate_error_ppm = 100.0;
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    input = stationary_input(1u, 2000u, 0u);
    input.irq_timestamp_us = 3100u;
    input.dma_complete_timestamp_us = 3120u;
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(output.integration_dt_ns == 1000000u);
    assert(!imu_clock_mapper_is_synchronized(&pipeline.clock));
    assert(fabs(pipeline.clock.us_per_tick - 1.0) < 1.0e-12);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_RATE_CLAMPED);
    assert(diagnostics.clock_rate_clamp_count == 1u);
    assert(diagnostics.clock_accepted_anchor_count == 2u);
    assert(diagnostics.clock_rejected_anchor_count == 0u);

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    pipeline.clock.last_anchor_sensor_tick = 5000u;
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_NON_MONOTONIC);
    assert(diagnostics.clock_rejected_anchor_count == 1u);

    imu_pipeline_default_config(&config, 1000u, 9u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    pipeline.clock.config.nominal_us_per_tick = 0.0;
    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    assert((output.validity & IMU_PIPELINE_VALID_TIME_SYNC) == 0u);
    assert(imu_pipeline_get_diagnostics(&pipeline, &diagnostics));
    assert(diagnostics.last_clock_anchor_result ==
           IMU_CLOCK_ANCHOR_INVALID);
}

static bool pipelines_equal_ignoring_generation(
    const imu_pipeline_t *left,
    const imu_pipeline_t *right)
{
    imu_pipeline_t left_copy;
    imu_pipeline_t right_copy;

    assert(left != NULL);
    assert(right != NULL);
    left_copy = *left;
    right_copy = *right;
    left_copy.state_generation = 0u;
    right_copy.state_generation = 0u;
    return memcmp(&left_copy, &right_copy,
                  sizeof(left_copy)) == 0;
}

static void run_transaction_to_ready_while_committed_is_unchanged(
    imu_pipeline_transaction_t *transaction,
    imu_pipeline_t *committed,
    const imu_pipeline_input_t *input,
    uint32_t *step_count)
{
    imu_pipeline_t before;
    imu_pipeline_transaction_step_result_t result;
    uint32_t count = 0u;

    assert(transaction != NULL);
    assert(committed != NULL);
    assert(input != NULL);
    before = *committed;
    assert(imu_pipeline_transaction_begin(
        transaction, committed, input));
    assert(memcmp(&before, committed, sizeof(before)) == 0);
    do {
        const imu_pipeline_transaction_phase_t before_phase =
            imu_pipeline_transaction_phase(transaction);

        result = imu_pipeline_transaction_step(transaction);
        count++;
        assert(count <= 5u);
        assert(memcmp(&before, committed, sizeof(before)) == 0);
        if (result == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS) {
            assert(imu_pipeline_transaction_phase(transaction) ==
                   (imu_pipeline_transaction_phase_t)
                       ((int)before_phase + 1));
        }
    } while (result == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(result == IMU_PIPELINE_TRANSACTION_STEP_READY);
    assert(imu_pipeline_transaction_phase(transaction) ==
           IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY);
    if (step_count != NULL) {
        *step_count = count;
    }
}

static void compare_legacy_and_transaction_input(
    imu_pipeline_t *legacy,
    imu_pipeline_t *staged,
    const imu_pipeline_input_t *input)
{
    imu_pipeline_transaction_t transaction;
    imu_pipeline_output_t legacy_output;
    imu_pipeline_output_t staged_output;
    const bool legacy_published = imu_pipeline_push(legacy, input);

    memset(&transaction, 0, sizeof(transaction));
    run_transaction_to_ready_while_committed_is_unchanged(
        &transaction, staged, input, NULL);
    assert(imu_pipeline_transaction_commit(&transaction, staged));
    assert(imu_pipeline_transaction_phase(&transaction) ==
           IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
    assert(legacy_published == staged->output_ready);
    assert(pipelines_equal_ignoring_generation(legacy, staged));
    assert(legacy->state_generation == staged->state_generation);
    if (legacy_published) {
        assert(imu_pipeline_take_output(legacy, &legacy_output));
        assert(imu_pipeline_take_output(staged, &staged_output));
        assert(memcmp(&legacy_output, &staged_output,
                      sizeof(legacy_output)) == 0);
        assert(pipelines_equal_ignoring_generation(legacy, staged));
        assert(legacy->state_generation == staged->state_generation);
    }
}

static void test_resumable_transaction_phase_isolation(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_t first_sample_pipeline;
    imu_pipeline_t committed_before;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_transaction_t transaction;
    uint32_t gyro_updates;
    uint32_t accel_updates;
    uint32_t step_count;

    imu_pipeline_default_config(&config, 1000u, 21u);
    configure_fast_stationary_detector(&config, 2000u);
    assert(imu_pipeline_init(&first_sample_pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    memset(&transaction, 0, sizeof(transaction));
    run_transaction_to_ready_while_committed_is_unchanged(
        &transaction, &first_sample_pipeline, &input, &step_count);
    assert(step_count == 1u);
    {
        bool candidate_output_ready = true;

        assert(imu_pipeline_transaction_output_ready(
            &transaction, &candidate_output_ready));
        assert(!candidate_output_ready);
    }
    assert(imu_pipeline_transaction_commit(
        &transaction, &first_sample_pipeline));
    assert(!first_sample_pipeline.output_ready);
    assert(first_sample_pipeline.preintegrator.previous_sample
               .reserved_zero == 0u);

    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));
    committed_before = pipeline;

    input = stationary_input(1u, 2000u, 0u);
    input.gyro_flu_rad_s = imu_vec3f(0.1f, -0.2f, 0.3f);
    memset(&transaction, 0, sizeof(transaction));
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_transaction_candidate(&transaction) != NULL);
    assert(imu_pipeline_transaction_input_candidate(&transaction) != NULL);
    gyro_updates = transaction.private_candidate.vqf.gyro_update_count;
    accel_updates = transaction.private_candidate.vqf.accel_update_count;

    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(transaction.phase ==
           IMU_PIPELINE_TRANSACTION_PHASE_VQF_GYRO);
    assert(transaction.private_candidate.vqf.gyro_update_count ==
           gyro_updates);
    assert(transaction.private_candidate.vqf.accel_update_count ==
           accel_updates);
    assert(transaction.private_candidate.preintegrator.previous_sample
               .reserved_zero == 0u);
    assert(!transaction.private_candidate.output_ready);
    assert(imu_pipeline_transaction_candidate(&transaction) == NULL);
    assert(memcmp(&committed_before, &pipeline,
                  sizeof(pipeline)) == 0);

    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(transaction.phase ==
           IMU_PIPELINE_TRANSACTION_PHASE_CONFIDENCE_STATIONARY);
    assert(transaction.private_candidate.vqf.gyro_update_count ==
           gyro_updates + 1u);
    assert(transaction.private_candidate.vqf.accel_update_count ==
           accel_updates);
    assert(!transaction.private_candidate.output_ready);
    assert(memcmp(&committed_before, &pipeline,
                  sizeof(pipeline)) == 0);

    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(transaction.phase ==
           IMU_PIPELINE_TRANSACTION_PHASE_VQF_ACCEL);
    assert(transaction.private_candidate.vqf.gyro_update_count ==
           gyro_updates + 1u);
    assert(transaction.private_candidate.vqf.accel_update_count ==
           accel_updates);
    assert(!transaction.private_candidate.output_ready);
    assert(memcmp(&committed_before, &pipeline,
                  sizeof(pipeline)) == 0);

    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(transaction.phase ==
           IMU_PIPELINE_TRANSACTION_PHASE_PUBLISH_HEALTH);
    assert(transaction.private_candidate.vqf.accel_update_count ==
           accel_updates + 1u);
    assert(!transaction.private_candidate.output_ready);
    assert(memcmp(&committed_before, &pipeline,
                  sizeof(pipeline)) == 0);

    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_READY);
    assert(transaction.phase ==
           IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY);
    assert(transaction.private_candidate.output_ready);
    {
        bool candidate_output_ready = false;

        assert(imu_pipeline_transaction_output_ready(
            &transaction, &candidate_output_ready));
        assert(candidate_output_ready);
    }
    assert(memcmp(&committed_before, &pipeline,
                  sizeof(pipeline)) == 0);
    assert(imu_pipeline_transaction_commit(
        &transaction, &pipeline));
    assert(pipeline.output_ready);
}

static void test_resumable_transaction_legacy_equivalence(void)
{
    imu_pipeline_t legacy;
    imu_pipeline_t staged;
    imu_pipeline_config_t config;

    imu_pipeline_default_config(&config, 1000u, 22u);
    configure_fast_stationary_detector(&config, 4000u);
    assert(imu_pipeline_init(&legacy, &config));
    assert(imu_pipeline_init(&staged, &config));

    for (uint32_t index = 0u; index < 96u; index++) {
        imu_pipeline_input_t input =
            stationary_input(index, 1000u + index * 1000u, 0u);

        input.gyro_flu_rad_s = imu_vec3f(
            0.01f * sinf((float)index * 0.1f),
            -0.02f * cosf((float)index * 0.07f),
            0.15f);
        input.specific_force_flu_m_s2.x =
            0.4f * sinf((float)index * 0.15f);
        input.specific_force_flu_m_s2.y =
            0.2f * cosf((float)index * 0.11f);
        if (index == 12u) {
            input.flags |= IMU_PIPELINE_INPUT_ACCEL_CLIPPED;
        }
        if (index == 24u) {
            input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
        }
        if (index == 40u) {
            input.reset_generation = 1u;
        } else if (index > 40u) {
            input.reset_generation = 1u;
        }
        if (index == 55u) {
            input.flags &= ~IMU_PIPELINE_INPUT_ONLINE;
            input.flags |= IMU_PIPELINE_INPUT_TRANSFER_ERROR;
        }
        if (index == 70u) {
            input.gyro_flu_rad_s.x = NAN;
        }
        compare_legacy_and_transaction_input(
            &legacy, &staged, &input);
    }
}

static void test_resumable_transaction_cancel_reset_gap_and_fault(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_t before;
    imu_pipeline_t reference;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_transaction_t transaction;
    imu_pipeline_fault_event_t event;
    imu_pipeline_output_t output;

    imu_pipeline_default_config(&config, 1000u, 23u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));

    before = pipeline;
    input = stationary_input(1u, 2000u, 0u);
    memset(&transaction, 0, sizeof(transaction));
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    imu_pipeline_transaction_cancel(&transaction);
    assert(transaction.phase == IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
    assert(memcmp(&before, &pipeline, sizeof(pipeline)) == 0);

    input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    imu_pipeline_transaction_cancel(&transaction);
    assert(memcmp(&before, &pipeline, sizeof(pipeline)) == 0);

    input = stationary_input(1u, 2000u, 0u);
    run_transaction_to_ready_while_committed_is_unchanged(
        &transaction, &pipeline, &input, NULL);
    imu_pipeline_reset(&pipeline, false);
    before = pipeline;
    assert(!imu_pipeline_transaction_commit(
        &transaction, &pipeline));
    assert(memcmp(&before, &pipeline, sizeof(pipeline)) == 0);
    imu_pipeline_transaction_cancel(&transaction);

    reference = pipeline;
    memset(&event, 0, sizeof(event));
    event.mcu_time_us = 3100u;
    event.reset_generation = 2u;
    event.faults = IMU_FAULT_COMMUNICATION;
    assert(imu_pipeline_report_fault_event(&reference, &event));

    input = stationary_input(2u, 3000u, 2u);
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_report_fault_event(
        imu_pipeline_transaction_candidate(&transaction), &event));
    assert(imu_pipeline_transaction_adopt_prepared_output(
        &transaction));
    assert(!pipeline.output_ready);
    assert(imu_pipeline_transaction_commit(
        &transaction, &pipeline));
    assert(pipelines_equal_ignoring_generation(
        &reference, &pipeline));
    assert(imu_pipeline_take_output(&reference, &output));
    assert(imu_pipeline_take_output(&pipeline, &output));
}

static void test_resumable_transaction_calibration_candidate(void)
{
    imu_pipeline_t legacy;
    imu_pipeline_t staged;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_transaction_t transaction;
    imu_pipeline_output_t legacy_output;
    imu_pipeline_output_t staged_output;
    const float old_bias[3] = {0.0f, 0.0f, 0.0f};
    const float new_bias[3] = {0.001f, -0.002f, 0.003f};

    imu_pipeline_default_config(&config, 1000u, 24u);
    assert(imu_pipeline_init(&legacy, &config));
    assert(imu_pipeline_init(&staged, &config));
    input = stationary_input(0u, 1000u, 0u);
    compare_legacy_and_transaction_input(&legacy, &staged, &input);

    assert(imu_pipeline_transition_calibration(
        &legacy, old_bias, new_bias, true, false, 8u) ==
        IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    input = stationary_input(1u, 2000u, 0u);
    input.calibration_generation = 8u;
    assert(imu_pipeline_push(&legacy, &input));

    memset(&transaction, 0, sizeof(transaction));
    assert(imu_pipeline_transaction_begin(
        &transaction, &staged, &input));
    assert(imu_pipeline_transition_calibration(
        imu_pipeline_transaction_candidate(&transaction),
        old_bias, new_bias, true, false, 8u) ==
        IMU_PIPELINE_CALIBRATION_TRANSITION_GYRO_REBASED);
    imu_pipeline_transaction_input_candidate(&transaction)
        ->calibration_generation = 8u;
    while (imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS) {
        assert(!staged.output_ready);
    }
    assert(imu_pipeline_transaction_commit(
        &transaction, &staged));
    assert(pipelines_equal_ignoring_generation(&legacy, &staged));
    assert(imu_pipeline_take_output(&legacy, &legacy_output));
    assert(imu_pipeline_take_output(&staged, &staged_output));
    assert(memcmp(&legacy_output, &staged_output,
                  sizeof(legacy_output)) == 0);
}

static void test_resumable_transaction_atomic_commit_and_take(void)
{
    imu_pipeline_t separate;
    imu_pipeline_t atomic;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;

    imu_pipeline_default_config(&config, 1000u, 26u);
    assert(imu_pipeline_init(&separate, &config));
    assert(imu_pipeline_init(&atomic, &config));
    for (uint32_t index = 0u; index < 3u; index++) {
        imu_pipeline_transaction_t separate_transaction;
        imu_pipeline_transaction_t atomic_transaction;
        imu_pipeline_output_t separate_output;
        imu_pipeline_output_t atomic_output;
        const unsigned char sentinel = 0xa5u;
        bool separate_have_output;
        bool atomic_have_output = true;

        input = stationary_input(
            index, 1000u + index * 1000u, 0u);
        memset(&separate_transaction, 0,
               sizeof(separate_transaction));
        memset(&atomic_transaction, 0,
               sizeof(atomic_transaction));
        memset(&separate_output, sentinel,
               sizeof(separate_output));
        memset(&atomic_output, sentinel, sizeof(atomic_output));
        run_transaction_to_ready_while_committed_is_unchanged(
            &separate_transaction, &separate, &input, NULL);
        run_transaction_to_ready_while_committed_is_unchanged(
            &atomic_transaction, &atomic, &input, NULL);

        assert(imu_pipeline_transaction_commit(
            &separate_transaction, &separate));
        separate_have_output =
            imu_pipeline_take_output(&separate, &separate_output);
        assert(imu_pipeline_transaction_commit_and_take(
            &atomic_transaction, &atomic,
            &atomic_output, &atomic_have_output));
        assert(atomic_have_output == separate_have_output);
        if (atomic_have_output) {
            assert(memcmp(&atomic_output, &separate_output,
                          sizeof(atomic_output)) == 0);
        } else {
            for (size_t byte = 0u;
                 byte < sizeof(atomic_output); byte++) {
                assert(((const unsigned char *)&atomic_output)[byte] ==
                       sentinel);
            }
        }
        assert(memcmp(&separate, &atomic,
                      sizeof(separate)) == 0);
    }
}

static void test_resumable_transaction_rejects_output_mutation_and_take(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_t after_mutation;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_output_t output;
    imu_pipeline_transaction_t transaction;
    imu_pipeline_transaction_step_result_t result;

    imu_pipeline_default_config(&config, 1000u, 27u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_push(&pipeline, &input));

    input = stationary_input(1u, 2000u, 0u);
    memset(&transaction, 0, sizeof(transaction));
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_push(&pipeline, &input));
    after_mutation = pipeline;
    do {
        result = imu_pipeline_transaction_step(&transaction);
    } while (result == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(result == IMU_PIPELINE_TRANSACTION_STEP_READY);
    assert(!imu_pipeline_transaction_commit(
        &transaction, &pipeline));
    assert(memcmp(&after_mutation, &pipeline,
                  sizeof(pipeline)) == 0);
    imu_pipeline_transaction_cancel(&transaction);
    assert(imu_pipeline_take_output(&pipeline, &output));

    input = stationary_input(2u, 3000u, 0u);
    assert(imu_pipeline_transaction_begin(
        &transaction, &pipeline, &input));
    assert(imu_pipeline_push(&pipeline, &input));
    assert(imu_pipeline_take_output(&pipeline, &output));
    after_mutation = pipeline;
    do {
        result = imu_pipeline_transaction_step(&transaction);
    } while (result == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    assert(result == IMU_PIPELINE_TRANSACTION_STEP_READY);
    assert(!imu_pipeline_transaction_commit_and_take(
        &transaction, &pipeline, &output,
        &(bool){false}));
    assert(memcmp(&after_mutation, &pipeline,
                  sizeof(pipeline)) == 0);
    imu_pipeline_transaction_cancel(&transaction);
}

static void test_resumable_transaction_dirty_storage_reuse(void)
{
    imu_pipeline_t direct;
    imu_pipeline_t staged;
    imu_pipeline_config_t config;
    imu_pipeline_transaction_t transaction;

    imu_pipeline_default_config(&config, 1000u, 28u);
    configure_fast_stationary_detector(&config, 2000u);
    assert(imu_pipeline_init(&direct, &config));
    assert(imu_pipeline_init(&staged, &config));

    /*
     * Begin must initialize every semantically live field.  Transaction
     * storage has no zero-initialization precondition, and commit/cancel leave
     * the large private candidate intentionally uncleared.
     */
    memset(&transaction, 0xa5, sizeof(transaction));
    for (uint32_t index = 0u; index < 16u; index++) {
        imu_pipeline_input_t input =
            stationary_input(index, 1000u + index * 1000u, 0u);
        imu_pipeline_output_t direct_output;
        imu_pipeline_output_t staged_output;
        bool direct_have_output;
        bool staged_have_output = true;

        input.gyro_flu_rad_s = imu_vec3f(
            0.003f * (float)index,
            -0.002f * (float)index,
            0.1f + 0.001f * (float)index);
        input.specific_force_flu_m_s2.x =
            0.02f * (float)(index & 3u);

        if (index == 4u) {
            imu_pipeline_t before_cancel = staged;
            imu_pipeline_input_t discarded = input;

            discarded.gyro_flu_rad_s =
                imu_vec3f(12.0f, -9.0f, 7.0f);
            discarded.specific_force_flu_m_s2 =
                imu_vec3f(30.0f, -20.0f, 5.0f);
            assert(imu_pipeline_transaction_begin(
                &transaction, &staged, &discarded));
            assert(imu_pipeline_transaction_step(&transaction) ==
                   IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
            assert(imu_pipeline_transaction_step(&transaction) ==
                   IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
            imu_pipeline_transaction_cancel(&transaction);
            assert(imu_pipeline_transaction_phase(&transaction) ==
                   IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
            assert(memcmp(&before_cancel, &staged,
                          sizeof(staged)) == 0);
        }

        if (index == 10u) {
            /*
             * Exercise another arbitrary dirty representation after several
             * commit and cancel reuse cycles.  Begin may not depend on bytes
             * retained by a former transaction.
             */
            memset(&transaction, 0x5a, sizeof(transaction));
        }

        direct_have_output = imu_pipeline_push(&direct, &input);
        if (direct_have_output) {
            assert(imu_pipeline_take_output(
                &direct, &direct_output));
        }

        run_transaction_to_ready_while_committed_is_unchanged(
            &transaction, &staged, &input, NULL);
        memset(&staged_output, 0x3c, sizeof(staged_output));
        assert(imu_pipeline_transaction_commit_and_take(
            &transaction, &staged, &staged_output,
            &staged_have_output));
        assert(imu_pipeline_transaction_phase(&transaction) ==
               IMU_PIPELINE_TRANSACTION_PHASE_IDLE);
        assert(staged_have_output == direct_have_output);
        if (staged_have_output) {
            assert(memcmp(&staged_output, &direct_output,
                          sizeof(staged_output)) == 0);
        }
        assert(memcmp(&staged, &direct, sizeof(staged)) == 0);
    }
}

static void test_resumable_transaction_invalid_api(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_transaction_t transaction;

    memset(&transaction, 0, sizeof(transaction));
    imu_pipeline_default_config(&config, 1000u, 25u);
    assert(imu_pipeline_init(&pipeline, &config));
    input = stationary_input(0u, 1000u, 0u);
    assert(!imu_pipeline_transaction_begin(NULL, &pipeline, &input));
    assert(!imu_pipeline_transaction_begin(
        &transaction, NULL, &input));
    assert(!imu_pipeline_transaction_begin(
        &transaction, &pipeline, NULL));
    assert(imu_pipeline_transaction_step(NULL) ==
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    assert(imu_pipeline_transaction_step(&transaction) ==
           IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    assert(imu_pipeline_transaction_candidate(NULL) == NULL);
    assert(imu_pipeline_transaction_input_candidate(NULL) == NULL);
    assert(!imu_pipeline_transaction_adopt_prepared_output(NULL));
    assert(!imu_pipeline_transaction_output_ready(NULL, NULL));
    assert(!imu_pipeline_transaction_output_ready(
        &transaction, NULL));
    assert(!imu_pipeline_transaction_commit(NULL, &pipeline));
    assert(!imu_pipeline_transaction_commit(
        &transaction, &pipeline));
    assert(!imu_pipeline_transaction_commit_and_take(
        NULL, &pipeline, NULL, NULL));
    imu_pipeline_transaction_cancel(NULL);
}

static void test_cached_commit_matches_direct_push(uint32_t rate_hz)
{
    imu_pipeline_config_t config;
    imu_pipeline_t direct;
    imu_pipeline_t cached;
    imu_pipeline_transaction_t transaction;
    const uint32_t period = 1000000u / rate_hz;

    imu_pipeline_default_config(&config, rate_hz, 31u);
    assert(imu_pipeline_init(&direct, &config));
    cached = direct;
    const float nominal_tick = direct.preintegrator.config.seconds_per_sensor_tick;
    bool tick_changed = false;
    imu_pipeline_transaction_init(&transaction);
    assert(imu_pipeline_transaction_prepared(NULL) == NULL);
    for (uint32_t i = 0u; i < 64u; i++) {
        imu_pipeline_input_t input =
            stationary_input(i, 1000u + i * period, 0u);
        const imu_pipeline_t before = cached;
        imu_pipeline_output_t expected;
        imu_pipeline_output_t actual;
        bool have_output = false;
        imu_pipeline_transaction_step_result_t step;

        /* Vary clock anchors independently of the sensor tick. */
        input.flags |= IMU_PIPELINE_INPUT_SENSOR_EDGE_ANCHOR;
        input.irq_timestamp_us += i % 7u;
        input.dma_complete_timestamp_us += i % 7u;
        input.gyro_flu_rad_s.z = 0.01f * (float)i;
        input.specific_force_flu_m_s2.x = 0.02f * (float)(i % 3u);
        if (i == 16u) {
            input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
        }
        if (i == 32u) {
            input.flags |= IMU_PIPELINE_INPUT_GYRO_CLIPPED;
        }
        assert(imu_pipeline_transaction_begin_cached(
            &transaction, &cached, &input));
        assert(imu_pipeline_transaction_prepared(&transaction) == NULL);
        assert(transaction.private_work.private_settings_unchanged ==
               (i != 0u));
        if (i == 8u) {
            /* An application requesting a writable view can change settings. */
            imu_pipeline_t *candidate =
                imu_pipeline_transaction_candidate(&transaction);
            assert(candidate != NULL);
            candidate->config.public_profile_id = 42u;
            candidate->health.config.max_recovery_attempts = 5u;
            direct.config.public_profile_id = 42u;
            direct.health.config.max_recovery_attempts = 5u;
            assert(!transaction.private_work.private_settings_unchanged);
        }
        do {
            step = imu_pipeline_transaction_step(&transaction);
            assert(memcmp(&before, &cached, sizeof(cached)) == 0);
        } while (step == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
        assert(step == IMU_PIPELINE_TRANSACTION_STEP_READY);
        assert(imu_pipeline_transaction_prepared(&transaction) ==
               &transaction.private_candidate);
        const bool published = imu_pipeline_push(&direct, &input);
        assert(imu_pipeline_transaction_commit_and_take(
            &transaction, &cached, &actual, &have_output));
        assert(imu_pipeline_transaction_prepared(&transaction) == NULL);
        assert(have_output == published);
        if (published) {
            assert(imu_pipeline_take_output(&direct, &expected));
            assert(memcmp(&expected, &actual, sizeof(actual)) == 0);
        }
        if (direct.preintegrator.config.seconds_per_sensor_tick != nominal_tick) {
            tick_changed = true;
        }
        assert(memcmp(&direct, &cached, sizeof(cached)) == 0);
    }
    assert(tick_changed);
}

static void test_cached_numeric_recovery_restores_coefficients(void)
{
    imu_pipeline_config_t config;
    imu_pipeline_t pipeline;
    imu_pipeline_transaction_t transaction;
    imu_pipeline_transaction_step_result_t result;

    imu_pipeline_default_config(&config, 1000u, 31u);
    assert(imu_pipeline_init(&pipeline, &config));
    const float initial_p0 = pipeline.vqf.bias_p0;
    /* The first sample primes the pipeline; the first gyro step on the
     * next cache hit must reinitialize the invalid estimator. */
    pipeline.vqf.magic = 0u;
    pipeline.vqf.bias_p0 = -1.0f;
    imu_pipeline_transaction_init(&transaction);
    for (uint32_t i = 0u; i < 2u; i++) {
        imu_pipeline_input_t input =
            stationary_input(i, 1000u + i * 1000u, 0u);
        assert(imu_pipeline_transaction_begin_cached(
            &transaction, &pipeline, &input));
        assert(transaction.private_work.private_settings_unchanged ==
               (i == 1u));
        do {
            result = imu_pipeline_transaction_step(&transaction);
        } while (result == IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
        assert(result == IMU_PIPELINE_TRANSACTION_STEP_READY);
        assert(pipeline.vqf.bias_p0 == -1.0f);
        assert(imu_pipeline_transaction_commit(&transaction, &pipeline));
    }
    assert(pipeline.output_ready);
    assert((pipeline.output.latched_faults & IMU_FAULT_ESTIMATOR) != 0u);
    assert(pipeline.vqf.bias_p0 == initial_p0);
    assert(memcmp(&pipeline, &transaction.private_candidate,
                  sizeof(pipeline)) == 0);
}

static void test_resumable_transaction_generation_guarded_cache(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;
    imu_pipeline_input_t input;
    imu_pipeline_transaction_t transaction;
    imu_pipeline_transaction_step_result_t step_result;
    uint32_t steps;

    imu_pipeline_default_config(&config, 1000u, 31u);
    assert(imu_pipeline_init(&pipeline, &config));
    imu_pipeline_transaction_init(&transaction);
    assert(transaction.private_cache_magic != 0u);
    assert(!transaction.private_cache_valid);

    input = stationary_input(0u, 1000u, 0u);
    assert(imu_pipeline_transaction_begin_cached(
        &transaction, &pipeline, &input));
    assert(transaction.private_cache_miss_count == 1u);
    assert(transaction.private_cache_hit_count == 0u);
    for (steps = 0u; steps < 8u; steps++) {
        step_result = imu_pipeline_transaction_step(&transaction);
        if (step_result == IMU_PIPELINE_TRANSACTION_STEP_READY) {
            break;
        }
        assert(step_result ==
               IMU_PIPELINE_TRANSACTION_STEP_IN_PROGRESS);
    }
    assert(step_result == IMU_PIPELINE_TRANSACTION_STEP_READY);
    assert(imu_pipeline_transaction_commit(&transaction, &pipeline));
    assert(transaction.private_cache_valid);
    assert(transaction.private_cache_state_generation ==
           pipeline.state_generation);

    input = stationary_input(1u, 2000u, 0u);
    assert(imu_pipeline_transaction_begin_cached(
        &transaction, &pipeline, &input));
    assert(transaction.private_cache_hit_count == 1u);
    assert(transaction.private_cache_miss_count == 1u);
    imu_pipeline_transaction_cancel(&transaction);
    assert(!transaction.private_cache_valid);

    /*
     * Cancellation and an out-of-band generation change independently force
     * the safe full-copy path before candidate mutation can resume.
     */
    imu_pipeline_reset(&pipeline, false);
    input = stationary_input(2u, 3000u, 0u);
    assert(imu_pipeline_transaction_begin_cached(
        &transaction, &pipeline, &input));
    assert(transaction.private_cache_hit_count == 1u);
    assert(transaction.private_cache_miss_count == 2u);
    assert(transaction.private_candidate.state_generation ==
           pipeline.state_generation);
    imu_pipeline_transaction_cancel(&transaction);

    memset(&transaction, 0, sizeof(transaction));
    assert(!imu_pipeline_transaction_begin_cached(
        &transaction, &pipeline, &input));
    imu_pipeline_transaction_init(NULL);
}

static void test_stationary_evidence_epoch_wraps_without_saturating(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;

    imu_pipeline_default_config(&config, 1000u, 29u);
    assert(imu_pipeline_init(&pipeline, &config));
    pipeline.stationary_evidence_epoch = UINT32_MAX;
    imu_pipeline_reset(&pipeline, false);
    assert(pipeline.initialized);
    assert(pipeline.stationary_evidence_epoch == 0u);
}

static void test_1024_hz_config_matches_vqf_backend(void)
{
    imu_pipeline_t pipeline;
    imu_pipeline_config_t config;

    imu_pipeline_default_config(&config, 1024u, 0u);
    assert(config.acquisition_hz == 1024u && config.output_hz == 1024u);
#if IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
    /* The precomputed 1 kHz coefficients must reject a different rate. */
    assert(!imu_pipeline_init(&pipeline, &config));
    assert(!pipeline.initialized);
#else
    assert(imu_pipeline_init(&pipeline, &config));
    assert(pipeline.gyro_antialias.bypass);
    assert(pipeline.accel_antialias.bypass);
#endif
    config.output_hz = 1000u;
    assert(!imu_pipeline_init(&pipeline, &config));

    /* A rejected configuration must not prevent a subsequent valid init. */
    imu_pipeline_default_config(&config, 1000u, 0u);
    assert(imu_pipeline_init(&pipeline, &config));
}

static void test_online_rate(void)
{
    imu_pipeline_config_t config;
    imu_pipeline_t pipeline;
    imu_pipeline_output_t out;
    imu_pipeline_default_config(&config, 1000u, 31u);
    assert(imu_pipeline_init(&pipeline, &config));
    const float rad = 0.01745329252f;
    for (uint32_t i = 0; i <= 11000u; ++i) {
        imu_pipeline_input_t input = stationary_input(i, 1000u + i * 1000u, 0u);
        input.gyro_flu_rad_s = imu_vec3f(1.5f * rad, -0.8f * rad,
            (i > 10000u ? 30.9f : 0.9f) * rad);
        const float before = pipeline.vqf.gyro_bias_rad_s[2];
        if (i == 0u) {
            assert(!imu_pipeline_push(&pipeline, &input));
            continue;
        }
        assert(imu_pipeline_push(&pipeline, &input));
        assert(imu_pipeline_take_output(&pipeline, &out));
        const imu_vec3f_t b = out.gyro_residual_flu_rad_s;
        assert(b.z == before);
        if (i == 3000u || i == 10000u || i == 11000u) {
            const float dt = (float)out.integration_dt_ns * 1e-9f;
            const float tolerance = i == 3000u ? 0.05f : 0.01f;
            const float expected_z = i == 11000u ? 30.0f : 0.0f;
            assert(fabsf(out.delta_angle_flu_rad.x / dt - b.x) < tolerance * rad);
            assert(fabsf(out.delta_angle_flu_rad.y / dt - b.y) < tolerance * rad);
            assert(fabsf(out.delta_angle_flu_rad.z / dt - b.z -
                         expected_z * rad) < tolerance * rad);
        }
    }
}

int main(void)
{
    test_online_rate();
    test_1024_hz_config_matches_vqf_backend();
    test_stationary_tilt_bootstrap_and_moving_startup();
    test_stationary_alignment_and_clock();
    test_adjacent_jerk_is_diagnostic_only();
    test_normal_pipeline_is_native_vqf_transparent();
    test_variable_dt_vqf_extension_against_analytic_yaw();
    test_four_khz_exact_window();
    test_multirate_window_fault_accumulation();
    test_gap_clipping_and_calibration_latch();
    test_explicit_fault_event_publication();
    test_fault_event_mcu_time_wrap();
    test_reset_and_timestamp_wrap();
    test_invalid_api_and_output_backpressure();
    test_input_fault_mapping_and_invalid_samples();
    test_reset_batch_clock_and_window_full_paths();
    test_profile_configuration_and_fatal_config();
    test_explicit_self_test_states();
    test_moving_startup_rejects_uncalibrated_gyro();
    test_uncalibrated_startup_does_not_consume_alignment_budget();
    test_defensive_boundary_paths();
    test_recovering_health_keeps_valid_attitude_available();
    test_failed_health_invalidates_every_public_output();
    test_runtime_configuration_recovery_and_exhaustion();
    test_atomic_calibration_transitions();
    test_calibration_transition_rate_phases();
    test_consumed_invalid_sample_is_published_once();
    test_calibration_reset_coalesces_with_sensor_gap();
    test_clean_rebase_coalesces_with_reset_gap_multirate();
    test_pending_calibration_boundary_fault_paths();
    test_fault_event_reset_preserves_dma_wrap_epoch();
    test_native_vqf_advances_while_startup_is_unqualified();
    test_hard_reject_skips_sample_then_native_vqf_resumes();
    test_hard_reject_recovery_does_not_overweight_tilt();
    test_stationary_rest_restarts_after_hard_reject();
    test_hard_integrity_rejections_are_fail_closed_once();
    test_accel_disturbance_coast_and_expiry();
    test_gyro_break_generation_and_validity_split();
    test_accel_unknown_gap_reprime_never_fakes_dt();
    test_fifo_structure_rejection_matrix();
    test_fifo_fault_stickiness_and_recovery();
    test_fifo_wrap_nonnominal_and_time_domains();
    test_explicit_sensor_edge_anchors_backlog_batch_end();
    test_clock_rate_drives_integration_without_phase_dt();
    test_clock_rate_activation_across_fifo_batch_rates();
    test_clock_clamp_blocks_time_sync_until_clean_rate();
    test_corrupt_clock_rate_config_fails_closed();
    test_clock_anchor_outcomes_fail_closed();
    test_resumable_transaction_phase_isolation();
    test_resumable_transaction_legacy_equivalence();
    test_resumable_transaction_cancel_reset_gap_and_fault();
    test_resumable_transaction_calibration_candidate();
    test_resumable_transaction_atomic_commit_and_take();
    test_resumable_transaction_rejects_output_mutation_and_take();
    test_resumable_transaction_dirty_storage_reuse();
    test_resumable_transaction_invalid_api();
    test_resumable_transaction_generation_guarded_cache();
    test_cached_commit_matches_direct_push(1000u);
    test_cached_commit_matches_direct_push(4000u);
    test_cached_numeric_recovery_restores_coefficients();
    test_stationary_evidence_epoch_wraps_without_saturating();
    return 0;
}
