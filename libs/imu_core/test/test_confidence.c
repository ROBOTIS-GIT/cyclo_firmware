/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_confidence.h"

#include <math.h>
#include <stddef.h>

#include "test_cases.h"
#include "test_support.h"

static imu_accel_confidence_config_t confidence_config(void)
{
    const imu_accel_confidence_config_t config = {
        .gravity_m_s2 = 9.80665f,
        .freefall_threshold_m_s2 = 2.0f,
        .norm_full_trust_error_m_s2 = 0.2f,
        .norm_zero_trust_error_m_s2 = 2.0f,
        .innovation_full_trust_rad = 0.10f,
        .innovation_zero_trust_rad = 0.50f,
        .moving_rise_rate_per_s = 0.5f,
        .stationary_rise_rate_per_s = 2.0f,
        .fall_rate_per_s = 4.0f,
        .enable_threshold = 0.80f,
        .disable_threshold = 0.40f,
        .max_dt_s = 0.10f
    };
    return config;
}

static imu_accel_confidence_input_t clean_input(bool stationary)
{
    const imu_accel_confidence_input_t input = {
        .accel_norm_m_s2 = 9.80665f,
        .gravity_innovation_rad = 0.02f,
        .dt_s = 0.10f,
        .reject_flags = 0u,
        .stationary = stationary,
        .stationary_bootstrap_active = false,
        .stationary_bootstrap_dwell_complete = false
    };
    return input;
}

static void test_explicit_stationary_bootstrap(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(false);

    config.moving_rise_rate_per_s = 10.0f;
    config.stationary_rise_rate_per_s = 10.0f;
    input.stationary_bootstrap_active = true;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));

    /* Bootstrap never treats a moving startup as trusted gravity. */
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.0f, 1.0e-6f);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_BOOTSTRAP_MOTION) != 0u);

    /*
     * A stationary bootstrap sample may bypass a large but finite
     * innovation. It still has to pass the norm and hard-input checks.
     */
    input.stationary = true;
    input.gravity_innovation_rad = 1.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_BOOTSTRAP_DWELL) != 0u);
    TEST_NEAR(gate.confidence, 0.0f, 1.0e-6f);

    input.stationary_bootstrap_dwell_complete = true;
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.target_confidence, 1.0f, 1.0e-6f);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INNOVATION) == 0u);

    input.stationary = false;
    input.gravity_innovation_rad = 0.02f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK(gate.confidence > config.disable_threshold);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_BOOTSTRAP_MOTION) != 0u);

    imu_accel_confidence_reset(&gate);
    input.stationary = true;
    input.gravity_innovation_rad = 1.0f;
    input.accel_norm_m_s2 =
        config.gravity_m_s2 + config.norm_zero_trust_error_m_s2;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_NORM) != 0u);
    TEST_NEAR(gate.target_confidence, 0.0f, 1.0e-6f);

    imu_accel_confidence_reset(&gate);
    input = clean_input(true);
    input.stationary_bootstrap_active = true;
    input.stationary_bootstrap_dwell_complete = true;
    input.gravity_innovation_rad = 1.0f;
    input.reject_flags = IMU_ACCEL_REJECT_CLIPPED;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_CLIPPED) != 0u);

    /* Stationary alone never bypasses innovation after bootstrap. */
    imu_accel_confidence_reset(&gate);
    input = clean_input(true);
    input.gravity_innovation_rad = 1.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INNOVATION) != 0u);
}

static void test_moving_startup_and_stationary_recovery(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(false);
    uint32_t index;

    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));
    for (index = 0u; index < 10u; index++) {
        TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    }
    TEST_NEAR(gate.confidence, 0.50f, 1.0e-6f);
    TEST_NEAR(gate.target_confidence, 1.0f, 1.0e-6f);

    input.stationary = true;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.70f, 1.0e-6f);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.90f, 1.0e-6f);
    TEST_CHECK(imu_accel_confidence_correction_enabled(&gate));
}

static void test_soft_impact_slew_and_hysteresis(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(true);
    float before;

    config.stationary_rise_rate_per_s = 10.0f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 1.0f, 1.0e-6f);

    input.stationary = false;
    input.accel_norm_m_s2 = 14.0f;
    input.gravity_innovation_rad = 0.8f;
    before = gate.confidence;
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.target_confidence, 0.0f, 1.0e-6f);
    TEST_NEAR(before - gate.confidence, 0.4f, 1.0e-6f);
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_NORM) != 0u);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INNOVATION) != 0u);

    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.2f, 1.0e-6f);
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));

    input = clean_input(false);
    for (uint32_t index = 0u; index < 11u; index++) {
        TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    }
    TEST_NEAR(gate.confidence, 0.75f, 2.0e-6f);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.80f, 2.0e-6f);
}

static void test_hard_rejects_disable_immediately(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(true);
    float previous_confidence;

    config.stationary_rise_rate_per_s = 10.0f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));

    previous_confidence = gate.confidence;
    input.reject_flags = IMU_ACCEL_REJECT_CLIPPED;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_CLIPPED) != 0u);
    TEST_NEAR(previous_confidence - gate.confidence, 0.4f, 1.0e-6f);

    imu_accel_confidence_reset(&gate);
    input = clean_input(true);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    input.reject_flags = IMU_ACCEL_REJECT_GAP;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_GAP) != 0u);

    imu_accel_confidence_reset(&gate);
    input = clean_input(true);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    input.accel_norm_m_s2 = 0.5f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_FREEFALL) != 0u);
    TEST_NEAR(gate.target_confidence, 0.0f, 1.0e-6f);

    imu_accel_confidence_reset(&gate);
    input = clean_input(true);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    input.reject_flags = IMU_ACCEL_REJECT_FREEFALL;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags & IMU_ACCEL_REJECT_FREEFALL) != 0u);

    input.reject_flags = IMU_ACCEL_REJECT_INPUT_INVALID;
    input.accel_norm_m_s2 = config.gravity_m_s2;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);
}

static void test_explicit_reject_uses_actual_elapsed_time(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(true);
    float before;

    config.stationary_rise_rate_per_s = 10.0f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 1.0f, 1.0e-6f);

    before = gate.confidence;
    TEST_CHECK(!imu_accel_confidence_reject(
        &gate, 0.001f, IMU_ACCEL_REJECT_CLIPPED));
    TEST_NEAR(before - gate.confidence, 0.004f, 1.0e-6f);
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));
    TEST_CHECK(gate.active_reject_flags == IMU_ACCEL_REJECT_CLIPPED);

    before = gate.confidence;
    TEST_CHECK(!imu_accel_confidence_reject(
        &gate, 0.0f, IMU_ACCEL_REJECT_GAP));
    TEST_NEAR(gate.confidence, before, 1.0e-6f);
    TEST_CHECK(gate.active_reject_flags == IMU_ACCEL_REJECT_GAP);

    before = gate.confidence;
    TEST_CHECK(!imu_accel_confidence_reject(&gate, NAN, 0u));
    TEST_NEAR(gate.confidence, before, 1.0e-6f);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);

    before = gate.confidence;
    TEST_CHECK(!imu_accel_confidence_reject(
        &gate, config.max_dt_s + 0.001f, IMU_ACCEL_REJECT_GAP));
    TEST_NEAR(gate.confidence, before, 1.0e-6f);
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);

    TEST_CHECK(!imu_accel_confidence_reject(
        NULL, 0.001f, IMU_ACCEL_REJECT_GAP));
    gate.initialized = false;
    TEST_CHECK(!imu_accel_confidence_reject(
        &gate, 0.001f, IMU_ACCEL_REJECT_GAP));
}

static void test_metric_score_and_invalid_input(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(true);
    float expected;

    config.stationary_rise_rate_per_s = 20.0f;
    config.fall_rate_per_s = 20.0f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));

    input.accel_norm_m_s2 =
        config.gravity_m_s2 +
        0.5f * (config.norm_full_trust_error_m_s2 +
                config.norm_zero_trust_error_m_s2);
    expected = 0.5f;
    (void)imu_accel_confidence_update(&gate, &input);
    TEST_NEAR(gate.target_confidence, expected, 1.0e-6f);
    TEST_NEAR(gate.confidence, expected, 1.0e-6f);

    input = clean_input(true);
    input.gravity_innovation_rad = 0.30f;
    (void)imu_accel_confidence_update(&gate, &input);
    TEST_NEAR(gate.target_confidence, 0.50f, 1.0e-6f);

    input = clean_input(true);
    input.dt_s = NAN;
    gate.confidence = 1.0f;
    gate.correction_enabled = true;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);
    TEST_NEAR(gate.confidence, 0.0f, 1.0e-6f);

    config = confidence_config();
    config.stationary_rise_rate_per_s = 10.0f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    input = clean_input(true);
    TEST_CHECK(imu_accel_confidence_update(&gate, &input));
    TEST_CHECK(!imu_accel_confidence_update(&gate, NULL));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_INPUT_INVALID) != 0u);
    TEST_NEAR(gate.confidence, 0.6f, 1.0e-6f);
    input = clean_input(false);
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK((gate.active_reject_flags &
                IMU_ACCEL_REJECT_RECOVERY) != 0u);
    TEST_NEAR(gate.confidence, 0.2f, 1.0e-6f);
    TEST_CHECK(!gate.hard_reject_recovery);
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.25f, 1.0e-6f);
}

static void test_hard_reject_requires_full_hysteretic_rearm(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(false);
    uint32_t recovery_updates = 0u;
    uint32_t rearm_updates = 0u;

    /*
     * Exercise the production-rate corner that previously re-enabled
     * correction on the first clean sample: one 1 ms hard reject leaves the
     * numeric confidence above the 0.8 enable threshold.
     */
    config.fall_rate_per_s = 10.0f;
    config.moving_rise_rate_per_s = 0.25f;
    config.stationary_rise_rate_per_s = 2.0f;
    config.max_dt_s = 0.010f;
    input.dt_s = 0.001f;
    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    gate.confidence = 1.0f;
    gate.target_confidence = 1.0f;
    gate.correction_enabled = true;

    input.reject_flags = IMU_ACCEL_REJECT_CLIPPED;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_NEAR(gate.confidence, 0.99f, 1.0e-6f);
    TEST_CHECK(gate.hard_reject_recovery);
    TEST_CHECK(!gate.correction_enabled);
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));

    input.reject_flags = 0u;
    do {
        TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
        TEST_CHECK(!gate.correction_enabled);
        TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));
        recovery_updates++;
        TEST_CHECK(recovery_updates < 100u);
    } while (gate.hard_reject_recovery);

    TEST_CHECK(gate.confidence <= config.disable_threshold);
    TEST_CHECK(!gate.correction_enabled);

    input.stationary = true;
    while (!imu_accel_confidence_update(&gate, &input)) {
        TEST_CHECK(!gate.correction_enabled);
        TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));
        rearm_updates++;
        TEST_CHECK(rearm_updates < 1000u);
    }
    TEST_CHECK(!gate.hard_reject_recovery);
    TEST_CHECK(gate.confidence >= config.enable_threshold);
    TEST_CHECK(gate.correction_enabled);
    TEST_CHECK(imu_accel_confidence_correction_enabled(&gate));
}

static void test_invalid_configuration(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();

    config.gravity_m_s2 = 0.0f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.freefall_threshold_m_s2 = config.gravity_m_s2;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.norm_zero_trust_error_m_s2 =
        config.norm_full_trust_error_m_s2;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.stationary_rise_rate_per_s =
        config.moving_rise_rate_per_s - 0.1f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.enable_threshold = config.disable_threshold;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.max_dt_s = 0.0f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    TEST_CHECK(!imu_accel_confidence_init(NULL, &config));
    TEST_CHECK(!imu_accel_confidence_update(NULL, NULL));
}

static void test_confidence_boundary_inputs(void)
{
    imu_accel_confidence_t gate;
    imu_accel_confidence_config_t config = confidence_config();
    imu_accel_confidence_input_t input = clean_input(true);

    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    imu_accel_confidence_reset(NULL);
    gate.initialized = false;
    imu_accel_confidence_reset(&gate);
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    TEST_CHECK(!imu_accel_confidence_correction_enabled(NULL));
    TEST_CHECK(!imu_accel_confidence_correction_enabled(&gate));

    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    gate.confidence = 2.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, NULL));
    TEST_NEAR(gate.confidence, 1.0f, 1.0e-6f);
    gate.confidence = -1.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, NULL));
    TEST_NEAR(gate.confidence, 0.0f, 1.0e-6f);
    gate.update_count = UINT32_MAX;
    gate.rejected_update_count = UINT32_MAX;
    TEST_CHECK(!imu_accel_confidence_update(&gate, NULL));
    TEST_CHECK(gate.update_count == UINT32_MAX);
    TEST_CHECK(gate.rejected_update_count == UINT32_MAX);

    TEST_CHECK(imu_accel_confidence_init(&gate, &config));
    input.accel_norm_m_s2 = -1.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    input = clean_input(true);
    input.gravity_innovation_rad = -0.1f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    input = clean_input(true);
    input.dt_s = 0.0f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    input = clean_input(true);
    input.dt_s = config.max_dt_s + 0.001f;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    input = clean_input(true);
    input.accel_norm_m_s2 = NAN;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));
    input = clean_input(true);
    input.gravity_innovation_rad = NAN;
    TEST_CHECK(!imu_accel_confidence_update(&gate, &input));

    config = confidence_config();
    config.gravity_m_s2 = NAN;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.freefall_threshold_m_s2 = -0.1f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.innovation_full_trust_rad = NAN;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.moving_rise_rate_per_s = -1.0f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.stationary_rise_rate_per_s = NAN;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.fall_rate_per_s = 0.0f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.enable_threshold = 1.1f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.disable_threshold = -0.1f;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
    config = confidence_config();
    config.max_dt_s = NAN;
    TEST_CHECK(!imu_accel_confidence_init(&gate, &config));
}

void test_confidence(void)
{
    test_explicit_stationary_bootstrap();
    test_moving_startup_and_stationary_recovery();
    test_soft_impact_slew_and_hysteresis();
    test_hard_rejects_disable_immediately();
    test_explicit_reject_uses_actual_elapsed_time();
    test_metric_score_and_invalid_input();
    test_hard_reject_requires_full_hysteretic_rearm();
    test_invalid_configuration();
    test_confidence_boundary_inputs();
}
