/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_health.h"

#include <string.h>

#include "test_cases.h"
#include "test_support.h"

static imu_validity_t required_validity(void)
{
    return IMU_VALID_GYRO | IMU_VALID_ACCEL | IMU_VALID_SENSOR_TIME;
}

static imu_health_config_t health_config(void)
{
    const imu_health_config_t config = {
        IMU_VALID_GYRO | IMU_VALID_ACCEL | IMU_VALID_SENSOR_TIME,
        IMU_FAULT_COMMUNICATION |
            IMU_FAULT_FIFO_OVERFLOW |
            IMU_FAULT_FIFO_GAP |
            IMU_FAULT_TIMESTAMP |
            IMU_FAULT_DATA_INVALID |
            IMU_FAULT_CALIBRATION |
            IMU_FAULT_ESTIMATOR |
            IMU_FAULT_CONFIGURATION,
        UINT32_MAX,
        IMU_FAULT_SELF_TEST |
            IMU_FAULT_INTERNAL |
            IMU_FAULT_RECOVERY_TIMEOUT,
        2u,
        2u,
        2u,
        2u,
        100u,
        200u,
        300u,
        150u,
        false
    };
    return config;
}

static imu_health_input_t healthy_input(uint64_t now_us)
{
    imu_health_input_t input;

    (void)memset(&input, 0, sizeof(input));
    input.now_us = now_us;
    input.validity = required_validity();
    input.self_test_started = true;
    input.self_test_passed = true;
    input.alignment_complete = true;
    input.recovery_complete = true;
    return input;
}

static void enter_running(imu_health_monitor_t *monitor,
                          const imu_health_config_t *config)
{
    imu_health_input_t input;

    TEST_CHECK(imu_health_init(monitor, config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(monitor, &input) == IMU_HEALTH_SELF_TEST);
    input = healthy_input(2u);
    input.self_test_complete = true;
    TEST_CHECK(imu_health_update(monitor, &input) == IMU_HEALTH_ALIGNING);
    input = healthy_input(3u);
    TEST_CHECK(imu_health_update(monitor, &input) == IMU_HEALTH_RUNNING);
}

static void test_nominal_lifecycle_and_latching(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    enter_running(&monitor, &config);
    TEST_CHECK(imu_health_is_output_usable(&monitor));
    TEST_CHECK(monitor.transition_count == 3u);
    TEST_CHECK(strcmp(imu_health_state_name(monitor.state), "RUNNING") == 0);

    input = healthy_input(4u);
    input.active_faults = IMU_FAULT_COMMUNICATION;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK(!imu_health_is_output_usable(&monitor));
    input.now_us = 5u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_COMMUNICATION) != 0u);

    input = healthy_input(6u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    input.now_us = 7u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    TEST_CHECK(monitor.recovery_attempts == 1u);
    input = healthy_input(8u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    input.now_us = 9u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK(imu_health_is_output_usable(&monitor));

    TEST_CHECK(imu_health_clear_latched_faults(
                   &monitor,
                   IMU_FAULT_COMMUNICATION) == IMU_FAULT_COMMUNICATION);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_COMMUNICATION) == 0u);
}

static void test_validity_and_active_fault_clear_rules(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    enter_running(&monitor, &config);
    input = healthy_input(4u);
    input.validity &= ~IMU_VALID_ACCEL;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_DATA_INVALID) != 0u);
    TEST_CHECK(imu_health_clear_latched_faults(
                   &monitor,
                   IMU_FAULT_DATA_INVALID) == 0u);
    input.now_us = 5u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_DATA_INVALID) != 0u);

    input = healthy_input(6u);
    (void)imu_health_update(&monitor, &input);
    TEST_CHECK(imu_health_clear_latched_faults(
                   &monitor,
                   IMU_FAULT_DATA_INVALID) == IMU_FAULT_DATA_INVALID);
}

static void test_self_test_paths(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(2u);
    input.self_test_complete = true;
    input.self_test_passed = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_SELF_TEST) != 0u);
    TEST_CHECK(imu_health_clear_latched_faults(
                   &monitor,
                   IMU_FAULT_SELF_TEST) == 0u);

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(101u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_SELF_TEST) != 0u);

    /* A hardware self-test that has not started may remain deferred. */
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.self_test_started = false;
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_SELF_TEST);
    input.now_us = 1001u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_SELF_TEST);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_SELF_TEST) == 0u);
}

static void test_skip_self_test_path(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    /*
     * An image built without a device self-test reports no started, complete,
     * or passed evidence. BOOT must reach ALIGNING directly instead of waiting
     * in SELF_TEST for evidence that cannot arrive.
     */
    config.skip_self_test = true;
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.self_test_started = false;
    input.self_test_passed = false;
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_ALIGNING);
    TEST_CHECK(!monitor.self_test_active);

    /* The skipped stage still reaches RUNNING and never fabricates a pass. */
    input = healthy_input(2u);
    input.self_test_started = false;
    input.self_test_passed = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_SELF_TEST) == 0u);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_SELF_TEST) == 0u);

    /*
     * The self-test deadline must not fire for a stage that never ran. Advance
     * well past config.self_test_timeout_us with no evidence at all.
     */
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.self_test_started = false;
    input.self_test_passed = false;
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_ALIGNING);
    input = healthy_input(config.self_test_timeout_us + 1000u);
    input.self_test_started = false;
    input.self_test_passed = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_SELF_TEST) == 0u);

    /* The default configuration keeps the ordinary BOOT -> SELF_TEST edge. */
    config.skip_self_test = false;
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_SELF_TEST);
}

static void test_alignment_and_recovery_timeouts(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(2u);
    input.self_test_complete = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(202u);
    input.alignment_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) != 0u);
    input = healthy_input(502u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_RECOVERY_TIMEOUT) != 0u);

    enter_running(&monitor, &config);
    input = healthy_input(4u);
    input.active_faults = IMU_FAULT_COMMUNICATION;
    (void)imu_health_update(&monitor, &input);
    input.now_us = 5u;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(6u);
    (void)imu_health_update(&monitor, &input);
    input.now_us = 7u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    input.now_us = 157u;
    input.recovery_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);

    config = health_config();
    config.fatal_fault_mask |= IMU_FAULT_ALIGNMENT_TIMEOUT;
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(2u);
    input.self_test_complete = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(202u);
    input.alignment_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) != 0u);
}

static void test_alignment_timeout_waits_for_calibration(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;
    const uint64_t calibration_complete_us = 1000002u;

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_SELF_TEST);

    input = healthy_input(2u);
    input.self_test_complete = true;
    input.alignment_complete = false;
    input.active_faults = IMU_FAULT_CALIBRATION;
    input.validity &= ~(IMU_VALID_GYRO | IMU_VALID_ACCEL);
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);

    /*
     * Exceed the nominal alignment budget by several orders of magnitude.
     * Missing calibration remains visible and latched, but must not create an
     * estimator-alignment timeout before alignment is physically possible.
     */
    input.now_us = 1000001u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_CALIBRATION) != 0u);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) == 0u);

    /*
     * The first calibration-valid update starts a fresh, complete alignment
     * epoch. Clearing an active prerequisite never clears its historical
     * latch.
     */
    input = healthy_input(calibration_complete_us);
    input.alignment_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) == 0u);

    input.now_us =
        calibration_complete_us + config.alignment_timeout_us - 1u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    input.now_us++;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_DEGRADED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) != 0u);

    /*
     * A separate late-calibration episode may complete alignment immediately
     * after its prerequisite becomes valid.
     */
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(2u);
    input.self_test_complete = true;
    input.alignment_complete = false;
    input.active_faults = IMU_FAULT_CALIBRATION;
    input.validity &= ~(IMU_VALID_GYRO | IMU_VALID_ACCEL);
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    input.now_us = 1000001u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    input = healthy_input(1000002u);
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_RUNNING);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_CALIBRATION) != 0u);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_ALIGNMENT_TIMEOUT) == 0u);
}

static void test_recovery_attempt_limit(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    config.max_recovery_attempts = 1u;
    enter_running(&monitor, &config);

    input = healthy_input(4u);
    input.active_faults = IMU_FAULT_COMMUNICATION;
    (void)imu_health_update(&monitor, &input);
    input.now_us = 5u;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(6u);
    (void)imu_health_update(&monitor, &input);
    input.now_us = 7u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);

    input.now_us = 8u;
    input.active_faults = IMU_FAULT_COMMUNICATION;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    input = healthy_input(9u);
    (void)imu_health_update(&monitor, &input);
    input.now_us = 10u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_RECOVERY_TIMEOUT) != 0u);
}

static void test_recovery_attempt_limit_is_per_episode(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input = healthy_input(0u);

    config.bad_updates_to_degraded = 1u;
    config.good_updates_to_recovering = 1u;
    config.good_updates_to_running = 1u;
    config.max_recovery_attempts = 1u;
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));

    input.start_requested = true;
    input.self_test_started = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_SELF_TEST);
    input.now_us++;
    input.self_test_complete = true;
    input.self_test_passed = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_ALIGNING);
    input.now_us++;
    input.alignment_complete = true;
    input.recovery_complete = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);

    input.now_us++;
    input.active_faults = IMU_FAULT_COMMUNICATION;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    input.now_us++;
    input.active_faults = 0u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    TEST_CHECK(monitor.recovery_episode_attempts == 1u);
    TEST_CHECK(monitor.recovery_attempts == 1u);
    input.now_us++;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK(monitor.recovery_episode_attempts == 0u);

    /*
     * A later, independent degradation receives its own bounded attempt
     * budget while the lifetime diagnostic continues to accumulate.
     */
    input.now_us++;
    input.active_faults = IMU_FAULT_COMMUNICATION;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    input.now_us++;
    input.active_faults = 0u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    TEST_CHECK(monitor.recovery_episode_attempts == 1u);
    TEST_CHECK(monitor.recovery_attempts == 2u);
}

static void test_configuration_fault_recovery_and_exhaustion(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    config.bad_updates_to_degraded = 99u;
    enter_running(&monitor, &config);
    input = healthy_input(4u);
    input.active_faults = IMU_FAULT_CONFIGURATION;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_DEGRADED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_CONFIGURATION) != 0u);

    input = healthy_input(5u);
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_DEGRADED);
    input.now_us = 6u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_RECOVERING);
    input.now_us = 7u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_RECOVERING);
    input.now_us = 8u;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_RUNNING);

    enter_running(&monitor, &config);
    input = healthy_input(4u);
    input.active_faults =
        IMU_FAULT_CONFIGURATION |
        IMU_FAULT_RECOVERY_TIMEOUT;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_CONFIGURATION) != 0u);
    TEST_CHECK((monitor.latched_faults &
                IMU_FAULT_RECOVERY_TIMEOUT) != 0u);

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_SELF_TEST);
    input = healthy_input(2u);
    input.self_test_complete = true;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    input = healthy_input(3u);
    input.active_faults = IMU_FAULT_CONFIGURATION;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_DEGRADED);
}

static void test_fatal_timebase_null_and_reset(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    config.fatal_fault_mask |= IMU_FAULT_TIMESTAMP;
    enter_running(&monitor, &config);
    input = healthy_input(2u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);

    imu_health_reset(&monitor, 20u, 0u);
    TEST_CHECK(monitor.state == IMU_HEALTH_BOOT);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);
    imu_health_reset(&monitor, 30u, UINT32_MAX);
    TEST_CHECK(monitor.latched_faults == 0u);
    TEST_CHECK(monitor.transition_count == 0u);

    TEST_CHECK(imu_health_update(&monitor, NULL) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_INTERNAL) != 0u);
    TEST_CHECK(strcmp(imu_health_state_name((imu_health_state_t)99),
                      "UNKNOWN") == 0);
}

static void test_time_regression_keeps_high_watermark(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    enter_running(&monitor, &config);
    TEST_CHECK(monitor.last_update_us == 3u);
    input = healthy_input(2u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RUNNING);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_TIMESTAMP) != 0u);
    TEST_CHECK(monitor.last_update_us == 3u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_DEGRADED);
    TEST_CHECK(monitor.last_update_us == 3u);
}

static void test_begin_alignment_time_regression_respects_fatal_mask(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    config.fatal_fault_mask |= IMU_FAULT_TIMESTAMP;
    enter_running(&monitor, &config);
    TEST_CHECK(monitor.last_update_us == 3u);

    /*
     * An explicit calibration/estimator realignment boundary is not allowed
     * to bypass a profile that classifies a regressing clock as fatal.
     */
    TEST_CHECK(imu_health_begin_alignment(&monitor, 2u));
    TEST_CHECK(monitor.state == IMU_HEALTH_FAILED);
    TEST_CHECK(monitor.last_update_us == 3u);
    TEST_CHECK((monitor.active_faults & IMU_FAULT_TIMESTAMP) != 0u);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);

    input = healthy_input(4u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_TIMESTAMP) != 0u);
}

static void test_invalid_configuration(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    config.bad_updates_to_degraded = 0u;
    TEST_CHECK(!imu_health_init(&monitor, &config, 0u));
    config = health_config();
    config.good_updates_to_recovering = 0u;
    TEST_CHECK(!imu_health_init(&monitor, &config, 0u));
    config = health_config();
    config.good_updates_to_running = 0u;
    TEST_CHECK(!imu_health_init(&monitor, &config, 0u));
    TEST_CHECK(!imu_health_init(NULL, &config, 0u));
    TEST_CHECK(imu_health_update(NULL, NULL) == IMU_HEALTH_FAILED);

    config = health_config();
    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    monitor.state = (imu_health_state_t)99;
    input = healthy_input(1u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK((monitor.latched_faults & IMU_FAULT_INTERNAL) != 0u);
}

static void test_remaining_health_boundaries(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    imu_health_reset(NULL, 0u, UINT32_MAX);
    TEST_CHECK(imu_health_clear_latched_faults(NULL, UINT32_MAX) == 0u);
    TEST_CHECK(!imu_health_is_output_usable(NULL));
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_BOOT), "BOOT") == 0);
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_SELF_TEST),
                      "SELF_TEST") == 0);
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_ALIGNING),
                      "ALIGNING") == 0);
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_DEGRADED),
                      "DEGRADED") == 0);
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_RECOVERING),
                      "RECOVERING") == 0);
    TEST_CHECK(strcmp(imu_health_state_name(IMU_HEALTH_FAILED), "FAILED") == 0);

    TEST_CHECK(imu_health_init(&monitor, &config, 0u));
    input = healthy_input(1u);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_BOOT);
    input.start_requested = true;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_SELF_TEST);
    input = healthy_input(2u);
    input.self_test_complete = true;
    input.active_faults = IMU_FAULT_SELF_TEST;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_FAILED);
    imu_health_reset(&monitor, 3u, UINT32_MAX);

    /* A recovering monitor with incomplete success must reset its good count. */
    enter_running(&monitor, &config);
    input = healthy_input(4u);
    input.active_faults = IMU_FAULT_COMMUNICATION;
    (void)imu_health_update(&monitor, &input);
    input.now_us = 5u;
    (void)imu_health_update(&monitor, &input);
    input = healthy_input(6u);
    (void)imu_health_update(&monitor, &input);
    input.now_us = 7u;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    input.now_us = 8u;
    input.recovery_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) == IMU_HEALTH_RECOVERING);
    TEST_CHECK(monitor.consecutive_good_updates == 0u);
}

static void test_explicit_realignment_and_estimator_unavailable(void)
{
    imu_health_monitor_t monitor;
    imu_health_config_t config = health_config();
    imu_health_input_t input;

    TEST_CHECK(!imu_health_begin_alignment(NULL, 0u));
    enter_running(&monitor, &config);
    TEST_CHECK(imu_health_begin_alignment(&monitor, 4u));
    TEST_CHECK(monitor.state == IMU_HEALTH_ALIGNING);
    TEST_CHECK(monitor.latched_faults == 0u);

    input = healthy_input(5u);
    input.alignment_complete = false;
    input.recovery_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_ALIGNING);
    input.now_us = 6u;
    input.alignment_complete = true;
    input.recovery_complete = true;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_RUNNING);

    input = healthy_input(7u);
    input.alignment_complete = false;
    input.recovery_complete = false;
    TEST_CHECK(imu_health_update(&monitor, &input) ==
               IMU_HEALTH_DEGRADED);
    for (uint64_t now_us = 8u; now_us < 20u; now_us++) {
        input.now_us = now_us;
        TEST_CHECK(imu_health_update(&monitor, &input) ==
                   IMU_HEALTH_DEGRADED);
    }
}

void test_health(void)
{
    test_nominal_lifecycle_and_latching();
    test_validity_and_active_fault_clear_rules();
    test_self_test_paths();
    test_skip_self_test_path();
    test_alignment_and_recovery_timeouts();
    test_alignment_timeout_waits_for_calibration();
    test_recovery_attempt_limit();
    test_recovery_attempt_limit_is_per_episode();
    test_configuration_fault_recovery_and_exhaustion();
    test_fatal_timebase_null_and_reset();
    test_time_regression_keeps_high_watermark();
    test_begin_alignment_time_regression_respects_fatal_mask();
    test_invalid_configuration();
    test_remaining_health_boundaries();
    test_explicit_realignment_and_estimator_unavailable();
}
