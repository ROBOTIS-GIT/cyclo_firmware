/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_mount_alignment_capture.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_PI_F (3.14159265358979323846f)

static void require_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void require_close(float actual,
                          float expected,
                          float tolerance,
                          const char *message)
{
    if (!isfinite(actual) ||
        fabsf(actual - expected) > tolerance) {
        fprintf(stderr,
                "FAIL: %s (actual %.9g expected %.9g tolerance %.9g)\n",
                message,
                (double)actual,
                (double)expected,
                (double)tolerance);
        exit(1);
    }
}

static imu_mount_alignment_capture_config_t short_config(void)
{
    imu_mount_alignment_capture_config_t config;

    imu_mount_alignment_capture_default_config(&config);
    config.stationary.window_sample_count = 4u;
    config.stationary.maximum_dt_us = 2000u;
    config.stationary.enter_dwell_us = 8000u;
    config.stationary.exit_dwell_us = 4000u;
    config.stationary.gyro_mean_enter_rad_s = 0.05f;
    config.stationary.gyro_mean_exit_rad_s = 0.10f;
    config.stationary.gyro_vibration_enter_rad_s = 0.01f;
    config.stationary.gyro_vibration_exit_rad_s = 0.03f;
    config.stationary.accel_norm_error_enter_m_s2 = 0.10f;
    config.stationary.accel_norm_error_exit_m_s2 = 0.20f;
    config.stationary.accel_vibration_enter_m_s2 = 0.02f;
    config.stationary.accel_vibration_exit_m_s2 = 0.05f;
    config.capture_sample_count = 4u;
    config.timeout_us = 30000u;
    return config;
}

typedef struct {
    imu_stationary_detector_t detector;
    uint32_t epoch;
} test_stationary_source_t;

static test_stationary_source_t test_stationary_source;

static void stationary_source_init(
    const imu_mount_alignment_capture_t *capture)
{
    memset(&test_stationary_source, 0,
           sizeof(test_stationary_source));
    require_true(
        capture != NULL &&
        imu_stationary_detector_init(
            &test_stationary_source.detector,
            &capture->config.stationary),
        "test production stationary source initializes");
}

static imu_mount_alignment_stationary_evidence_t
stationary_evidence_snapshot(void)
{
    imu_mount_alignment_stationary_evidence_t evidence;
    const imu_stationary_detector_t *detector =
        &test_stationary_source.detector;

    memset(&evidence, 0, sizeof(evidence));
    evidence.epoch = test_stationary_source.epoch;
    evidence.completed_window_count =
        detector->completed_window_count;
    evidence.window_sample_count =
        detector->window_sample_count;
    evidence.gyro_mean_norm_rad_s =
        detector->last_gyro_mean_norm_rad_s;
    evidence.gyro_vibration_rad_s =
        detector->last_gyro_vibration_rad_s;
    evidence.accel_norm_error_m_s2 =
        detector->last_accel_norm_error_m_s2;
    evidence.accel_vibration_m_s2 =
        detector->last_accel_vibration_m_s2;
    evidence.initialized = detector->initialized;
    return evidence;
}

static imu_mount_alignment_capture_result_t start_level(
    imu_mount_alignment_capture_t *capture,
    const imu_mount_alignment_t *reference)
{
    imu_mount_alignment_stationary_evidence_t evidence;

    stationary_source_init(capture);
    evidence = stationary_evidence_snapshot();
    return imu_mount_alignment_capture_start_level(
        capture, reference, &evidence);
}

static imu_mount_alignment_capture_result_t push_sample_with_dt(
    imu_mount_alignment_capture_t *capture,
    imu_vec3f_t gyro,
    imu_vec3f_t accel,
    uint32_t dt_us,
    bool valid)
{
    imu_mount_alignment_stationary_evidence_t evidence;
    imu_stationary_update_t update =
        IMU_STATIONARY_UPDATE_INVALID;

    if (valid) {
        update = imu_stationary_detector_update(
            &test_stationary_source.detector,
            gyro, accel, dt_us);
    } else {
        imu_stationary_detector_reject(
            &test_stationary_source.detector);
    }
    if (!valid || update == IMU_STATIONARY_UPDATE_INVALID) {
        test_stationary_source.epoch++;
    }
    evidence = stationary_evidence_snapshot();
    return imu_mount_alignment_capture_update(
        capture, &accel, &evidence, dt_us, valid);
}

static imu_mount_alignment_capture_result_t push_sample(
    imu_mount_alignment_capture_t *capture,
    imu_vec3f_t gyro,
    imu_vec3f_t accel)
{
    return push_sample_with_dt(
        capture, gyro, accel, 1000u, true);
}

static void push_stationary_dwell(
    imu_mount_alignment_capture_t *capture,
    imu_vec3f_t accel)
{
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    imu_mount_alignment_capture_result_t result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    uint32_t sample;

    for (sample = 0u; sample < 8u; sample++) {
        result = push_sample(capture, zero, accel);
    }
    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING,
        "stationary dwell starts averaging at a window boundary");
    require_true(
        imu_mount_alignment_capture_get_state(capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING,
        "dwell exposes averaging state");
    require_true(
        capture->averaging_sample_count == 0u,
        "dwell samples are not reused as capture samples");
}

static void test_default_config_matches_production_pipeline(void)
{
    imu_mount_alignment_capture_config_t config;

    imu_mount_alignment_capture_default_config(&config);
    require_true(config.stationary.window_sample_count == 32u,
                 "default stationary window");
    require_true(config.stationary.maximum_dt_us == 10000u,
                 "default maximum dt");
    require_true(config.stationary.enter_dwell_us == 512000u,
                 "default stationary entry dwell");
    require_true(config.stationary.exit_dwell_us == 64000u,
                 "default stationary exit dwell");
    require_close(config.stationary.gravity_m_s2,
                  IMU_CORE_STANDARD_GRAVITY_M_S2,
                  0.0f,
                  "default gravity");
    require_close(config.stationary.gyro_mean_enter_rad_s,
                  0.05f, 0.0f, "default gyro mean enter");
    require_close(config.stationary.gyro_mean_exit_rad_s,
                  0.08f, 0.0f, "default gyro mean exit");
    require_close(config.stationary.gyro_vibration_enter_rad_s,
                  0.01f, 0.0f, "default gyro vibration enter");
    require_close(config.stationary.gyro_vibration_exit_rad_s,
                  0.03f, 0.0f, "default gyro vibration exit");
    require_close(config.stationary.accel_norm_error_enter_m_s2,
                  0.15f, 0.0f, "default accel norm enter");
    require_close(config.stationary.accel_norm_error_exit_m_s2,
                  0.30f, 0.0f, "default accel norm exit");
    require_close(config.stationary.accel_vibration_enter_m_s2,
                  0.10f, 0.0f, "default accel vibration enter");
    require_close(config.stationary.accel_vibration_exit_m_s2,
                  0.25f, 0.0f, "default accel vibration exit");
    require_true(config.capture_sample_count == 32u,
                 "default capture is one complete qualified window");
    require_true(
        config.timeout_us ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_DEFAULT_TIMEOUT_US,
        "default bounded timeout");

    imu_mount_alignment_capture_default_config(NULL);
}

static void test_profile_rate_retiming_is_exact_and_bounded(void)
{
    static const uint32_t rates_hz[] = {
        1000u, 2000u, 4000u, 8000u
    };
    imu_mount_alignment_capture_config_t config;
    imu_mount_alignment_capture_config_t before;
    imu_mount_alignment_capture_t capture;
    uint32_t index;

    for (index = 0u;
         index < (uint32_t)(sizeof(rates_hz) /
                            sizeof(rates_hz[0]));
         index++) {
        imu_mount_alignment_capture_default_config(&config);
        require_true(
            imu_mount_alignment_capture_config_retime(
                &config, rates_hz[index], 1000u),
            "supported profile rate retimes exactly");
        require_true(
            config.stationary.window_sample_count ==
                32u * (rates_hz[index] / 1000u),
            "stationary window remains 32 ms");
        require_true(
            config.capture_sample_count ==
                32u * (rates_hz[index] / 1000u),
            "capture average remains 32 ms");
        require_true(
            imu_mount_alignment_capture_init(&capture, &config) ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
            "retimed profile remains a valid bounded capture");
    }

    imu_mount_alignment_capture_default_config(&config);
    before = config;
    require_true(
        !imu_mount_alignment_capture_config_retime(
            &config, 1001u, 1000u),
        "fractional sample count is rejected");
    require_true(
        memcmp(&config, &before, sizeof(config)) == 0,
        "fractional failure is atomic");
    require_true(
        !imu_mount_alignment_capture_config_retime(
            &config, 16000u, 1000u),
        "stationary hard bound rejects unsupported rate");
    require_true(
        memcmp(&config, &before, sizeof(config)) == 0,
        "hard-bound failure is atomic");
    require_true(
        !imu_mount_alignment_capture_config_retime(
            &config, UINT32_MAX, 1u),
        "maximum integer rate cannot overflow or bypass bounds");
    require_true(
        memcmp(&config, &before, sizeof(config)) == 0,
        "maximum-rate failure is atomic");
    require_true(
        !imu_mount_alignment_capture_config_retime(
            &config, 0u, 1000u) &&
        !imu_mount_alignment_capture_config_retime(
            &config, 1000u, 0u) &&
        !imu_mount_alignment_capture_config_retime(
            NULL, 1000u, 1000u),
        "zero/null rate configuration is rejected");
}

static void test_profile_capture_duration_is_invariant(void)
{
    static const uint32_t rates_hz[] = {
        1000u, 2000u, 4000u, 8000u
    };
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_mount_alignment_capture_config_t config;
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    imu_mount_alignment_capture_result_t result;
    uint32_t rate_index;

    imu_mount_alignment_init_identity(&identity);
    for (rate_index = 0u;
         rate_index < (uint32_t)(sizeof(rates_hz) /
                                 sizeof(rates_hz[0]));
         rate_index++) {
        const uint32_t rate_hz = rates_hz[rate_index];
        const uint32_t dt_us = 1000000u / rate_hz;
        const uint32_t expected_samples =
            (512u + 32u) * (rate_hz / 1000u);
        uint32_t sample_count = 0u;

        imu_mount_alignment_capture_default_config(&config);
        require_true(
            imu_mount_alignment_capture_config_retime(
                &config, rate_hz, 1000u),
            "duration profile retimes");
        require_true(
            imu_mount_alignment_capture_init(&capture, &config) ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
            "duration profile initializes");
        require_true(
            start_level(&capture, &identity) ==
                IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
            "duration profile starts");

        do {
            result = push_sample_with_dt(
                &capture, zero, gravity, dt_us, true);
            sample_count++;
            require_true(sample_count <= expected_samples,
                         "capture cannot overrun expected duration");
        } while (result !=
                 IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);

        require_true(sample_count == expected_samples,
                     "dwell plus average is exactly 544 ms");
        require_true(capture.elapsed_us == 544000u,
                     "actual-dt elapsed time is profile invariant");
    }
}

static void test_init_validation_and_null_api(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;

    require_true(
        imu_mount_alignment_capture_init(NULL, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT,
        "null capture rejected");
    require_true(
        imu_mount_alignment_capture_init(&capture, NULL) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG,
        "null config rejected");
    require_true(!capture.initialized,
                 "invalid config never partially initializes");
    require_true(
        imu_mount_alignment_capture_get_state(NULL) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_UNINITIALIZED,
        "null state is explicit");
    require_true(
        imu_mount_alignment_capture_get_last_result(NULL) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT,
        "null last result is explicit");
    require_true(
        imu_mount_alignment_capture_get_last_rejection(NULL) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_ARGUMENT,
        "null rejection is explicit");
    require_true(
        imu_mount_alignment_capture_get_last_core_result(NULL) ==
            IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT,
        "null core result is explicit");
    require_true(!imu_mount_alignment_capture_has_candidate(NULL),
                 "null capture has no candidate");

    config.capture_sample_count = 6u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG,
        "partial detector window is rejected");
    config = short_config();
    config.capture_sample_count =
        IMU_MOUNT_ALIGNMENT_CAPTURE_MAX_SAMPLES + 1u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG,
        "unbounded capture count rejected");
    config = short_config();
    config.timeout_us = config.stationary.enter_dwell_us;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CONFIG,
        "timeout must extend beyond dwell");

    config = short_config();
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "valid configurable service initializes");
    require_true(
        imu_mount_alignment_capture_get_state(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE,
        "initialized service is idle");
}

static void test_manual_identity_and_atomic_rejection(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t candidate;
    imu_mount_alignment_t retained;
    imu_mount_alignment_t invalid_reference;
    imu_mount_alignment_source_t source =
        IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
    float roll;
    float pitch;
    float yaw;

    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "manual test init");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NO_CANDIDATE,
        "unstaged service has no implicit identity candidate");

    require_true(
        imu_mount_alignment_capture_stage_manual_rpy(
            &capture, 0.20f, -0.30f, 0.70f) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "manual RPY stages candidate");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "manual candidate is retrievable");
    require_true(source == IMU_MOUNT_ALIGNMENT_SOURCE_MANUAL,
                 "manual source has public encoding");
    require_true(
        imu_mount_alignment_to_rpy(
            &candidate, &roll, &pitch, &yaw) ==
            IMU_MOUNT_ALIGNMENT_OK,
        "manual candidate decodes");
    require_close(roll, 0.20f, 1.0e-5f, "manual roll");
    require_close(pitch, -0.30f, 1.0e-5f, "manual pitch");
    require_close(yaw, 0.70f, 1.0e-5f, "manual yaw");
    retained = candidate;

    require_true(
        imu_mount_alignment_capture_stage_manual_rpy(
            &capture, NAN, 0.0f, 0.0f) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_CORE_ERROR,
        "nonfinite manual candidate rejected explicitly");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "failed replacement preserves prior candidate");
    require_close(candidate.q_robot_from_board.w,
                  retained.q_robot_from_board.w,
                  0.0f,
                  "failed manual replacement is atomic");

    invalid_reference.q_robot_from_board.w = 0.0f;
    invalid_reference.q_robot_from_board.x = 0.0f;
    invalid_reference.q_robot_from_board.y = 0.0f;
    invalid_reference.q_robot_from_board.z = 0.0f;
    require_true(
        start_level(&capture, &invalid_reference) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CANDIDATE,
        "invalid level yaw reference rejected");
    require_true(imu_mount_alignment_capture_has_candidate(&capture),
                 "failed start preserves staged candidate");

    require_true(
        imu_mount_alignment_capture_stage_identity(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "identity stages explicitly");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "identity candidate retrievable");
    require_true(source == IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY,
                 "identity source has public encoding");
    require_close(candidate.q_robot_from_board.w,
                  1.0f, 0.0f, "identity scalar");
    require_true(
        imu_mount_alignment_capture_clear_candidate(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "candidate clear succeeds");
    require_true(!imu_mount_alignment_capture_has_candidate(&capture),
                 "candidate clear is observable");
}

static void test_level_capture_preserves_reference_yaw(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t reference;
    imu_mount_alignment_t candidate;
    imu_mount_alignment_source_t source =
        IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
    const float tilt = 20.0f * TEST_PI_F / 180.0f;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t specific_force = {
        sinf(tilt) * IMU_CORE_STANDARD_GRAVITY_M_S2,
        0.0f,
        cosf(tilt) * IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_vec3f_t aligned_force;
    imu_mount_alignment_capture_result_t result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    float roll;
    float pitch;
    float yaw;
    uint32_t sample;

    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "level test init");
    require_true(
        imu_mount_alignment_from_rpy(
            0.20f, -0.30f, 0.70f, &reference) ==
            IMU_MOUNT_ALIGNMENT_OK,
        "level yaw reference with existing tilt");
    require_true(
        start_level(&capture, &reference) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
        "level capture starts asynchronously");
    push_stationary_dwell(&capture, specific_force);
    for (sample = 0u; sample < 4u; sample++) {
        result = push_sample(&capture, zero, specific_force);
    }

    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "complete qualified capture produces candidate");
    require_true(
        capture.state ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY &&
        capture.averaging_sample_count == 4u,
        "candidate requires the entire configured window");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "level candidate retrievable");
    require_true(source == IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL,
                 "level source has public encoding");
    require_true(
        imu_mount_alignment_rotate_board_to_robot(
            &candidate, &specific_force, &aligned_force),
        "level candidate rotates board force");
    require_close(aligned_force.x, 0.0f, 2.0e-5f,
                  "level candidate removes x tilt");
    require_close(aligned_force.y, 0.0f, 2.0e-5f,
                  "level candidate removes y tilt");
    require_close(aligned_force.z,
                  IMU_CORE_STANDARD_GRAVITY_M_S2,
                  2.0e-5f,
                  "level candidate maps measured up to robot up");
    require_true(
        imu_mount_alignment_to_rpy(
            &candidate, &roll, &pitch, &yaw) ==
            IMU_MOUNT_ALIGNMENT_OK,
        "level candidate RPY");
    require_close(yaw, 0.70f, 1.0e-5f,
                  "gravity capture preserves explicit reference yaw");
    require_true(capture.accepted_sample_count == 12u,
                 "accepted dwell and capture samples counted");
    require_true(capture.rejected_sample_count == 0u,
                 "clean capture has no hidden rejection");
}

static void test_invalid_source_discards_all_evidence_and_times_out(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_mount_alignment_capture_result_t result;
    uint32_t sample;

    config.timeout_us = 14000u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "invalid source test init");
    imu_mount_alignment_init_identity(&identity);
    require_true(
        start_level(&capture, &identity) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
        "invalid source capture start");
    push_stationary_dwell(&capture, gravity);
    require_true(
        push_sample(&capture, zero, gravity) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING,
        "first qualified average accepted");
    require_true(
        push_sample(&capture, zero, gravity) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING,
        "second qualified average accepted");

    result = push_sample_with_dt(
        &capture, zero, gravity, 1000u, false);
    require_true(
        result ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
        "caller-invalid source rejected explicitly");
    require_true(
        capture.state ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY &&
        capture.averaging_sample_count == 0u &&
        capture.stationary_evidence_us == 0u,
        "gap clears dwell and averaged evidence");
    require_true(capture.rejected_sample_count == 1u &&
                 capture.averaging_restart_count == 1u,
                 "rejection remains diagnosable");

    for (sample = 0u; sample < 3u; sample++) {
        result = push_sample(&capture, zero, gravity);
    }
    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT,
        "invalid evidence cannot extend bounded transaction");
    require_true(
        capture.state == IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED &&
        capture.last_rejection ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT &&
        !imu_mount_alignment_capture_has_candidate(&capture),
        "timeout is terminal with no stale candidate");
}

static void test_motion_restarts_dwell_before_recovery(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t moving = {0.20f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_mount_alignment_capture_result_t result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    uint32_t sample;

    config.timeout_us = 50000u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "motion test init");
    imu_mount_alignment_init_identity(&identity);
    (void)start_level(&capture, &identity);
    push_stationary_dwell(&capture, gravity);

    for (sample = 0u; sample < 4u; sample++) {
        result = push_sample(&capture, moving, gravity);
    }
    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION,
        "motion in qualified window rejects that entire window");
    require_true(
        capture.state ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY &&
        capture.averaging_sample_count == 0u &&
        capture.motion_rejection_count == 1u &&
        capture.averaging_restart_count == 1u,
        "motion forces fresh dwell and records reason");

    push_stationary_dwell(&capture, gravity);
    for (sample = 0u; sample < 4u; sample++) {
        result = push_sample(&capture, zero, gravity);
    }
    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK &&
        imu_mount_alignment_capture_has_candidate(&capture),
        "fresh complete dwell and window can recover");
}

static void test_bad_timing_busy_cancel_and_core_rejections(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    imu_mount_alignment_t candidate;
    imu_mount_alignment_source_t source =
        IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_mount_alignment_capture_result_t result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;
    uint32_t sample;

    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "timing test init");
    imu_mount_alignment_init_identity(&identity);
    (void)start_level(&capture, &identity);
    require_true(
        imu_mount_alignment_capture_stage_identity(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY,
        "staging cannot replace active capture");
    require_true(
        imu_mount_alignment_capture_clear_candidate(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BUSY,
        "candidate clear cannot mutate active capture");
    require_true(
        push_sample_with_dt(
            &capture, zero, gravity, 0u, true) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_BAD_DT,
        "zero dt terminates capture explicitly");
    require_true(
        capture.state == IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED,
        "bad dt is fail-closed");
    require_true(
        imu_mount_alignment_capture_cancel(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NOT_COLLECTING,
        "terminal transaction is not silently called active");
    require_true(
        start_level(&capture, &identity) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
        "new command can restart terminal transaction");
    require_true(
        imu_mount_alignment_capture_cancel(&capture) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "active capture cancels");
    require_true(capture.state == IMU_MOUNT_ALIGNMENT_CAPTURE_IDLE &&
                 !imu_mount_alignment_capture_has_candidate(&capture),
                 "cancel leaves no candidate");

    (void)start_level(&capture, &identity);
    {
        const float tilt = 70.0f * TEST_PI_F / 180.0f;
        const imu_vec3f_t side_force = {
            sinf(tilt) * IMU_CORE_STANDARD_GRAVITY_M_S2,
            0.0f,
            cosf(tilt) * IMU_CORE_STANDARD_GRAVITY_M_S2
        };

        push_stationary_dwell(&capture, side_force);
        for (sample = 0u; sample < 4u; sample++) {
            result = push_sample(&capture, zero, side_force);
        }
    }
    require_true(
        result ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_EXCESS_TILT,
        "automatic capture rejects excessive installation tilt");
    require_true(
        capture.last_core_result ==
            IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT &&
        capture.state == IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED,
        "core rejection reason is retained");
    require_true(
        imu_mount_alignment_capture_get_candidate(
            &capture, &candidate, &source) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NO_CANDIDATE,
        "rejected core candidate cannot be retrieved");
}

static void test_nonfinite_sample_is_caller_visible(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t invalid = {
        NAN, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };

    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "nonfinite test init");
    imu_mount_alignment_init_identity(&identity);
    (void)start_level(&capture, &identity);
    require_true(
        push_sample(&capture, zero, invalid) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
        "nonfinite valid-marked input still fails closed");
    require_true(capture.rejected_sample_count == 1u &&
                 test_stationary_source.detector
                     .rejected_sample_count == 1u,
                 "nonfinite rejection is counted at both layers");
}

static void test_midwindow_command_discards_partial_evidence(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    imu_mount_alignment_stationary_evidence_t evidence;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };
    imu_mount_alignment_capture_result_t result =
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;

    config.timeout_us = 50000u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "midwindow test init");
    imu_mount_alignment_init_identity(&identity);
    stationary_source_init(&capture);
    require_true(
        imu_stationary_detector_update(
            &test_stationary_source.detector,
            zero, gravity, 1000u) ==
            IMU_STATIONARY_UPDATE_ACCUMULATING &&
        imu_stationary_detector_update(
            &test_stationary_source.detector,
            zero, gravity, 1000u) ==
            IMU_STATIONARY_UPDATE_ACCUMULATING,
        "production evidence is deliberately midwindow");
    evidence = stationary_evidence_snapshot();
    require_true(evidence.window_sample_count == 2u,
                 "midwindow baseline is visible");
    require_true(
        imu_mount_alignment_capture_start_level(
            &capture, &identity, &evidence) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
        "midwindow command starts without borrowing old evidence");

    for (uint32_t sample = 0u; sample < 13u; ++sample) {
        result = push_sample(&capture, zero, gravity);
        require_true(
            result != IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
            "partial pre-command window cannot shorten capture");
    }
    result = push_sample(&capture, zero, gravity);
    require_true(
        result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "fresh dwell plus capture finishes after discarded partial window");
    require_true(capture.elapsed_us == 14000u,
                 "midwindow command adds only remaining partial-window time");
}

static void test_evidence_epoch_wrap_and_counter_jump_fail_closed(void)
{
    imu_mount_alignment_capture_config_t config = short_config();
    imu_mount_alignment_capture_t capture;
    imu_mount_alignment_t identity;
    imu_mount_alignment_stationary_evidence_t evidence;
    const imu_vec3f_t zero = {0.0f, 0.0f, 0.0f};
    const imu_vec3f_t gravity = {
        0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2
    };

    config.timeout_us = 50000u;
    require_true(
        imu_mount_alignment_capture_init(&capture, &config) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
        "epoch wrap test init");
    imu_mount_alignment_init_identity(&identity);
    stationary_source_init(&capture);
    test_stationary_source.epoch = UINT32_MAX;
    evidence = stationary_evidence_snapshot();
    require_true(
        imu_mount_alignment_capture_start_level(
            &capture, &identity, &evidence) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING,
        "maximum epoch baseline starts");
    require_true(
        push_sample_with_dt(
            &capture, zero, gravity, 1000u, false) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
        "wrapped epoch discontinuity remains visible");
    require_true(
        test_stationary_source.epoch == 0u &&
        capture.observed_evidence_epoch == 0u &&
        capture.stationary_evidence_us == 0u,
        "uint32 wrap resynchronizes without stale dwell");

    evidence = stationary_evidence_snapshot();
    evidence.completed_window_count += 2u;
    require_true(
        imu_mount_alignment_capture_update(
            &capture, &gravity, &evidence, 1000u, true) ==
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
        "skipped evidence-window counter fails closed");
    require_true(capture.rejected_sample_count == 2u,
                 "both discontinuities remain diagnosable");
}

int main(void)
{
    test_default_config_matches_production_pipeline();
    test_profile_rate_retiming_is_exact_and_bounded();
    test_profile_capture_duration_is_invariant();
    test_init_validation_and_null_api();
    test_manual_identity_and_atomic_rejection();
    test_level_capture_preserves_reference_yaw();
    test_invalid_source_discards_all_evidence_and_times_out();
    test_motion_restarts_dwell_before_recovery();
    test_bad_timing_busy_cancel_and_core_rejections();
    test_nonfinite_sample_is_caller_visible();
    test_midwindow_command_discards_partial_evidence();
    test_evidence_epoch_wrap_and_counter_jump_fail_closed();
    puts("imu mount alignment capture tests passed");
    return 0;
}
