/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "imu_core_frame.h"
#include "imu_precision_level_service.h"

#define TEST_PI (3.14159265358979323846f)

static imu_quatf_t yaw_quaternion(float yaw)
{
    const float half = 0.5f * yaw;
    return (imu_quatf_t){cosf(half), 0.0f, 0.0f, sinf(half)};
}

static imu_mount_alignment_capture_config_t test_config(void)
{
    imu_mount_alignment_capture_config_t config;

    imu_mount_alignment_capture_default_config(&config);
    config.stationary.window_sample_count = 2u;
    config.stationary.enter_dwell_us = 2000u;
    config.stationary.exit_dwell_us = 1000u;
    config.capture_sample_count = 1u;
    config.timeout_us = 2000000u;
    return config;
}

static imu_mount_alignment_stationary_evidence_t evidence(
    uint32_t sample_count)
{
    imu_mount_alignment_stationary_evidence_t value;

    memset(&value, 0, sizeof(value));
    value.epoch = 1u;
    value.completed_window_count = sample_count / 2u;
    value.window_sample_count = sample_count % 2u;
    value.initialized = true;
    return value;
}

static imu_vec3f_t pose_force(float yaw)
{
    const imu_vec3f_t table_up = {
        -sinf(2.0f * TEST_PI / 180.0f),
        0.0f,
        cosf(2.0f * TEST_PI / 180.0f),
    };
    const imu_quatf_t inverse = yaw_quaternion(-yaw);
    imu_vec3f_t result;

    assert(imu_quatf_rotate(&inverse, &table_up, &result));
    return imu_vec3f_scale(
        result, IMU_CORE_STANDARD_GRAVITY_M_S2);
}

static imu_precision_level_service_result_t update_once(
    imu_precision_level_service_t *service,
    float yaw,
    uint32_t *completed,
    uint32_t calibration_generation)
{
    imu_mount_alignment_stationary_evidence_t current;
    imu_precision_level_update_t update;

    *completed += 1u;
    current = evidence(*completed);
    memset(&update, 0, sizeof(update));
    update.specific_force_board_m_s2 = pose_force(yaw);
    update.q_world_from_board = yaw_quaternion(yaw);
    update.stationary_evidence = &current;
    update.dt_us = 1000u;
    update.calibration_generation = calibration_generation;
    update.reset_generation = 2u;
    update.estimator_generation = 3u;
    update.source_valid = true;
    update.attitude_valid = true;
    return imu_precision_level_service_update(service, &update);
}

static imu_precision_level_service_result_t update_custom(
    imu_precision_level_service_t *service,
    float yaw,
    uint32_t *completed,
    uint32_t calibration_generation,
    uint32_t reset_generation,
    uint32_t estimator_generation,
    uint32_t dt_us,
    bool source_valid,
    bool attitude_valid,
    bool nonfinite_force)
{
    imu_mount_alignment_stationary_evidence_t current;
    imu_precision_level_update_t update;

    *completed += 1u;
    current = evidence(*completed);
    memset(&update, 0, sizeof(update));
    update.specific_force_board_m_s2 = pose_force(yaw);
    if (nonfinite_force) {
        update.specific_force_board_m_s2.x = NAN;
    }
    update.q_world_from_board = yaw_quaternion(yaw);
    update.stationary_evidence = &current;
    update.dt_us = dt_us;
    update.calibration_generation = calibration_generation;
    update.reset_generation = reset_generation;
    update.estimator_generation = estimator_generation;
    update.source_valid = source_valid;
    update.attitude_valid = attitude_valid;
    return imu_precision_level_service_update(service, &update);
}

static void rotate_to(imu_precision_level_service_t *service,
                      float from,
                      float to,
                      uint32_t *completed)
{
    for (uint8_t step = 1u; step <= 3u; ++step) {
        const float yaw =
            from + (to - from) * ((float)step / 3.0f);
        assert(update_once(service, yaw, completed, 1u) ==
               IMU_PRECISION_LEVEL_SERVICE_WAITING);
    }
}

static void capture_pose(imu_precision_level_service_t *service,
                         float yaw,
                         uint32_t *completed)
{
    imu_mount_alignment_stationary_evidence_t current =
        evidence(*completed);
    imu_precision_level_service_result_t result;

    assert(imu_precision_level_service_capture_next(
               service, &current) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    for (uint32_t sample = 0u; sample < 520u; ++sample) {
        result = update_once(service, yaw, completed, 1u);
        if (service->state == IMU_PRECISION_LEVEL_STATE_WAIT_POSE ||
            service->state == IMU_PRECISION_LEVEL_STATE_CANDIDATE) {
            return;
        }
        assert(result == IMU_PRECISION_LEVEL_SERVICE_WAITING ||
               result == IMU_PRECISION_LEVEL_SERVICE_AVERAGING ||
               result == IMU_PRECISION_LEVEL_SERVICE_MOTION);
    }
    assert(false);
}

static void test_successful_sequence(void)
{
    imu_precision_level_service_t service;
    imu_mount_alignment_capture_config_t config = test_config();
    imu_mount_alignment_t identity;
    imu_mount_alignment_t candidate;
    uint32_t completed = 0u;

    imu_mount_alignment_init_identity(&identity);
    assert(imu_precision_level_service_init(
        &service, &config, 1000u));
    assert(service.pose_capture_config.capture_sample_count == 512u);
    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);

    capture_pose(&service, 0.0f, &completed);
    for (uint8_t pose = 1u; pose < 5u; ++pose) {
        const float from =
            (float)(pose - 1u) * 0.5f * TEST_PI;
        const float to = (float)pose * 0.5f * TEST_PI;
        rotate_to(&service, from, to, &completed);
        capture_pose(&service, to, &completed);
    }
    assert(service.state == IMU_PRECISION_LEVEL_STATE_CANDIDATE);
    assert(service.captured_mask == 0x1fu);
    assert(service.solver_flags != 0u);
    assert(imu_precision_level_service_get_candidate(
        &service, &candidate));
    assert(fabsf(candidate.q_robot_from_board.x) < 0.001f);
    assert(fabsf(candidate.q_robot_from_board.y) < 0.001f);
}

static void test_abort_paths(void)
{
    imu_precision_level_service_t service;
    imu_mount_alignment_capture_config_t config = test_config();
    imu_mount_alignment_t identity;
    imu_mount_alignment_stationary_evidence_t current = evidence(0u);
    uint32_t completed = 0u;

    imu_mount_alignment_init_identity(&identity);
    assert(imu_precision_level_service_init(
        &service, &config, 1000u));
    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    capture_pose(&service, 0.0f, &completed);
    assert(imu_precision_level_service_capture_next(
               &service, &current) ==
           IMU_PRECISION_LEVEL_SERVICE_WRONG_POSE);
    assert(service.state == IMU_PRECISION_LEVEL_STATE_REJECTED);
    assert(!imu_precision_level_service_has_candidate(&service));

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_once(&service, 0.0f, &completed, 2u) ==
           IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED);
    assert(service.rejection_flags &
           IMU_PRECISION_LEVEL_REJECT_GENERATION);
    assert(imu_precision_level_service_cancel(&service) ==
           IMU_PRECISION_LEVEL_SERVICE_OK);
    assert(service.state == IMU_PRECISION_LEVEL_STATE_IDLE);
}

static void assert_terminal_without_candidate(
    const imu_precision_level_service_t *service)
{
    assert(service->state == IMU_PRECISION_LEVEL_STATE_REJECTED);
    assert(service->rejection_flags != 0u);
    assert(!imu_precision_level_service_has_candidate(service));
}

static void test_fail_closed_source_and_generation_boundaries(void)
{
    imu_precision_level_service_t service;
    imu_mount_alignment_capture_config_t config = test_config();
    imu_mount_alignment_t identity;
    uint32_t completed = 0u;

    imu_mount_alignment_init_identity(&identity);
    assert(imu_precision_level_service_init(
        &service, &config, 1000u));

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_custom(
               &service, 0.0f, &completed, 1u, 2u, 3u,
               1000u, false, true, false) ==
           IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID);
    assert_terminal_without_candidate(&service);
    assert(service.rejection_flags &
           IMU_PRECISION_LEVEL_REJECT_SOURCE);

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_custom(
               &service, 0.0f, &completed, 1u, 2u, 3u,
               1000u, true, true, true) ==
           IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID);
    assert_terminal_without_candidate(&service);

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_custom(
               &service, 0.0f, &completed, 1u, 2u, 3u,
               config.stationary.maximum_dt_us + 1u,
               true, true, false) ==
           IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID);
    assert_terminal_without_candidate(&service);

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_custom(
               &service, 0.0f, &completed, 1u, 4u, 3u,
               1000u, true, true, false) ==
           IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED);
    assert_terminal_without_candidate(&service);

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(update_custom(
               &service, 0.0f, &completed, 1u, 2u, 4u,
               1000u, true, true, false) ==
           IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED);
    assert_terminal_without_candidate(&service);
}

static void test_yaw_continuity_timeout_cancel_and_restart(void)
{
    imu_precision_level_service_t service;
    imu_mount_alignment_capture_config_t config = test_config();
    imu_mount_alignment_t identity;
    imu_mount_alignment_stationary_evidence_t current;
    uint32_t completed = 0u;
    uint32_t first_session;

    imu_mount_alignment_init_identity(&identity);
    assert(imu_precision_level_service_init(
        &service, &config, 1000u));
    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    first_session = service.session_id;
    capture_pose(&service, 0.0f, &completed);
    assert(update_once(
               &service, 90.0f * TEST_PI / 180.0f,
               &completed, 1u) ==
           IMU_PRECISION_LEVEL_SERVICE_YAW_CONTINUITY_LOST);
    assert_terminal_without_candidate(&service);
    assert(service.rejection_flags &
           IMU_PRECISION_LEVEL_REJECT_YAW_CONTINUITY);

    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    assert(service.session_id == first_session + 1u);
    assert(imu_precision_level_service_cancel(&service) ==
           IMU_PRECISION_LEVEL_SERVICE_OK);
    assert(service.state == IMU_PRECISION_LEVEL_STATE_IDLE);
    assert(service.captured_mask == 0u);
    assert(!imu_precision_level_service_has_candidate(&service));

    config.timeout_us = 4000u;
    assert(imu_precision_level_service_init(
        &service, &config, 1000u));
    assert(imu_precision_level_service_begin(
               &service, &identity, 1u, 2u, 3u) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    current = evidence(completed);
    assert(imu_precision_level_service_capture_next(
               &service, &current) ==
           IMU_PRECISION_LEVEL_SERVICE_WAITING);
    for (uint8_t sample = 0u;
         sample < 8u &&
         service.state != IMU_PRECISION_LEVEL_STATE_REJECTED;
         ++sample) {
        (void)update_once(
            &service, 0.0f, &completed, 1u);
    }
    assert_terminal_without_candidate(&service);
    assert(service.last_result ==
           IMU_PRECISION_LEVEL_SERVICE_TIMEOUT);
    assert(service.rejection_flags &
           IMU_PRECISION_LEVEL_REJECT_TIMEOUT);
}

static void test_rev07_rate_initialization(void)
{
    imu_precision_level_service_t service;
    imu_mount_alignment_capture_config_t config;
    imu_mount_alignment_capture_default_config(&config);
    assert(imu_precision_level_service_init(&service, &config, 1000u));
    assert(service.pose_capture_config.capture_sample_count == 512u);
    assert(imu_precision_level_service_init(&service, &config, 1024u));
    const uint32_t count = service.pose_capture_config.capture_sample_count;
    assert(count == 544u);
    assert(count % config.stationary.window_sample_count == 0u);
    assert((uint64_t)count * 1000000u >=
           (uint64_t)IMU_PRECISION_LEVEL_AVERAGING_US * 1024u);
    assert((uint64_t)(count - config.stationary.window_sample_count) * 1000000u <
           (uint64_t)IMU_PRECISION_LEVEL_AVERAGING_US * 1024u);
    assert(!imu_precision_level_service_init(&service, &config, 0u));
    assert(!imu_precision_level_service_init(&service, &config, UINT32_MAX));
}

int main(void)
{
    test_rev07_rate_initialization();
    test_successful_sequence();
    test_abort_paths();
    test_fail_closed_source_and_generation_boundaries();
    test_yaw_continuity_timeout_cancel_and_restart();
    (void)printf("imu precision level service tests passed\n");
    return 0;
}
