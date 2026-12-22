/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_precision_level_service.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "imu_core_frame.h"

#define PRECISION_PI (3.14159265358979323846f)
#define PRECISION_HALF_PI (1.57079632679489661923f)
#define PRECISION_MAX_YAW_STEP_RAD (0.78539816339744830962f)

static uint32_t sat_inc(uint32_t value)
{
    return value == UINT32_MAX ? UINT32_MAX : value + 1u;
}

static uint32_t sat_add(uint32_t first, uint32_t second)
{
    return UINT32_MAX - first < second ? UINT32_MAX : first + second;
}

static float wrap_pi(float angle)
{
    while (angle > PRECISION_PI) {
        angle -= 2.0f * PRECISION_PI;
    }
    while (angle <= -PRECISION_PI) {
        angle += 2.0f * PRECISION_PI;
    }
    return angle;
}

static imu_precision_level_service_result_t set_result(
    imu_precision_level_service_t *service,
    imu_precision_level_service_result_t result)
{
    if (service != NULL) {
        service->last_result = result;
    }
    return result;
}

static imu_precision_level_service_result_t reject(
    imu_precision_level_service_t *service,
    imu_precision_level_service_result_t result,
    uint32_t flag)
{
    if (service == NULL) {
        return result;
    }
    service->state = IMU_PRECISION_LEVEL_STATE_REJECTED;
    service->rejection_flags |= flag;
    service->rejected_sample_count =
        sat_inc(service->rejected_sample_count);
    (void)imu_mount_alignment_capture_cancel(
        &service->pose_capture);
    return set_result(service, result);
}

static bool state_is_session(imu_precision_level_state_t state)
{
    return state == IMU_PRECISION_LEVEL_STATE_WAIT_POSE ||
           state == IMU_PRECISION_LEVEL_STATE_WAIT_STATIONARY ||
           state == IMU_PRECISION_LEVEL_STATE_AVERAGING ||
           state == IMU_PRECISION_LEVEL_STATE_SOLVING;
}

static bool generations_match(
    const imu_precision_level_service_t *service,
    const imu_precision_level_update_t *update)
{
    return update->calibration_generation ==
               service->calibration_generation &&
           update->reset_generation == service->reset_generation &&
           update->estimator_generation ==
               service->estimator_generation;
}

static bool update_yaw(imu_precision_level_service_t *service,
                       const imu_quatf_t *q_world_from_board)
{
    float principal;
    float delta;

    if (!service->yaw_initialized) {
        return true;
    }
    if (!imu_precision_level_relative_twist(
            &service->yaw_reference_q_world_from_board,
            q_world_from_board,
            &service->yaw_axis_reference_board,
            &principal)) {
        return false;
    }
    delta = wrap_pi(principal - service->last_principal_yaw_rad);
    if (!isfinite(delta) || fabsf(delta) > PRECISION_MAX_YAW_STEP_RAD) {
        return false;
    }
    service->unwrapped_yaw_rad += delta;
    service->last_principal_yaw_rad = principal;
    return isfinite(service->unwrapped_yaw_rad);
}

static bool pose_yaw_is_admissible(
    imu_precision_level_service_t *service,
    uint8_t pose)
{
    float target;
    float error;

    if (pose == 0u) {
        return true;
    }
    if (!service->yaw_initialized) {
        return false;
    }
    if (pose == 1u) {
        if (fabsf(fabsf(service->unwrapped_yaw_rad) -
                  PRECISION_HALF_PI) >
            IMU_PRECISION_LEVEL_YAW_TOLERANCE_RAD) {
            return false;
        }
        service->yaw_direction =
            service->unwrapped_yaw_rad >= 0.0f ? 1 : -1;
    }
    if (service->yaw_direction == 0) {
        return false;
    }
    target = (float)service->yaw_direction *
             (float)pose * PRECISION_HALF_PI;
    error = fabsf(service->unwrapped_yaw_rad - target);
    if (error > service->max_yaw_error_rad) {
        service->max_yaw_error_rad = error;
    }
    return error <= IMU_PRECISION_LEVEL_YAW_TOLERANCE_RAD;
}

static imu_precision_level_service_result_t map_solver_result(
    imu_precision_level_service_t *service,
    imu_precision_level_result_t result)
{
    switch (result) {
    case IMU_PRECISION_LEVEL_ERROR_CLOSURE:
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_CLOSURE_MISMATCH,
                      IMU_PRECISION_LEVEL_REJECT_CLOSURE);
    case IMU_PRECISION_LEVEL_ERROR_PAIR_AXIS:
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_PAIR_MISMATCH,
                      IMU_PRECISION_LEVEL_REJECT_PAIR_AXIS);
    case IMU_PRECISION_LEVEL_ERROR_PAIR_SLOPE:
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_PAIR_MISMATCH,
                      IMU_PRECISION_LEVEL_REJECT_PAIR_SLOPE);
    case IMU_PRECISION_LEVEL_ERROR_SURFACE_TILT:
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_SURFACE_TILT,
                      IMU_PRECISION_LEVEL_REJECT_SURFACE_TILT);
    case IMU_PRECISION_LEVEL_OK:
        break;
    default:
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_REJECTED,
                      IMU_PRECISION_LEVEL_REJECT_SOLVER);
    }
    return IMU_PRECISION_LEVEL_SERVICE_OK;
}

bool imu_precision_level_service_init(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_capture_config_t *base_capture_config,
    uint32_t source_rate_hz)
{
    imu_mount_alignment_capture_config_t config;
    uint64_t sample_count;
    uint64_t window_duration_numerator;

    if (service == NULL || base_capture_config == NULL ||
        source_rate_hz == 0u ||
        base_capture_config->stationary.window_sample_count == 0u) {
        return false;
    }
    config = *base_capture_config;
    sample_count =
        ((uint64_t)IMU_PRECISION_LEVEL_AVERAGING_US *
         source_rate_hz);
    /* Round up to complete stationary windows, including non-integer rate
     * conversions. At nominal 1000 Hz this remains exactly 512 samples. */
    window_duration_numerator = UINT64_C(1000000) *
        config.stationary.window_sample_count;
    sample_count = ((sample_count + window_duration_numerator - 1u) /
                    window_duration_numerator) *
                   config.stationary.window_sample_count;
    if (sample_count == 0u ||
        sample_count > IMU_MOUNT_ALIGNMENT_CAPTURE_MAX_SAMPLES ||
        (sample_count %
         config.stationary.window_sample_count) != 0u) {
        return false;
    }
    config.capture_sample_count = (uint32_t)sample_count;

    memset(service, 0, sizeof(*service));
    if (imu_mount_alignment_capture_init(
            &service->pose_capture, &config) !=
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
        return false;
    }
    service->pose_capture_config = config;
    service->expected_pose = IMU_PRECISION_LEVEL_EXPECTED_NONE;
    service->state = IMU_PRECISION_LEVEL_STATE_IDLE;
    service->initialized = true;
    return true;
}

imu_precision_level_service_result_t imu_precision_level_service_begin(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_t *active_alignment,
    uint32_t calibration_generation,
    uint32_t reset_generation,
    uint32_t estimator_generation)
{
    if (service == NULL || active_alignment == NULL) {
        return IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT;
    }
    if (!service->initialized ||
        !imu_mount_alignment_is_valid(active_alignment)) {
        return set_result(
            service, IMU_PRECISION_LEVEL_SERVICE_INVALID_CONFIG);
    }
    if (state_is_session(service->state)) {
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_BUSY);
    }

    service->active_alignment = *active_alignment;
    memset(&service->observations, 0, sizeof(service->observations));
    memset(&service->solution, 0, sizeof(service->solution));
    memset(service->relative_yaw_rad, 0,
           sizeof(service->relative_yaw_rad));
    service->session_id = sat_inc(service->session_id);
    service->calibration_generation = calibration_generation;
    service->reset_generation = reset_generation;
    service->estimator_generation = estimator_generation;
    service->accepted_sample_count = 0u;
    service->rejected_sample_count = 0u;
    service->completed_pose_restart_count = 0u;
    service->restart_count = 0u;
    service->rejection_flags = 0u;
    service->solver_flags = 0u;
    service->captured_mask = 0u;
    service->expected_pose = 0u;
    service->yaw_direction = 0;
    service->yaw_initialized = false;
    service->max_yaw_error_rad = 0.0f;
    service->state = IMU_PRECISION_LEVEL_STATE_WAIT_POSE;
    return set_result(service, IMU_PRECISION_LEVEL_SERVICE_WAITING);
}

imu_precision_level_service_result_t
imu_precision_level_service_capture_next(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_stationary_evidence_t *stationary_evidence)
{
    imu_mount_alignment_capture_result_t result;

    if (service == NULL || stationary_evidence == NULL) {
        return IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT;
    }
    if (service->state != IMU_PRECISION_LEVEL_STATE_WAIT_POSE ||
        service->expected_pose >= IMU_PRECISION_LEVEL_POSE_COUNT) {
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_BUSY);
    }
    if (!pose_yaw_is_admissible(service, service->expected_pose)) {
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_WRONG_POSE,
                      IMU_PRECISION_LEVEL_REJECT_WRONG_POSE);
    }
    result = imu_mount_alignment_capture_start_level(
        &service->pose_capture, &service->active_alignment,
        stationary_evidence);
    if (result != IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING) {
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_REJECTED,
                      IMU_PRECISION_LEVEL_REJECT_SOURCE);
    }
    service->state = IMU_PRECISION_LEVEL_STATE_WAIT_STATIONARY;
    return set_result(service, IMU_PRECISION_LEVEL_SERVICE_WAITING);
}

static imu_precision_level_service_result_t complete_pose(
    imu_precision_level_service_t *service,
    const imu_precision_level_update_t *update)
{
    imu_vec3f_t mean;
    float norm;
    imu_precision_level_result_t solver_result;
    const uint8_t pose = service->expected_pose;

    if (imu_mount_alignment_capture_get_qualified_mean(
            &service->pose_capture, &mean) !=
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
        return reject(service, IMU_PRECISION_LEVEL_SERVICE_REJECTED,
                      IMU_PRECISION_LEVEL_REJECT_SOLVER);
    }
    if (pose > 0u && !pose_yaw_is_admissible(service, pose)) {
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_WRONG_POSE,
                      IMU_PRECISION_LEVEL_REJECT_WRONG_POSE);
    }
    service->observations.pose_mean_specific_force_board_m_s2[pose] =
        mean;
    service->relative_yaw_rad[pose] =
        pose == 0u ? 0.0f : service->unwrapped_yaw_rad;
    service->captured_mask |= (uint8_t)(1u << pose);
    service->completed_pose_restart_count = sat_add(
        service->completed_pose_restart_count,
        service->pose_capture.averaging_restart_count);
    service->restart_count = service->completed_pose_restart_count;

    if (pose == 0u) {
        norm = imu_vec3f_norm(mean);
        if (!isfinite(norm) || norm <= 0.0f) {
            return reject(service,
                          IMU_PRECISION_LEVEL_SERVICE_REJECTED,
                          IMU_PRECISION_LEVEL_REJECT_SOLVER);
        }
        service->yaw_axis_reference_board =
            imu_vec3f_scale(mean, 1.0f / norm);
        service->yaw_reference_q_world_from_board =
            update->q_world_from_board;
        service->last_principal_yaw_rad = 0.0f;
        service->unwrapped_yaw_rad = 0.0f;
        service->yaw_initialized = true;
    }

    if (pose + 1u < IMU_PRECISION_LEVEL_POSE_COUNT) {
        service->expected_pose = (uint8_t)(pose + 1u);
        service->state = IMU_PRECISION_LEVEL_STATE_WAIT_POSE;
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_OK);
    }

    service->state = IMU_PRECISION_LEVEL_STATE_SOLVING;
    solver_result = imu_precision_level_solve(
        &service->active_alignment, &service->observations,
        &service->solution);
    if (solver_result != IMU_PRECISION_LEVEL_OK) {
        return map_solver_result(service, solver_result);
    }
    service->solver_flags =
        IMU_PRECISION_LEVEL_SOLVER_EQUAL_WEIGHTED |
        IMU_PRECISION_LEVEL_SOLVER_YAW_PRESERVED |
        IMU_PRECISION_LEVEL_SOLVER_REVERSAL;
    service->expected_pose = IMU_PRECISION_LEVEL_EXPECTED_NONE;
    service->state = IMU_PRECISION_LEVEL_STATE_CANDIDATE;
    return set_result(service, IMU_PRECISION_LEVEL_SERVICE_OK);
}

imu_precision_level_service_result_t imu_precision_level_service_update(
    imu_precision_level_service_t *service,
    const imu_precision_level_update_t *update)
{
    imu_precision_level_update_t checked_update;
    imu_mount_alignment_capture_result_t capture_result;
    imu_mount_alignment_capture_state_t capture_state;

    if (service == NULL || update == NULL) {
        return IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT;
    }
    if (!state_is_session(service->state)) {
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_NONE);
    }
    if (!generations_match(service, update)) {
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED,
                      IMU_PRECISION_LEVEL_REJECT_GENERATION);
    }
    checked_update = *update;
    if (!update->source_valid || !update->attitude_valid ||
        update->dt_us == 0u ||
        update->dt_us >
            service->pose_capture_config.stationary.maximum_dt_us ||
        update->stationary_evidence == NULL ||
        !imu_vec3f_is_finite(update->specific_force_board_m_s2) ||
        !imu_quatf_normalize(
            &update->q_world_from_board,
            &checked_update.q_world_from_board)) {
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID,
                      IMU_PRECISION_LEVEL_REJECT_SOURCE);
    }
    if (!update_yaw(
            service, &checked_update.q_world_from_board)) {
        return reject(
            service,
            IMU_PRECISION_LEVEL_SERVICE_YAW_CONTINUITY_LOST,
            IMU_PRECISION_LEVEL_REJECT_YAW_CONTINUITY);
    }
    service->accepted_sample_count =
        sat_inc(service->accepted_sample_count);

    if (service->state == IMU_PRECISION_LEVEL_STATE_WAIT_POSE) {
        return set_result(service,
                          IMU_PRECISION_LEVEL_SERVICE_WAITING);
    }

    capture_result = imu_mount_alignment_capture_update(
        &service->pose_capture,
        &checked_update.specific_force_board_m_s2,
        checked_update.stationary_evidence,
        checked_update.dt_us, true);
    capture_state = imu_mount_alignment_capture_get_state(
        &service->pose_capture);
    service->restart_count = sat_add(
        service->completed_pose_restart_count,
        service->pose_capture.averaging_restart_count);
    if (capture_state ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY) {
        return complete_pose(service, &checked_update);
    }
    if (capture_state == IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED) {
        if (capture_result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT) {
            return reject(service,
                          IMU_PRECISION_LEVEL_SERVICE_TIMEOUT,
                          IMU_PRECISION_LEVEL_REJECT_TIMEOUT);
        }
        return reject(service,
                      IMU_PRECISION_LEVEL_SERVICE_REJECTED,
                      IMU_PRECISION_LEVEL_REJECT_SOURCE);
    }
    if (capture_state == IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING) {
        service->state = IMU_PRECISION_LEVEL_STATE_AVERAGING;
        return set_result(
            service, IMU_PRECISION_LEVEL_SERVICE_AVERAGING);
    }
    service->state = IMU_PRECISION_LEVEL_STATE_WAIT_STATIONARY;
    if (capture_result == IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION) {
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_MOTION);
    }
    return set_result(service, IMU_PRECISION_LEVEL_SERVICE_WAITING);
}

imu_precision_level_service_result_t imu_precision_level_service_cancel(
    imu_precision_level_service_t *service)
{
    if (service == NULL) {
        return IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT;
    }
    if (state_is_session(service->state)) {
        (void)imu_mount_alignment_capture_cancel(
            &service->pose_capture);
    }
    service->state = IMU_PRECISION_LEVEL_STATE_IDLE;
    service->expected_pose = IMU_PRECISION_LEVEL_EXPECTED_NONE;
    service->captured_mask = 0u;
    service->yaw_initialized = false;
    return set_result(service, IMU_PRECISION_LEVEL_SERVICE_OK);
}

imu_precision_level_service_result_t
imu_precision_level_service_abort_generation_change(
    imu_precision_level_service_t *service)
{
    if (service == NULL) {
        return IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT;
    }
    if (!state_is_session(service->state)) {
        return set_result(service, IMU_PRECISION_LEVEL_SERVICE_NONE);
    }
    return reject(service,
                  IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED,
                  IMU_PRECISION_LEVEL_REJECT_GENERATION);
}

bool imu_precision_level_service_has_candidate(
    const imu_precision_level_service_t *service)
{
    return service != NULL && service->initialized &&
           service->state == IMU_PRECISION_LEVEL_STATE_CANDIDATE &&
           service->solver_flags != 0u;
}

bool imu_precision_level_service_get_candidate(
    const imu_precision_level_service_t *service,
    imu_mount_alignment_t *candidate)
{
    if (!imu_precision_level_service_has_candidate(service) ||
        candidate == NULL) {
        return false;
    }
    *candidate = service->solution.candidate;
    return true;
}
