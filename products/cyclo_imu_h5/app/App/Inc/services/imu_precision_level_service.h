/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Fixed-allocation five-pose precision level calibration coordinator.
 */

#ifndef IMU_PRECISION_LEVEL_SERVICE_H
#define IMU_PRECISION_LEVEL_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_precision_level.h"
#include "imu_mount_alignment_capture.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_PRECISION_LEVEL_SCHEMA_VERSION 1u
#define IMU_PRECISION_LEVEL_EXPECTED_NONE 255u
#define IMU_PRECISION_LEVEL_AVERAGING_US UINT32_C(512000)

typedef enum {
    IMU_PRECISION_LEVEL_STATE_IDLE = 0,
    IMU_PRECISION_LEVEL_STATE_WAIT_POSE = 1,
    IMU_PRECISION_LEVEL_STATE_WAIT_STATIONARY = 2,
    IMU_PRECISION_LEVEL_STATE_AVERAGING = 3,
    IMU_PRECISION_LEVEL_STATE_SOLVING = 4,
    IMU_PRECISION_LEVEL_STATE_CANDIDATE = 5,
    IMU_PRECISION_LEVEL_STATE_REJECTED = 6
} imu_precision_level_state_t;

typedef enum {
    IMU_PRECISION_LEVEL_SERVICE_NONE = 0,
    IMU_PRECISION_LEVEL_SERVICE_OK,
    IMU_PRECISION_LEVEL_SERVICE_WAITING,
    IMU_PRECISION_LEVEL_SERVICE_AVERAGING,
    IMU_PRECISION_LEVEL_SERVICE_WRONG_POSE,
    IMU_PRECISION_LEVEL_SERVICE_YAW_CONTINUITY_LOST,
    IMU_PRECISION_LEVEL_SERVICE_CLOSURE_MISMATCH,
    IMU_PRECISION_LEVEL_SERVICE_PAIR_MISMATCH,
    IMU_PRECISION_LEVEL_SERVICE_SURFACE_TILT,
    IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED,
    IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID,
    IMU_PRECISION_LEVEL_SERVICE_MOTION,
    IMU_PRECISION_LEVEL_SERVICE_TIMEOUT,
    IMU_PRECISION_LEVEL_SERVICE_REJECTED,
    IMU_PRECISION_LEVEL_SERVICE_BUSY,
    IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT,
    IMU_PRECISION_LEVEL_SERVICE_INVALID_CONFIG
} imu_precision_level_service_result_t;

#define IMU_PRECISION_LEVEL_REJECT_WRONG_POSE       (UINT32_C(1) << 0)
#define IMU_PRECISION_LEVEL_REJECT_YAW_CONTINUITY   (UINT32_C(1) << 1)
#define IMU_PRECISION_LEVEL_REJECT_CLOSURE          (UINT32_C(1) << 2)
#define IMU_PRECISION_LEVEL_REJECT_PAIR_AXIS        (UINT32_C(1) << 3)
#define IMU_PRECISION_LEVEL_REJECT_PAIR_SLOPE       (UINT32_C(1) << 4)
#define IMU_PRECISION_LEVEL_REJECT_SURFACE_TILT     (UINT32_C(1) << 5)
#define IMU_PRECISION_LEVEL_REJECT_GENERATION       (UINT32_C(1) << 6)
#define IMU_PRECISION_LEVEL_REJECT_SOURCE           (UINT32_C(1) << 7)
#define IMU_PRECISION_LEVEL_REJECT_TIMEOUT          (UINT32_C(1) << 8)
#define IMU_PRECISION_LEVEL_REJECT_SOLVER           (UINT32_C(1) << 9)
#define IMU_PRECISION_LEVEL_SOLVER_EQUAL_WEIGHTED   (UINT32_C(1) << 0)
#define IMU_PRECISION_LEVEL_SOLVER_YAW_PRESERVED    (UINT32_C(1) << 1)
#define IMU_PRECISION_LEVEL_SOLVER_REVERSAL          (UINT32_C(1) << 2)

typedef struct {
    imu_vec3f_t specific_force_board_m_s2;
    imu_quatf_t q_world_from_board;
    const imu_mount_alignment_stationary_evidence_t *stationary_evidence;
    uint32_t dt_us;
    uint32_t calibration_generation;
    uint32_t reset_generation;
    uint32_t estimator_generation;
    bool source_valid;
    bool attitude_valid;
} imu_precision_level_update_t;

typedef struct {
    imu_mount_alignment_capture_t pose_capture;
    imu_mount_alignment_capture_config_t pose_capture_config;
    imu_mount_alignment_t active_alignment;
    imu_precision_level_observations_t observations;
    imu_precision_level_solution_t solution;
    imu_quatf_t yaw_reference_q_world_from_board;
    imu_vec3f_t yaw_axis_reference_board;
    float relative_yaw_rad[IMU_PRECISION_LEVEL_POSE_COUNT];
    float last_principal_yaw_rad;
    float unwrapped_yaw_rad;
    float max_yaw_error_rad;
    uint32_t session_id;
    uint32_t calibration_generation;
    uint32_t reset_generation;
    uint32_t estimator_generation;
    uint32_t accepted_sample_count;
    uint32_t rejected_sample_count;
    uint32_t completed_pose_restart_count;
    uint32_t restart_count;
    uint32_t rejection_flags;
    uint32_t solver_flags;
    uint8_t expected_pose;
    uint8_t captured_mask;
    int8_t yaw_direction;
    imu_precision_level_state_t state;
    imu_precision_level_service_result_t last_result;
    bool yaw_initialized;
    bool initialized;
} imu_precision_level_service_t;

bool imu_precision_level_service_init(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_capture_config_t *base_capture_config,
    uint32_t source_rate_hz);
imu_precision_level_service_result_t imu_precision_level_service_begin(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_t *active_alignment,
    uint32_t calibration_generation,
    uint32_t reset_generation,
    uint32_t estimator_generation);
imu_precision_level_service_result_t
imu_precision_level_service_capture_next(
    imu_precision_level_service_t *service,
    const imu_mount_alignment_stationary_evidence_t *stationary_evidence);
imu_precision_level_service_result_t imu_precision_level_service_update(
    imu_precision_level_service_t *service,
    const imu_precision_level_update_t *update);
imu_precision_level_service_result_t imu_precision_level_service_cancel(
    imu_precision_level_service_t *service);
imu_precision_level_service_result_t
imu_precision_level_service_abort_generation_change(
    imu_precision_level_service_t *service);
bool imu_precision_level_service_has_candidate(
    const imu_precision_level_service_t *service);
bool imu_precision_level_service_get_candidate(
    const imu_precision_level_service_t *service,
    imu_mount_alignment_t *candidate);

#ifdef __cplusplus
}
#endif

#endif
