/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Allocation-free multi-yaw reversal solver for installed IMU level alignment.
 */

#ifndef IMU_CORE_PRECISION_LEVEL_H
#define IMU_CORE_PRECISION_LEVEL_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_mount_alignment.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_PRECISION_LEVEL_POSE_COUNT 5u
#define IMU_PRECISION_LEVEL_CLOSURE_MAX_RAD (0.00261799387799149437f)
#define IMU_PRECISION_LEVEL_PAIR_AXIS_MAX_RAD (0.00261799387799149437f)
#define IMU_PRECISION_LEVEL_PAIR_SLOPE_MAX_RAD (0.00349065850398865915f)
#define IMU_PRECISION_LEVEL_SURFACE_TILT_MAX_RAD (0.0872664625997164788f)
#define IMU_PRECISION_LEVEL_YAW_TOLERANCE_RAD (0.1745329251994329577f)

typedef enum {
    IMU_PRECISION_LEVEL_OK = 0,
    IMU_PRECISION_LEVEL_ERROR_NULL_ARGUMENT,
    IMU_PRECISION_LEVEL_ERROR_NONFINITE,
    IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM,
    IMU_PRECISION_LEVEL_ERROR_CLOSURE,
    IMU_PRECISION_LEVEL_ERROR_PAIR_AXIS,
    IMU_PRECISION_LEVEL_ERROR_PAIR_SLOPE,
    IMU_PRECISION_LEVEL_ERROR_SURFACE_TILT,
    IMU_PRECISION_LEVEL_ERROR_MOUNT_SOLVER
} imu_precision_level_result_t;

typedef struct {
    imu_vec3f_t pose_mean_specific_force_board_m_s2[
        IMU_PRECISION_LEVEL_POSE_COUNT];
} imu_precision_level_observations_t;

typedef struct {
    imu_mount_alignment_t candidate;
    imu_vec3f_t estimated_robot_up_board;
    float table_roll_rad;
    float table_pitch_rad;
    float closure_error_rad;
    float pair_axis_error_rad;
    float pair_slope_error_rad;
    float surface_tilt_rad;
    float candidate_tilt_rad;
    imu_mount_alignment_result_t mount_result;
} imu_precision_level_solution_t;

/*
 * Solve the five-pose sequence 0, 90, 180, 270, 0 degrees. Each observation
 * is normalized independently before equal-weight reversal; sample count or
 * dynamic weighting can therefore never hide a poor pose.
 *
 * Yaw is intentionally absent from this solve. The supplied active alignment
 * is passed to imu_mount_alignment_level_candidate(), which preserves its yaw
 * exactly.
 */
imu_precision_level_result_t imu_precision_level_solve(
    const imu_mount_alignment_t *active_alignment,
    const imu_precision_level_observations_t *observations,
    imu_precision_level_solution_t *solution);

/*
 * Signed swing-twist angle of current relative to reference about an axis
 * expressed in the reference board frame. The returned principal angle is in
 * [-pi, pi]. Callers unwrap successive samples to retain continuity.
 */
bool imu_precision_level_relative_twist(
    const imu_quatf_t *q_world_from_board_reference,
    const imu_quatf_t *q_world_from_board_current,
    const imu_vec3f_t *axis_reference_board,
    float *angle_rad);

#ifdef __cplusplus
}
#endif

#endif
