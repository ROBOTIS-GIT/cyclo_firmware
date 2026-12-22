/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_precision_level.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "imu_core_frame.h"
#include "imu_math_route.h"

#define IMU_PRECISION_LEVEL_PI (3.14159265358979323846f)

static float clamp_unit(float value)
{
    if (value > 1.0f) {
        return 1.0f;
    }
    if (value < -1.0f) {
        return -1.0f;
    }
    return value;
}

static bool normalize_vector(imu_vec3f_t input, imu_vec3f_t *output)
{
    float norm;

    if (output == NULL || !imu_vec3f_is_finite(input)) {
        return false;
    }
    norm = imu_vec3f_norm(input);
    if (!isfinite(norm) ||
        norm < IMU_MOUNT_ALIGNMENT_MIN_LEVEL_FORCE_M_S2 ||
        norm > IMU_MOUNT_ALIGNMENT_MAX_LEVEL_FORCE_M_S2) {
        return false;
    }
    *output = imu_vec3f_scale(input, 1.0f / norm);
    return imu_vec3f_is_finite(*output);
}

static bool normalize_direction(imu_vec3f_t input, imu_vec3f_t *output)
{
    float norm;

    if (output == NULL || !imu_vec3f_is_finite(input)) {
        return false;
    }
    norm = imu_vec3f_norm(input);
    if (!isfinite(norm) || norm <= 0.5f) {
        return false;
    }
    *output = imu_vec3f_scale(input, 1.0f / norm);
    return imu_vec3f_is_finite(*output);
}

static bool angle_between(imu_vec3f_t first,
                          imu_vec3f_t second,
                          float *angle)
{
    const float dot = imu_vec3f_dot(first, second);

    return angle != NULL &&
           isfinite(dot) &&
           imu_math_acos_unit(clamp_unit(dot), angle);
}

static bool pair_slope(imu_vec3f_t first,
                       imu_vec3f_t second,
                       float *slope)
{
    const float half_pair_norm =
        0.5f * imu_vec3f_norm(imu_vec3f_add(first, second));

    return slope != NULL &&
           isfinite(half_pair_norm) &&
           imu_math_acos_unit(clamp_unit(half_pair_norm), slope);
}

static bool table_rpy(const imu_mount_alignment_t *candidate,
                      imu_vec3f_t pose_zero_up_board,
                      float *roll,
                      float *pitch)
{
    imu_vec3f_t up_robot;
    float horizontal_norm;

    if (roll == NULL || pitch == NULL ||
        !imu_mount_alignment_rotate_board_to_robot(
            candidate, &pose_zero_up_board, &up_robot)) {
        return false;
    }
    horizontal_norm =
        sqrtf(up_robot.y * up_robot.y + up_robot.z * up_robot.z);
    return isfinite(horizontal_norm) &&
           imu_math_atan2_finite(up_robot.y, up_robot.z, roll) &&
           imu_math_atan2_finite(-up_robot.x, horizontal_norm, pitch);
}

imu_precision_level_result_t imu_precision_level_solve(
    const imu_mount_alignment_t *active_alignment,
    const imu_precision_level_observations_t *observations,
    imu_precision_level_solution_t *solution)
{
    imu_precision_level_solution_t candidate_solution;
    imu_vec3f_t unit[IMU_PRECISION_LEVEL_POSE_COUNT];
    imu_vec3f_t zero_average;
    imu_vec3f_t pair_axis_a;
    imu_vec3f_t pair_axis_b;
    imu_vec3f_t combined_axis;
    imu_vec3f_t level_force;
    float pair_slope_a;
    float pair_slope_b;

    if (active_alignment == NULL || observations == NULL ||
        solution == NULL) {
        return IMU_PRECISION_LEVEL_ERROR_NULL_ARGUMENT;
    }
    memset(&candidate_solution, 0, sizeof(candidate_solution));
    candidate_solution.mount_result = IMU_MOUNT_ALIGNMENT_OK;
    *solution = candidate_solution;

    for (uint8_t i = 0u; i < IMU_PRECISION_LEVEL_POSE_COUNT; ++i) {
        if (!normalize_vector(
                observations->pose_mean_specific_force_board_m_s2[i],
                &unit[i])) {
            return IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM;
        }
    }

    if (!angle_between(unit[0], unit[4],
                       &candidate_solution.closure_error_rad)) {
        return IMU_PRECISION_LEVEL_ERROR_NONFINITE;
    }
    *solution = candidate_solution;
    if (candidate_solution.closure_error_rad >
        IMU_PRECISION_LEVEL_CLOSURE_MAX_RAD) {
        return IMU_PRECISION_LEVEL_ERROR_CLOSURE;
    }

    if (!normalize_direction(imu_vec3f_add(unit[0], unit[4]),
                             &zero_average) ||
        !normalize_direction(imu_vec3f_add(zero_average, unit[2]),
                             &pair_axis_a) ||
        !normalize_direction(imu_vec3f_add(unit[1], unit[3]),
                             &pair_axis_b)) {
        return IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM;
    }

    if (!angle_between(pair_axis_a, pair_axis_b,
                       &candidate_solution.pair_axis_error_rad)) {
        return IMU_PRECISION_LEVEL_ERROR_NONFINITE;
    }
    *solution = candidate_solution;
    if (candidate_solution.pair_axis_error_rad >
        IMU_PRECISION_LEVEL_PAIR_AXIS_MAX_RAD) {
        return IMU_PRECISION_LEVEL_ERROR_PAIR_AXIS;
    }

    if (!pair_slope(zero_average, unit[2], &pair_slope_a) ||
        !pair_slope(unit[1], unit[3], &pair_slope_b)) {
        return IMU_PRECISION_LEVEL_ERROR_NONFINITE;
    }
    candidate_solution.pair_slope_error_rad =
        fabsf(pair_slope_a - pair_slope_b);
    candidate_solution.surface_tilt_rad =
        0.5f * (pair_slope_a + pair_slope_b);
    *solution = candidate_solution;
    if (!isfinite(candidate_solution.pair_slope_error_rad) ||
        candidate_solution.pair_slope_error_rad >
            IMU_PRECISION_LEVEL_PAIR_SLOPE_MAX_RAD) {
        return IMU_PRECISION_LEVEL_ERROR_PAIR_SLOPE;
    }
    if (!isfinite(candidate_solution.surface_tilt_rad) ||
        candidate_solution.surface_tilt_rad >
            IMU_PRECISION_LEVEL_SURFACE_TILT_MAX_RAD) {
        return IMU_PRECISION_LEVEL_ERROR_SURFACE_TILT;
    }

    if (!normalize_direction(
            imu_vec3f_add(pair_axis_a, pair_axis_b),
            &combined_axis)) {
        return IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM;
    }
    level_force = imu_vec3f_scale(
        combined_axis, IMU_CORE_STANDARD_GRAVITY_M_S2);
    candidate_solution.mount_result =
        imu_mount_alignment_level_candidate(
            active_alignment, &level_force,
            &candidate_solution.candidate);
    candidate_solution.estimated_robot_up_board = combined_axis;
    *solution = candidate_solution;
    if (candidate_solution.mount_result != IMU_MOUNT_ALIGNMENT_OK) {
        return IMU_PRECISION_LEVEL_ERROR_MOUNT_SOLVER;
    }
    if (!table_rpy(&candidate_solution.candidate, zero_average,
                   &candidate_solution.table_roll_rad,
                   &candidate_solution.table_pitch_rad) ||
        !angle_between(
            combined_axis, (imu_vec3f_t){0.0f, 0.0f, 1.0f},
            &candidate_solution.candidate_tilt_rad)) {
        *solution = candidate_solution;
        return IMU_PRECISION_LEVEL_ERROR_NONFINITE;
    }

    *solution = candidate_solution;
    return IMU_PRECISION_LEVEL_OK;
}

bool imu_precision_level_relative_twist(
    const imu_quatf_t *q_world_from_board_reference,
    const imu_quatf_t *q_world_from_board_current,
    const imu_vec3f_t *axis_reference_board,
    float *angle_rad)
{
    imu_quatf_t reference;
    imu_quatf_t current;
    imu_quatf_t relative;
    imu_vec3f_t axis;
    float axis_norm;
    float projection;
    float twist_norm;
    float angle;

    if (q_world_from_board_reference == NULL ||
        q_world_from_board_current == NULL ||
        axis_reference_board == NULL || angle_rad == NULL ||
        !imu_quatf_normalize(q_world_from_board_reference, &reference) ||
        !imu_quatf_normalize(q_world_from_board_current, &current) ||
        !imu_vec3f_is_finite(*axis_reference_board)) {
        return false;
    }
    axis_norm = imu_vec3f_norm(*axis_reference_board);
    if (!isfinite(axis_norm) || axis_norm <= 0.0f) {
        return false;
    }
    axis = imu_vec3f_scale(*axis_reference_board, 1.0f / axis_norm);

    relative = imu_quatf_multiply(
        imu_quatf_conjugate(reference), current);
    if (!imu_quatf_normalize(&relative, &relative)) {
        return false;
    }
    projection = relative.x * axis.x +
                 relative.y * axis.y +
                 relative.z * axis.z;
    twist_norm = sqrtf(relative.w * relative.w +
                       projection * projection);
    if (!isfinite(twist_norm) || twist_norm <= 0.0f) {
        return false;
    }
    if (!imu_math_atan2_finite(
            projection / twist_norm,
            relative.w / twist_norm,
            &angle)) {
        return false;
    }
    angle *= 2.0f;
    while (angle > IMU_PRECISION_LEVEL_PI) {
        angle -= 2.0f * IMU_PRECISION_LEVEL_PI;
    }
    while (angle <= -IMU_PRECISION_LEVEL_PI) {
        angle += 2.0f * IMU_PRECISION_LEVEL_PI;
    }
    *angle_rad = angle;
    return true;
}
