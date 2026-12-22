/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_precision_level.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

#include "imu_core_frame.h"
#include "test_cases.h"
#include "test_support.h"

#define DEG_TO_RAD (0.01745329251994329577f)

static imu_quatf_t yaw_quaternion(float yaw)
{
    const float half = 0.5f * yaw;
    return (imu_quatf_t){cosf(half), 0.0f, 0.0f, sinf(half)};
}

static imu_vec3f_t synthesize_pose(
    const imu_mount_alignment_t *mount,
    imu_vec3f_t table_up_robot_at_zero,
    float yaw)
{
    const imu_quatf_t inverse_yaw = yaw_quaternion(-yaw);
    const imu_quatf_t board_from_robot =
        imu_quatf_conjugate(mount->q_robot_from_board);
    imu_vec3f_t up_robot;
    imu_vec3f_t up_board;

    TEST_CHECK(imu_quatf_rotate(
        &inverse_yaw, &table_up_robot_at_zero, &up_robot));
    TEST_CHECK(imu_quatf_rotate(
        &board_from_robot, &up_robot, &up_board));
    return imu_vec3f_scale(
        up_board, IMU_CORE_STANDARD_GRAVITY_M_S2);
}

static float quaternion_error_rad(imu_quatf_t first, imu_quatf_t second)
{
    imu_quatf_t relative = imu_quatf_multiply(
        imu_quatf_conjugate(first), second);
    const float vector_norm = sqrtf(
        relative.x * relative.x +
        relative.y * relative.y +
        relative.z * relative.z);

    /*
     * acos(dot) is ill-conditioned near identical quaternions and cannot
     * reliably resolve the 0.01 degree oracle in binary32.  The relative
     * quaternion atan2 form remains well-conditioned at zero and is invariant
     * to the q/-q representation.
     */
    return 2.0f * atan2f(vector_norm, fabsf(relative.w));
}

static imu_vec3f_t table_up_from_rpy(float roll, float pitch)
{
    return (imu_vec3f_t){
        -sinf(pitch),
        sinf(roll) * cosf(pitch),
        cosf(roll) * cosf(pitch),
    };
}

static void check_recovery_grid(void)
{
    const float relative_yaws[IMU_PRECISION_LEVEL_POSE_COUNT] = {
        0.0f, 90.0f * DEG_TO_RAD, 180.0f * DEG_TO_RAD,
        270.0f * DEG_TO_RAD, 360.0f * DEG_TO_RAD,
    };

    for (int mount_case = 0; mount_case < 7; ++mount_case) {
        const float roll = (-12.0f + 4.0f * (float)mount_case) *
                           DEG_TO_RAD;
        const float pitch = (9.0f - 3.0f * (float)mount_case) *
                            DEG_TO_RAD;
        const float yaw = (-150.0f + 47.0f * (float)mount_case) *
                          DEG_TO_RAD;
        imu_mount_alignment_t truth;
        imu_mount_alignment_t active_yaw;

        TEST_CHECK(imu_mount_alignment_from_rpy(
            roll, pitch, yaw, &truth) == IMU_MOUNT_ALIGNMENT_OK);
        TEST_CHECK(imu_mount_alignment_from_rpy(
            0.0f, 0.0f, yaw, &active_yaw) ==
            IMU_MOUNT_ALIGNMENT_OK);

        for (int slope_case = 0; slope_case <= 5; ++slope_case) {
            const float slope = (float)slope_case * DEG_TO_RAD;
            const float slope_heading =
                (31.0f + 53.0f * (float)mount_case) * DEG_TO_RAD;
            const float table_roll =
                slope * sinf(slope_heading);
            const float table_pitch =
                slope * cosf(slope_heading);
            const imu_vec3f_t table_up =
                table_up_from_rpy(table_roll, table_pitch);

            for (int global_case = 0; global_case < 4; ++global_case) {
                const float global_yaw =
                    (float)global_case * 37.0f * DEG_TO_RAD;
                imu_precision_level_observations_t observations;
                imu_precision_level_solution_t solution;

                for (uint8_t pose = 0u;
                     pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
                    observations
                        .pose_mean_specific_force_board_m_s2[pose] =
                        synthesize_pose(
                            &truth, table_up,
                            global_yaw + relative_yaws[pose]);
                }
                TEST_CHECK(imu_precision_level_solve(
                    &active_yaw, &observations, &solution) ==
                    IMU_PRECISION_LEVEL_OK);
                TEST_NEAR(
                    quaternion_error_rad(
                        solution.candidate.q_robot_from_board,
                        truth.q_robot_from_board),
                    0.0f, 0.01f * DEG_TO_RAD);
            }
        }
    }
}

static void check_solver_failure_gates(void)
{
    static const float yaws[IMU_PRECISION_LEVEL_POSE_COUNT] = {
        0.0f, 90.0f * DEG_TO_RAD, 180.0f * DEG_TO_RAD,
        270.0f * DEG_TO_RAD, 360.0f * DEG_TO_RAD,
    };
    imu_mount_alignment_t truth;
    imu_mount_alignment_t active_yaw;
    imu_precision_level_observations_t observations;
    imu_precision_level_solution_t solution;
    imu_vec3f_t table_up =
        table_up_from_rpy(0.0f, 2.0f * DEG_TO_RAD);

    TEST_CHECK(imu_mount_alignment_from_rpy(
        4.0f * DEG_TO_RAD, -3.0f * DEG_TO_RAD,
        17.0f * DEG_TO_RAD, &truth) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_from_rpy(
        0.0f, 0.0f, 17.0f * DEG_TO_RAD,
        &active_yaw) == IMU_MOUNT_ALIGNMENT_OK);

    for (uint8_t pose = 0u;
         pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
        observations.pose_mean_specific_force_board_m_s2[pose] =
            synthesize_pose(&truth, table_up, yaws[pose]);
    }
    observations.pose_mean_specific_force_board_m_s2[2].x += 0.10f;
    TEST_CHECK(imu_precision_level_solve(
        &active_yaw, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_PAIR_AXIS);
    TEST_CHECK(solution.pair_axis_error_rad >
               IMU_PRECISION_LEVEL_PAIR_AXIS_MAX_RAD);

    table_up = table_up_from_rpy(0.0f, 2.0f * DEG_TO_RAD);
    for (uint8_t pose = 0u;
         pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
        const imu_vec3f_t pose_table_up =
            (pose == 1u || pose == 3u) ?
                table_up_from_rpy(
                    0.0f, 4.0f * DEG_TO_RAD) :
                table_up;
        observations.pose_mean_specific_force_board_m_s2[pose] =
            synthesize_pose(&truth, pose_table_up, yaws[pose]);
    }
    TEST_CHECK(imu_precision_level_solve(
        &active_yaw, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_PAIR_SLOPE);
    TEST_CHECK(solution.pair_slope_error_rad >
               IMU_PRECISION_LEVEL_PAIR_SLOPE_MAX_RAD);

    table_up = table_up_from_rpy(0.0f, 5.5f * DEG_TO_RAD);
    for (uint8_t pose = 0u;
         pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
        observations.pose_mean_specific_force_board_m_s2[pose] =
            synthesize_pose(&truth, table_up, yaws[pose]);
    }
    TEST_CHECK(imu_precision_level_solve(
        &active_yaw, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_SURFACE_TILT);
    TEST_CHECK(solution.surface_tilt_rad >
               IMU_PRECISION_LEVEL_SURFACE_TILT_MAX_RAD);

    TEST_CHECK(imu_mount_alignment_from_rpy(
        61.0f * DEG_TO_RAD, 0.0f, 0.0f,
        &truth) == IMU_MOUNT_ALIGNMENT_OK);
    imu_mount_alignment_init_identity(&active_yaw);
    table_up = table_up_from_rpy(0.0f, 0.0f);
    for (uint8_t pose = 0u;
         pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
        observations.pose_mean_specific_force_board_m_s2[pose] =
            synthesize_pose(&truth, table_up, yaws[pose]);
    }
    TEST_CHECK(imu_precision_level_solve(
        &active_yaw, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_MOUNT_SOLVER);
    TEST_CHECK(solution.mount_result ==
               IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT);
}

static void check_public_api_rejection_paths(void)
{
    imu_mount_alignment_t identity;
    imu_precision_level_observations_t observations;
    imu_precision_level_solution_t solution;
    imu_quatf_t q_identity = imu_quatf_identity();
    imu_quatf_t q_invalid = {0.0f, 0.0f, 0.0f, 0.0f};
    imu_quatf_t q_current;
    imu_vec3f_t axis = {0.0f, 0.0f, 1.0f};
    float angle;

    imu_mount_alignment_init_identity(&identity);
    for (uint8_t pose = 0u;
         pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
        observations.pose_mean_specific_force_board_m_s2[pose] =
            (imu_vec3f_t){0.0f, 0.0f,
                          IMU_CORE_STANDARD_GRAVITY_M_S2};
    }

    TEST_CHECK(imu_precision_level_solve(
        NULL, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_precision_level_solve(
        &identity, NULL, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, NULL) ==
        IMU_PRECISION_LEVEL_ERROR_NULL_ARGUMENT);

    observations.pose_mean_specific_force_board_m_s2[0] =
        (imu_vec3f_t){0.0f, 0.0f, 0.0f};
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);
    observations.pose_mean_specific_force_board_m_s2[0] =
        (imu_vec3f_t){0.0f, 0.0f,
                      2.0f * IMU_CORE_STANDARD_GRAVITY_M_S2};
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);
    observations.pose_mean_specific_force_board_m_s2[0] =
        (imu_vec3f_t){FLT_MAX, FLT_MAX, FLT_MAX};
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);

    observations.pose_mean_specific_force_board_m_s2[0] =
        (imu_vec3f_t){0.0f, 0.0f,
                      IMU_CORE_STANDARD_GRAVITY_M_S2};
    observations.pose_mean_specific_force_board_m_s2[2].z =
        -IMU_CORE_STANDARD_GRAVITY_M_S2;
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);
    observations.pose_mean_specific_force_board_m_s2[2].z =
        IMU_CORE_STANDARD_GRAVITY_M_S2;
    observations.pose_mean_specific_force_board_m_s2[3].z =
        -IMU_CORE_STANDARD_GRAVITY_M_S2;
    TEST_CHECK(imu_precision_level_solve(
        &identity, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);

    TEST_CHECK(!imu_precision_level_relative_twist(
        NULL, &q_identity, &axis, &angle));
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, NULL, &axis, &angle));
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_identity, NULL, &angle));
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_identity, &axis, NULL));
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_invalid, &q_identity, &axis, &angle));
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_invalid, &axis, &angle));
    axis.x = NAN;
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_identity, &axis, &angle));
    axis = (imu_vec3f_t){0.0f, 0.0f, 0.0f};
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_identity, &axis, &angle));
    axis = (imu_vec3f_t){FLT_MAX, FLT_MAX, FLT_MAX};
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_identity, &axis, &angle));

    axis = (imu_vec3f_t){0.0f, 0.0f, 1.0f};
    q_current = (imu_quatf_t){0.0f, 1.0f, 0.0f, 0.0f};
    TEST_CHECK(!imu_precision_level_relative_twist(
        &q_identity, &q_current, &axis, &angle));
    q_current = yaw_quaternion(270.0f * DEG_TO_RAD);
    TEST_CHECK(imu_precision_level_relative_twist(
        &q_identity, &q_current, &axis, &angle));
    TEST_NEAR(angle, -90.0f * DEG_TO_RAD, 0.00001f);
}

void test_precision_level(void)
{
    imu_mount_alignment_t mount;
    imu_precision_level_observations_t observations;
    imu_precision_level_solution_t solution;
    imu_vec3f_t table_up = {
        -sinf(2.0f * DEG_TO_RAD),
        sinf(-1.0f * DEG_TO_RAD) * cosf(2.0f * DEG_TO_RAD),
        cosf(-1.0f * DEG_TO_RAD) * cosf(2.0f * DEG_TO_RAD),
    };
    const float yaws[IMU_PRECISION_LEVEL_POSE_COUNT] = {
        0.0f, 90.0f * DEG_TO_RAD, 180.0f * DEG_TO_RAD,
        270.0f * DEG_TO_RAD, 360.0f * DEG_TO_RAD,
    };
    imu_quatf_t q_reference;
    imu_quatf_t q_current;
    imu_vec3f_t axis = {0.0f, 0.0f, 1.0f};
    float twist;

    TEST_CHECK(imu_mount_alignment_from_rpy(
        4.0f * DEG_TO_RAD, -3.0f * DEG_TO_RAD,
        17.0f * DEG_TO_RAD, &mount) == IMU_MOUNT_ALIGNMENT_OK);
    for (uint8_t i = 0u; i < IMU_PRECISION_LEVEL_POSE_COUNT; ++i) {
        observations.pose_mean_specific_force_board_m_s2[i] =
            synthesize_pose(&mount, table_up, yaws[i]);
    }
    TEST_CHECK(imu_precision_level_solve(
        &mount, &observations, &solution) == IMU_PRECISION_LEVEL_OK);
    TEST_NEAR(quaternion_error_rad(
                  solution.candidate.q_robot_from_board,
                  mount.q_robot_from_board),
              0.0, 0.000174533);
    TEST_NEAR(solution.surface_tilt_rad,
              sqrtf(5.0f) * DEG_TO_RAD, 0.00002);
    TEST_NEAR(solution.closure_error_rad, 0.0, 0.00001);
    TEST_NEAR(solution.pair_axis_error_rad, 0.0, 0.0006);
    TEST_NEAR(solution.pair_slope_error_rad, 0.0, 0.00001);

    q_reference = imu_quatf_identity();
    q_current = yaw_quaternion(90.0f * DEG_TO_RAD);
    TEST_CHECK(imu_precision_level_relative_twist(
        &q_reference, &q_current, &axis, &twist));
    TEST_NEAR(twist, 90.0f * DEG_TO_RAD, 0.00001);
    q_current.w = -q_current.w;
    q_current.z = -q_current.z;
    TEST_CHECK(imu_precision_level_relative_twist(
        &q_reference, &q_current, &axis, &twist));
    TEST_NEAR(twist, 90.0f * DEG_TO_RAD, 0.00001);

    observations.pose_mean_specific_force_board_m_s2[4].x += 0.05f;
    TEST_CHECK(imu_precision_level_solve(
        &mount, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_CLOSURE);

    check_recovery_grid();
    check_solver_failure_gates();
    check_public_api_rejection_paths();

    for (uint8_t i = 0u; i < IMU_PRECISION_LEVEL_POSE_COUNT; ++i) {
        observations.pose_mean_specific_force_board_m_s2[i] =
            synthesize_pose(&mount, table_up, yaws[i]);
        observations.pose_mean_specific_force_board_m_s2[i].x +=
            (float)((int)i - 2) * 0.00035f;
        observations.pose_mean_specific_force_board_m_s2[i].y +=
            (float)(2 - (int)i) * 0.00020f;
    }
    TEST_CHECK(imu_precision_level_solve(
        &mount, &observations, &solution) == IMU_PRECISION_LEVEL_OK);
    TEST_NEAR(quaternion_error_rad(
                  solution.candidate.q_robot_from_board,
                  mount.q_robot_from_board),
              0.0f, 0.05f * DEG_TO_RAD);

    observations.pose_mean_specific_force_board_m_s2[2].x += 0.08f;
    TEST_CHECK(imu_precision_level_solve(
        &mount, &observations, &solution) != IMU_PRECISION_LEVEL_OK);

    observations.pose_mean_specific_force_board_m_s2[0].x = NAN;
    TEST_CHECK(imu_precision_level_solve(
        &mount, &observations, &solution) ==
        IMU_PRECISION_LEVEL_ERROR_VECTOR_NORM);
}
