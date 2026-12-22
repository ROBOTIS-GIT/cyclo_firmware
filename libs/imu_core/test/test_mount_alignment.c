/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_mount_alignment.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "imu_core_frame.h"
#include "imu_core_preintegration.h"
#include "test_cases.h"
#include "test_support.h"

#define TEST_PI (3.14159265358979323846f)
#define TEST_DEG_TO_RAD (TEST_PI / 180.0f)

static float quat_dot(imu_quatf_t a, imu_quatf_t b)
{
    return (a.w * b.w) + (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

static int32_t radians_to_cdeg(float radians)
{
    const double scaled =
        (double)radians * (18000.0 / 3.14159265358979323846);

    return (int32_t)(scaled >= 0.0 ?
                     floor(scaled + 0.5) :
                     ceil(scaled - 0.5));
}

static void test_identity_and_validation(void)
{
    const imu_quatf_t scaled_valid = {1.005f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t too_large = {1.02f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t zero = {0.0f, 0.0f, 0.0f, 0.0f};
    const imu_quatf_t negative_identity = {-1.0f, 0.0f, 0.0f, 0.0f};
    imu_mount_alignment_t alignment;
    imu_mount_alignment_t before;
    imu_vec3f_t input = {1.0f, -2.0f, 3.0f};
    imu_vec3f_t output;
    imu_quatf_t invalid;

    imu_mount_alignment_init_identity(&alignment);
    TEST_CHECK(imu_mount_alignment_is_valid(&alignment));
    TEST_NEAR(alignment.q_robot_from_board.w, 1.0f, 0.0f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&alignment,
                                                         &input,
                                                         &output));
    TEST_VEC_NEAR(output, input, 1.0e-6f);

    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment,
                                                  &scaled_valid) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(alignment.q_robot_from_board.w, 1.0f, 1.0e-6f);
    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment,
                                                  &negative_identity) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(alignment.q_robot_from_board.w, 1.0f, 1.0e-6f);

    before = alignment;
    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment, &too_large) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    TEST_NEAR(alignment.q_robot_from_board.w,
              before.q_robot_from_board.w,
              0.0f);
    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment, &zero) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    invalid = zero;
    invalid.x = NAN;
    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment, &invalid) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE);
    TEST_CHECK(imu_mount_alignment_set_quaternion(NULL, &scaled_valid) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_set_quaternion(&alignment, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);

    imu_mount_alignment_init_identity(NULL);
    TEST_CHECK(!imu_mount_alignment_is_valid(NULL));
    alignment.q_robot_from_board = zero;
    TEST_CHECK(!imu_mount_alignment_is_valid(&alignment));
    TEST_CHECK(!imu_mount_alignment_rotate_board_to_robot(&alignment,
                                                          &input,
                                                          &output));
    TEST_CHECK(!imu_mount_alignment_rotate_board_to_robot(NULL,
                                                          &input,
                                                          &output));
}

static void test_manual_rpy(void)
{
    imu_mount_alignment_t alignment;
    imu_mount_alignment_t before;
    imu_quatf_t q_roll;
    imu_quatf_t q_pitch;
    imu_quatf_t q_yaw;
    imu_quatf_t expected;
    imu_vec3f_t input;
    imu_vec3f_t output;
    float roll;
    float pitch;
    float yaw;

    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f,
                                            0.0f,
                                            0.5f * TEST_PI,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_OK);
    input = imu_vec3f(1.0f, 0.0f, 0.0f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&alignment,
                                                         &input,
                                                         &output));
    TEST_VEC_NEAR(output, imu_vec3f(0.0f, 1.0f, 0.0f), 2.0e-6f);

    TEST_CHECK(imu_mount_alignment_from_rpy(0.5f * TEST_PI,
                                            0.0f,
                                            0.0f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_OK);
    input = imu_vec3f(0.0f, 1.0f, 0.0f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&alignment,
                                                         &input,
                                                         &output));
    TEST_VEC_NEAR(output, imu_vec3f(0.0f, 0.0f, 1.0f), 2.0e-6f);

    TEST_CHECK(imu_quatf_from_rotation_vector(
        imu_vec3f(0.3f, 0.0f, 0.0f), &q_roll));
    TEST_CHECK(imu_quatf_from_rotation_vector(
        imu_vec3f(0.0f, -0.4f, 0.0f), &q_pitch));
    TEST_CHECK(imu_quatf_from_rotation_vector(
        imu_vec3f(0.0f, 0.0f, 0.7f), &q_yaw));
    expected = imu_quatf_multiply(q_yaw,
                                  imu_quatf_multiply(q_pitch, q_roll));
    TEST_CHECK(imu_mount_alignment_from_rpy(0.3f,
                                            -0.4f,
                                            0.7f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(fabsf(quat_dot(expected, alignment.q_robot_from_board)),
              1.0f,
              2.0e-6f);
    TEST_CHECK(imu_mount_alignment_to_rpy(&alignment,
                                          &roll,
                                          &pitch,
                                          &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(roll, 0.3f, 2.0e-6f);
    TEST_NEAR(pitch, -0.4f, 2.0e-6f);
    TEST_NEAR(yaw, 0.7f, 2.0e-6f);

    before = alignment;
    TEST_CHECK(imu_mount_alignment_from_rpy(NAN, 0.0f, 0.0f, &alignment) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE);
    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f,
                                            INFINITY,
                                            0.0f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE);
    TEST_CHECK(imu_mount_alignment_from_rpy(TEST_PI + 0.01f,
                                            0.0f,
                                            0.0f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE);
    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f,
                                            -0.5f * TEST_PI - 0.01f,
                                            0.0f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE);
    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f,
                                            0.0f,
                                            TEST_PI + 0.01f,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE);
    TEST_NEAR(fabsf(quat_dot(before.q_robot_from_board,
                             alignment.q_robot_from_board)),
              1.0f,
              1.0e-6f);
    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f, 0.0f, 0.0f, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_to_rpy(NULL, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_to_rpy(&alignment, NULL, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_to_rpy(&alignment, &roll, NULL, &yaw) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_to_rpy(&alignment, &roll, &pitch, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    alignment.q_robot_from_board =
        (imu_quatf_t){0.0f, 0.0f, 0.0f, 0.0f};
    TEST_CHECK(imu_mount_alignment_to_rpy(&alignment,
                                          &roll,
                                          &pitch,
                                          &yaw) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
}

static void test_manual_rpy_gimbal_readback_is_canonical(void)
{
    imu_mount_alignment_t alignment;
    imu_mount_alignment_t decoded;
    imu_mount_alignment_t reconstructed;
    imu_mount_alignment_q30_t encoded;
    float roll;
    float pitch;
    float yaw;

    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.7f,
                   0.5f * TEST_PI,
                   -0.4f,
                   &alignment) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &alignment, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(roll, 0.0f, 0.0f);
    TEST_NEAR(pitch, 0.5f * TEST_PI, 2.0e-6f);
    TEST_NEAR(yaw, -1.1f, 2.0e-6f);

    TEST_CHECK(imu_mount_alignment_encode_q30(&alignment, &encoded) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_decode_q30(&encoded, &decoded) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &decoded, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(roll, 0.0f, 0.0f);
    TEST_NEAR(pitch, 0.5f * TEST_PI, 2.0e-6f);
    TEST_NEAR(yaw, -1.1f, 2.0e-6f);

    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.7f,
                   -0.5f * TEST_PI,
                   -0.4f,
                   &alignment) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &alignment, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(roll, 0.0f, 0.0f);
    TEST_NEAR(pitch, -0.5f * TEST_PI, 2.0e-6f);
    TEST_NEAR(yaw, 0.3f, 2.0e-6f);

    /*
     * Near-singular rotations are still observable. Readback must not use a
     * coarse sin(pitch) threshold that snaps them to exactly +/-90 degrees
     * and changes the physical rotation when the values are staged again.
     */
    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.7f,
                   89.95f * TEST_DEG_TO_RAD,
                   -0.4f,
                   &alignment) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &alignment, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_from_rpy(
                   roll, pitch, yaw, &reconstructed) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(fabsf(quat_dot(alignment.q_robot_from_board,
                             reconstructed.q_robot_from_board)),
              1.0f,
              2.0e-6f);
    TEST_NEAR(roll, 0.7f, 5.0e-4f);
    TEST_NEAR(pitch, 89.95f * TEST_DEG_TO_RAD, 2.0e-4f);
    TEST_NEAR(yaw, -0.4f, 5.0e-4f);

    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.7f,
                   -89.95f * TEST_DEG_TO_RAD,
                   -0.4f,
                   &alignment) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &alignment, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_from_rpy(
                   roll, pitch, yaw, &reconstructed) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(fabsf(quat_dot(alignment.q_robot_from_board,
                             reconstructed.q_robot_from_board)),
              1.0f,
              2.0e-6f);
    TEST_NEAR(roll, 0.7f, 5.0e-4f);
    TEST_NEAR(pitch, -89.95f * TEST_DEG_TO_RAD, 2.0e-4f);
    TEST_NEAR(yaw, -0.4f, 5.0e-4f);
}

static void test_q30_round_trip(void)
{
    const imu_mount_alignment_q30_t zero = {0, 0, 0, 0};
    const imu_mount_alignment_q30_t corrupt = {
        INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX};
    imu_mount_alignment_t source;
    imu_mount_alignment_t decoded;
    imu_mount_alignment_t before;
    imu_mount_alignment_q30_t encoded;

    TEST_CHECK(imu_mount_alignment_from_rpy(0.4f,
                                            -0.5f,
                                            1.2f,
                                            &source) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_encode_q30(&source, &encoded) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_decode_q30(&encoded, &decoded) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(fabsf(quat_dot(source.q_robot_from_board,
                             decoded.q_robot_from_board)),
              1.0f,
              2.0e-6f);

    source.q_robot_from_board =
        (imu_quatf_t){-1.0f, 0.0f, 0.0f, 0.0f};
    TEST_CHECK(imu_mount_alignment_encode_q30(&source, &encoded) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(encoded.w == INT32_C(1073741824));
    TEST_CHECK(encoded.x == 0);
    TEST_CHECK(encoded.y == 0);
    TEST_CHECK(encoded.z == 0);

    before = decoded;
    TEST_CHECK(imu_mount_alignment_decode_q30(&zero, &decoded) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    TEST_CHECK(imu_mount_alignment_decode_q30(&corrupt, &decoded) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    TEST_NEAR(fabsf(quat_dot(before.q_robot_from_board,
                             decoded.q_robot_from_board)),
              1.0f,
              1.0e-6f);

    source.q_robot_from_board =
        (imu_quatf_t){0.0f, 0.0f, 0.0f, 0.0f};
    TEST_CHECK(imu_mount_alignment_encode_q30(&source, &encoded) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    TEST_CHECK(imu_mount_alignment_encode_q30(NULL, &encoded) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_encode_q30(&decoded, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_decode_q30(NULL, &decoded) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_decode_q30(&encoded, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
}

static void test_q30_rpy_readback_is_control_table_stable(void)
{
    static const int32_t roll_yaw_cdeg[] = {
        -18000, -12345, -1, 0, 1, 12345, 18000
    };
    static const int32_t pitch_cdeg[] = {
        -9000, -8999, -8995, -8900, -4500, 0,
        4500, 8900, 8995, 8999, 9000
    };
    imu_mount_alignment_t staged;
    imu_mount_alignment_t rebooted;
    imu_mount_alignment_q30_t encoded;
    float staged_roll;
    float staged_pitch;
    float staged_yaw;
    float rebooted_roll;
    float rebooted_pitch;
    float rebooted_yaw;
    uint32_t roll_index;
    uint32_t pitch_index;
    uint32_t yaw_index;

    /*
     * The dashboard fingerprints the firmware-canonical staging readback,
     * then requires an exact centidegree match after Q30 persistence/reboot.
     * Sweep endpoints and the ill-conditioned pitch neighborhood so a branch
     * change cannot make a physically identical saved quaternion appear to
     * have failed verification.
     */
    for (roll_index = 0u;
         roll_index < (uint32_t)(sizeof(roll_yaw_cdeg) /
                                 sizeof(roll_yaw_cdeg[0]));
         roll_index++) {
        for (pitch_index = 0u;
             pitch_index < (uint32_t)(sizeof(pitch_cdeg) /
                                      sizeof(pitch_cdeg[0]));
             pitch_index++) {
            for (yaw_index = 0u;
                 yaw_index < (uint32_t)(sizeof(roll_yaw_cdeg) /
                                        sizeof(roll_yaw_cdeg[0]));
                 yaw_index++) {
                TEST_CHECK(imu_mount_alignment_from_rpy(
                    (float)roll_yaw_cdeg[roll_index] *
                        TEST_DEG_TO_RAD / 100.0f,
                    (float)pitch_cdeg[pitch_index] *
                        TEST_DEG_TO_RAD / 100.0f,
                    (float)roll_yaw_cdeg[yaw_index] *
                        TEST_DEG_TO_RAD / 100.0f,
                    &staged) == IMU_MOUNT_ALIGNMENT_OK);
                TEST_CHECK(imu_mount_alignment_to_rpy(
                    &staged,
                    &staged_roll,
                    &staged_pitch,
                    &staged_yaw) == IMU_MOUNT_ALIGNMENT_OK);
                TEST_CHECK(imu_mount_alignment_encode_q30(
                    &staged, &encoded) == IMU_MOUNT_ALIGNMENT_OK);
                TEST_CHECK(imu_mount_alignment_decode_q30(
                    &encoded, &rebooted) == IMU_MOUNT_ALIGNMENT_OK);
                TEST_CHECK(imu_mount_alignment_to_rpy(
                    &rebooted,
                    &rebooted_roll,
                    &rebooted_pitch,
                    &rebooted_yaw) == IMU_MOUNT_ALIGNMENT_OK);
                TEST_CHECK(radians_to_cdeg(staged_roll) ==
                           radians_to_cdeg(rebooted_roll));
                TEST_CHECK(radians_to_cdeg(staged_pitch) ==
                           radians_to_cdeg(rebooted_pitch));
                TEST_CHECK(radians_to_cdeg(staged_yaw) ==
                           radians_to_cdeg(rebooted_yaw));
                TEST_NEAR(fabsf(quat_dot(
                              staged.q_robot_from_board,
                              rebooted.q_robot_from_board)),
                          1.0f,
                          2.0e-6f);
            }
        }
    }
}

static void test_level_capture_properties(void)
{
    imu_mount_alignment_t identity;
    imu_mount_alignment_t current;
    imu_mount_alignment_t candidate;
    imu_mount_alignment_t before;
    imu_vec3f_t force;
    imu_vec3f_t rotated;
    float current_roll;
    float current_pitch;
    float current_yaw;
    float candidate_roll;
    float candidate_pitch;
    float candidate_yaw;
    float tilt;
    float azimuth;
    unsigned int tilt_index;
    unsigned int azimuth_index;

    imu_mount_alignment_init_identity(&identity);
    force = imu_vec3f(0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(candidate.q_robot_from_board.w, 1.0f, 1.0e-6f);

    /*
     * Property sweep: every admitted direction maps measured stationary +g
     * onto robot +Z without changing vector magnitude.
     */
    for (tilt_index = 0u; tilt_index <= 11u; ++tilt_index) {
        tilt = ((float)tilt_index * 5.0f) * TEST_DEG_TO_RAD;
        for (azimuth_index = 0u; azimuth_index < 24u; ++azimuth_index) {
            azimuth =
                ((float)azimuth_index * 15.0f) * TEST_DEG_TO_RAD;
            force.x = IMU_CORE_STANDARD_GRAVITY_M_S2 *
                      sinf(tilt) * cosf(azimuth);
            force.y = IMU_CORE_STANDARD_GRAVITY_M_S2 *
                      sinf(tilt) * sinf(azimuth);
            force.z = IMU_CORE_STANDARD_GRAVITY_M_S2 * cosf(tilt);

            TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                           &force,
                                                           &candidate) ==
                       IMU_MOUNT_ALIGNMENT_OK);
            TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&candidate,
                                                                 &force,
                                                                 &rotated));
            TEST_VEC_NEAR(rotated,
                          imu_vec3f(0.0f,
                                    0.0f,
                                    IMU_CORE_STANDARD_GRAVITY_M_S2),
                          5.0e-5f);
            TEST_CHECK(imu_mount_alignment_to_rpy(
                &candidate,
                &candidate_roll,
                &candidate_pitch,
                &candidate_yaw) == IMU_MOUNT_ALIGNMENT_OK);
            TEST_NEAR(candidate_yaw, 0.0f, 2.0e-6f);
        }
    }

    /*
     * Preserve the exact public intrinsic-ZYX yaw, including when the active
     * alignment has nonzero roll and pitch.
     */
    TEST_CHECK(imu_mount_alignment_from_rpy(0.2f, -0.3f, 0.8f, &current) ==
               IMU_MOUNT_ALIGNMENT_OK);
    force.x = IMU_CORE_STANDARD_GRAVITY_M_S2 * sinf(25.0f * TEST_DEG_TO_RAD);
    force.y = 0.0f;
    force.z = IMU_CORE_STANDARD_GRAVITY_M_S2 * cosf(25.0f * TEST_DEG_TO_RAD);
    TEST_CHECK(imu_mount_alignment_level_candidate(&current,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
        &current, &current_roll, &current_pitch, &current_yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
        &candidate,
        &candidate_roll,
        &candidate_pitch,
        &candidate_yaw) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(current_yaw, 0.8f, 2.0e-6f);
    TEST_NEAR(candidate_yaw, current_yaw, 2.0e-6f);
    TEST_NEAR(candidate_roll, 0.0f, 2.0e-6f);
    TEST_NEAR(candidate_pitch,
              -25.0f * TEST_DEG_TO_RAD,
              2.0e-6f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&candidate,
                                                         &force,
                                                         &rotated));
    TEST_VEC_NEAR(rotated,
                  imu_vec3f(0.0f,
                            0.0f,
                            IMU_CORE_STANDARD_GRAVITY_M_S2),
                  8.0e-6f);

    /*
     * At a current pitch singularity there is no unique separate roll/yaw.
     * Level capture preserves the same deterministic active readback branch
     * used by the control table and Q30 reboot path.
     */
    TEST_CHECK(imu_mount_alignment_from_rpy(
        0.7f, 0.5f * TEST_PI, -0.4f, &current) ==
               IMU_MOUNT_ALIGNMENT_OK);
    force.x = IMU_CORE_STANDARD_GRAVITY_M_S2 *
              sinf(15.0f * TEST_DEG_TO_RAD);
    force.y = IMU_CORE_STANDARD_GRAVITY_M_S2 *
              sinf(10.0f * TEST_DEG_TO_RAD);
    force.z = sqrtf(
        (IMU_CORE_STANDARD_GRAVITY_M_S2 *
         IMU_CORE_STANDARD_GRAVITY_M_S2) -
        (force.x * force.x) - (force.y * force.y));
    TEST_CHECK(imu_mount_alignment_to_rpy(
        &current, &current_roll, &current_pitch, &current_yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(current_roll, 0.0f, 0.0f);
    TEST_NEAR(current_yaw, -1.1f, 2.0e-6f);
    TEST_CHECK(imu_mount_alignment_level_candidate(
        &current, &force, &candidate) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
        &candidate,
        &candidate_roll,
        &candidate_pitch,
        &candidate_yaw) == IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(candidate_yaw, current_yaw, 2.0e-6f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &candidate, &force, &rotated));
    TEST_VEC_NEAR(rotated,
                  imu_vec3f(0.0f,
                            0.0f,
                            IMU_CORE_STANDARD_GRAVITY_M_S2),
                  8.0e-6f);

    before = candidate;
    force = imu_vec3f(0.0f, 0.0f, 0.1f);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_SPECIFIC_FORCE_NORM);
    force = imu_vec3f(0.0f,
                      0.0f,
                      1.3f * IMU_CORE_STANDARD_GRAVITY_M_S2);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_SPECIFIC_FORCE_NORM);
    force = imu_vec3f(NAN, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE);
    force = imu_vec3f(0.0f, 0.0f, -IMU_CORE_STANDARD_GRAVITY_M_S2);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANTIPARALLEL);
    force.x = IMU_CORE_STANDARD_GRAVITY_M_S2 *
              sinf(61.0f * TEST_DEG_TO_RAD);
    force.y = 0.0f;
    force.z = IMU_CORE_STANDARD_GRAVITY_M_S2 *
              cosf(61.0f * TEST_DEG_TO_RAD);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT);
    TEST_NEAR(fabsf(quat_dot(before.q_robot_from_board,
                             candidate.q_robot_from_board)),
              1.0f,
              1.0e-6f);

    current.q_robot_from_board =
        (imu_quatf_t){0.0f, 0.0f, 0.0f, 0.0f};
    TEST_CHECK(imu_mount_alignment_level_candidate(&current,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM);
    TEST_CHECK(imu_mount_alignment_level_candidate(NULL,
                                                   &force,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   NULL,
                                                   &candidate) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_level_candidate(&identity,
                                                   &force,
                                                   NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
}

static void test_composition_helpers(void)
{
    imu_mount_alignment_t alignment;
    imu_quatf_t q_board_from_sensor;
    imu_quatf_t q_robot_from_sensor;
    imu_quatf_t q_world_from_robot_expected;
    imu_quatf_t q_world_from_board;
    imu_quatf_t q_world_from_robot;
    imu_quatf_t invalid = {0.0f, 0.0f, 0.0f, 0.0f};
    imu_vec3f_t vector = {0.2f, -0.7f, 1.3f};
    imu_vec3f_t intermediate;
    imu_vec3f_t sequential;
    imu_vec3f_t composed;

    TEST_CHECK(imu_mount_alignment_from_rpy(0.0f,
                                            0.0f,
                                            0.5f * TEST_PI,
                                            &alignment) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.5f * TEST_PI,
                                          0.0f,
                                          0.0f,
                                          &q_board_from_sensor));
    TEST_CHECK(imu_mount_alignment_compose_sensor_to_robot(
        &alignment, &q_board_from_sensor, &q_robot_from_sensor));
    TEST_CHECK(imu_quatf_rotate(&q_board_from_sensor,
                                &vector,
                                &intermediate));
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(&alignment,
                                                         &intermediate,
                                                         &sequential));
    TEST_CHECK(imu_quatf_rotate(&q_robot_from_sensor, &vector, &composed));
    TEST_VEC_NEAR(composed, sequential, 3.0e-6f);

    TEST_CHECK(imu_quatf_enu_from_flu_rpy(0.3f,
                                          -0.2f,
                                          0.4f,
                                          &q_world_from_robot_expected));
    q_world_from_board =
        imu_quatf_multiply(q_world_from_robot_expected,
                           alignment.q_robot_from_board);
    TEST_CHECK(imu_mount_alignment_compose_world_from_robot(
        &alignment, &q_world_from_board, &q_world_from_robot));
    TEST_NEAR(fabsf(quat_dot(q_world_from_robot_expected,
                             q_world_from_robot)),
              1.0f,
              2.0e-6f);

    TEST_CHECK(!imu_mount_alignment_compose_sensor_to_robot(
        NULL, &q_board_from_sensor, &q_robot_from_sensor));
    TEST_CHECK(!imu_mount_alignment_compose_sensor_to_robot(
        &alignment, NULL, &q_robot_from_sensor));
    TEST_CHECK(!imu_mount_alignment_compose_sensor_to_robot(
        &alignment, &invalid, &q_robot_from_sensor));
    TEST_CHECK(!imu_mount_alignment_compose_sensor_to_robot(
        &alignment, &q_board_from_sensor, NULL));
    TEST_CHECK(!imu_mount_alignment_compose_world_from_robot(
        NULL, &q_world_from_board, &q_world_from_robot));
    TEST_CHECK(!imu_mount_alignment_compose_world_from_robot(
        &alignment, NULL, &q_world_from_robot));
    TEST_CHECK(!imu_mount_alignment_compose_world_from_robot(
        &alignment, &invalid, &q_world_from_robot));
    TEST_CHECK(!imu_mount_alignment_compose_world_from_robot(
        &alignment, &q_world_from_board, NULL));
}

static void test_manual_trim_composition(void)
{
    const float ten_deg =
        IMU_MOUNT_ALIGNMENT_MAX_TRIM_AXIS_RAD;
    imu_mount_alignment_t base;
    imu_mount_alignment_t trim;
    imu_mount_alignment_t composed;
    imu_mount_alignment_t before;
    imu_vec3f_t board = {0.7f, -0.2f, 1.4f};
    imu_vec3f_t base_vector;
    imu_vec3f_t sequential;
    imu_vec3f_t direct;
    float roll;
    float pitch;
    float yaw;

    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.12f, -0.08f, 0.4f, &base) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_trim_from_roll_pitch(
                   0.03f, -0.02f, &trim) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_to_rpy(
                   &trim, &roll, &pitch, &yaw) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_NEAR(roll, 0.03f, 2.0e-6f);
    TEST_NEAR(pitch, -0.02f, 2.0e-6f);
    TEST_NEAR(yaw, 0.0f, 2.0e-6f);

    TEST_CHECK(imu_mount_alignment_compose_trim(
                   &base, &trim, &composed) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &base, &board, &base_vector));
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &trim, &base_vector, &sequential));
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &composed, &board, &direct));
    TEST_VEC_NEAR(direct, sequential, 3.0e-6f);

    before = trim;
    TEST_CHECK(imu_mount_alignment_trim_from_roll_pitch(
                   ten_deg + 1.0e-4f, 0.0f, &trim) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE);
    TEST_CHECK(memcmp(&before, &trim, sizeof(trim)) == 0);
    TEST_CHECK(imu_mount_alignment_trim_from_roll_pitch(
                   0.0f, -ten_deg - 1.0e-4f, &trim) ==
               IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE);
    TEST_CHECK(imu_mount_alignment_trim_from_roll_pitch(
                   NAN, 0.0f, &trim) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE);
    TEST_CHECK(imu_mount_alignment_trim_from_roll_pitch(
                   0.0f, 0.0f, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_compose_trim(
                   NULL, &trim, &composed) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_compose_trim(
                   &base, NULL, &composed) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
    TEST_CHECK(imu_mount_alignment_compose_trim(
                   &base, &trim, NULL) ==
               IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT);
}

static void test_preintegration_is_frame_equivariant(void)
{
    static const imu_vec3f_t gyro_board[] = {
        {0.3f, -0.1f, 0.2f},
        {0.1f, 0.4f, -0.2f},
        {-0.2f, 0.3f, 0.5f},
        {0.6f, -0.4f, 0.1f},
        {-0.1f, 0.2f, -0.3f},
    };
    static const imu_vec3f_t force_board[] = {
        {0.2f, -0.4f, 9.7f},
        {0.3f, -0.2f, 9.8f},
        {-0.1f, 0.1f, 9.9f},
        {0.4f, 0.3f, 9.6f},
        {-0.2f, -0.3f, 9.85f},
    };
    const imu_preintegrator_config_t config = {
        .seconds_per_sensor_tick = 0.001f,
        .min_dt_s = 0.0005f,
        .max_dt_s = 0.0015f,
        .max_window_dt_s = 0.010f,
        .max_intervals = 8u,
    };
    imu_mount_alignment_t alignment;
    imu_preintegrator_t board_integrator;
    imu_preintegrator_t robot_integrator;
    imu_increment_t board_increment;
    imu_increment_t robot_increment;
    imu_sample_t board_sample;
    imu_sample_t robot_sample;
    imu_vec3f_t expected_robot_angle;
    imu_vec3f_t expected_robot_velocity;
    imu_quatf_t q_world_from_board;
    imu_quatf_t q_world_from_robot;
    imu_quatf_t next_world_from_board;
    imu_quatf_t next_world_from_robot;
    imu_quatf_t expected_next_world_from_robot;
    uint32_t sample_index;

    TEST_CHECK(imu_mount_alignment_from_rpy(
                   0.4f, -0.3f, 0.7f, &alignment) ==
               IMU_MOUNT_ALIGNMENT_OK);
    TEST_CHECK(imu_preintegrator_init(&board_integrator, &config));
    TEST_CHECK(imu_preintegrator_init(&robot_integrator, &config));

    for (sample_index = 0u;
         sample_index < (uint32_t)(sizeof(gyro_board) /
                                   sizeof(gyro_board[0]));
         sample_index++) {
        memset(&board_sample, 0, sizeof(board_sample));
        board_sample.sequence = sample_index;
        board_sample.sensor_time_ticks = sample_index;
        board_sample.mcu_time_us =
            (uint64_t)sample_index * UINT64_C(1000);
        board_sample.gyro_rad_s = gyro_board[sample_index];
        board_sample.accel_m_s2 = force_board[sample_index];
        board_sample.valid =
            IMU_VALID_GYRO | IMU_VALID_ACCEL |
            IMU_VALID_SENSOR_TIME | IMU_VALID_MCU_TIME;
        robot_sample = board_sample;
        TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
            &alignment,
            &board_sample.gyro_rad_s,
            &robot_sample.gyro_rad_s));
        TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
            &alignment,
            &board_sample.accel_m_s2,
            &robot_sample.accel_m_s2));
        TEST_CHECK(imu_preintegrator_push(
                       &board_integrator, &board_sample) !=
                   IMU_PREINTEGRATOR_INVALID_ARGUMENT);
        TEST_CHECK(imu_preintegrator_push(
                       &robot_integrator, &robot_sample) !=
                   IMU_PREINTEGRATOR_INVALID_ARGUMENT);
    }

    TEST_CHECK(imu_preintegrator_take(
        &board_integrator, &board_increment));
    TEST_CHECK(imu_preintegrator_take(
        &robot_integrator, &robot_increment));
    TEST_CHECK((board_increment.valid &
                (IMU_VALID_DELTA_ANGLE |
                 IMU_VALID_DELTA_VELOCITY |
                 IMU_VALID_INTERVAL)) ==
               (IMU_VALID_DELTA_ANGLE |
                IMU_VALID_DELTA_VELOCITY |
                IMU_VALID_INTERVAL));
    TEST_CHECK(robot_increment.valid == board_increment.valid);
    TEST_NEAR(robot_increment.dt_s, board_increment.dt_s, 0.0f);
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &alignment,
        &board_increment.delta_angle_rad,
        &expected_robot_angle));
    TEST_CHECK(imu_mount_alignment_rotate_board_to_robot(
        &alignment,
        &board_increment.delta_velocity_m_s,
        &expected_robot_velocity));
    TEST_VEC_NEAR(robot_increment.delta_angle_rad,
                  expected_robot_angle,
                  2.0e-7f);
    TEST_VEC_NEAR(robot_increment.delta_velocity_m_s,
                  expected_robot_velocity,
                  2.0e-7f);

    /*
     * The same constant frame rotation must also commute with body-delta
     * attitude propagation. This is why the production path rotates samples
     * once before both preintegration and VQF, rather than post-rotating only
     * the published quaternion.
     */
    TEST_CHECK(imu_quatf_enu_from_flu_rpy(
        -0.2f, 0.5f, -0.6f, &q_world_from_board));
    TEST_CHECK(imu_mount_alignment_compose_world_from_robot(
        &alignment,
        &q_world_from_board,
        &q_world_from_robot));
    TEST_CHECK(imu_quatf_apply_body_delta(
        &q_world_from_board,
        board_increment.delta_angle_rad,
        &next_world_from_board));
    TEST_CHECK(imu_quatf_apply_body_delta(
        &q_world_from_robot,
        robot_increment.delta_angle_rad,
        &next_world_from_robot));
    TEST_CHECK(imu_mount_alignment_compose_world_from_robot(
        &alignment,
        &next_world_from_board,
        &expected_next_world_from_robot));
    TEST_NEAR(fabsf(quat_dot(next_world_from_robot,
                             expected_next_world_from_robot)),
              1.0f,
              2.0e-6f);
}

void test_mount_alignment(void)
{
    test_identity_and_validation();
    test_manual_rpy();
    test_manual_rpy_gimbal_readback_is_canonical();
    test_q30_round_trip();
    test_q30_rpy_readback_is_control_table_stable();
    test_level_capture_properties();
    test_composition_helpers();
    test_manual_trim_composition();
    test_preintegration_is_frame_equivariant();
}
