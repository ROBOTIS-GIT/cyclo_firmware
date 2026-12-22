/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Allocation-free IMU installation/mount alignment.
 */

#ifndef IMU_CORE_MOUNT_ALIGNMENT_H
#define IMU_CORE_MOUNT_ALIGNMENT_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_core_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * q_robot_from_board is scalar-first Hamilton and rotates vectors expressed in
 * the physical board-body FLU frame into the robot-body FLU frame:
 *
 *     v_robot = q_robot_from_board * v_board
 *               * conjugate(q_robot_from_board)
 *
 * Sensor-to-board orientation and installation alignment are different
 * physical relationships.  Compose them once with
 * imu_mount_alignment_compose_sensor_to_robot(); do not apply either twice.
 */
typedef struct {
    imu_quatf_t q_robot_from_board;
} imu_mount_alignment_t;

/*
 * Deterministic persisted/control-table representation. Q30 has enough
 * resolution for a unit quaternion while retaining a full sign bit.
 */
typedef struct {
    int32_t w;
    int32_t x;
    int32_t y;
    int32_t z;
} imu_mount_alignment_q30_t;

#define IMU_MOUNT_ALIGNMENT_Q30_SCALE (1073741824.0f)

typedef enum {
    IMU_MOUNT_ALIGNMENT_OK = 0,
    IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT,
    IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE,
    IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM,
    IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE,
    IMU_MOUNT_ALIGNMENT_ERROR_SPECIFIC_FORCE_NORM,
    IMU_MOUNT_ALIGNMENT_ERROR_ANTIPARALLEL,
    IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT,
    IMU_MOUNT_ALIGNMENT_ERROR_YAW_AMBIGUOUS
} imu_mount_alignment_result_t;

/*
 * Persisted quaternions are expected to already be unit length.  The small
 * tolerance permits float/quantization error but rejects corrupt values rather
 * than silently converting an arbitrary four-vector into a rotation.
 */
#define IMU_MOUNT_ALIGNMENT_MAX_QUATERNION_NORM_ERROR (0.01f)

/*
 * Level capture consumes calibrated SI-unit stationary specific force.
 * A stationary accelerometer measures approximately +g opposite gravity.
 * Admission logic must separately establish stationarity; these semantic
 * bounds catch wrong units, freefall, clipping, and gross dynamic inputs.
 */
#define IMU_MOUNT_ALIGNMENT_MIN_LEVEL_FORCE_M_S2 \
    (0.75f * IMU_CORE_STANDARD_GRAVITY_M_S2)
#define IMU_MOUNT_ALIGNMENT_MAX_LEVEL_FORCE_M_S2 \
    (1.25f * IMU_CORE_STANDARD_GRAVITY_M_S2)

/*
 * Automatic level capture is intentionally limited to a roughly upright
 * installation.  Above 60 degrees, a wrong reference pose becomes too easy to
 * accept and yaw/tilt separation becomes poorly conditioned.  Deliberately
 * side-mounted or inverted installations must use manual RPY.
 */
#define IMU_MOUNT_ALIGNMENT_MAX_LEVEL_TILT_RAD (1.04719755119659774615f)

/*
 * A service trim is intentionally much smaller than an installation
 * alignment. It corrects the robot reference after a measured mount
 * alignment; it must never become a second unrestricted mount transform.
 */
#define IMU_MOUNT_ALIGNMENT_MAX_TRIM_AXIS_RAD \
    (0.17453292519943295769f)

/* Initialize to the production-safe default: board FLU equals robot FLU. */
void imu_mount_alignment_init_identity(imu_mount_alignment_t *alignment);

/*
 * Validate, normalize, and canonicalize an externally supplied quaternion.
 * The destination is not modified on failure.  Canonicalization selects the
 * equivalent quaternion with a non-negative scalar component.
 */
imu_mount_alignment_result_t imu_mount_alignment_set_quaternion(
    imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_robot_from_board);

bool imu_mount_alignment_is_valid(const imu_mount_alignment_t *alignment);

/*
 * Manual installation candidate.
 *
 * RPY is in radians and uses intrinsic ZYX (yaw, pitch, roll), with the
 * equivalent active Hamilton composition
 *
 *     q_robot_from_board = Rz(yaw) * Ry(pitch) * Rx(roll)
 *
 * so Rx(roll) acts first on a board-frame vector. +X/+Y/+Z are FLU axes and
 * right-hand signs are used. Roll/yaw are limited to [-pi, +pi], and pitch
 * to [-pi/2, +pi/2] so one staged RPY tuple has one documented branch.
 */
imu_mount_alignment_result_t imu_mount_alignment_from_rpy(
    float roll_rad,
    float pitch_rad,
    float yaw_rad,
    imu_mount_alignment_t *candidate);

/*
 * Construct a tilt-only service trim. Yaw is deliberately excluded because a
 * six-axis level reference cannot validate it. Roll and pitch are each limited
 * to +/-10 degrees.
 */
imu_mount_alignment_result_t imu_mount_alignment_trim_from_roll_pitch(
    float roll_rad,
    float pitch_rad,
    imu_mount_alignment_t *trim);

/*
 * Compose exactly once:
 *
 *   q_reported_robot_from_board =
 *       q_trimmed_robot_from_robot * q_robot_from_board
 *
 * The left-multiplied trim is expressed about the calibrated robot axes, not
 * the physical board axes.
 */
imu_mount_alignment_result_t imu_mount_alignment_compose_trim(
    const imu_mount_alignment_t *base,
    const imu_mount_alignment_t *trim,
    imu_mount_alignment_t *composed);

/*
 * At the intrinsic-ZYX pitch singularities (+/-pi/2), readback uses the
 * deterministic equivalent branch roll=0 with the coupled rotation in yaw.
 * The equivalent +/-pi roll/yaw endpoint is always reported as +pi. These
 * branches keep staged values stable across Q30 persistence and reboot.
 */
imu_mount_alignment_result_t imu_mount_alignment_to_rpy(
    const imu_mount_alignment_t *alignment,
    float *roll_rad,
    float *pitch_rad,
    float *yaw_rad);

/*
 * Q30 encode/decode both validate the quaternion. Decode does not modify the
 * destination on failure; encode selects the canonical quaternion sign.
 */
imu_mount_alignment_result_t imu_mount_alignment_encode_q30(
    const imu_mount_alignment_t *alignment,
    imu_mount_alignment_q30_t *encoded);
imu_mount_alignment_result_t imu_mount_alignment_decode_q30(
    const imu_mount_alignment_q30_t *encoded,
    imu_mount_alignment_t *alignment);

/*
 * Automatic level candidate from a stationary mean specific-force vector in
 * the physical board-body FLU frame.
 *
 * Gravity cannot observe intrinsic-ZYX yaw. The candidate therefore preserves
 * the exact yaw reported by imu_mount_alignment_to_rpy(current), replaces
 * roll/pitch with the standard stationary-gravity solution, and maps measured
 * +g to robot +Z. This makes the public "preserve active yaw" contract exact,
 * including when the current alignment has nonzero roll and pitch.
 *
 * Stationarity, clipping, sample count, variance, sensor health, and
 * calibration validity are caller admission requirements.
 */
imu_mount_alignment_result_t imu_mount_alignment_level_candidate(
    const imu_mount_alignment_t *current,
    const imu_vec3f_t *mean_specific_force_board_m_s2,
    imu_mount_alignment_t *candidate);

bool imu_mount_alignment_rotate_board_to_robot(
    const imu_mount_alignment_t *alignment,
    const imu_vec3f_t *value_board,
    imu_vec3f_t *value_robot);

/*
 * q_board_from_sensor rotates sensor vectors into physical board FLU.
 * Result: q_robot_from_sensor = q_robot_from_board * q_board_from_sensor.
 */
bool imu_mount_alignment_compose_sensor_to_robot(
    const imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_board_from_sensor,
    imu_quatf_t *q_robot_from_sensor);

/*
 * Convert an estimator attitude q_world_from_board to the aligned robot
 * attitude:
 *
 *     q_world_from_robot =
 *         q_world_from_board * inverse(q_robot_from_board)
 */
bool imu_mount_alignment_compose_world_from_robot(
    const imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_world_from_board,
    imu_quatf_t *q_world_from_robot);

#ifdef __cplusplus
}
#endif

#endif
