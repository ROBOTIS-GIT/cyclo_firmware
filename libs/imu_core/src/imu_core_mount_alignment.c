/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_mount_alignment.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

#include "imu_core_frame.h"
#include "imu_math_route.h"

#define IMU_MOUNT_ALIGNMENT_PI (3.14159265358979323846f)
#define IMU_MOUNT_ALIGNMENT_HALF_PI (1.57079632679489661923f)
#define IMU_MOUNT_ALIGNMENT_ANTIPARALLEL_DOT (-0.999999f)
#define IMU_MOUNT_ALIGNMENT_RPY_GIMBAL_COS_THRESHOLD \
    (32.0f * FLT_EPSILON)
#define IMU_MOUNT_ALIGNMENT_Q30_INVERSE_SCALE \
    (1.0f / IMU_MOUNT_ALIGNMENT_Q30_SCALE)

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

/* Keep configuration math on the same explicit route as estimator math. */
static bool principal_atan2(float y, float x, float *angle)
{
    return imu_math_atan2_finite(y, x, angle);
}

static bool principal_asin(float value, float *angle)
{
    return imu_math_asin_unit(clamp_unit(value), angle);
}

static float wrap_pi(float angle)
{
    const float two_pi = 2.0f * IMU_MOUNT_ALIGNMENT_PI;
    const float endpoint_tolerance = 32.0f * FLT_EPSILON;

    if (angle > IMU_MOUNT_ALIGNMENT_PI) {
        angle -= two_pi;
    } else if (angle <= -IMU_MOUNT_ALIGNMENT_PI) {
        angle += two_pi;
    }
    if (fabsf(fabsf(angle) - IMU_MOUNT_ALIGNMENT_PI) <=
        endpoint_tolerance) {
        angle = IMU_MOUNT_ALIGNMENT_PI;
    }
    return angle;
}

static void canonicalize_quaternion(imu_quatf_t *q)
{
    const bool negate =
        (q->w < 0.0f) ||
        ((q->w == 0.0f) && (q->x < 0.0f)) ||
        ((q->w == 0.0f) && (q->x == 0.0f) && (q->y < 0.0f)) ||
        ((q->w == 0.0f) && (q->x == 0.0f) && (q->y == 0.0f) &&
         (q->z < 0.0f));

    if (negate) {
        q->w = -q->w;
        q->x = -q->x;
        q->y = -q->y;
        q->z = -q->z;
    }
}

static imu_mount_alignment_result_t validate_quaternion(
    const imu_quatf_t *input,
    imu_quatf_t *normalized)
{
    float norm_squared;
    float norm;

    if ((input == NULL) || (normalized == NULL)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    if (!imu_quatf_is_finite(*input)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }

    norm_squared = (input->w * input->w) + (input->x * input->x) +
                   (input->y * input->y) + (input->z * input->z);
    if (!isfinite(norm_squared) || (norm_squared <= 0.0f)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM;
    }

    norm = sqrtf(norm_squared);
    if (!isfinite(norm) ||
        (fabsf(norm - 1.0f) >
         IMU_MOUNT_ALIGNMENT_MAX_QUATERNION_NORM_ERROR) ||
        !imu_quatf_normalize(input, normalized)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_QUATERNION_NORM;
    }

    canonicalize_quaternion(normalized);
    return IMU_MOUNT_ALIGNMENT_OK;
}

void imu_mount_alignment_init_identity(imu_mount_alignment_t *alignment)
{
    if (alignment != NULL) {
        alignment->q_robot_from_board = imu_quatf_identity();
    }
}

imu_mount_alignment_result_t imu_mount_alignment_set_quaternion(
    imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_robot_from_board)
{
    imu_quatf_t normalized;
    imu_mount_alignment_result_t result;

    if (alignment == NULL) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    result = validate_quaternion(q_robot_from_board, &normalized);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }

    alignment->q_robot_from_board = normalized;
    return IMU_MOUNT_ALIGNMENT_OK;
}

bool imu_mount_alignment_is_valid(const imu_mount_alignment_t *alignment)
{
    imu_quatf_t normalized;

    return (alignment != NULL) &&
           (validate_quaternion(&alignment->q_robot_from_board, &normalized) ==
            IMU_MOUNT_ALIGNMENT_OK);
}

imu_mount_alignment_result_t imu_mount_alignment_from_rpy(
    float roll_rad,
    float pitch_rad,
    float yaw_rad,
    imu_mount_alignment_t *candidate)
{
    imu_quatf_t q;

    if (candidate == NULL) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    if (!isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_rad)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }

    if ((fabsf(roll_rad) > IMU_MOUNT_ALIGNMENT_PI) ||
        (fabsf(pitch_rad) > IMU_MOUNT_ALIGNMENT_HALF_PI) ||
        (fabsf(yaw_rad) > IMU_MOUNT_ALIGNMENT_PI)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE;
    }

    /*
     * The existing FLU/ENU helper implements the same generic active
     * Hamilton Rz * Ry * Rx composition.  Frame names do not affect the
     * algebra.
     */
    if (!imu_quatf_enu_from_flu_rpy(roll_rad, pitch_rad, yaw_rad, &q)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }

    return imu_mount_alignment_set_quaternion(candidate, &q);
}

imu_mount_alignment_result_t imu_mount_alignment_trim_from_roll_pitch(
    float roll_rad,
    float pitch_rad,
    imu_mount_alignment_t *trim)
{
    if (trim == NULL) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }
    if (!isfinite(roll_rad) || !isfinite(pitch_rad)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }
    if (fabsf(roll_rad) >
            IMU_MOUNT_ALIGNMENT_MAX_TRIM_AXIS_RAD ||
        fabsf(pitch_rad) >
            IMU_MOUNT_ALIGNMENT_MAX_TRIM_AXIS_RAD) {
        return IMU_MOUNT_ALIGNMENT_ERROR_ANGLE_RANGE;
    }
    return imu_mount_alignment_from_rpy(
        roll_rad, pitch_rad, 0.0f, trim);
}

imu_mount_alignment_result_t imu_mount_alignment_compose_trim(
    const imu_mount_alignment_t *base,
    const imu_mount_alignment_t *trim,
    imu_mount_alignment_t *composed)
{
    imu_mount_alignment_t normalized_base;
    imu_mount_alignment_t normalized_trim;
    imu_quatf_t product;
    imu_mount_alignment_result_t result;

    if (base == NULL || trim == NULL || composed == NULL) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }
    result = imu_mount_alignment_set_quaternion(
        &normalized_base, &base->q_robot_from_board);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }
    result = imu_mount_alignment_set_quaternion(
        &normalized_trim, &trim->q_robot_from_board);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }

    product = imu_quatf_multiply(
        normalized_trim.q_robot_from_board,
        normalized_base.q_robot_from_board);
    return imu_mount_alignment_set_quaternion(composed, &product);
}

imu_mount_alignment_result_t imu_mount_alignment_to_rpy(
    const imu_mount_alignment_t *alignment,
    float *roll_rad,
    float *pitch_rad,
    float *yaw_rad)
{
    imu_quatf_t normalized;
    imu_mount_alignment_result_t result;
    float roll;
    float pitch;
    float yaw;
    float sin_pitch;
    float roll_numerator;
    float roll_denominator;
    float yaw_numerator;
    float yaw_denominator;
    float cos_pitch_observable_squared;

    if ((alignment == NULL) || (roll_rad == NULL) ||
        (pitch_rad == NULL) || (yaw_rad == NULL)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    result = validate_quaternion(&alignment->q_robot_from_board, &normalized);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }

    sin_pitch = 2.0f * ((normalized.w * normalized.y) -
                       (normalized.z * normalized.x));
    if (!isfinite(sin_pitch)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }
    roll_numerator =
        2.0f * ((normalized.w * normalized.x) +
                (normalized.y * normalized.z));
    roll_denominator =
        1.0f - (2.0f * ((normalized.x * normalized.x) +
                        (normalized.y * normalized.y)));
    yaw_numerator =
        2.0f * ((normalized.w * normalized.z) +
                (normalized.x * normalized.y));
    yaw_denominator =
        1.0f - (2.0f * ((normalized.y * normalized.y) +
                        (normalized.z * normalized.z)));
    cos_pitch_observable_squared =
        fmaxf((roll_numerator * roll_numerator) +
                  (roll_denominator * roll_denominator),
              (yaw_numerator * yaw_numerator) +
                  (yaw_denominator * yaw_denominator));
    if (!isfinite(cos_pitch_observable_squared)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }

    /*
     * Intrinsic-ZYX roll and yaw are not separately observable at pitch
     * +/-90 degrees.  The generic matrix conversion is numerically unstable
     * there (atan2 of two values near zero), and Q30 readback can otherwise
     * select a different equivalent branch after reboot.  Use one explicit
     * canonical branch: roll=0 and put the coupled rotation in yaw. Detect
     * the singularity from the observable cos(pitch) matrix terms rather than
     * a coarse sin(pitch) threshold; nearby but nonsingular manual rotations
     * must round-trip without being snapped to +/-90 degrees.
     */
    if (cos_pitch_observable_squared <=
        (IMU_MOUNT_ALIGNMENT_RPY_GIMBAL_COS_THRESHOLD *
         IMU_MOUNT_ALIGNMENT_RPY_GIMBAL_COS_THRESHOLD)) {
        roll = 0.0f;
        pitch = copysignf(IMU_MOUNT_ALIGNMENT_HALF_PI, sin_pitch);
        if (!principal_atan2(normalized.z, normalized.w, &yaw)) {
            return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
        }
        yaw = wrap_pi(2.0f * yaw);
    } else {
        if (!principal_atan2(
                roll_numerator, roll_denominator, &roll) ||
            !principal_asin(sin_pitch, &pitch) ||
            !principal_atan2(
                yaw_numerator, yaw_denominator, &yaw)) {
            return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
        }
    }
    /*
     * +pi and -pi are the same physical endpoint. Always publish +pi so a
     * signed-zero change introduced by Q30 quantization cannot make exact
     * post-reboot control-table verification fail.
     */
    roll = wrap_pi(roll);
    yaw = wrap_pi(yaw);

    *roll_rad = roll;
    *pitch_rad = pitch;
    *yaw_rad = yaw;
    return IMU_MOUNT_ALIGNMENT_OK;
}

static int32_t encode_q30_component(float component)
{
    float bounded;
    float scaled;

    bounded = component;
    if (bounded > 1.0f) {
        bounded = 1.0f;
    } else if (bounded < -1.0f) {
        bounded = -1.0f;
    }

    /*
     * Multiplication by 2^30 is an exact binary exponent adjustment for a
     * finite float.  The input has no precision that a double intermediary
     * could recover, and the bounded result is safely inside int32_t.
     */
    scaled = bounded * IMU_MOUNT_ALIGNMENT_Q30_SCALE;
    if (scaled >= 0.0f) {
        return (int32_t)(scaled + 0.5f);
    }
    return (int32_t)(scaled - 0.5f);
}

imu_mount_alignment_result_t imu_mount_alignment_encode_q30(
    const imu_mount_alignment_t *alignment,
    imu_mount_alignment_q30_t *encoded)
{
    imu_quatf_t normalized;
    imu_mount_alignment_q30_t result_encoded;
    imu_mount_alignment_result_t result;

    if ((alignment == NULL) || (encoded == NULL)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    result = validate_quaternion(&alignment->q_robot_from_board, &normalized);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }

    result_encoded.w = encode_q30_component(normalized.w);
    result_encoded.x = encode_q30_component(normalized.x);
    result_encoded.y = encode_q30_component(normalized.y);
    result_encoded.z = encode_q30_component(normalized.z);
    *encoded = result_encoded;
    return IMU_MOUNT_ALIGNMENT_OK;
}

imu_mount_alignment_result_t imu_mount_alignment_decode_q30(
    const imu_mount_alignment_q30_t *encoded,
    imu_mount_alignment_t *alignment)
{
    imu_quatf_t decoded;

    if ((encoded == NULL) || (alignment == NULL)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    decoded.w = (float)encoded->w *
                IMU_MOUNT_ALIGNMENT_Q30_INVERSE_SCALE;
    decoded.x = (float)encoded->x *
                IMU_MOUNT_ALIGNMENT_Q30_INVERSE_SCALE;
    decoded.y = (float)encoded->y *
                IMU_MOUNT_ALIGNMENT_Q30_INVERSE_SCALE;
    decoded.z = (float)encoded->z *
                IMU_MOUNT_ALIGNMENT_Q30_INVERSE_SCALE;
    return imu_mount_alignment_set_quaternion(alignment, &decoded);
}

imu_mount_alignment_result_t imu_mount_alignment_level_candidate(
    const imu_mount_alignment_t *current,
    const imu_vec3f_t *mean_specific_force_board_m_s2,
    imu_mount_alignment_t *candidate)
{
    imu_vec3f_t measured_up;
    float force_norm;
    float dot_up;
    float tilt_rad;
    float ignored_roll;
    float ignored_pitch;
    float preserved_yaw;
    float level_roll;
    float level_pitch;
    imu_mount_alignment_result_t result;

    if ((current == NULL) ||
        (mean_specific_force_board_m_s2 == NULL) ||
        (candidate == NULL)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NULL_ARGUMENT;
    }

    result = imu_mount_alignment_to_rpy(
        current, &ignored_roll, &ignored_pitch, &preserved_yaw);
    if (result != IMU_MOUNT_ALIGNMENT_OK) {
        return result;
    }

    if (!imu_vec3f_is_finite(*mean_specific_force_board_m_s2)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }

    force_norm = imu_vec3f_norm(*mean_specific_force_board_m_s2);
    if (!isfinite(force_norm) ||
        (force_norm < IMU_MOUNT_ALIGNMENT_MIN_LEVEL_FORCE_M_S2) ||
        (force_norm > IMU_MOUNT_ALIGNMENT_MAX_LEVEL_FORCE_M_S2)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_SPECIFIC_FORCE_NORM;
    }

    measured_up =
        imu_vec3f_scale(*mean_specific_force_board_m_s2, 1.0f / force_norm);
    dot_up = clamp_unit(measured_up.z);

    /*
     * The shortest rotation from -Z to +Z has infinitely many axes.  Report
     * that ambiguity explicitly before enforcing the normal upright limit.
     */
    if (dot_up <= IMU_MOUNT_ALIGNMENT_ANTIPARALLEL_DOT) {
        return IMU_MOUNT_ALIGNMENT_ERROR_ANTIPARALLEL;
    }

    if (!imu_math_acos_unit(dot_up, &tilt_rad) ||
        (tilt_rad > IMU_MOUNT_ALIGNMENT_MAX_LEVEL_TILT_RAD)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_TILT_LIMIT;
    }

    /*
     * For R = Rz(yaw) Ry(pitch) Rx(roll), the board-frame direction that maps
     * to robot +Z is the third row of R:
     *
     *   measured_up =
     *       [-sin(pitch), cos(pitch) sin(roll),
     *        cos(pitch) cos(roll)].
     *
     * The admitted upright range has cos(pitch) > 0, so this branch is unique.
     * Yaw does not appear in the equation and is copied exactly from the
     * active intrinsic-ZYX representation.
     */
    if (!principal_atan2(
            measured_up.y, measured_up.z, &level_roll) ||
        !principal_asin(-measured_up.x, &level_pitch)) {
        return IMU_MOUNT_ALIGNMENT_ERROR_NONFINITE;
    }
    return imu_mount_alignment_from_rpy(
        level_roll, level_pitch, preserved_yaw, candidate);
}

bool imu_mount_alignment_rotate_board_to_robot(
    const imu_mount_alignment_t *alignment,
    const imu_vec3f_t *value_board,
    imu_vec3f_t *value_robot)
{
    if ((alignment == NULL) || !imu_mount_alignment_is_valid(alignment)) {
        return false;
    }

    return imu_quatf_rotate(&alignment->q_robot_from_board,
                            value_board,
                            value_robot);
}

bool imu_mount_alignment_compose_sensor_to_robot(
    const imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_board_from_sensor,
    imu_quatf_t *q_robot_from_sensor)
{
    imu_quatf_t q_robot_from_board;
    imu_quatf_t q_board_from_sensor_normalized;
    imu_quatf_t composed;

    if ((alignment == NULL) || (q_robot_from_sensor == NULL) ||
        (validate_quaternion(&alignment->q_robot_from_board,
                             &q_robot_from_board) !=
         IMU_MOUNT_ALIGNMENT_OK) ||
        !imu_quatf_normalize(q_board_from_sensor,
                             &q_board_from_sensor_normalized)) {
        return false;
    }

    composed = imu_quatf_multiply(q_robot_from_board,
                                  q_board_from_sensor_normalized);
    return imu_quatf_normalize(&composed, q_robot_from_sensor);
}

bool imu_mount_alignment_compose_world_from_robot(
    const imu_mount_alignment_t *alignment,
    const imu_quatf_t *q_world_from_board,
    imu_quatf_t *q_world_from_robot)
{
    imu_quatf_t q_robot_from_board;
    imu_quatf_t q_board_from_robot;
    imu_quatf_t q_world_from_board_normalized;
    imu_quatf_t composed;

    if ((alignment == NULL) || (q_world_from_robot == NULL) ||
        (validate_quaternion(&alignment->q_robot_from_board,
                             &q_robot_from_board) !=
         IMU_MOUNT_ALIGNMENT_OK) ||
        !imu_quatf_inverse(&q_robot_from_board, &q_board_from_robot) ||
        !imu_quatf_normalize(q_world_from_board,
                             &q_world_from_board_normalized)) {
        return false;
    }

    composed = imu_quatf_multiply(q_world_from_board_normalized,
                                  q_board_from_robot);
    return imu_quatf_normalize(&composed, q_world_from_robot);
}
