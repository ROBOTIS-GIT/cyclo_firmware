/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_mount_alignment_policy.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "icm_dxl_ct.h"

static bool vec3_is_finite(imu_vec3f_t value)
{
    return isfinite(value.x) &&
           isfinite(value.y) &&
           isfinite(value.z);
}

bool imu_mount_alignment_runtime_rotation_prepare(
    imu_mount_alignment_runtime_rotation_t *runtime,
    const imu_mount_alignment_t *alignment)
{
    imu_mount_alignment_runtime_rotation_t candidate;
    imu_mount_alignment_t normalized;
    const imu_quatf_t *q;
    float xx;
    float yy;
    float zz;
    float xy;
    float xz;
    float yz;
    float wx;
    float wy;
    float wz;

    if (runtime == NULL || alignment == NULL ||
        imu_mount_alignment_set_quaternion(
            &normalized, &alignment->q_robot_from_board) !=
            IMU_MOUNT_ALIGNMENT_OK) {
        return false;
    }

    memset(&candidate, 0, sizeof(candidate));
    q = &normalized.q_robot_from_board;
    xx = q->x * q->x;
    yy = q->y * q->y;
    zz = q->z * q->z;
    xy = q->x * q->y;
    xz = q->x * q->z;
    yz = q->y * q->z;
    wx = q->w * q->x;
    wy = q->w * q->y;
    wz = q->w * q->z;

    candidate.matrix[0][0] = 1.0f - 2.0f * (yy + zz);
    candidate.matrix[0][1] = 2.0f * (xy - wz);
    candidate.matrix[0][2] = 2.0f * (xz + wy);
    candidate.matrix[1][0] = 2.0f * (xy + wz);
    candidate.matrix[1][1] = 1.0f - 2.0f * (xx + zz);
    candidate.matrix[1][2] = 2.0f * (yz - wx);
    candidate.matrix[2][0] = 2.0f * (xz - wy);
    candidate.matrix[2][1] = 2.0f * (yz + wx);
    candidate.matrix[2][2] = 1.0f - 2.0f * (xx + yy);

    for (uint8_t row = 0u; row < 3u; ++row) {
        for (uint8_t column = 0u; column < 3u; ++column) {
            if (!isfinite(candidate.matrix[row][column])) {
                return false;
            }
        }
    }
    candidate.valid = true;
    *runtime = candidate;
    return true;
}

bool imu_mount_alignment_runtime_rotation_apply(
    const imu_mount_alignment_runtime_rotation_t *runtime,
    const imu_vec3f_t *board_vector,
    imu_vec3f_t *robot_vector)
{
    imu_vec3f_t candidate;

    if (runtime == NULL || !runtime->valid ||
        board_vector == NULL || robot_vector == NULL ||
        !vec3_is_finite(*board_vector)) {
        return false;
    }

    candidate.x =
        runtime->matrix[0][0] * board_vector->x +
        runtime->matrix[0][1] * board_vector->y +
        runtime->matrix[0][2] * board_vector->z;
    candidate.y =
        runtime->matrix[1][0] * board_vector->x +
        runtime->matrix[1][1] * board_vector->y +
        runtime->matrix[1][2] * board_vector->z;
    candidate.z =
        runtime->matrix[2][0] * board_vector->x +
        runtime->matrix[2][1] * board_vector->y +
        runtime->matrix[2][2] * board_vector->z;
    if (!vec3_is_finite(candidate)) {
        return false;
    }

    *robot_vector = candidate;
    return true;
}

void imu_mount_alignment_active_provenance_capture(
    imu_mount_alignment_active_provenance_t *active,
    const icm_persist_params_t *boot_params,
    bool decoded_mount_loaded)
{
    if (active == NULL) {
        return;
    }

    memset(active, 0, sizeof(*active));
    if (boot_params == NULL || !decoded_mount_loaded ||
        !boot_params->mount_alignment_valid) {
        return;
    }

    active->source = boot_params->mount_alignment_source;
    active->accel_cal_saved_version =
        boot_params->mount_accel_cal_saved_version;
    active->accel_cal_pose_mask =
        boot_params->mount_accel_cal_pose_mask;
    memcpy(active->accel_bias_q20,
           boot_params->mount_accel_bias_q20,
           sizeof(active->accel_bias_q20));
    memcpy(active->accel_scale_q20,
           boot_params->mount_accel_scale_q20,
           sizeof(active->accel_scale_q20));
    active->loaded_from_persistence = true;
}

bool imu_mount_alignment_load_gate_required(
    bool mount_record_present,
    bool mount_record_rejected,
    bool decoded_mount_loaded)
{
    return mount_record_rejected ||
           (mount_record_present && !decoded_mount_loaded);
}

bool imu_mount_alignment_dependency_gate_required(
    const imu_mount_alignment_active_provenance_t *active,
    const icm_persist_params_t *current_params,
    bool persistence_dependency_mismatch)
{
    if (persistence_dependency_mismatch) {
        return true;
    }
    if (active == NULL || current_params == NULL) {
        return true;
    }
    if (!active->loaded_from_persistence ||
        (active->source != ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL &&
         active->source !=
             ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL)) {
        return false;
    }

    return !current_params->accel_cal_valid ||
           current_params->accel_cal_saved_version !=
               active->accel_cal_saved_version ||
           current_params->accel_cal_pose_mask !=
               active->accel_cal_pose_mask ||
           memcmp(current_params->accel_bias_q20,
                  active->accel_bias_q20,
                  sizeof(active->accel_bias_q20)) != 0 ||
           memcmp(current_params->accel_scale_q20,
                  active->accel_scale_q20,
                  sizeof(active->accel_scale_q20)) != 0;
}

bool imu_mount_alignment_runtime_output_authorized(
    bool active_alignment_valid,
    bool load_gate_required,
    bool dependency_gate_required)
{
    return active_alignment_valid &&
           !load_gate_required &&
           !dependency_gate_required;
}

bool imu_mount_alignment_eeprom_saved_visible(
    bool candidate_ready,
    bool candidate_checked_saved,
    bool durable_record_present,
    bool active_loaded_from_persistence)
{
    if (candidate_ready) {
        return candidate_checked_saved;
    }
    return durable_record_present &&
           active_loaded_from_persistence;
}
