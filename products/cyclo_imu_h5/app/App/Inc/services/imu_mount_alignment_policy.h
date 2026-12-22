/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Fail-closed authorization policy for the boot-selected mount alignment.
 */

#ifndef IMU_MOUNT_ALIGNMENT_POLICY_H
#define IMU_MOUNT_ALIGNMENT_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#include "icm_persist.h"
#include "imu_core_mount_alignment.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * This snapshot describes only the transform selected at boot. It must not be
 * rewritten when a new reboot-pending mount candidate is saved, otherwise an
 * unrelated later calibration command could accidentally authorize the old
 * transform using the new candidate's provenance.
 */
typedef struct {
    uint8_t source;
    uint16_t accel_cal_saved_version;
    uint8_t accel_cal_pose_mask;
    int32_t accel_bias_q20[3];
    int32_t accel_scale_q20[3];
    bool loaded_from_persistence;
} imu_mount_alignment_active_provenance_t;

/*
 * Immutable, boot-prepared board-to-robot rotation for the 1 kHz data path.
 * The persisted quaternion is normalized and validated once during setup;
 * samples then use this finite-input checked matrix without silently
 * renormalizing configuration on every vector.
 */
typedef struct {
    float matrix[3][3];
    bool valid;
} imu_mount_alignment_runtime_rotation_t;

bool imu_mount_alignment_runtime_rotation_prepare(
    imu_mount_alignment_runtime_rotation_t *runtime,
    const imu_mount_alignment_t *alignment);
bool imu_mount_alignment_runtime_rotation_apply(
    const imu_mount_alignment_runtime_rotation_t *runtime,
    const imu_vec3f_t *board_vector,
    imu_vec3f_t *robot_vector);

void imu_mount_alignment_active_provenance_capture(
    imu_mount_alignment_active_provenance_t *active,
    const icm_persist_params_t *boot_params,
    bool decoded_mount_loaded);

/*
 * An absent optional record authorizes the documented identity default. A
 * present record must be both accepted by persistence and decoded by the
 * runtime; any disagreement is an explicit authorization failure. Global
 * EEPROM scan health is intentionally not an input: it may fault validity,
 * but cannot replace an independently valid mount with identity.
 */
bool imu_mount_alignment_load_gate_required(
    bool mount_record_present,
    bool mount_record_rejected,
    bool decoded_mount_loaded);

/*
 * LEVEL alignment depends on the exact accelerometer calibration captured at
 * boot. MANUAL and identity alignments do not acquire this dependency.
 * persistence_dependency_mismatch is key-specific rejection evidence from
 * boot and therefore remains fail-closed even when no transform was loaded.
 */
bool imu_mount_alignment_dependency_gate_required(
    const imu_mount_alignment_active_provenance_t *active,
    const icm_persist_params_t *current_params,
    bool persistence_dependency_mismatch);

bool imu_mount_alignment_runtime_output_authorized(
    bool active_alignment_valid,
    bool load_gate_required,
    bool dependency_gate_required);

/*
 * EEPROM_SAVED follows the object described by the public state/source: a
 * ready candidate must have been checked-saved itself; otherwise the bit may
 * describe only a boot-selected active record that still exists durably.
 */
bool imu_mount_alignment_eeprom_saved_visible(
    bool candidate_ready,
    bool candidate_checked_saved,
    bool durable_record_present,
    bool active_loaded_from_persistence);

#ifdef __cplusplus
}
#endif

#endif
