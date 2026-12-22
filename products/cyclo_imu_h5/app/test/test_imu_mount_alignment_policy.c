/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_mount_alignment_policy.h"
#include "icm_dxl_ct.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI_F 3.14159265358979323846f

static bool nearly_equal(float left, float right)
{
    return fabsf(left - right) <= 1.0e-5f;
}

static void test_runtime_rotation_is_prepared_once_and_fail_closed(void)
{
    imu_mount_alignment_runtime_rotation_t runtime;
    imu_mount_alignment_runtime_rotation_t unchanged;
    imu_mount_alignment_t alignment;
    imu_vec3f_t input = {1.0f, 2.0f, 3.0f};
    imu_vec3f_t output = {9.0f, 8.0f, 7.0f};
    imu_vec3f_t sentinel;

    memset(&runtime, 0xa5, sizeof(runtime));
    imu_mount_alignment_init_identity(&alignment);
    assert(imu_mount_alignment_runtime_rotation_prepare(
        &runtime, &alignment));
    assert(runtime.valid);
    assert(imu_mount_alignment_runtime_rotation_apply(
        &runtime, &input, &output));
    assert(nearly_equal(output.x, input.x));
    assert(nearly_equal(output.y, input.y));
    assert(nearly_equal(output.z, input.z));

    assert(imu_mount_alignment_from_rpy(
               0.0f, 0.0f, 0.5f * TEST_PI_F, &alignment) ==
           IMU_MOUNT_ALIGNMENT_OK);
    assert(imu_mount_alignment_runtime_rotation_prepare(
        &runtime, &alignment));
    input = (imu_vec3f_t){1.0f, 0.0f, 0.0f};
    assert(imu_mount_alignment_runtime_rotation_apply(
        &runtime, &input, &output));
    assert(nearly_equal(output.x, 0.0f));
    assert(nearly_equal(output.y, 1.0f));
    assert(nearly_equal(output.z, 0.0f));

    unchanged = runtime;
    alignment.q_robot_from_board.w = NAN;
    assert(!imu_mount_alignment_runtime_rotation_prepare(
        &runtime, &alignment));
    assert(memcmp(&runtime, &unchanged, sizeof(runtime)) == 0);

    sentinel = (imu_vec3f_t){11.0f, 12.0f, 13.0f};
    output = sentinel;
    input.x = INFINITY;
    assert(!imu_mount_alignment_runtime_rotation_apply(
        &runtime, &input, &output));
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);
    runtime.valid = false;
    input = (imu_vec3f_t){1.0f, 2.0f, 3.0f};
    assert(!imu_mount_alignment_runtime_rotation_apply(
        &runtime, &input, &output));
    assert(memcmp(&output, &sentinel, sizeof(output)) == 0);
}

static icm_persist_params_t valid_level_params(void)
{
    icm_persist_params_t params;

    memset(&params, 0, sizeof(params));
    params.accel_cal_valid = true;
    params.accel_cal_saved_version = 7u;
    params.accel_cal_pose_mask = 0x3fu;
    params.accel_bias_q20[0] = 101;
    params.accel_bias_q20[1] = -202;
    params.accel_bias_q20[2] = 303;
    params.accel_scale_q20[0] = 1048500;
    params.accel_scale_q20[1] = 1048600;
    params.accel_scale_q20[2] = 1048700;
    params.mount_alignment_valid = true;
    params.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    params.mount_accel_cal_saved_version =
        params.accel_cal_saved_version;
    params.mount_accel_cal_pose_mask =
        params.accel_cal_pose_mask;
    memcpy(params.mount_accel_bias_q20,
           params.accel_bias_q20,
           sizeof(params.mount_accel_bias_q20));
    memcpy(params.mount_accel_scale_q20,
           params.accel_scale_q20,
           sizeof(params.mount_accel_scale_q20));
    return params;
}

static void test_load_gate_is_key_specific_and_fail_closed(void)
{
    assert(!imu_mount_alignment_load_gate_required(
        false, false, false));
    assert(!imu_mount_alignment_load_gate_required(
        true, false, true));
    /*
     * A global scan anomaly is deliberately absent from this policy: an
     * accepted, decoded mount remains selected instead of silently becoming
     * identity. Generic persistence health still faults packet validity.
     */
    assert(!imu_mount_alignment_load_gate_required(
        true, false, true));
    assert(imu_mount_alignment_load_gate_required(
        true, true, false));
    assert(imu_mount_alignment_load_gate_required(
        true, false, false));
    assert(imu_mount_alignment_load_gate_required(
        false, true, false));
}

static void test_level_dependency_uses_boot_selected_snapshot(void)
{
    icm_persist_params_t boot = valid_level_params();
    icm_persist_params_t current = boot;
    imu_mount_alignment_active_provenance_t active;

    imu_mount_alignment_active_provenance_capture(
        &active, &boot, true);
    assert(!imu_mount_alignment_dependency_gate_required(
        &active, &current, false));

    current.accel_bias_q20[1]++;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
    current = boot;
    current.accel_scale_q20[2]--;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
    current = boot;
    current.accel_cal_saved_version++;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
    current = boot;
    current.accel_cal_pose_mask ^= 1u;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
    current = boot;
    current.accel_cal_valid = false;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));

    /*
     * Saving a fresh reboot-pending mount mutates current mount fields. It
     * must not rewrite the active snapshot or authorize the old transform.
     */
    current = boot;
    current.accel_bias_q20[0]++;
    current.mount_accel_bias_q20[0] =
        current.accel_bias_q20[0];
    current.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
}

static void test_manual_alignment_has_no_accel_dependency(void)
{
    icm_persist_params_t boot = valid_level_params();
    icm_persist_params_t current;
    imu_mount_alignment_active_provenance_t active;

    boot.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    imu_mount_alignment_active_provenance_capture(
        &active, &boot, true);
    memset(&current, 0, sizeof(current));
    assert(!imu_mount_alignment_dependency_gate_required(
        &active, &current, false));

    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, true));
}

static void test_precision_level_has_exact_accel_dependency(void)
{
    icm_persist_params_t boot = valid_level_params();
    icm_persist_params_t current = boot;
    imu_mount_alignment_active_provenance_t active;

    boot.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL;
    current = boot;
    imu_mount_alignment_active_provenance_capture(
        &active, &boot, true);
    assert(!imu_mount_alignment_dependency_gate_required(
        &active, &current, false));

    current.accel_bias_q20[0]++;
    assert(imu_mount_alignment_dependency_gate_required(
        &active, &current, false));
}

static void test_runtime_authorization_requires_every_gate(void)
{
    assert(imu_mount_alignment_runtime_output_authorized(
        true, false, false));
    assert(!imu_mount_alignment_runtime_output_authorized(
        false, false, false));
    assert(!imu_mount_alignment_runtime_output_authorized(
        true, true, false));
    assert(!imu_mount_alignment_runtime_output_authorized(
        true, false, true));
    assert(!imu_mount_alignment_runtime_output_authorized(
        true, true, true));
}

static void test_eeprom_saved_visibility_follows_public_object(void)
{
    assert(imu_mount_alignment_eeprom_saved_visible(
        false, false, true, true));
    assert(!imu_mount_alignment_eeprom_saved_visible(
        false, true, false, true));
    assert(!imu_mount_alignment_eeprom_saved_visible(
        false, true, true, false));

    assert(imu_mount_alignment_eeprom_saved_visible(
        true, true, false, false));
    assert(!imu_mount_alignment_eeprom_saved_visible(
        true, false, true, true));
}

static void test_null_policy_inputs_fail_closed(void)
{
    icm_persist_params_t params = valid_level_params();
    imu_mount_alignment_active_provenance_t active;

    memset(&active, 0xa5, sizeof(active));
    imu_mount_alignment_active_provenance_capture(
        &active, NULL, true);
    assert(!active.loaded_from_persistence);
    assert(imu_mount_alignment_dependency_gate_required(
        NULL, &params, false));
    assert(imu_mount_alignment_dependency_gate_required(
        &active, NULL, false));
    imu_mount_alignment_active_provenance_capture(
        NULL, &params, true);
}

int main(void)
{
    test_runtime_rotation_is_prepared_once_and_fail_closed();
    test_load_gate_is_key_specific_and_fail_closed();
    test_level_dependency_uses_boot_selected_snapshot();
    test_manual_alignment_has_no_accel_dependency();
    test_precision_level_has_exact_accel_dependency();
    test_runtime_authorization_requires_every_gate();
    test_eeprom_saved_visibility_follows_public_object();
    test_null_policy_inputs_fail_closed();
    puts("imu mount alignment policy tests: OK");
    return 0;
}
