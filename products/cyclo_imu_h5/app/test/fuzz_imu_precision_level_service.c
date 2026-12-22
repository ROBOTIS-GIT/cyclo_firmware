/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Stateful command/update fuzzer for the precision-level coordinator.
 */

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "imu_precision_level_service.h"

#define FUZZ_PI (3.14159265358979323846f)

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

static imu_quatf_t yaw_quaternion(float yaw)
{
    const float half = 0.5f * yaw;

    return (imu_quatf_t){
        cosf(half), 0.0f, 0.0f, sinf(half)
    };
}

static void assert_invariants(
    const imu_precision_level_service_t *service)
{
    imu_mount_alignment_t candidate;

    if (service == NULL ||
        service->state > IMU_PRECISION_LEVEL_STATE_REJECTED ||
        (service->expected_pose != IMU_PRECISION_LEVEL_EXPECTED_NONE &&
         service->expected_pose >= IMU_PRECISION_LEVEL_POSE_COUNT) ||
        (service->captured_mask & UINT8_C(0xe0)) != 0u) {
        abort();
    }
    if (service->state == IMU_PRECISION_LEVEL_STATE_REJECTED &&
        imu_precision_level_service_has_candidate(service)) {
        abort();
    }
    if (imu_precision_level_service_has_candidate(service) &&
        (!imu_precision_level_service_get_candidate(
             service, &candidate) ||
         !imu_mount_alignment_is_valid(&candidate) ||
         service->state != IMU_PRECISION_LEVEL_STATE_CANDIDATE ||
         service->rejection_flags != 0u ||
         service->solver_flags == 0u)) {
        abort();
    }
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
    imu_mount_alignment_capture_config_t config;
    imu_precision_level_service_t service;
    imu_mount_alignment_t identity;
    imu_mount_alignment_stationary_evidence_t evidence;
    uint32_t sample_count = 0u;
    float yaw = 0.0f;

    if (data == NULL || size == 0u) {
        return 0;
    }

    imu_mount_alignment_capture_default_config(&config);
    config.stationary.window_sample_count = 2u;
    config.stationary.enter_dwell_us = 512000u;
    config.stationary.exit_dwell_us = 8000u;
    config.stationary.maximum_dt_us = 10000u;
    config.capture_sample_count = 2u;
    config.timeout_us = 3000000u;
    if (!imu_precision_level_service_init(
            &service, &config, 125u)) {
        abort();
    }
    imu_mount_alignment_init_identity(&identity);
    memset(&evidence, 0, sizeof(evidence));
    evidence.epoch = 1u;
    evidence.initialized = true;

    for (size_t index = 0u; index < size; ++index) {
        const uint8_t value = data[index];
        const uint8_t operation = value & UINT8_C(0x07);

        if (operation == 0u) {
            (void)imu_precision_level_service_begin(
                &service, &identity, 1u, 2u, 3u);
        } else if (operation == 1u) {
            (void)imu_precision_level_service_capture_next(
                &service, &evidence);
        } else if (operation == 2u) {
            (void)imu_precision_level_service_cancel(&service);
        } else if (operation == 3u) {
            (void)imu_precision_level_service_abort_generation_change(
                &service);
        } else {
            imu_precision_level_update_t update;
            const int8_t yaw_step =
                (int8_t)((value >> 4u) & UINT8_C(0x07)) - 3;

            yaw += (float)yaw_step * (FUZZ_PI / 18.0f);
            ++sample_count;
            evidence.completed_window_count = sample_count / 2u;
            evidence.window_sample_count = sample_count % 2u;
            evidence.gyro_mean_norm_rad_s =
                (value & UINT8_C(0x08)) != 0u ? 0.2f : 0.0f;
            evidence.gyro_vibration_rad_s = 0.0f;
            evidence.accel_norm_error_m_s2 = 0.0f;
            evidence.accel_vibration_m_s2 = 0.0f;
            if ((value & UINT8_C(0x80)) != 0u) {
                evidence.epoch += 1u;
            }

            memset(&update, 0, sizeof(update));
            update.specific_force_board_m_s2 =
                (imu_vec3f_t){
                    0.0f, 0.0f,
                    IMU_CORE_STANDARD_GRAVITY_M_S2
                };
            if ((value & UINT8_C(0x40)) != 0u) {
                update.specific_force_board_m_s2.x = NAN;
            }
            update.q_world_from_board = yaw_quaternion(yaw);
            update.stationary_evidence = &evidence;
            update.dt_us =
                (value & UINT8_C(0x20)) != 0u ? 0u : 8000u;
            update.calibration_generation =
                (value & UINT8_C(0x10)) != 0u ? 4u : 1u;
            update.reset_generation = 2u;
            update.estimator_generation = 3u;
            update.source_valid =
                (value & UINT8_C(0x04)) == 0u;
            update.attitude_valid =
                (value & UINT8_C(0x02)) == 0u;
            (void)imu_precision_level_service_update(
                &service, &update);
        }
        assert_invariants(&service);
    }
    return 0;
}
