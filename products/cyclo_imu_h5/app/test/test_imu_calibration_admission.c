/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_accel_calibration.h"
#include "imu_calibration_admission.h"
#include "imu_gyro_calibration.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef enum {
    FAULT_TIMESTAMP_FALLBACK = 0,
    FAULT_IRQ_TIMESTAMP_INVALID,
    FAULT_DMA_TIMESTAMP_INVALID,
    FAULT_TIMESTAMP_COUNTER,
    FAULT_RESET_GENERATION,
    FAULT_FIFO_RESET,
    FAULT_FIFO_SKIP,
    FAULT_FIFO_OVERFLOW,
    FAULT_FIFO_STATUS,
    FAULT_TRANSFER_STATUS,
    FAULT_TRANSFER_COUNTER,
    FAULT_CONFIG_STATUS,
    FAULT_CONFIG_COUNTER,
    FAULT_WRONG_CHIP,
    FAULT_GYRO_CLIP,
    FAULT_ACCEL_CLIP,
    FAULT_OFFLINE
} fault_case_t;

static void require_true(int condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static imu_calibration_integrity_observation_t clean_observation(void)
{
    imu_calibration_integrity_observation_t observation = {
        .online = true,
        .expected_chip = true,
        .irq_timestamp_valid = true,
        .dma_complete_timestamp_valid = true,
        .reset_generation = 7u,
    };

    return observation;
}

static imu_calibration_reject_flags_t inject_fault(
    imu_calibration_integrity_observation_t *observation,
    fault_case_t fault)
{
    switch (fault) {
    case FAULT_TIMESTAMP_FALLBACK:
        observation->timestamp_fallback = true;
        return IMU_CALIBRATION_REJECT_TIMESTAMP;
    case FAULT_IRQ_TIMESTAMP_INVALID:
        observation->irq_timestamp_valid = false;
        return IMU_CALIBRATION_REJECT_TIMESTAMP;
    case FAULT_DMA_TIMESTAMP_INVALID:
        observation->dma_complete_timestamp_valid = false;
        return IMU_CALIBRATION_REJECT_TIMESTAMP;
    case FAULT_TIMESTAMP_COUNTER:
        observation->fifo_invalid_timestamp_count++;
        return IMU_CALIBRATION_REJECT_TIMESTAMP;
    case FAULT_RESET_GENERATION:
        observation->reset_generation++;
        return IMU_CALIBRATION_REJECT_FIFO_GAP;
    case FAULT_FIFO_RESET:
        observation->fifo_reset_count++;
        return IMU_CALIBRATION_REJECT_FIFO_GAP;
    case FAULT_FIFO_SKIP:
        observation->fifo_skipped_sample_count++;
        return IMU_CALIBRATION_REJECT_FIFO_GAP;
    case FAULT_FIFO_OVERFLOW:
        observation->fifo_overflow_count++;
        return IMU_CALIBRATION_REJECT_FIFO_OVERFLOW;
    case FAULT_FIFO_STATUS:
        observation->fifo_error = true;
        return IMU_CALIBRATION_REJECT_FIFO;
    case FAULT_TRANSFER_STATUS:
        observation->transfer_error = true;
        return IMU_CALIBRATION_REJECT_TRANSFER;
    case FAULT_TRANSFER_COUNTER:
        observation->bad_transfer_count++;
        return IMU_CALIBRATION_REJECT_TRANSFER;
    case FAULT_CONFIG_STATUS:
        observation->config_error = true;
        return IMU_CALIBRATION_REJECT_CONFIG;
    case FAULT_CONFIG_COUNTER:
        observation->config_error_count++;
        return IMU_CALIBRATION_REJECT_CONFIG;
    case FAULT_WRONG_CHIP:
        observation->expected_chip = false;
        return IMU_CALIBRATION_REJECT_CONFIG;
    case FAULT_GYRO_CLIP:
        observation->gyro_clipped = true;
        return IMU_CALIBRATION_REJECT_GYRO_CLIPPED;
    case FAULT_ACCEL_CLIP:
        observation->accel_clipped = true;
        return IMU_CALIBRATION_REJECT_ACCEL_CLIPPED;
    case FAULT_OFFLINE:
        observation->online = false;
        return IMU_CALIBRATION_REJECT_OFFLINE;
    default:
        return IMU_CALIBRATION_REJECT_CONFIG;
    }
}

static void seed_active_evidence(imu_gyro_calibration_t *gyro,
                                 imu_accel_calibration_t *accel)
{
    imu_gyro_calibration_init(gyro);
    imu_gyro_calibration_start(gyro);
    imu_accel_calibration_init(accel);
    require_true(
        imu_accel_calibration_start_pose(
            accel, IMU_ACCEL_CAL_POSE_POS_Z),
        "start active accel evidence");

    for (uint32_t sample = 1u; sample <= 10u; sample++) {
        const uint32_t timestamp_us = sample * 1000u;

        (void)imu_gyro_calibration_update(
            gyro, 0.01f, -0.02f, 0.03f,
            0.0f, 0.0f, 1.0f, false, timestamp_us);
        (void)imu_accel_calibration_update(
            accel, 0.0f, 0.0f, 1.0f,
            0.01f, -0.02f, 0.03f,
            false, true, timestamp_us);
    }

    require_true(
        imu_gyro_calibration_get_sample_count(gyro) == 10u,
        "gyro evidence seeded");
    require_true(
        imu_accel_calibration_get_sample_count(accel) == 10u,
        "accel evidence seeded");
}

static void test_fault_matrix_resets_active_evidence(void)
{
    for (fault_case_t fault = FAULT_TIMESTAMP_FALLBACK;
         fault <= FAULT_OFFLINE;
         fault = (fault_case_t)(fault + 1)) {
        imu_calibration_admission_t admission;
        imu_calibration_integrity_observation_t observation =
            clean_observation();
        imu_calibration_admission_result_t result;
        imu_gyro_calibration_t gyro;
        imu_accel_calibration_t accel;
        imu_calibration_reject_flags_t expected;

        imu_calibration_admission_init(&admission);
        result = imu_calibration_admission_observe(
            &admission, &observation);
        require_true(result.reject_flags == 0u, "clean baseline accepted");
        imu_calibration_admission_start_gyro(&admission);
        imu_calibration_admission_start_accel(&admission, false);
        seed_active_evidence(&gyro, &accel);

        expected = inject_fault(&observation, fault);
        result = imu_calibration_admission_observe(
            &admission, &observation);
        require_true(
            (result.reject_flags & expected) == expected,
            "fault category classified");
        require_true(
            result.reset_gyro_evidence &&
                result.reset_accel_evidence,
            "fault rejects both calibration inputs");

        imu_gyro_calibration_reset_evidence(&gyro);
        imu_accel_calibration_reset_evidence(&accel);
        require_true(
            imu_gyro_calibration_get_sample_count(&gyro) == 0u,
            "fault clears gyro evidence");
        require_true(
            imu_accel_calibration_get_sample_count(&accel) == 0u,
            "fault clears accel evidence");
        require_true(
            (imu_gyro_calibration_get_status(&gyro) &
             IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u,
            "gyro calibration remains active after evidence reset");
        require_true(
            (imu_accel_calibration_get_status(&accel) &
             IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u,
            "accel pose remains active after evidence reset");
        require_true(
            !imu_calibration_admission_accel_completion_allowed(
                &admission),
            "fault dirties complete accel transaction");
        require_true(
            !imu_calibration_admission_gyro_save_allowed(&admission) &&
                !imu_calibration_admission_accel_save_allowed(
                    &admission),
            "fault cannot be saved");
        require_true(
            (admission.gyro.reject_flags_latched & expected) ==
                    expected &&
                admission.gyro.rejected_sample_count == 1u,
            "active gyro transaction latches rejection evidence");
        require_true(
            (admission.accel.reject_flags_latched & expected) ==
                    expected &&
                admission.accel.rejected_sample_count == 1u,
            "active accel transaction latches rejection evidence");
    }
}

static void test_rejection_episode_advances_generation_once(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t first;
    imu_calibration_admission_result_t repeated;
    imu_calibration_admission_result_t recovered;

    imu_calibration_admission_init(&admission);
    (void)imu_calibration_admission_observe(&admission, &observation);
    observation.timestamp_fallback = true;
    first = imu_calibration_admission_observe(
        &admission, &observation);
    repeated = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        first.integrity_generation == repeated.integrity_generation,
        "one sustained rejection episode advances one generation");

    observation.timestamp_fallback = false;
    recovered = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        recovered.reject_flags == 0u,
        "clean sample closes rejection episode");
}

static void test_clean_gyro_completion_freezes_save_provenance(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_gyro_calibration_t gyro;
    uint8_t status = 0u;

    imu_calibration_admission_init(&admission);
    (void)imu_calibration_admission_observe(&admission, &observation);
    imu_calibration_admission_start_gyro(&admission);
    imu_gyro_calibration_init(&gyro);
    imu_gyro_calibration_start(&gyro);

    for (uint32_t sample = 1u; sample <= 1024u; sample++) {
        imu_calibration_admission_result_t result =
            imu_calibration_admission_observe(
                &admission, &observation);

        require_true(result.reject_flags == 0u, "clean gyro sample");
        status = imu_gyro_calibration_update(
            &gyro, 0.01f, -0.02f, 0.03f,
            0.0f, 0.0f, 1.0f, false, sample * 1000u);
    }

    require_true(
        (status & IMU_GYRO_CAL_STATUS_VALID) != 0u,
        "clean gyro window completes");
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "clean gyro completion receives provenance");
    require_true(
        imu_calibration_admission_gyro_save_allowed(&admission),
        "clean current-generation gyro completion is saveable");

    observation.timestamp_fallback = true;
    (void)imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        imu_calibration_admission_gyro_save_allowed(&admission),
        "fault after completion preserves qualified gyro result");
    require_true(
        admission.gyro.completion_integrity_generation !=
            admission.integrity_generation,
        "runtime generation advances after gyro completion");
    require_true(
        admission.gyro.reject_flags_latched ==
            IMU_CALIBRATION_REJECT_TIMESTAMP &&
            admission.gyro.rejected_sample_count == 1u,
        "post-completion gyro fault remains diagnosable");
}

static void pose_sample(uint8_t pose, float sample_g[3])
{
    sample_g[0] = 0.0f;
    sample_g[1] = 0.0f;
    sample_g[2] = 0.0f;
    switch (pose) {
    case IMU_ACCEL_CAL_POSE_POS_X:
        sample_g[0] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_X:
        sample_g[0] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Y:
        sample_g[1] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Y:
        sample_g[1] = -1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_POS_Z:
        sample_g[2] = 1.0f;
        break;
    case IMU_ACCEL_CAL_POSE_NEG_Z:
        sample_g[2] = -1.0f;
        break;
    default:
        break;
    }
}

static void test_clean_six_face_completion(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_accel_calibration_t accel;
    uint32_t timestamp_us = 0u;

    imu_calibration_admission_init(&admission);
    (void)imu_calibration_admission_observe(&admission, &observation);
    imu_accel_calibration_init(&accel);
    imu_calibration_admission_start_accel(&admission, false);

    for (uint8_t pose = IMU_ACCEL_CAL_POSE_POS_X;
         pose <= IMU_ACCEL_CAL_POSE_NEG_Z;
         pose++) {
        float sample_g[3];

        pose_sample(pose, sample_g);
        require_true(
            imu_accel_calibration_start_pose(&accel, pose),
            "start clean accel face");
        for (uint32_t sample = 0u; sample < 1024u; sample++) {
            imu_calibration_admission_result_t result;

            timestamp_us += 1000u;
            result = imu_calibration_admission_observe(
                &admission, &observation);
            require_true(
                result.reject_flags == 0u, "clean accel sample");
            (void)imu_accel_calibration_update(
                &accel, sample_g[0], sample_g[1], sample_g[2],
                0.0f, 0.0f, 0.0f, false, true, timestamp_us);
        }
    }

    require_true(
        imu_calibration_admission_accel_completion_allowed(
            &admission),
        "clean six-face transaction may solve");
    require_true(
        imu_accel_calibration_solve(&accel),
        "clean six-face values solve");
    require_true(
        imu_calibration_admission_complete_accel(&admission),
        "clean accel solve receives provenance");
    require_true(
        imu_calibration_admission_accel_save_allowed(&admission),
        "clean current-generation accel result is saveable");

    observation.reset_generation++;
    (void)imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        imu_calibration_admission_accel_save_allowed(&admission),
        "reset after completion preserves qualified accel result");
    require_true(
        admission.accel.completion_reset_generation !=
            admission.reset_generation,
        "runtime reset generation advances after accel completion");
    require_true(
        admission.accel.reject_flags_latched ==
            IMU_CALIBRATION_REJECT_FIFO_GAP &&
            admission.accel.rejected_sample_count == 1u,
        "post-completion accel fault remains diagnosable");
}

static void test_fault_dirties_retained_accel_faces(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();

    imu_calibration_admission_init(&admission);
    (void)imu_calibration_admission_observe(&admission, &observation);
    imu_calibration_admission_start_accel(&admission, false);

    observation.fifo_skipped_sample_count++;
    (void)imu_calibration_admission_observe(
        &admission, &observation);
    observation.fifo_skipped_sample_count =
        admission.fifo_skipped_sample_count;
    (void)imu_calibration_admission_observe(
        &admission, &observation);

    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "gap keeps retained-face transaction dirty after recovery");
    require_true(
        !imu_calibration_admission_complete_accel(&admission),
        "dirty accel transaction cannot complete");

    imu_calibration_admission_cancel_accel(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    require_true(
        imu_calibration_admission_accel_completion_allowed(
            &admission),
        "explicit clear/restart establishes a clean accel transaction");
}

static void test_prebaseline_clean_first_sample_binds_transactions(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;

    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);

    require_true(
        !admission.gyro.source_bound &&
            !admission.accel.source_bound,
        "prebaseline transactions wait for source generation");

    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        result.reject_flags == 0u,
        "clean first observation accepted");
    require_true(
        admission.gyro.source_bound &&
            admission.accel.source_bound,
        "clean first observation binds both transactions");
    require_true(
        admission.gyro.start_reset_generation ==
                observation.reset_generation &&
            admission.accel.start_reset_generation ==
                observation.reset_generation,
        "transactions bind real boot reset generation");
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "prebaseline gyro transaction can complete after clean bind");
    require_true(
        imu_calibration_admission_accel_completion_allowed(
            &admission),
        "prebaseline accel transaction can solve after clean bind");
    require_true(
        imu_calibration_admission_complete_accel(&admission),
        "prebaseline accel transaction can complete after clean bind");
    require_true(
        imu_calibration_admission_gyro_save_allowed(&admission) &&
            imu_calibration_admission_accel_save_allowed(
                &admission),
        "clean first-sample transactions are saveable");
}

static void test_prebaseline_fault_first_sample_rejects_transactions(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;

    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);

    observation.timestamp_fallback = true;
    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        (result.reject_flags & IMU_CALIBRATION_REJECT_TIMESTAMP) !=
            0u,
        "faulty first observation is rejected");
    require_true(
        result.reset_gyro_evidence &&
            result.reset_accel_evidence,
        "faulty first observation resets both evidence windows");
    require_true(
        admission.gyro.source_bound &&
            admission.accel.source_bound,
        "fault path records the observed reset generation");
    require_true(
        admission.gyro.active &&
            !imu_calibration_admission_gyro_save_allowed(
                &admission),
        "gyro remains active and unsaveable after faulty first observation");
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "faulty first observation dirties accel transaction");

    observation.timestamp_fallback = false;
    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        result.reject_flags == 0u,
        "clean observation recovers gyro admission");
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "gyro may complete after its reset evidence window is rebuilt");
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "accel remains dirty because retained faces span the fault");

    imu_calibration_admission_cancel_accel(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    require_true(
        imu_calibration_admission_accel_completion_allowed(
            &admission),
        "explicit accel restart clears first-observation fault");
}

static void test_prebaseline_out_of_band_reject_waits_for_source(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;

    observation.reset_generation = 1u;
    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);

    result = imu_calibration_admission_reject(
        &admission, IMU_CALIBRATION_REJECT_OFFLINE);
    require_true(
        result.reject_flags == IMU_CALIBRATION_REJECT_OFFLINE &&
            result.reset_gyro_evidence &&
            result.reset_accel_evidence &&
            result.integrity_generation == 2u,
        "prebaseline explicit rejection advances integrity and resets evidence");
    require_true(
        !admission.observation_initialized &&
            !admission.gyro.source_bound &&
            !admission.accel.source_bound,
        "out-of-band rejection cannot bind placeholder source generation");
    require_true(
        admission.gyro.start_reset_generation == 0u &&
            admission.accel.start_reset_generation == 0u,
        "placeholder reset generation is not transaction provenance");
    require_true(
        admission.accel.dirty,
        "out-of-band rejection dirties retained-face transaction");

    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        result.reject_flags == 0u,
        "first real clean observation accepted after explicit rejection");
    require_true(
        admission.gyro.source_bound &&
            admission.gyro.start_reset_generation == 1u,
        "gyro binds the first real reset generation");
    require_true(
        imu_calibration_admission_complete_gyro(&admission) &&
            imu_calibration_admission_gyro_save_allowed(
                &admission),
        "rebuilt clean gyro window may complete and save");
    require_true(
        admission.accel.source_bound &&
            admission.accel.start_reset_generation == 1u &&
            admission.accel.dirty &&
            !imu_calibration_admission_accel_completion_allowed(
                &admission) &&
            !imu_calibration_admission_accel_save_allowed(
                &admission),
        "accelerometer remains dirty and unsaveable after source binding");
}

static void test_prebaseline_out_of_band_then_faulted_observation(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;

    observation.reset_generation = 3u;
    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    (void)imu_calibration_admission_reject(
        &admission, IMU_CALIBRATION_REJECT_OFFLINE);

    observation.timestamp_fallback = true;
    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        (result.reject_flags & IMU_CALIBRATION_REJECT_TIMESTAMP) !=
                0u &&
            result.reset_gyro_evidence &&
            result.reset_accel_evidence,
        "faulted first real observation follows normal rejection path");
    require_true(
        admission.gyro.source_bound &&
            admission.accel.source_bound &&
            admission.gyro.start_reset_generation == 3u &&
            admission.accel.start_reset_generation == 3u,
        "faulted real observation binds its real reset generation");
    require_true(
        !imu_calibration_admission_gyro_save_allowed(&admission) &&
            !imu_calibration_admission_accel_completion_allowed(
                &admission),
        "faulted first real observation cannot produce calibration output");

    observation.timestamp_fallback = false;
    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        result.reject_flags == 0u &&
            imu_calibration_admission_complete_gyro(&admission),
        "gyro may recover after rebuilding a clean evidence window");
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "accelerometer stays dirty across first-observation fault");
}

static imu_calibration_admission_t initialized_admission(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;

    imu_calibration_admission_init(&admission);
    result = imu_calibration_admission_observe(
        &admission, &observation);
    require_true(
        result.reject_flags == 0u,
        "initialized admission has a clean observation");
    return admission;
}

static void test_public_api_null_invalid_and_cancel_paths(void)
{
    imu_calibration_admission_t admission;
    imu_calibration_integrity_observation_t observation =
        clean_observation();
    imu_calibration_admission_result_t result;
    uint32_t accel_start_generation;

    imu_calibration_admission_init(NULL);
    result = imu_calibration_admission_observe(NULL, &observation);
    require_true(
        result.reject_flags == IMU_CALIBRATION_REJECT_CONFIG,
        "null admission observation fails closed");

    imu_calibration_admission_init(&admission);
    result = imu_calibration_admission_observe(&admission, NULL);
    require_true(
        result.reject_flags == IMU_CALIBRATION_REJECT_CONFIG &&
            result.reset_gyro_evidence &&
            result.reset_accel_evidence,
        "null observation rejects calibration evidence");

    result = imu_calibration_admission_reject(
        NULL, IMU_CALIBRATION_REJECT_TIMESTAMP);
    require_true(
        result.reject_flags == IMU_CALIBRATION_REJECT_CONFIG,
        "null explicit rejection fails closed");

    admission = initialized_admission();
    result = imu_calibration_admission_reject(
        &admission, UINT32_C(1) << 31);
    require_true(
        result.reject_flags == 0u &&
            !result.reset_gyro_evidence &&
            !result.reset_accel_evidence,
        "unknown rejection bits cannot create an invalid state");

    imu_calibration_admission_start_gyro(NULL);
    imu_calibration_admission_cancel_gyro(NULL);
    imu_calibration_admission_start_accel(NULL, false);
    imu_calibration_admission_cancel_accel(NULL);
    require_true(
        !imu_calibration_admission_complete_gyro(NULL) &&
            !imu_calibration_admission_gyro_save_allowed(NULL) &&
            !imu_calibration_admission_accel_completion_allowed(NULL) &&
            !imu_calibration_admission_complete_accel(NULL) &&
            !imu_calibration_admission_accel_save_allowed(NULL),
        "null transaction APIs fail closed");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_cancel_gyro(&admission);
    require_true(
        !admission.gyro.active &&
            !imu_calibration_admission_complete_gyro(&admission),
        "cancelled gyro transaction cannot complete");

    imu_calibration_admission_start_accel(&admission, false);
    accel_start_generation =
        admission.accel.start_integrity_generation;
    imu_calibration_admission_start_accel(&admission, true);
    require_true(
        admission.accel.active &&
            !admission.accel.dirty &&
            admission.accel.start_integrity_generation ==
                accel_start_generation,
        "active accel transaction cannot be silently restarted");
    imu_calibration_admission_cancel_accel(&admission);
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "cancelled accel transaction cannot solve");
}

static void test_generation_exhaustion_is_fail_closed(void)
{
    imu_calibration_admission_t admission =
        initialized_admission();
    imu_calibration_admission_result_t result;

    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    admission.integrity_generation = UINT32_MAX;
    admission.rejected_sample_count = UINT32_MAX;
    admission.rejection_episode_active = false;

    result = imu_calibration_admission_reject(
        &admission, IMU_CALIBRATION_REJECT_TIMESTAMP);
    require_true(
        result.reject_flags == IMU_CALIBRATION_REJECT_TIMESTAMP &&
            result.integrity_generation == UINT32_MAX &&
            admission.rejected_sample_count == UINT32_MAX,
        "generation and rejection counters saturate without wrapping");
    require_true(
        admission.generation_exhausted &&
            admission.gyro.dirty &&
            admission.accel.dirty,
        "generation exhaustion dirties every active transaction");

    admission = initialized_admission();
    admission.generation_exhausted = true;
    imu_calibration_admission_start_gyro(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    require_true(
        admission.gyro.dirty && admission.accel.dirty &&
            !imu_calibration_admission_complete_gyro(&admission) &&
            !imu_calibration_admission_accel_completion_allowed(
                &admission),
        "new transactions cannot bypass exhausted provenance");
}

static void test_transaction_generation_guards(void)
{
    imu_calibration_admission_t admission;

    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        !imu_calibration_admission_complete_gyro(&admission),
        "unbound gyro transaction cannot complete");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    admission.generation_exhausted = true;
    require_true(
        !imu_calibration_admission_complete_gyro(&admission),
        "exhausted gyro transaction cannot complete");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    admission.integrity_generation++;
    require_true(
        !imu_calibration_admission_complete_gyro(&admission),
        "gyro integrity-generation mismatch fails closed");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    admission.reset_generation++;
    require_true(
        !imu_calibration_admission_complete_gyro(&admission),
        "gyro reset-generation mismatch fails closed");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    admission.last_reject_flags = IMU_CALIBRATION_REJECT_FIFO_GAP;
    require_true(
        !imu_calibration_admission_complete_gyro(&admission),
        "gyro cannot complete while a rejection is active");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        imu_calibration_admission_complete_gyro(&admission) &&
            !imu_calibration_admission_complete_gyro(&admission),
        "completed gyro transaction cannot complete twice");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, true);
    require_true(
        admission.accel.dirty &&
            !imu_calibration_admission_accel_completion_allowed(
                &admission) &&
            !imu_calibration_admission_complete_accel(&admission),
        "existing untracked accel faces dirty a new transaction");
}

static void test_accel_completion_generation_guards(void)
{
    imu_calibration_admission_t admission;

    imu_calibration_admission_init(&admission);
    imu_calibration_admission_start_accel(&admission, false);
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "unbound accel transaction cannot solve");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, false);
    admission.generation_exhausted = true;
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "exhausted accel transaction cannot solve");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, false);
    admission.last_reject_flags = IMU_CALIBRATION_REJECT_FIFO_GAP;
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "accel cannot solve while a rejection is active");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, false);
    admission.integrity_generation++;
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "accel integrity-generation mismatch fails closed");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, false);
    admission.reset_generation++;
    require_true(
        !imu_calibration_admission_accel_completion_allowed(
            &admission),
        "accel reset-generation mismatch fails closed");
}

static void test_save_qualified_snapshot_guards(void)
{
    imu_calibration_admission_t admission;

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "prepare completed gyro transaction");
    admission.gyro.active = true;
    require_true(
        !imu_calibration_admission_gyro_save_allowed(&admission),
        "active gyro transaction cannot be saved");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "prepare source-bound gyro transaction");
    admission.gyro.source_bound = false;
    require_true(
        !imu_calibration_admission_gyro_save_allowed(&admission),
        "unbound completed gyro transaction cannot be saved");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "prepare generation-guarded gyro transaction");
    admission.generation_exhausted = true;
    require_true(
        imu_calibration_admission_gyro_save_allowed(&admission),
        "later generation exhaustion preserves completed gyro provenance");

    admission = initialized_admission();
    imu_calibration_admission_start_gyro(&admission);
    require_true(
        imu_calibration_admission_complete_gyro(&admission),
        "prepare integrity-matched gyro transaction");
    admission.integrity_generation++;
    require_true(
        imu_calibration_admission_gyro_save_allowed(&admission),
        "later gyro integrity generation preserves completed result");

    admission = initialized_admission();
    imu_calibration_admission_start_accel(&admission, false);
    require_true(
        imu_calibration_admission_complete_accel(&admission),
        "prepare reset-matched accel transaction");
    admission.reset_generation++;
    require_true(
        imu_calibration_admission_accel_save_allowed(&admission),
        "later accel reset generation preserves completed result");
}

int main(void)
{
    test_fault_matrix_resets_active_evidence();
    test_rejection_episode_advances_generation_once();
    test_clean_gyro_completion_freezes_save_provenance();
    test_clean_six_face_completion();
    test_fault_dirties_retained_accel_faces();
    test_prebaseline_clean_first_sample_binds_transactions();
    test_prebaseline_fault_first_sample_rejects_transactions();
    test_prebaseline_out_of_band_reject_waits_for_source();
    test_prebaseline_out_of_band_then_faulted_observation();
    test_public_api_null_invalid_and_cancel_paths();
    test_generation_exhaustion_is_fail_closed();
    test_transaction_generation_guards();
    test_accel_completion_generation_guards();
    test_save_qualified_snapshot_guards();
    printf("imu_calibration_admission tests passed\n");
    return 0;
}
