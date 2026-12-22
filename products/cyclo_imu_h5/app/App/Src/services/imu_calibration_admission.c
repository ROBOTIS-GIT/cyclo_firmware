/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_calibration_admission.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

static uint32_t saturating_increment_u32(uint32_t value)
{
    return value == UINT32_MAX ? UINT32_MAX : value + 1u;
}

static void transaction_cancel(imu_calibration_transaction_t *transaction)
{
    if (transaction != NULL) {
        memset(transaction, 0, sizeof(*transaction));
    }
}

static void transaction_start(imu_calibration_transaction_t *transaction,
                              const imu_calibration_admission_t *admission,
                              bool dirty)
{
    if (transaction == NULL || admission == NULL) {
        return;
    }

    memset(transaction, 0, sizeof(*transaction));
    transaction->active = true;
    transaction->source_bound = admission->observation_initialized;
    if (transaction->source_bound) {
        transaction->start_integrity_generation =
            admission->integrity_generation;
        transaction->start_reset_generation =
            admission->reset_generation;
    }
    transaction->dirty = dirty || admission->generation_exhausted;
}

static void transaction_bind_source(
    imu_calibration_transaction_t *transaction,
    const imu_calibration_admission_t *admission)
{
    if (transaction == NULL || admission == NULL ||
        !transaction->active || transaction->source_bound) {
        return;
    }

    transaction->start_integrity_generation =
        admission->integrity_generation;
    transaction->start_reset_generation = admission->reset_generation;
    transaction->source_bound = true;
}

static bool transaction_complete(
    imu_calibration_transaction_t *transaction,
    const imu_calibration_admission_t *admission)
{
    if (transaction == NULL || admission == NULL ||
        !transaction->active || !transaction->source_bound ||
        transaction->dirty ||
        admission->generation_exhausted ||
        transaction->start_integrity_generation !=
            admission->integrity_generation ||
        transaction->start_reset_generation != admission->reset_generation ||
        admission->last_reject_flags != 0u) {
        if (transaction != NULL) {
            transaction->dirty = true;
        }
        return false;
    }

    transaction->completion_integrity_generation =
        admission->integrity_generation;
    transaction->completion_reset_generation =
        admission->reset_generation;
    transaction->active = false;
    transaction->complete = true;
    return true;
}

static bool transaction_save_allowed(
    const imu_calibration_transaction_t *transaction,
    const imu_calibration_admission_t *admission)
{
    /*
     * Completion freezes the provenance of an immutable calibration result.
     * Later runtime faults must still degrade live IMU outputs, and are
     * retained in reject_flags_latched for diagnosis, but they did not
     * contribute to the completed calibration and therefore cannot revoke
     * its persistence eligibility.
     */
    return transaction != NULL && admission != NULL &&
           transaction->complete && !transaction->active &&
           transaction->source_bound && !transaction->dirty;
}

static void transaction_note_rejection(
    imu_calibration_transaction_t *transaction,
    imu_calibration_reject_flags_t reject_flags)
{
    if (transaction == NULL || reject_flags == 0u ||
        (!transaction->active && !transaction->complete)) {
        return;
    }

    transaction->reject_flags_latched |= reject_flags;
    transaction->rejected_sample_count =
        saturating_increment_u32(
            transaction->rejected_sample_count);
}

static imu_calibration_admission_result_t reject_internal(
    imu_calibration_admission_t *admission,
    imu_calibration_reject_flags_t reject_flags,
    uint32_t reset_generation)
{
    imu_calibration_admission_result_t result;

    memset(&result, 0, sizeof(result));
    if (admission == NULL) {
        result.reject_flags = IMU_CALIBRATION_REJECT_CONFIG;
        return result;
    }

    reject_flags &= IMU_CALIBRATION_REJECT_SAMPLE_MASK;
    admission->reset_generation = reset_generation;
    admission->last_reject_flags = reject_flags;
    if (reject_flags != 0u) {
        transaction_note_rejection(
            &admission->gyro, reject_flags);
        transaction_note_rejection(
            &admission->accel, reject_flags);
        admission->rejected_sample_count =
            saturating_increment_u32(admission->rejected_sample_count);
        if (!admission->rejection_episode_active) {
            if (admission->integrity_generation == UINT32_MAX) {
                admission->generation_exhausted = true;
            } else {
                admission->integrity_generation++;
            }
        }
        admission->rejection_episode_active = true;

        /*
         * Gyro calibration contains only the active averaging window. The
         * caller discards that complete window on this result, so it can be
         * rebound safely to the new integrity generation.
         *
         * Accelerometer calibration retains already captured faces outside its
         * active averaging window. A discontinuity therefore dirties the full
         * six-face transaction until the host explicitly clears and restarts
         * it.
         */
        if (admission->gyro.active) {
            if (admission->observation_initialized) {
                admission->gyro.start_integrity_generation =
                    admission->integrity_generation;
                admission->gyro.start_reset_generation =
                    admission->reset_generation;
                admission->gyro.source_bound = true;
            } else {
                admission->gyro.start_integrity_generation = 0u;
                admission->gyro.start_reset_generation = 0u;
                admission->gyro.source_bound = false;
            }
            admission->gyro.dirty = admission->generation_exhausted;
            admission->gyro.complete = false;
        }
        if (admission->accel.active) {
            if (admission->observation_initialized) {
                admission->accel.start_integrity_generation =
                    admission->integrity_generation;
                admission->accel.start_reset_generation =
                    admission->reset_generation;
                admission->accel.source_bound = true;
            } else {
                admission->accel.start_integrity_generation = 0u;
                admission->accel.start_reset_generation = 0u;
                admission->accel.source_bound = false;
            }
            admission->accel.dirty = true;
            admission->accel.complete = false;
        }
    } else {
        admission->rejection_episode_active = false;
        /*
         * A host may start calibration immediately after boot, before the
         * first sensor observation establishes the driver's reset generation.
         * Bind such transactions only after this observation has passed every
         * integrity check. Faulted first observations take the rejection path
         * above and are never mistaken for a clean provenance baseline.
         */
        transaction_bind_source(&admission->gyro, admission);
        transaction_bind_source(&admission->accel, admission);
    }

    result.reject_flags = reject_flags;
    result.integrity_generation = admission->integrity_generation;
    result.reset_generation = admission->reset_generation;
    result.reset_gyro_evidence = reject_flags != 0u;
    result.reset_accel_evidence = reject_flags != 0u;
    return result;
}

void imu_calibration_admission_init(
    imu_calibration_admission_t *admission)
{
    if (admission == NULL) {
        return;
    }

    memset(admission, 0, sizeof(*admission));
    admission->integrity_generation = 1u;
}

imu_calibration_admission_result_t
imu_calibration_admission_observe(
    imu_calibration_admission_t *admission,
    const imu_calibration_integrity_observation_t *observation)
{
    imu_calibration_reject_flags_t flags = 0u;

    if (admission == NULL || observation == NULL) {
        return reject_internal(
            admission, IMU_CALIBRATION_REJECT_CONFIG, 0u);
    }

    if (!observation->online) {
        flags |= IMU_CALIBRATION_REJECT_OFFLINE;
    }
    if (observation->transfer_error) {
        flags |= IMU_CALIBRATION_REJECT_TRANSFER;
    }
    if (observation->config_error || !observation->expected_chip) {
        flags |= IMU_CALIBRATION_REJECT_CONFIG;
    }
    if (observation->fifo_error) {
        flags |= IMU_CALIBRATION_REJECT_FIFO;
    }
    if (observation->timestamp_fallback ||
        !observation->irq_timestamp_valid ||
        !observation->dma_complete_timestamp_valid) {
        flags |= IMU_CALIBRATION_REJECT_TIMESTAMP;
    }
    if (observation->gyro_clipped) {
        flags |= IMU_CALIBRATION_REJECT_GYRO_CLIPPED;
    }
    if (observation->accel_clipped) {
        flags |= IMU_CALIBRATION_REJECT_ACCEL_CLIPPED;
    }

    if (admission->observation_initialized) {
        if (observation->bad_transfer_count !=
            admission->bad_transfer_count) {
            flags |= IMU_CALIBRATION_REJECT_TRANSFER;
        }
        if (observation->config_error_count !=
            admission->config_error_count) {
            flags |= IMU_CALIBRATION_REJECT_CONFIG;
        }
        if (observation->fifo_overflow_count !=
            admission->fifo_overflow_count) {
            flags |= IMU_CALIBRATION_REJECT_FIFO_OVERFLOW;
        }
        if (observation->fifo_reset_count !=
                admission->fifo_reset_count ||
            observation->fifo_skipped_sample_count !=
                admission->fifo_skipped_sample_count ||
            observation->reset_generation != admission->reset_generation) {
            flags |= IMU_CALIBRATION_REJECT_FIFO_GAP;
        }
        if (observation->fifo_invalid_timestamp_count !=
            admission->fifo_invalid_timestamp_count) {
            flags |= IMU_CALIBRATION_REJECT_TIMESTAMP;
        }
    }

    admission->bad_transfer_count = observation->bad_transfer_count;
    admission->config_error_count = observation->config_error_count;
    admission->fifo_overflow_count = observation->fifo_overflow_count;
    admission->fifo_reset_count = observation->fifo_reset_count;
    admission->fifo_invalid_timestamp_count =
        observation->fifo_invalid_timestamp_count;
    admission->fifo_skipped_sample_count =
        observation->fifo_skipped_sample_count;
    admission->observation_initialized = true;

    return reject_internal(
        admission, flags, observation->reset_generation);
}

imu_calibration_admission_result_t
imu_calibration_admission_reject(
    imu_calibration_admission_t *admission,
    imu_calibration_reject_flags_t reject_flags)
{
    const uint32_t reset_generation =
        admission != NULL ? admission->reset_generation : 0u;

    return reject_internal(admission, reject_flags, reset_generation);
}

void imu_calibration_admission_start_gyro(
    imu_calibration_admission_t *admission)
{
    if (admission != NULL) {
        transaction_start(&admission->gyro, admission, false);
    }
}

void imu_calibration_admission_cancel_gyro(
    imu_calibration_admission_t *admission)
{
    if (admission != NULL) {
        transaction_cancel(&admission->gyro);
    }
}

bool imu_calibration_admission_complete_gyro(
    imu_calibration_admission_t *admission)
{
    return admission != NULL &&
           transaction_complete(&admission->gyro, admission);
}

bool imu_calibration_admission_gyro_save_allowed(
    const imu_calibration_admission_t *admission)
{
    return admission != NULL &&
           transaction_save_allowed(&admission->gyro, admission);
}

void imu_calibration_admission_start_accel(
    imu_calibration_admission_t *admission,
    bool existing_pose_evidence)
{
    if (admission == NULL || admission->accel.active) {
        return;
    }

    transaction_start(
        &admission->accel, admission, existing_pose_evidence);
}

void imu_calibration_admission_cancel_accel(
    imu_calibration_admission_t *admission)
{
    if (admission != NULL) {
        transaction_cancel(&admission->accel);
    }
}

bool imu_calibration_admission_accel_completion_allowed(
    const imu_calibration_admission_t *admission)
{
    return admission != NULL && admission->accel.active &&
           admission->accel.source_bound && !admission->accel.dirty &&
           !admission->generation_exhausted &&
           admission->last_reject_flags == 0u &&
           admission->accel.start_integrity_generation ==
               admission->integrity_generation &&
           admission->accel.start_reset_generation ==
               admission->reset_generation;
}

bool imu_calibration_admission_complete_accel(
    imu_calibration_admission_t *admission)
{
    return admission != NULL &&
           transaction_complete(&admission->accel, admission);
}

bool imu_calibration_admission_accel_save_allowed(
    const imu_calibration_admission_t *admission)
{
    return admission != NULL &&
           transaction_save_allowed(&admission->accel, admission);
}
