#include "imu_calibration_persistence_policy.h"

#include <assert.h>
#include <stddef.h>

#include "icm_dxl_ct.h"

typedef struct {
    icm_persist_calibration_save_result_t internal;
    uint8_t gyro;
    uint8_t accel;
    uint8_t mount;
    bool quarantines;
    bool storage_failure;
} result_case_t;

int main(void)
{
    static const result_case_t cases[] = {
        {ICM_PERSIST_CAL_SAVE_OK,
         ICM_GYRO_CAL_RESULT_OK,
         ICM_ACCEL_CAL_RESULT_OK,
         ICM_MOUNT_RESULT_OK,
         false, false},
        {ICM_PERSIST_CAL_SAVE_NOT_READY,
         ICM_GYRO_CAL_RESULT_PERSIST_NOT_READY,
         ICM_ACCEL_CAL_RESULT_PERSIST_NOT_READY,
         ICM_MOUNT_RESULT_PERSIST_NOT_READY,
         false, false},
        {ICM_PERSIST_CAL_SAVE_INVALID_RECORD,
         ICM_GYRO_CAL_RESULT_PERSIST_INVALID_RECORD,
         ICM_ACCEL_CAL_RESULT_PERSIST_INVALID_RECORD,
         ICM_MOUNT_RESULT_INVALID_CANDIDATE,
         false, false},
        {ICM_PERSIST_CAL_SAVE_WRITE_FAILED,
         ICM_GYRO_CAL_RESULT_PERSIST_WRITE_FAILED,
         ICM_ACCEL_CAL_RESULT_PERSIST_WRITE_FAILED,
         ICM_MOUNT_RESULT_PERSIST_WRITE_FAILED,
         false, true},
        {ICM_PERSIST_CAL_SAVE_WRITE_FAILED_QUARANTINED,
         ICM_GYRO_CAL_RESULT_PERSIST_WRITE_FAILED,
         ICM_ACCEL_CAL_RESULT_PERSIST_WRITE_FAILED,
         ICM_MOUNT_RESULT_PERSIST_WRITE_FAILED,
         true, true},
        {ICM_PERSIST_CAL_SAVE_READBACK_FAILED,
         ICM_GYRO_CAL_RESULT_PERSIST_READBACK_FAILED,
         ICM_ACCEL_CAL_RESULT_PERSIST_READBACK_FAILED,
         ICM_MOUNT_RESULT_PERSIST_READBACK_FAILED,
         true, true},
        {ICM_PERSIST_CAL_SAVE_READBACK_LENGTH_MISMATCH,
         ICM_GYRO_CAL_RESULT_PERSIST_LENGTH_MISMATCH,
         ICM_ACCEL_CAL_RESULT_PERSIST_LENGTH_MISMATCH,
         ICM_MOUNT_RESULT_PERSIST_LENGTH_MISMATCH,
         true, true},
        {ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID,
         ICM_GYRO_CAL_RESULT_PERSIST_SEMANTIC_INVALID,
         ICM_ACCEL_CAL_RESULT_PERSIST_SEMANTIC_INVALID,
         ICM_MOUNT_RESULT_PERSIST_SEMANTIC_INVALID,
         true, true},
        {ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH,
         ICM_GYRO_CAL_RESULT_PERSIST_DATA_MISMATCH,
         ICM_ACCEL_CAL_RESULT_PERSIST_DATA_MISMATCH,
         ICM_MOUNT_RESULT_PERSIST_DATA_MISMATCH,
         true, true},
        {ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED,
         ICM_GYRO_CAL_RESULT_PERSIST_INVALIDATION_FAILED,
         ICM_ACCEL_CAL_RESULT_PERSIST_INVALIDATION_FAILED,
         ICM_MOUNT_RESULT_PERSIST_INVALIDATION_FAILED,
         true, true},
    };

    for (size_t index = 0u;
         index < sizeof(cases) / sizeof(cases[0]);
         ++index) {
        assert(imu_calibration_persist_gyro_result_to_public(
                   cases[index].internal) == cases[index].gyro);
        assert(imu_calibration_persist_accel_result_to_public(
                   cases[index].internal) == cases[index].accel);
        assert(imu_calibration_persist_mount_result_to_public(
                   cases[index].internal) == cases[index].mount);
        assert(imu_calibration_persist_result_quarantines_key(
                   cases[index].internal) == cases[index].quarantines);
        assert(imu_calibration_persist_result_is_storage_failure(
                   cases[index].internal) == cases[index].storage_failure);
    }

    assert(imu_calibration_persist_gyro_result_to_public(
               (icm_persist_calibration_save_result_t)255) ==
           ICM_GYRO_CAL_RESULT_PERSIST_READBACK_FAILED);
    assert(imu_calibration_persist_accel_result_to_public(
               (icm_persist_calibration_save_result_t)255) ==
           ICM_ACCEL_CAL_RESULT_PERSIST_READBACK_FAILED);
    assert(imu_calibration_persist_mount_result_to_public(
               (icm_persist_calibration_save_result_t)255) ==
           ICM_MOUNT_RESULT_PERSIST_READBACK_FAILED);

    return 0;
}
