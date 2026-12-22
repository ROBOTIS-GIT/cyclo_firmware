/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm_imu_public_contract.h"

#include <assert.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "icm_dxl_ct.h"

int main(void)
{
    imu_pipeline_output_t output;
    const imu_pipeline_validity_t all_internal_validity =
        IMU_PIPELINE_VALID_RAW |
        IMU_PIPELINE_VALID_CALIBRATED |
        IMU_PIPELINE_VALID_INCREMENTS |
        IMU_PIPELINE_VALID_ATTITUDE |
        IMU_PIPELINE_VALID_TIME_SYNC |
        IMU_PIPELINE_VALID_TEMPERATURE |
        IMU_PIPELINE_VALID_YAW_RELATIVE |
        IMU_PIPELINE_VALID_DELTA_ANGLE |
        IMU_PIPELINE_VALID_DELTA_VELOCITY |
        IMU_PIPELINE_VALID_GRAVITY_AIDED |
        IMU_PIPELINE_VALID_ATTITUDE_COASTING;
    const uint32_t all_public_validity =
        ICM_IMU_VALIDITY_RAW_SAMPLE |
        ICM_IMU_VALIDITY_CALIBRATED |
        ICM_IMU_VALIDITY_INCREMENTS |
        ICM_IMU_VALIDITY_ATTITUDE |
        ICM_IMU_VALIDITY_TIME_SYNC |
        ICM_IMU_VALIDITY_TEMPERATURE |
        ICM_IMU_VALIDITY_YAW_RELATIVE |
        ICM_IMU_VALIDITY_DELTA_ANGLE |
        ICM_IMU_VALIDITY_DELTA_VELOCITY |
        ICM_IMU_VALIDITY_GRAVITY_AIDED |
        ICM_IMU_VALIDITY_ATTITUDE_COASTING;
    const imu_faults_t representative_faults =
        IMU_FAULT_SELF_TEST |
        IMU_FAULT_COMMUNICATION |
        IMU_FAULT_FIFO_GAP |
        IMU_FAULT_FIFO_OVERFLOW |
        IMU_FAULT_TIMESTAMP |
        IMU_FAULT_ACCEL_SATURATED |
        IMU_FAULT_ESTIMATOR |
        IMU_FAULT_CALIBRATION;
    const uint32_t all_public_faults =
        ICM_IMU_FAULT_CONFIG |
        ICM_IMU_FAULT_SPI_TRANSFER |
        ICM_IMU_FAULT_FIFO_GAP |
        ICM_IMU_FAULT_FIFO_OVERFLOW |
        ICM_IMU_FAULT_TIMESTAMP |
        ICM_IMU_FAULT_CLIPPING |
        ICM_IMU_FAULT_NUMERICAL |
        ICM_IMU_FAULT_CALIBRATION;

    assert(ICM_FIRMWARE_VERSION == 1u);
    assert(ICM_CONTROL_TABLE_VERSION == 1u);
    assert(ICM_CT_CAL_SOURCE_FLAGS == 27u);
    assert(ICM_CT_CAL_SOURCE_FLAGS + 1u == ICM_CT_CAL_BACKUP_UID);
    assert(ICM_CT_CAL_BACKUP_BASE == 12u && ICM_CT_CAL_BACKUP_LEN == 36u);
    assert(ICM_CT_PRECISION_LEVEL_BASE == 316u);
    assert(ICM_CT_PRECISION_LEVEL_END == 380u);
    assert(ICM_CT_INDIRECT_ADDRESS_BASE == 384u);
    assert(ICM_CT_INDIRECT_DATA_BASE == 512u);
    assert(ICM_CT_RAW_NATIVE_END == 664u);
    assert(ICM_CT_FACTORY_DATA_BASE == 2816u && ICM_CT_PRODUCTION_SIZE == 2976u);
    assert(ICM_CT_PRECISION_LEVEL_SOLVER_FLAGS == 376u);
    assert(ICM_MOUNT_SOURCE_PRECISION_LEVEL == 3u);
    assert(ICM_MOUNT_CMD_BEGIN_PRECISION_LEVEL == 6u);
    assert(ICM_MOUNT_CMD_CAPTURE_NEXT_POSE == 7u);
    assert(ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL == 8u);

    assert(icm_imu_public_validity_flags(0u) == 0u);
    assert(icm_imu_public_validity_flags(all_internal_validity) ==
           all_public_validity);
    assert(icm_imu_public_fault_flags(0u) == 0u);
    assert(icm_imu_public_fault_flags(representative_faults) ==
           all_public_faults);

    assert(icm_imu_public_hardware_error(0u) == 0u);
    assert(icm_imu_public_hardware_error(IMU_FAULT_CALIBRATION) == 0u);
    assert(icm_imu_public_hardware_error(IMU_FAULT_COMMUNICATION) ==
           ICM_HW_ERR_IMU_TRANSFER);
    assert(icm_imu_public_hardware_error(IMU_FAULT_FIFO_GAP |
                                        IMU_FAULT_FIFO_OVERFLOW) ==
           ICM_HW_ERR_IMU_FIFO);
    assert(icm_imu_public_hardware_error(IMU_FAULT_TIMESTAMP) ==
           ICM_HW_ERR_IMU_TIMING);
    assert(icm_imu_public_hardware_error(IMU_FAULT_ESTIMATOR) ==
           ICM_HW_ERR_IMU_DATA);
    assert(icm_imu_public_hardware_error(IMU_FAULT_INTERNAL) ==
           ICM_HW_ERR_IMU_DATA);
    assert(icm_imu_public_hardware_error(IMU_FAULT_RECOVERY_TIMEOUT) ==
           ICM_HW_ERR_IMU_DATA);
    assert(icm_imu_public_hardware_error(IMU_FAULT_DATA_INVALID) ==
           ICM_HW_ERR_IMU_DATA);
    assert(icm_imu_public_hardware_error(IMU_FAULT_GYRO_SATURATED |
                                        IMU_FAULT_ACCEL_SATURATED) ==
           ICM_HW_ERR_IMU_DATA);
    assert(icm_imu_public_hardware_error(IMU_FAULT_SELF_TEST |
                                        IMU_FAULT_CONFIGURATION) ==
           ICM_HW_ERR_IMU_CONFIG);
    memset(&output, 0, sizeof(output));
    output.latched_faults = IMU_FAULT_COMMUNICATION | IMU_FAULT_TIMESTAMP;
    assert(icm_imu_public_hardware_error(output.active_faults) == 0u);
    assert(icm_imu_public_fault_flags(output.latched_faults) ==
           (ICM_IMU_FAULT_SPI_TRANSFER | ICM_IMU_FAULT_TIMESTAMP));

    /* DATA_INVALID is a numerical fault only when no mapped root cause exists. */
    assert(icm_imu_public_fault_flags(IMU_FAULT_DATA_INVALID) ==
           ICM_IMU_FAULT_NUMERICAL);
    assert(icm_imu_public_fault_flags(
               IMU_FAULT_DATA_INVALID | IMU_FAULT_CALIBRATION) ==
           ICM_IMU_FAULT_CALIBRATION);
    assert(icm_imu_public_fault_flags(
               IMU_FAULT_DATA_INVALID | IMU_FAULT_FIFO_GAP) ==
           ICM_IMU_FAULT_FIFO_GAP);
    assert(icm_imu_public_fault_flags(
               IMU_FAULT_DATA_INVALID | IMU_FAULT_GYRO_SATURATED) ==
           ICM_IMU_FAULT_CLIPPING);
    assert(icm_imu_public_fault_flags(
               IMU_FAULT_DATA_INVALID | IMU_FAULT_INTERNAL) ==
           ICM_IMU_FAULT_NUMERICAL);
    assert(icm_imu_public_fault_flags(IMU_FAULT_CONFIGURATION) ==
           ICM_IMU_FAULT_CONFIG);
    assert(icm_imu_public_fault_flags(
               IMU_FAULT_DATA_INVALID |
               IMU_FAULT_CONFIGURATION) ==
           ICM_IMU_FAULT_CONFIG);

    assert(icm_imu_public_orientation_status(NULL) ==
           (ICM_ORI_STATUS_YAW_UNREFERENCED |
            ICM_ORI_STATUS_ACCEL_INVALID |
            ICM_ORI_STATUS_DT_INVALID |
            ICM_ORI_STATUS_INITIALIZING));

    memset(&output, 0, sizeof(output));
    output.validity = IMU_PIPELINE_VALID_ATTITUDE |
                      IMU_PIPELINE_VALID_GRAVITY_AIDED |
                      IMU_PIPELINE_VALID_DELTA_ANGLE;
    output.integration_dt_ns = 1000000u;
    output.health_state = IMU_HEALTH_RUNNING;
    output.estimator_state = IMU_PIPELINE_ESTIMATOR_TRACKING;
    output.accel_reject_flags =
        IMU_ACCEL_REJECT_NORM | IMU_ACCEL_REJECT_INNOVATION;
    assert(icm_imu_public_orientation_status(&output) ==
           (ICM_ORI_STATUS_YAW_UNREFERENCED |
            ICM_ORI_STATUS_READY));

    output.estimator_state = IMU_PIPELINE_ESTIMATOR_REACQUIRE;
    assert(icm_imu_public_orientation_status(&output) ==
           (ICM_ORI_STATUS_YAW_UNREFERENCED |
            ICM_ORI_STATUS_READY |
            ICM_ORI_STATUS_INITIALIZING |
            ICM_ORI_STATUS_MOTION_DURING_INIT));

    /* Pure rotation can block bootstrap with no accel-norm/innovation error. */
    output.accel_reject_flags = IMU_ACCEL_REJECT_BOOTSTRAP_MOTION;
    assert((icm_imu_public_orientation_status(&output) &
            ICM_ORI_STATUS_MOTION_DURING_INIT) != 0u);
    output.estimator_state = IMU_PIPELINE_ESTIMATOR_ALIGNING;
    output.health_state = IMU_HEALTH_ALIGNING;
    assert((icm_imu_public_orientation_status(&output) &
            ICM_ORI_STATUS_MOTION_DURING_INIT) != 0u);
    output.estimator_state = IMU_PIPELINE_ESTIMATOR_TRACKING;
    output.health_state = IMU_HEALTH_RUNNING;
    assert((icm_imu_public_orientation_status(&output) &
            ICM_ORI_STATUS_MOTION_DURING_INIT) == 0u);
    output.accel_reject_flags = 0u;
    output.estimator_state = IMU_PIPELINE_ESTIMATOR_REACQUIRE;

    output.active_faults = IMU_FAULT_ACCEL_SATURATED;
    output.latched_faults = IMU_FAULT_RECOVERY_TIMEOUT;
    assert((icm_imu_public_orientation_status(&output) &
            (ICM_ORI_STATUS_SATURATED |
             ICM_ORI_STATUS_INIT_TIMEOUT)) ==
           (ICM_ORI_STATUS_SATURATED |
            ICM_ORI_STATUS_INIT_TIMEOUT));

    assert(icm_imu_public_float_to_q20(0.0f) == 0);
    assert(icm_imu_public_float_to_q20(1.0f) == 1048576);
    assert(icm_imu_public_float_to_q20(-1.0f) == -1048576);
    assert(icm_imu_public_float_to_q20(0.5f / 1048576.0f) == 1);
    assert(icm_imu_public_float_to_q20(-0.5f / 1048576.0f) == -1);
    assert(icm_imu_public_float_to_q20(NAN) == 0);
    assert(icm_imu_public_float_to_q20(INFINITY) == 0);
    assert(icm_imu_public_float_to_q20(-INFINITY) == 0);
    assert(icm_imu_public_float_to_q20(FLT_MAX) == INT32_MAX);
    assert(icm_imu_public_float_to_q20(-FLT_MAX) == INT32_MIN);
    assert(icm_imu_public_float_to_q20(2048.0f) == INT32_MAX);
    assert(icm_imu_public_float_to_q20(-2048.0f) == INT32_MIN);
    assert(icm_imu_public_float_to_q20(
               nextafterf(2048.0f, 0.0f)) == INT32_C(2147483520));
    assert(icm_imu_public_float_to_q20(
               nextafterf(-2048.0f, 0.0f)) == -INT32_C(2147483520));
    assert(icm_imu_public_float_to_q30(0.0f) == 0);
    assert(icm_imu_public_float_to_q30(1.0f) == INT32_C(1073741824));
    assert(icm_imu_public_float_to_q30(-1.0f) == -INT32_C(1073741824));
    assert(icm_imu_public_float_to_q30(0.5f / 1073741824.0f) == 1);
    assert(icm_imu_public_float_to_q30(-0.5f / 1073741824.0f) == -1);
    assert(icm_imu_public_float_to_q30(NAN) == 0);
    assert(icm_imu_public_float_to_q30(INFINITY) == 0);
    assert(icm_imu_public_float_to_q30(2.0f) == INT32_MAX);
    assert(icm_imu_public_float_to_q30(-2.0f) == INT32_MIN);
    assert(icm_imu_public_float_to_q30(
               nextafterf(2.0f, 0.0f)) == INT32_C(2147483520));
    assert(icm_imu_public_float_to_q30(
               nextafterf(-2.0f, 0.0f)) == -INT32_C(2147483520));

    assert(icm_imu_public_float_to_q24(0.0f) == 0);
    assert(icm_imu_public_float_to_q24(1.0f) == INT32_C(16777216));
    assert(icm_imu_public_float_to_q24(-1.0f) == -INT32_C(16777216));
    assert(icm_imu_public_float_to_q24(0.5f / 16777216.0f) == 1);
    assert(icm_imu_public_float_to_q24(-0.5f / 16777216.0f) == -1);
    assert(icm_imu_public_float_to_q24(NAN) == 0);
    assert(icm_imu_public_float_to_q24(-INFINITY) == 0);
    assert(icm_imu_public_float_to_q24(128.0f) == INT32_MAX);
    assert(icm_imu_public_float_to_q24(-128.0f) == INT32_MIN);
    assert(icm_imu_public_float_to_q24(
               nextafterf(128.0f, 0.0f)) == INT32_C(2147483520));
    assert(icm_imu_public_float_to_q24(
               nextafterf(-128.0f, 0.0f)) == -INT32_C(2147483520));
    return 0;
}
