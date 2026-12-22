/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm_imu_public_contract.h"

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "icm_dxl_ct.h"

uint32_t icm_imu_public_validity_flags(
    imu_pipeline_validity_t validity)
{
    uint32_t public_flags = 0u;

    if ((validity & IMU_PIPELINE_VALID_RAW) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_RAW_SAMPLE;
    }
    if ((validity & IMU_PIPELINE_VALID_CALIBRATED) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_CALIBRATED;
    }
    if ((validity & IMU_PIPELINE_VALID_INCREMENTS) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_INCREMENTS;
    }
    if ((validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_ATTITUDE;
    }
    if ((validity & IMU_PIPELINE_VALID_TIME_SYNC) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_TIME_SYNC;
    }
    if ((validity & IMU_PIPELINE_VALID_TEMPERATURE) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_TEMPERATURE;
    }
    if ((validity & IMU_PIPELINE_VALID_YAW_RELATIVE) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_YAW_RELATIVE;
    }
    if ((validity & IMU_PIPELINE_VALID_DELTA_ANGLE) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_DELTA_ANGLE;
    }
    if ((validity & IMU_PIPELINE_VALID_DELTA_VELOCITY) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_DELTA_VELOCITY;
    }
    if ((validity & IMU_PIPELINE_VALID_GRAVITY_AIDED) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_GRAVITY_AIDED;
    }
    if ((validity & IMU_PIPELINE_VALID_ATTITUDE_COASTING) != 0u) {
        public_flags |= ICM_IMU_VALIDITY_ATTITUDE_COASTING;
    }
    return public_flags;
}

uint32_t icm_imu_public_fault_flags(imu_faults_t faults)
{
    const imu_faults_t explained_data_invalid =
        IMU_FAULT_COMMUNICATION |
        IMU_FAULT_FIFO_OVERFLOW |
        IMU_FAULT_FIFO_GAP |
        IMU_FAULT_TIMESTAMP |
        IMU_FAULT_GYRO_SATURATED |
        IMU_FAULT_ACCEL_SATURATED |
        IMU_FAULT_CALIBRATION |
        IMU_FAULT_SELF_TEST |
        IMU_FAULT_CONFIGURATION |
        IMU_FAULT_ALIGNMENT_TIMEOUT;
    const bool unexplained_data_invalid =
        (faults & IMU_FAULT_DATA_INVALID) != 0u &&
        (faults & explained_data_invalid) == 0u;
    uint32_t public_flags = 0u;

    if ((faults & (IMU_FAULT_SELF_TEST |
                   IMU_FAULT_CONFIGURATION |
                   IMU_FAULT_ALIGNMENT_TIMEOUT)) != 0u) {
        public_flags |= ICM_IMU_FAULT_CONFIG;
    }
    if ((faults & IMU_FAULT_COMMUNICATION) != 0u) {
        public_flags |= ICM_IMU_FAULT_SPI_TRANSFER;
    }
    if ((faults & IMU_FAULT_FIFO_GAP) != 0u) {
        public_flags |= ICM_IMU_FAULT_FIFO_GAP;
    }
    if ((faults & IMU_FAULT_FIFO_OVERFLOW) != 0u) {
        public_flags |= ICM_IMU_FAULT_FIFO_OVERFLOW;
    }
    if ((faults & IMU_FAULT_TIMESTAMP) != 0u) {
        public_flags |= ICM_IMU_FAULT_TIMESTAMP;
    }
    if ((faults & (IMU_FAULT_GYRO_SATURATED |
                   IMU_FAULT_ACCEL_SATURATED)) != 0u) {
        public_flags |= ICM_IMU_FAULT_CLIPPING;
    }
    if (unexplained_data_invalid ||
        (faults & (IMU_FAULT_ESTIMATOR |
                   IMU_FAULT_RECOVERY_TIMEOUT |
                   IMU_FAULT_INTERNAL)) != 0u) {
        public_flags |= ICM_IMU_FAULT_NUMERICAL;
    }
    if ((faults & IMU_FAULT_CALIBRATION) != 0u) {
        public_flags |= ICM_IMU_FAULT_CALIBRATION;
    }
    return public_flags;
}

uint8_t icm_imu_public_orientation_status(
    const imu_pipeline_output_t *output)
{
    uint8_t status = ICM_ORI_STATUS_YAW_UNREFERENCED;
    bool initializing;

    if (output == NULL) {
        return status | ICM_ORI_STATUS_ACCEL_INVALID |
               ICM_ORI_STATUS_DT_INVALID |
               ICM_ORI_STATUS_INITIALIZING;
    }

    if ((output->validity & IMU_PIPELINE_VALID_ATTITUDE) != 0u) {
        status |= ICM_ORI_STATUS_READY;
    }
    if ((output->validity & IMU_PIPELINE_VALID_GRAVITY_AIDED) == 0u) {
        status |= ICM_ORI_STATUS_ACCEL_INVALID;
    }
    if ((output->validity & IMU_PIPELINE_VALID_DELTA_ANGLE) == 0u ||
        output->integration_dt_ns == 0u) {
        status |= ICM_ORI_STATUS_DT_INVALID;
    }
    if ((output->active_faults &
         (IMU_FAULT_GYRO_SATURATED |
          IMU_FAULT_ACCEL_SATURATED)) != 0u) {
        status |= ICM_ORI_STATUS_SATURATED;
    }

    initializing =
        output->health_state == IMU_HEALTH_BOOT ||
        output->health_state == IMU_HEALTH_SELF_TEST ||
        output->health_state == IMU_HEALTH_ALIGNING ||
        output->estimator_state == IMU_PIPELINE_ESTIMATOR_ALIGNING ||
        output->estimator_state == IMU_PIPELINE_ESTIMATOR_REACQUIRE;
    if (initializing) {
        status |= ICM_ORI_STATUS_INITIALIZING;
    }
    if (initializing &&
        (output->accel_reject_flags &
         (IMU_ACCEL_REJECT_NORM |
          IMU_ACCEL_REJECT_INNOVATION |
          IMU_ACCEL_REJECT_BOOTSTRAP_MOTION)) != 0u) {
        status |= ICM_ORI_STATUS_MOTION_DURING_INIT;
    }
    if ((output->latched_faults &
         (IMU_FAULT_ALIGNMENT_TIMEOUT |
          IMU_FAULT_RECOVERY_TIMEOUT)) != 0u) {
        status |= ICM_ORI_STATUS_INIT_TIMEOUT;
    }
    return status;
}

uint8_t icm_imu_public_hardware_error(imu_faults_t active_faults)
{
    const uint32_t faults = icm_imu_public_fault_flags(active_faults);
    uint8_t error = 0u;

    if ((faults & (ICM_IMU_FAULT_FIFO_GAP | ICM_IMU_FAULT_FIFO_OVERFLOW)) != 0u) {
        error |= ICM_HW_ERR_IMU_FIFO;
    }
    if ((faults & ICM_IMU_FAULT_SPI_TRANSFER) != 0u) {
        error |= ICM_HW_ERR_IMU_TRANSFER;
    }
    if ((faults & ICM_IMU_FAULT_CONFIG) != 0u) {
        error |= ICM_HW_ERR_IMU_CONFIG;
    }
    if ((faults & ICM_IMU_FAULT_TIMESTAMP) != 0u) {
        error |= ICM_HW_ERR_IMU_TIMING;
    }
    if ((faults & (ICM_IMU_FAULT_NUMERICAL | ICM_IMU_FAULT_CLIPPING)) != 0u) {
        error |= ICM_HW_ERR_IMU_DATA;
    }
    return error;
}

static int32_t float_to_scaled_i32(float value,
                                   float scale,
                                   float input_limit)
{
    float scaled;

    if (!isfinite(value)) {
        return 0;
    }

    /*
     * Check in input units. input_limit * scale is exactly 2^31, while the
     * next representable float below input_limit scales inside int32_t.
     * This keeps the 1 kHz publication path single-precision and makes the
     * subsequent float-to-integer conversion defined for every finite input.
     */
    if (value >= input_limit) {
        return INT32_MAX;
    }
    if (value <= -input_limit) {
        return INT32_MIN;
    }

    scaled = value * scale;
    return (int32_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

int32_t icm_imu_public_float_to_q20(float value)
{
    return float_to_scaled_i32(value, 1048576.0f, 2048.0f);
}

int32_t icm_imu_public_float_to_q30(float value)
{
    return float_to_scaled_i32(value, 1073741824.0f, 2.0f);
}

int32_t icm_imu_public_float_to_q24(float value)
{
    return float_to_scaled_i32(value, 16777216.0f, 128.0f);
}
