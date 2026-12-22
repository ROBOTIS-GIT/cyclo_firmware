/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "imu_core_precision_level.h"

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size);

static uint32_t read_u32(const uint8_t *data, size_t size, size_t offset)
{
    uint32_t value = 0u;
    const size_t remaining = offset < size ? size - offset : 0u;
    const size_t count = remaining < sizeof(value) ?
                         remaining : sizeof(value);

    if (count != 0u) {
        memcpy(&value, &data[offset], count);
    }
    return value;
}

static float map_float(uint32_t value, float magnitude)
{
    const float unit = (float)(value & UINT32_C(0x00ffffff)) /
                       16777215.0f;
    return (2.0f * unit - 1.0f) * magnitude;
}

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
    imu_mount_alignment_t active;
    imu_precision_level_observations_t observations;
    imu_precision_level_solution_t solution;
    imu_quatf_t reference;
    imu_quatf_t current;
    imu_vec3f_t axis;
    float twist;
    size_t offset = 0u;

    if (data == NULL || size == 0u) {
        return 0;
    }
    if (imu_mount_alignment_from_rpy(
            map_float(read_u32(data, size, offset), 1.0f),
            map_float(read_u32(data, size, offset + 4u), 1.0f),
            map_float(read_u32(data, size, offset + 8u), 3.14159265f),
            &active) != IMU_MOUNT_ALIGNMENT_OK) {
        abort();
    }
    offset += 12u;
    for (uint8_t pose = 0u; pose < IMU_PRECISION_LEVEL_POSE_COUNT;
         ++pose) {
        observations.pose_mean_specific_force_board_m_s2[pose].x =
            map_float(read_u32(data, size, offset), 12.0f);
        observations.pose_mean_specific_force_board_m_s2[pose].y =
            map_float(read_u32(data, size, offset + 4u), 12.0f);
        observations.pose_mean_specific_force_board_m_s2[pose].z =
            map_float(read_u32(data, size, offset + 8u), 12.0f);
        offset += 12u;
    }

    const imu_precision_level_result_t result =
        imu_precision_level_solve(&active, &observations, &solution);
    if (result == IMU_PRECISION_LEVEL_OK &&
        (!imu_mount_alignment_is_valid(&solution.candidate) ||
         !isfinite(solution.closure_error_rad) ||
         solution.closure_error_rad >
             IMU_PRECISION_LEVEL_CLOSURE_MAX_RAD ||
         !isfinite(solution.pair_axis_error_rad) ||
         solution.pair_axis_error_rad >
             IMU_PRECISION_LEVEL_PAIR_AXIS_MAX_RAD ||
         !isfinite(solution.pair_slope_error_rad) ||
         solution.pair_slope_error_rad >
             IMU_PRECISION_LEVEL_PAIR_SLOPE_MAX_RAD ||
         !isfinite(solution.surface_tilt_rad) ||
         solution.surface_tilt_rad >
             IMU_PRECISION_LEVEL_SURFACE_TILT_MAX_RAD)) {
        abort();
    }

    reference = (imu_quatf_t){
        map_float(read_u32(data, size, offset), 1.0f),
        map_float(read_u32(data, size, offset + 4u), 1.0f),
        map_float(read_u32(data, size, offset + 8u), 1.0f),
        map_float(read_u32(data, size, offset + 12u), 1.0f),
    };
    current = (imu_quatf_t){
        map_float(read_u32(data, size, offset + 16u), 1.0f),
        map_float(read_u32(data, size, offset + 20u), 1.0f),
        map_float(read_u32(data, size, offset + 24u), 1.0f),
        map_float(read_u32(data, size, offset + 28u), 1.0f),
    };
    axis = (imu_vec3f_t){
        map_float(read_u32(data, size, offset + 32u), 1.0f),
        map_float(read_u32(data, size, offset + 36u), 1.0f),
        map_float(read_u32(data, size, offset + 40u), 1.0f),
    };
    if (imu_precision_level_relative_twist(
            &reference, &current, &axis, &twist) &&
        (!isfinite(twist) ||
         twist < -3.14159266f || twist > 3.14159266f)) {
        abort();
    }
    return 0;
}
