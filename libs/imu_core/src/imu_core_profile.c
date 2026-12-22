/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_profile.h"

#include <stddef.h>

#define PROFILE_ENTRY(profile_id, rate_hz) \
    { \
        IMU_CORE_PROFILE_SCHEMA_VERSION, \
        (uint16_t)sizeof(imu_rate_profile_t), \
        (uint16_t)(profile_id), \
        0u, \
        UINT32_C(rate_hz), \
        IMU_CORE_OUTPUT_HZ, \
        UINT32_C(1000000) / UINT32_C(rate_hz), \
        UINT32_C(1000000) / IMU_CORE_OUTPUT_HZ, \
        (uint16_t)(UINT32_C(rate_hz) / IMU_CORE_OUTPUT_HZ), \
        (uint16_t)(UINT32_C(rate_hz) / IMU_CORE_OUTPUT_HZ), \
        UINT32_C(3) * (UINT32_C(1000000) / IMU_CORE_OUTPUT_HZ) \
    }

typedef char imu_core_profile_size_must_be_32_bytes[
    (sizeof(imu_rate_profile_t) == 32u) ? 1 : -1];
typedef char imu_core_manifest_size_must_be_44_bytes[
    (sizeof(imu_core_manifest_t) == 44u) ? 1 : -1];

const imu_rate_profile_t
    imu_core_rate_profiles[IMU_CORE_RATE_PROFILE_COUNT] = {
    PROFILE_ENTRY(IMU_RATE_PROFILE_1KHZ, 1000),
    PROFILE_ENTRY(IMU_RATE_PROFILE_2KHZ, 2000),
    PROFILE_ENTRY(IMU_RATE_PROFILE_4KHZ, 4000),
    PROFILE_ENTRY(IMU_RATE_PROFILE_8KHZ, 8000)
};

const imu_rate_profile_t imu_core_build_rate_profile =
    PROFILE_ENTRY(IMU_CORE_BUILD_PROFILE_ID, IMU_CORE_ACQUISITION_HZ);

const imu_core_manifest_t imu_core_build_manifest = {
    IMU_CORE_MANIFEST_MAGIC,
    IMU_CORE_MANIFEST_VERSION,
    (uint16_t)sizeof(imu_core_manifest_t),
    IMU_CORE_ABI_VERSION,
    IMU_CORE_CONFIG_REVISION,
    IMU_CORE_BUILD_ID,
    IMU_CORE_FEATURES,
    (uint16_t)IMU_CORE_BUILD_PROFILE_ID,
    0u,
    (uint32_t)IMU_CORE_ACQUISITION_HZ,
    IMU_CORE_OUTPUT_HZ,
    IMU_CORE_SAMPLE_PERIOD_US,
    IMU_CORE_SAMPLES_PER_OUTPUT,
    0u
};

const imu_rate_profile_t *imu_core_rate_profile_for_hz(uint32_t acquisition_hz)
{
    size_t index;

    for (index = 0u;
         index < (size_t)IMU_CORE_RATE_PROFILE_COUNT;
         index++) {
        if (imu_core_rate_profiles[index].acquisition_hz == acquisition_hz) {
            return &imu_core_rate_profiles[index];
        }
    }

    return NULL;
}
