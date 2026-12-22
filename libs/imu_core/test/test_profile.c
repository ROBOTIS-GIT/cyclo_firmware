/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_core_profile.h"

#include <stddef.h>

#include "test_cases.h"
#include "test_support.h"

void test_profile(void)
{
    static const uint32_t rates[IMU_CORE_RATE_PROFILE_COUNT] = {
        1000u, 2000u, 4000u, 8000u
    };
    size_t index;

    for (index = 0u; index < (size_t)IMU_CORE_RATE_PROFILE_COUNT; index++) {
        const imu_rate_profile_t *profile =
            imu_core_rate_profile_for_hz(rates[index]);

        TEST_CHECK(profile != NULL);
        if (profile == NULL) {
            continue;
        }
        TEST_CHECK(profile->schema_version ==
                   IMU_CORE_PROFILE_SCHEMA_VERSION);
        TEST_CHECK(profile->structure_size ==
                   (uint16_t)sizeof(imu_rate_profile_t));
        TEST_CHECK((uint32_t)profile->id == rates[index] / 1000u);
        TEST_CHECK(profile->acquisition_hz == rates[index]);
        TEST_CHECK(profile->output_hz == 1000u);
        TEST_CHECK(profile->sample_period_us == 1000000u / rates[index]);
        TEST_CHECK(profile->output_period_us == 1000u);
        TEST_CHECK(profile->samples_per_output ==
                   (uint16_t)(rates[index] / 1000u));
        TEST_CHECK(profile->fifo_watermark_samples ==
                   profile->samples_per_output);
        TEST_CHECK(profile->nominal_watchdog_us ==
                   3u * profile->output_period_us);
    }

    TEST_CHECK(imu_core_rate_profile_for_hz(1600u) == NULL);
    TEST_CHECK(imu_core_build_rate_profile.acquisition_hz ==
               (uint32_t)IMU_CORE_ACQUISITION_HZ);
    TEST_CHECK(imu_core_build_rate_profile.id == IMU_CORE_BUILD_PROFILE_ID);
    TEST_CHECK(imu_core_build_rate_profile.sample_period_us ==
               IMU_CORE_SAMPLE_PERIOD_US);
    TEST_CHECK(imu_core_build_rate_profile.samples_per_output ==
               IMU_CORE_SAMPLES_PER_OUTPUT);

    TEST_CHECK(imu_core_build_manifest.magic == IMU_CORE_MANIFEST_MAGIC);
    TEST_CHECK(imu_core_build_manifest.manifest_version ==
               IMU_CORE_MANIFEST_VERSION);
    TEST_CHECK(imu_core_build_manifest.structure_size ==
               (uint16_t)sizeof(imu_core_manifest_t));
    TEST_CHECK(imu_core_build_manifest.abi_version == IMU_CORE_ABI_VERSION);
    TEST_CHECK(imu_core_build_manifest.config_revision ==
               IMU_CORE_CONFIG_REVISION);
    TEST_CHECK(imu_core_build_manifest.build_id == IMU_CORE_BUILD_ID);
    TEST_CHECK(imu_core_build_manifest.feature_flags == IMU_CORE_FEATURES);
    TEST_CHECK(imu_core_build_manifest.rate_profile_id ==
               IMU_CORE_BUILD_PROFILE_ID);
    TEST_CHECK(imu_core_build_manifest.acquisition_hz ==
               (uint32_t)IMU_CORE_ACQUISITION_HZ);
    TEST_CHECK(imu_core_build_manifest.output_hz == IMU_CORE_OUTPUT_HZ);
    TEST_CHECK(imu_core_build_manifest.sample_period_us ==
               IMU_CORE_SAMPLE_PERIOD_US);
    TEST_CHECK(imu_core_build_manifest.samples_per_output ==
               IMU_CORE_SAMPLES_PER_OUTPUT);
}
