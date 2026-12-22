/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Compile-time IMU acquisition profiles and machine-readable manifest.
 */

#ifndef IMU_CORE_PROFILE_H
#define IMU_CORE_PROFILE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_CORE_ABI_VERSION             UINT32_C(1)
#define IMU_CORE_PROFILE_SCHEMA_VERSION  UINT16_C(1)
#define IMU_CORE_MANIFEST_VERSION        UINT16_C(1)
#define IMU_CORE_MANIFEST_MAGIC          UINT32_C(0x494D5543) /* "IMUC" */
#define IMU_CORE_OUTPUT_HZ                UINT32_C(1000)
#define IMU_CORE_RATE_PROFILE_COUNT       UINT32_C(4)

#ifndef IMU_CORE_ACQUISITION_HZ
#define IMU_CORE_ACQUISITION_HZ 2000
#endif

#ifndef IMU_CORE_CONFIG_REVISION
#define IMU_CORE_CONFIG_REVISION UINT32_C(1)
#endif

#ifndef IMU_CORE_BUILD_ID
#define IMU_CORE_BUILD_ID UINT32_C(0)
#endif

#if (IMU_CORE_ACQUISITION_HZ != 1000) && \
    (IMU_CORE_ACQUISITION_HZ != 2000) && \
    (IMU_CORE_ACQUISITION_HZ != 4000) && \
    (IMU_CORE_ACQUISITION_HZ != 8000)
#error "IMU_CORE_ACQUISITION_HZ must be 1000, 2000, 4000, or 8000"
#endif

#define IMU_CORE_SAMPLE_PERIOD_US \
    (UINT32_C(1000000) / (uint32_t)IMU_CORE_ACQUISITION_HZ)
#define IMU_CORE_SAMPLES_PER_OUTPUT \
    ((uint16_t)((uint32_t)IMU_CORE_ACQUISITION_HZ / IMU_CORE_OUTPUT_HZ))

typedef enum {
    IMU_RATE_PROFILE_1KHZ = 1,
    IMU_RATE_PROFILE_2KHZ = 2,
    IMU_RATE_PROFILE_4KHZ = 4,
    IMU_RATE_PROFILE_8KHZ = 8
} imu_rate_profile_id_t;

#define IMU_CORE_BUILD_PROFILE_ID \
    ((imu_rate_profile_id_t)((uint32_t)IMU_CORE_ACQUISITION_HZ / UINT32_C(1000)))

typedef struct {
    uint16_t schema_version;
    uint16_t structure_size;
    uint16_t id;
    uint16_t reserved;
    uint32_t acquisition_hz;
    uint32_t output_hz;
    uint32_t sample_period_us;
    uint32_t output_period_us;
    uint16_t samples_per_output;
    uint16_t fifo_watermark_samples;
    /* Three missed nominal 1 kHz output/watermark service opportunities. */
    uint32_t nominal_watchdog_us;
} imu_rate_profile_t;

#define IMU_CORE_FEATURE_TYPED_SAMPLES      (UINT32_C(1) << 0)
#define IMU_CORE_FEATURE_FLU_ENU_QUATERNION (UINT32_C(1) << 1)
#define IMU_CORE_FEATURE_AFFINE_CLOCK       (UINT32_C(1) << 2)
#define IMU_CORE_FEATURE_CONING             (UINT32_C(1) << 3)
#define IMU_CORE_FEATURE_HEALTH_FSM         (UINT32_C(1) << 4)
#define IMU_CORE_FEATURE_ACCEL_CONFIDENCE   (UINT32_C(1) << 5)
#define IMU_CORE_FEATURE_ANTIALIAS           (UINT32_C(1) << 6)

#define IMU_CORE_FEATURES (IMU_CORE_FEATURE_TYPED_SAMPLES | \
                           IMU_CORE_FEATURE_FLU_ENU_QUATERNION | \
                           IMU_CORE_FEATURE_AFFINE_CLOCK | \
                           IMU_CORE_FEATURE_CONING | \
                           IMU_CORE_FEATURE_HEALTH_FSM | \
                           IMU_CORE_FEATURE_ACCEL_CONFIDENCE | \
                           IMU_CORE_FEATURE_ANTIALIAS)

typedef struct {
    uint32_t magic;
    uint16_t manifest_version;
    uint16_t structure_size;
    uint32_t abi_version;
    uint32_t config_revision;
    uint32_t build_id;
    uint32_t feature_flags;
    uint16_t rate_profile_id;
    uint16_t reserved0;
    uint32_t acquisition_hz;
    uint32_t output_hz;
    uint32_t sample_period_us;
    uint16_t samples_per_output;
    uint16_t reserved1;
} imu_core_manifest_t;

/*
 * These are native C objects, not packed wire records.  Transport code must
 * serialize individual fields with an explicit byte order.
 */
extern const imu_rate_profile_t
    imu_core_rate_profiles[IMU_CORE_RATE_PROFILE_COUNT];
extern const imu_rate_profile_t imu_core_build_rate_profile;
extern const imu_core_manifest_t imu_core_build_manifest;

const imu_rate_profile_t *imu_core_rate_profile_for_hz(uint32_t acquisition_hz);

#ifdef __cplusplus
}
#endif

#endif
