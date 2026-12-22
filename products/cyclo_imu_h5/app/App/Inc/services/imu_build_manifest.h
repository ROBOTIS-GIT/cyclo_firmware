/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IMU_BUILD_MANIFEST_H
#define IMU_BUILD_MANIFEST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_BUILD_MANIFEST_MAGIC 0x494d554du
#define IMU_BUILD_MANIFEST_SCHEMA_VERSION 1u
#define IMU_BUILD_FLAG_CHARACTERIZATION_ONLY (1u << 0)
#define IMU_BUILD_FLAG_ATTITUDE_UNQUALIFIED  (1u << 1)
#define IMU_BUILD_FLAG_LAB_ONLY              (1u << 2)
#define IMU_BUILD_FLAG_DIRTY_SOURCE           (1u << 3)
#define IMU_BUILD_FLAG_SOURCE_HASH_UNAVAILABLE (1u << 4)
#define IMU_BUILD_FLAG_ANALYSIS_ONLY_NOT_FLASHABLE (1u << 5)
#define IMU_BUILD_FLAG_DEPLOYABLE_CHARACTERIZATION (1u << 6)
#define IMU_BUILD_FLAG_VQF_FIXED_DEFAULT_1KHZ (1u << 7)
#define IMU_BUILD_FLAG_SENSOR_CLKIN_32000HZ  (1u << 8)
#define IMU_BUILD_FLAG_SENSOR_INT2_FIFO_FULL (1u << 9)
#define IMU_BUILD_FLAG_SYNCHRONIZED_TIMER_TRIGGER (1u << 10)
#define IMU_BUILD_FLAG_HANDOFF_DIAGNOSTICS_V2 (1u << 11)
#define IMU_BUILD_FLAG_DXL_CRC_STRICT_HW     (1u << 12)
#define IMU_BUILD_FLAG_STM32C5_CORDIC_MATH  (1u << 13)
#define IMU_BUILD_FLAG_STM32C5_CORDIC_HIL   (1u << 14)
#define IMU_BUILD_FLAG_MOUNT_ALIGNMENT_WORKFLOW (1u << 15)

typedef struct {
    uint32_t magic;
    uint16_t schema_version;
    uint16_t struct_size;
    uint16_t profile_id;
    uint16_t board_profile_id;
    uint16_t flags;
    uint8_t board_interrupt_count;
    uint8_t reserved0;
    uint32_t sensor_odr_hz;
    uint32_t output_rate_hz;
    uint16_t fifo_watermark_samples;
    uint16_t control_table_version;
    uint16_t gyro_aaf_candidate_hz;
    uint16_t accel_aaf_candidate_hz;
    uint32_t profile_config_hash;
    uint32_t filter_coefficient_hash;
    uint32_t compiler_version;
    uint32_t sensor_to_body_transform_id;
    char git_revision[16];
    char profile_name[24];
    char board_profile_name[24];
    char sensor_to_body_transform_name[32];
    char sensor_to_body_qualification[24];
    char qualification_marking[56];
    char source_tree_sha256[65];
    char profile_config_sha256[65];
    char filter_coefficient_sha256[65];
    uint8_t reserved1;
    int8_t sensor_to_body[3][3];
    uint8_t reserved2[3];
} imu_build_manifest_t;

const imu_build_manifest_t *imu_build_manifest_get(void);

#ifdef __cplusplus
}
#endif

#endif
