/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "imu_build_manifest.h"

#include <stddef.h>

#include "cyclo_image_identity.h"
#include "icm_dxl_ct.h"
#include "icm_board_profile.h"

CYCLO_IMAGE_IDENTITY("k1_imu_rev07", 0x08020000u, 384u * 1024u,
                     ICM_FIRMWARE_VERSION, ICM_MODEL_NUMBER);

#ifndef ICM_IMU_PROFILE_ID
#define ICM_IMU_PROFILE_ID 0u
#endif
#ifndef ICM42688_ODR_HZ
#define ICM42688_ODR_HZ 1000u
#endif
#ifndef ICM_IMU_FIFO_WATERMARK
#define ICM_IMU_FIFO_WATERMARK 1u
#endif
#ifndef ICM_CHARACTERIZATION_ONLY
#define ICM_CHARACTERIZATION_ONLY 1u
#endif
#ifndef ICM_ATTITUDE_UNQUALIFIED
#define ICM_ATTITUDE_UNQUALIFIED 1u
#endif
#ifndef ICM_BUILD_GIT_REVISION
#define ICM_BUILD_GIT_REVISION "unknown"
#endif
#ifndef ICM_BUILD_GIT_DIRTY
#define ICM_BUILD_GIT_DIRTY 1u
#endif
#ifndef ICM_BUILD_SOURCE_TREE_SHA256
#define ICM_BUILD_SOURCE_TREE_SHA256 "unavailable"
#endif
#ifndef ICM_BUILD_PROFILE_NAME
#define ICM_BUILD_PROFILE_NAME "production_1k"
#endif
#ifndef ICM_PROFILE_CONFIG_HASH
#define ICM_PROFILE_CONFIG_HASH 0u
#endif
#ifndef ICM_PROFILE_CONFIG_SHA256
#define ICM_PROFILE_CONFIG_SHA256 "unavailable"
#endif
#ifndef ICM_FILTER_COEFFICIENT_HASH
#define ICM_FILTER_COEFFICIENT_HASH 0u
#endif
#ifndef ICM_FILTER_COEFFICIENT_SHA256
#define ICM_FILTER_COEFFICIENT_SHA256 "unavailable"
#endif
#ifndef ICM_BUILD_LTO
#error "ICM_BUILD_LTO must be provided by the target build"
#endif
#ifndef ICM_BUILD_ARTIFACT_ROLE
#error "ICM_BUILD_ARTIFACT_ROLE must be provided by the generated build configuration"
#endif
#ifndef ICM_BUILD_ARTIFACT_FLASHABLE
#error "ICM_BUILD_ARTIFACT_FLASHABLE must be provided by the generated build configuration"
#endif
#ifndef ICM_IMU_PRODUCTION_PIPELINE
#error "ICM_IMU_PRODUCTION_PIPELINE must be provided by the target build"
#endif
#ifndef IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ
#error "IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ must be provided by the target build"
#endif
#ifndef ICM42688_USE_CLKIN_32KHZ
#error "ICM42688_USE_CLKIN_32KHZ must be provided by the target build"
#endif
#ifndef ICM42688_ENABLE_INT2_FIFO_FULL
#error "ICM42688_ENABLE_INT2_FIFO_FULL must be provided by the target build"
#endif
#ifndef ICM_IMU_TRIGGER_MODE
#error "ICM_IMU_TRIGGER_MODE must be provided by the target build"
#endif
#ifndef DXL_CRC_STM32_STRICT_HW
#error "DXL_CRC_STM32_STRICT_HW must be provided by the target build"
#endif
#ifndef STM32C5_CORDIC_MATH
#error "STM32C5_CORDIC_MATH must be provided by the target build"
#endif
#ifndef STM32C5_CORDIC_HIL
#error "STM32C5_CORDIC_HIL must be provided by the target build"
#endif
#ifndef ICM_MOUNT_ALIGNMENT_WORKFLOW
#error "ICM_MOUNT_ALIGNMENT_WORKFLOW must be provided by the target build"
#endif
#ifndef ICM_MOUNT_ALIGNMENT_AB_BYPASS
#error "ICM_MOUNT_ALIGNMENT_AB_BYPASS must be provided by the target build"
#endif

#if IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ != 0 && \
    IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ != 1
#error "IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ must be 0 or 1"
#endif
#if ICM42688_USE_CLKIN_32KHZ != 0 && ICM42688_USE_CLKIN_32KHZ != 1
#error "ICM42688_USE_CLKIN_32KHZ must be 0 or 1"
#endif
#if ICM42688_ENABLE_INT2_FIFO_FULL != 0 && \
    ICM42688_ENABLE_INT2_FIFO_FULL != 1
#error "ICM42688_ENABLE_INT2_FIFO_FULL must be 0 or 1"
#endif
#if ICM_IMU_TRIGGER_MODE != 1 && ICM_IMU_TRIGGER_MODE != 2
#error "ICM_IMU_TRIGGER_MODE must be 1 or 2"
#endif
#if DXL_CRC_STM32_STRICT_HW != 0 && DXL_CRC_STM32_STRICT_HW != 1
#error "DXL_CRC_STM32_STRICT_HW must be 0 or 1"
#endif
#if STM32C5_CORDIC_MATH != 0 && STM32C5_CORDIC_MATH != 1
#error "STM32C5_CORDIC_MATH must be 0 or 1"
#endif
#if STM32C5_CORDIC_HIL != 0 && STM32C5_CORDIC_HIL != 1
#error "STM32C5_CORDIC_HIL must be 0 or 1"
#endif
#if ICM_MOUNT_ALIGNMENT_WORKFLOW != 0 && \
    ICM_MOUNT_ALIGNMENT_WORKFLOW != 1
#error "ICM_MOUNT_ALIGNMENT_WORKFLOW must be 0 or 1"
#endif
#if ICM_MOUNT_ALIGNMENT_AB_BYPASS != 0 && \
    ICM_MOUNT_ALIGNMENT_AB_BYPASS != 1
#error "ICM_MOUNT_ALIGNMENT_AB_BYPASS must be 0 or 1"
#endif
#if ICM_IMU_PROFILE_ID == 0u && \
    ICM_MOUNT_ALIGNMENT_WORKFLOW != 1 && \
    ICM_MOUNT_ALIGNMENT_AB_BYPASS != 1
#error "production_1k requires the mount-alignment workflow"
#endif
#if STM32C5_CORDIC_HIL == 1 && STM32C5_CORDIC_MATH != 1
#error "STM32C5_CORDIC_HIL requires STM32C5_CORDIC_MATH"
#endif
#if STM32C5_CORDIC_HIL == 1 && ICM_BUILD_ARTIFACT_FLASHABLE != 0u
#error "STM32C5_CORDIC_HIL must be marked non-flashable"
#endif
#if ICM42688_USE_CLKIN_32KHZ && ICM42688_ENABLE_INT2_FIFO_FULL
#error "ICM pin 9 cannot be CLKIN and INT2 simultaneously"
#endif

#if ICM_IMU_PRODUCTION_PIPELINE == 1
#define IMU_BUILD_OUTPUT_RATE_HZ ICM42688_ODR_HZ
#elif ICM_IMU_PRODUCTION_PIPELINE == 0
#define IMU_BUILD_OUTPUT_RATE_HZ 0u
#else
#error "ICM_IMU_PRODUCTION_PIPELINE must be 0 or 1"
#endif

#if ICM42688_ODR_HZ == 8000u
#define IMU_BUILD_LAB_FLAG IMU_BUILD_FLAG_LAB_ONLY
#else
#define IMU_BUILD_LAB_FLAG 0u
#endif

#if ICM_IMU_PRODUCTION_PIPELINE == 1 && \
    IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ == 1
#define IMU_BUILD_VQF_INIT_FLAG IMU_BUILD_FLAG_VQF_FIXED_DEFAULT_1KHZ
#else
#define IMU_BUILD_VQF_INIT_FLAG 0u
#endif

#if ICM42688_USE_CLKIN_32KHZ == 1
#define IMU_BUILD_SENSOR_CLOCK_FLAG IMU_BUILD_FLAG_SENSOR_CLKIN_32000HZ
#else
#define IMU_BUILD_SENSOR_CLOCK_FLAG 0u
#endif

#if ICM42688_ENABLE_INT2_FIFO_FULL == 1
#define IMU_BUILD_SENSOR_INT2_FLAG IMU_BUILD_FLAG_SENSOR_INT2_FIFO_FULL
#else
#define IMU_BUILD_SENSOR_INT2_FLAG 0u
#endif

#if ICM_IMU_TRIGGER_MODE == 2
#define IMU_BUILD_TRIGGER_FLAG IMU_BUILD_FLAG_SYNCHRONIZED_TIMER_TRIGGER
#else
#define IMU_BUILD_TRIGGER_FLAG 0u
#endif

#if ICM_HANDOFF_DIAGNOSTICS == 1
#define IMU_BUILD_HANDOFF_LAYOUT_FLAG IMU_BUILD_FLAG_HANDOFF_DIAGNOSTICS_V2
#else
#define IMU_BUILD_HANDOFF_LAYOUT_FLAG 0u
#endif

#if DXL_CRC_STM32_STRICT_HW == 1
#define IMU_BUILD_DXL_CRC_STRICT_FLAG IMU_BUILD_FLAG_DXL_CRC_STRICT_HW
#else
#define IMU_BUILD_DXL_CRC_STRICT_FLAG 0u
#endif

#if STM32C5_CORDIC_MATH == 1
#define IMU_BUILD_CORDIC_MATH_FLAG IMU_BUILD_FLAG_STM32C5_CORDIC_MATH
#else
#define IMU_BUILD_CORDIC_MATH_FLAG 0u
#endif

#if STM32C5_CORDIC_HIL == 1
#define IMU_BUILD_CORDIC_HIL_FLAGS \
    (IMU_BUILD_FLAG_STM32C5_CORDIC_HIL | IMU_BUILD_FLAG_LAB_ONLY)
#else
#define IMU_BUILD_CORDIC_HIL_FLAGS 0u
#endif

#if ICM_MOUNT_ALIGNMENT_WORKFLOW == 1
#define IMU_BUILD_MOUNT_WORKFLOW_FLAG \
    IMU_BUILD_FLAG_MOUNT_ALIGNMENT_WORKFLOW
#else
#define IMU_BUILD_MOUNT_WORKFLOW_FLAG 0u
#endif

#if ICM_BUILD_GIT_DIRTY
#define IMU_BUILD_DIRTY_FLAG IMU_BUILD_FLAG_DIRTY_SOURCE
#else
#define IMU_BUILD_DIRTY_FLAG 0u
#endif

#if defined(ICM_BUILD_SOURCE_HASH_AVAILABLE) && ICM_BUILD_SOURCE_HASH_AVAILABLE
#define IMU_BUILD_SOURCE_HASH_FLAG 0u
#else
#define IMU_BUILD_SOURCE_HASH_FLAG IMU_BUILD_FLAG_SOURCE_HASH_UNAVAILABLE
#endif

#if ICM_BUILD_ARTIFACT_FLASHABLE == 1u
#define IMU_BUILD_ARTIFACT_ROLE_FLAG \
    IMU_BUILD_FLAG_DEPLOYABLE_CHARACTERIZATION
#elif ICM_BUILD_ARTIFACT_FLASHABLE == 0u
#define IMU_BUILD_ARTIFACT_ROLE_FLAG \
    IMU_BUILD_FLAG_ANALYSIS_ONLY_NOT_FLASHABLE
#else
#error "ICM_BUILD_ARTIFACT_FLASHABLE must be 0 or 1"
#endif

_Static_assert(ICM_BUILD_LTO == 0 || ICM_BUILD_LTO == 1,
               "ICM_BUILD_LTO must be 0 or 1");
_Static_assert(ICM_BUILD_LTO == 1 ||
               ICM_BUILD_ARTIFACT_FLASHABLE == 0u,
               "non-LTO build must be marked non-flashable");
_Static_assert(ICM_IMU_PRODUCTION_PIPELINE == 0 ||
               STM32C5_CORDIC_MATH == 1 ||
               ICM_BUILD_ARTIFACT_FLASHABLE == 0u,
               "CORDIC-disabled production estimator must be non-flashable");
_Static_assert(STM32C5_CORDIC_HIL == 0 ||
               ICM_BUILD_ARTIFACT_FLASHABLE == 0u,
               "CORDIC HIL must never be a deployable artifact");

_Static_assert(ICM42688_ODR_HZ == 1000u ||
               ICM42688_ODR_HZ == 2000u ||
               ICM42688_ODR_HZ == 4000u ||
               ICM42688_ODR_HZ == 8000u,
               "unsupported build-manifest ODR");
_Static_assert(ICM_IMU_FIFO_WATERMARK == (ICM42688_ODR_HZ / 1000u),
               "FIFO watermark must produce a nominal 1 kHz batch rate");
_Static_assert(
    ICM_BOARD_PROFILE_ID <= UINT16_MAX,
    "board profile ID does not fit the binary build manifest");
_Static_assert(
    ICM_BOARD_INTERRUPT_COUNT <= UINT8_MAX,
    "interrupt count does not fit the binary build manifest");
_Static_assert(
    sizeof(ICM_BOARD_PROFILE_NAME) <=
        sizeof(((imu_build_manifest_t *)0)->board_profile_name),
    "board profile name does not fit the binary build manifest");
_Static_assert(
    sizeof(ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_NAME) <=
        sizeof(((imu_build_manifest_t *)0)->sensor_to_body_transform_name),
    "sensor-to-body transform name does not fit the binary build manifest");
_Static_assert(
    sizeof(ICM_BOARD_SENSOR_TO_BODY_QUALIFICATION) <=
        sizeof(((imu_build_manifest_t *)0)->sensor_to_body_qualification),
    "sensor-to-body qualification does not fit the binary build manifest");
_Static_assert(
    IMU_BUILD_MANIFEST_MAGIC == 0x494d554du,
    "binary build manifest magic changed");
_Static_assert(
    IMU_BUILD_MANIFEST_SCHEMA_VERSION == 1u,
    "binary build manifest schema changed");
_Static_assert(
    sizeof(imu_build_manifest_t) == 432u,
    "binary build manifest size changed");
_Static_assert(
    offsetof(imu_build_manifest_t, schema_version) == 4u,
    "schema version offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, struct_size) == 6u,
    "struct size offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, board_profile_id) == 10u,
    "board profile ID offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, board_interrupt_count) == 14u,
    "interrupt count offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, reserved0) == 15u,
    "reserved byte offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, sensor_to_body_transform_id) == 44u,
    "transform ID offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, board_profile_name) == 88u,
    "board profile name offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, sensor_to_body_transform_name) == 112u,
    "transform name offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, reserved1) == 419u,
    "reserved1 offset changed");
_Static_assert(
    offsetof(imu_build_manifest_t, sensor_to_body) == 420u,
    "sensor-to-body matrix offset changed");
_Static_assert(
    sizeof(((imu_build_manifest_t *)0)->sensor_to_body) == 9u,
    "sensor-to-body matrix size changed");
_Static_assert(
    offsetof(imu_build_manifest_t, reserved2) == 429u,
    "reserved2 offset changed");
_Static_assert(
    sizeof(ICM_BUILD_ARTIFACT_ROLE) == 28u,
    "artifact-role marker must occupy the fixed 28-byte field");

/*
 * Keep the role marker and structured record in distinct retained sections.
 * This gives post-link tooling an unambiguous record boundary while retaining
 * the filename-independent role identity used by the flashing safeguards.
 */
__attribute__((used, section(".imu_build_manifest.role")))
static const char build_artifact_role[] = ICM_BUILD_ARTIFACT_ROLE;

__attribute__((used, section(".imu_build_manifest.record")))
static const imu_build_manifest_t build_manifest = {
    .magic = IMU_BUILD_MANIFEST_MAGIC,
    .schema_version = IMU_BUILD_MANIFEST_SCHEMA_VERSION,
    .struct_size = (uint16_t)sizeof(imu_build_manifest_t),
    .profile_id = ICM_IMU_PROFILE_ID,
    .board_profile_id = ICM_BOARD_PROFILE_ID,
    .flags = (ICM_CHARACTERIZATION_ONLY ? IMU_BUILD_FLAG_CHARACTERIZATION_ONLY : 0u) |
             (ICM_ATTITUDE_UNQUALIFIED ? IMU_BUILD_FLAG_ATTITUDE_UNQUALIFIED : 0u) |
             IMU_BUILD_LAB_FLAG |
             IMU_BUILD_DIRTY_FLAG |
             IMU_BUILD_SOURCE_HASH_FLAG |
             IMU_BUILD_ARTIFACT_ROLE_FLAG |
             IMU_BUILD_VQF_INIT_FLAG |
             IMU_BUILD_SENSOR_CLOCK_FLAG |
             IMU_BUILD_SENSOR_INT2_FLAG |
             IMU_BUILD_TRIGGER_FLAG |
             IMU_BUILD_HANDOFF_LAYOUT_FLAG |
             IMU_BUILD_DXL_CRC_STRICT_FLAG |
             IMU_BUILD_CORDIC_MATH_FLAG |
             IMU_BUILD_CORDIC_HIL_FLAGS |
             IMU_BUILD_MOUNT_WORKFLOW_FLAG,
    .board_interrupt_count = ICM_BOARD_INTERRUPT_COUNT,
    .reserved0 = 0u,
    .sensor_odr_hz = ICM42688_ODR_HZ,
    .output_rate_hz = IMU_BUILD_OUTPUT_RATE_HZ,
    .fifo_watermark_samples = ICM_IMU_FIFO_WATERMARK,
    .control_table_version = ICM_CONTROL_TABLE_VERSION,
    .gyro_aaf_candidate_hz = 585u,
    .accel_aaf_candidate_hz = 585u,
    .profile_config_hash = ICM_PROFILE_CONFIG_HASH,
    .filter_coefficient_hash = ICM_FILTER_COEFFICIENT_HASH,
    .compiler_version = ((uint32_t)__GNUC__ << 16) |
                        ((uint32_t)__GNUC_MINOR__ << 8) |
                        (uint32_t)__GNUC_PATCHLEVEL__,
    .sensor_to_body_transform_id =
        ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID,
    .git_revision = ICM_BUILD_GIT_REVISION,
    .profile_name = ICM_BUILD_PROFILE_NAME,
    .board_profile_name = ICM_BOARD_PROFILE_NAME,
    .sensor_to_body_transform_name =
        ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_NAME,
    .sensor_to_body_qualification =
        ICM_BOARD_SENSOR_TO_BODY_QUALIFICATION,
    .qualification_marking = "CHARACTERIZATION_ONLY;ATTITUDE_UNQUALIFIED",
    .source_tree_sha256 = ICM_BUILD_SOURCE_TREE_SHA256,
    .profile_config_sha256 = ICM_PROFILE_CONFIG_SHA256,
    .filter_coefficient_sha256 = ICM_FILTER_COEFFICIENT_SHA256,
    .reserved1 = 0u,
    .sensor_to_body = ICM_BOARD_SENSOR_TO_BODY_INITIALIZER,
    /* MCU-generated 32000 Hz clock, gated by the application. */
    .reserved2 = {0u, 125u, 0u},
};

const imu_build_manifest_t *imu_build_manifest_get(void)
{
    return &build_manifest;
}
