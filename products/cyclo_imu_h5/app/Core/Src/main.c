/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef STM32C5_CORDIC_HIL
#define STM32C5_CORDIC_HIL 0
#endif

#include "cyclo_firmware_framework.h"
#include "cyclo_diag.h"
#include "cyclo_stm32_timebase.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "icm_app_boot_entry.h"
#include "icm_dxl_ct.h"
#include "icm_imu_public_contract.h"
#include "icm_dxl_uart.h"
#include "icm_persist.h"
#include "retained_h562.h"
#include "icm_sensor_clock.h"
#include "icm_sample_calibration.h"
#include "icm_sample_evidence.h"
#include "icm_sample_frame.h"
#include "icm_fatal_stop.h"
#include "icm_spi_dma.h"
#include "icm42670p.h"
#include "imu_fifo_gap_trace.h"
#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS
#include "imu_fifo_trace.h"
#endif

#if ICM_IMU_DEBUG_STREAM || !ICM_IMU_PRODUCTION_PIPELINE || \
    ICM_CT_DEBUG_DIAGNOSTICS || ICM_HANDOFF_DIAGNOSTICS
#error "REV07 requires the production pipeline. Use the profiles build for instrumentation."
#endif
#include "imu_accel_calibration.h"
#include "imu_build_manifest.h"
#include "imu_calibration_admission.h"
#include "imu_calibration_persistence_policy.h"
#include "imu_control_service_liveness.h"
#include "imu_frontend.h"
#include "imu_gyro_calibration.h"
#include "icm_realtime_pack.h"
#include "icm_write_policy.h"
#include "imu_profile.h"
#if ICM_MIXED_READ_PLAN
#include "icm_mixed_read.h"
#endif
#include "icm_dxl_capture_timer.h"
#include "imu_core_mount_alignment.h"
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
#include "imu_mount_alignment_capture.h"
#include "imu_precision_level_service.h"
#endif
#include "imu_mount_alignment_policy.h"
#include "imu_pipeline.h"
#include "imu_pipeline_coordinator.h"
#include "imu_service_policy.h"
#include "imu_vqf_build_config.h"
#if STM32C5_CORDIC_MATH
#include "stm32_cordic_math.h"
#endif
#if STM32C5_CORDIC_HIL
#include "stm32c5_cordic_hil.h"
#endif
#include "stm32_system.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ICM_IMU_ACTUAL_ODR_HZ ICM42688_ODR_HZ
#ifndef ICM42688_ODR_HZ
#define ICM42688_ODR_HZ 1000u
#endif
#ifndef ICM_IMU_PROFILE_ID
#define ICM_IMU_PROFILE_ID 0u
#endif
#ifndef ICM_IMU_FIFO_WATERMARK
#define ICM_IMU_FIFO_WATERMARK (ICM42688_ODR_HZ / 1000u)
#endif
#ifndef ICM_MOUNT_ALIGNMENT_WORKFLOW
#error "ICM_MOUNT_ALIGNMENT_WORKFLOW must be provided by the target build"
#endif
#ifndef ICM_MOUNT_ALIGNMENT_AB_BYPASS
#error "ICM_MOUNT_ALIGNMENT_AB_BYPASS must be provided by the target build"
#endif
#ifndef STM32C5_CORDIC_MATH
#define STM32C5_CORDIC_MATH 0
#endif

#if (ICM_IMU_DEBUG_STREAM != 0 && ICM_IMU_DEBUG_STREAM != 1) || \
    (ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != 0 && \
     ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != 1) || \
    (ICM_MOUNT_ALIGNMENT_WORKFLOW != 0 && \
     ICM_MOUNT_ALIGNMENT_WORKFLOW != 1) || \
    (ICM_MOUNT_ALIGNMENT_AB_BYPASS != 0 && \
     ICM_MOUNT_ALIGNMENT_AB_BYPASS != 1) || \
    (STM32C5_CORDIC_MATH != 0 && STM32C5_CORDIC_MATH != 1) || \
    (ICM_IMU_PRODUCTION_PIPELINE != 0 && \
     ICM_IMU_PRODUCTION_PIPELINE != 1)
#error "IMU firmware feature and role flags must be boolean"
#endif
#if ICM_IMU_PROFILE_ID == 0u && \
    ICM_MOUNT_ALIGNMENT_WORKFLOW != 1 && \
    ICM_MOUNT_ALIGNMENT_AB_BYPASS != 1
#error "production_1k requires the mount-alignment workflow"
#endif

#if ICM42688_ENABLE_INT2_FIFO_FULL && !ICM_BOARD_HAS_IMU_PIN9
#error "ICM-42688 INT2 requires a board route to physical sensor pin 9"
#endif
#if ICM42688_USE_CLKIN_32KHZ && !ICM_BOARD_HAS_IMU_PIN9 && !ICM42688_CLKIN_ALWAYS_ON
#error "ICM-42688 CLKIN requires a board route to physical sensor pin 9"
#endif
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != ICM_IMU_DEBUG_STREAM
#error "characterization observers must exactly match the raw IMUDBG role"
#endif

#define ICM_IMU_SAMPLE_PERIOD_S (1.0f / (float)ICM_IMU_ACTUAL_ODR_HZ)
#define ICM_ACCEL_Q20_SCALE 1048576.0f
#define ICM_TWO_PI 6.28318530717958647692f
#define ICM_ORIENTATION_ACCEL_LPF_CUTOFF_HZ 25u
#define ICM_LED_ERROR_DEBOUNCE_MS 250u
#define ICM_LED_SERVICE_PERIOD_MS 10u
#define ICM_DXL_PACKET_MAX 192u
#define ICM_DXL_PROCESS_BYTE_BUDGET 1024u
#define ICM_DXL_IDLE_DRAIN_ITERATIONS 4u
#define ICM_DXL_SAMPLE_DRAIN_ITERATIONS 2u
#define ICM_DXL_STATUS_BUILD_BYTE_BUDGET 32u
#define ICM_DXL_STATUS_CRC_BYTE_BUDGET 512u
#define ICM_DXL_RESET_GUARD_US 2000u
#define ICM_MCU_RESET_PREPARE_ATTEMPTS 3u
#define ICM_DXL_REALTIME_CHUNK_BYTE_BUDGET 32u
#define ICM_DXL_REALTIME_CYCLE_BUDGET 6000u
#define ICM_DXL_BACKGROUND_STATUS_CYCLE_BUDGET 2500u
#ifndef ICM_READ_VIEW_DIAGNOSTICS
#define ICM_READ_VIEW_DIAGNOSTICS 0
#endif
#ifndef ICM_RUNTIME_DIAGNOSTICS
#define ICM_RUNTIME_DIAGNOSTICS 0
#endif
#ifndef ICM_IMU_SCHEDULER_DIAGNOSTICS
#define ICM_IMU_SCHEDULER_DIAGNOSTICS 0
#endif
#define ICM_IMU_JOB_TIMING \
  (ICM_RUNTIME_DIAGNOSTICS || ICM_IMU_SCHEDULER_DIAGNOSTICS || ICM_IMU_PROFILE_DETAIL)
#if defined(__GNUC__) && !defined(__clang__)
/*
 * Keep cold paths, including optional telemetry, small.
 */
#define ICM_COLD_SIZE_OPT \
  __attribute__((cold, noinline, optimize("Oz")))
#elif defined(__clang__)
#define ICM_COLD_SIZE_OPT __attribute__((cold, noinline))
#else
#define ICM_COLD_SIZE_OPT
#endif
#define ICM_COMPARATOR_UNUSED __attribute__((unused))
#define ICM_IMU_SERVICE_HZ 1000u
#define ICM_CT_PUBLISH_DIVIDER (ICM42688_ODR_HZ / 1000u)
#define ICM_CT_PUBLISH_RATE_HZ ICM_IMU_ACTUAL_ODR_HZ
#define ICM_REALTIME_SNAPSHOT_COUNT 3u
#define ICM_IMU_TRIGGER_MODE_INT1 1u
#define ICM_IMU_TRIGGER_MODE_SYNCHRONIZED_TIMER 2u
#ifndef ICM_IMU_TRIGGER_MODE
#define ICM_IMU_TRIGGER_MODE ICM_IMU_TRIGGER_MODE_INT1
#endif
#define ICM_IMU_NOMINAL_FIFO_IRQ_PERIOD_US \
  (((1000000u * ICM_IMU_FIFO_WATERMARK) + ICM42688_ODR_HZ - 1u) / \
   ICM42688_ODR_HZ)
/*
 * One FIFO-threshold pulse may be coalesced while its prior asynchronous
 * count/data transaction is still in flight. The next observable edge can
 * therefore be two nominal periods after the last captured edge. Allow one
 * further period so the watchdog cannot expire on that exact boundary.
 * Sensor-timestamp continuity remains independently checked and still fails
 * closed on a real sample gap.
 */
#define ICM_IMU_WATCHDOG_TIMEOUT_US \
  (3u * ICM_IMU_NOMINAL_FIFO_IRQ_PERIOD_US)
#define ICM_CONTROL_SERVICE_DEADLINE_US \
  (4u * ICM_IMU_WATCHDOG_TIMEOUT_US)
#if ICM_CONTROL_SERVICE_DEADLINE_US == 0u || \
    ICM_CONTROL_SERVICE_DEADLINE_US >= INT32_MAX
#error "control-service deadline must be nonzero and wrap-safe"
#endif
#define ICM_IMU_STALE_FAULT_PERIOD_US 1000u
/*
 * The documented ICM-42688 self-test performs four 200-sample captures plus
 * stimulus/restore settling before FIFO acquisition starts.  Keep this
 * startup-only envelope above the bounded self-test deadline; the normal
 * running watchdog remains three profile-derived FIFO interrupt periods.
 */
#define ICM_IMU_STARTUP_FAULT_TIMEOUT_US 4000000u
#define ICM_DIAG_PERIOD_MS 100u
#define ICM_DXL_REALTIME_DRAIN_ITERATIONS 1u
#define ICM_IMU_ASYNC_PHASE_IDLE 0u
#define ICM_IMU_ASYNC_PHASE_WAIT_COUNT 1u
#ifndef ICM_PROFILE_ORIENTATION_LED
#define ICM_PROFILE_ORIENTATION_LED 0
#endif
#ifndef ICM_DXL_LATENCY_TEST_NO_IMU
#define ICM_DXL_LATENCY_TEST_NO_IMU 0
#endif
#ifndef ICM_STATUS_LED_ACTIVE_LOW
#define ICM_STATUS_LED_ACTIVE_LOW 1
#endif
#define ICM_REALTIME_PROOF_IMU_DEADLINE_US 1000u
/*
 * With no UART work pending, finish one complete 12-stage production sample
 * transaction in the same scheduler visit. The shared drain checks
 * imu_service_stop_requested_cb() after every bounded stage, so a newly
 * arrived DXL packet waits for at most the current stage rather than the
 * complete sample transaction. When RX was already pending, the independent
 * preempt limit below preserves one-stage/one-packet fairness.
 */
#ifndef ICM_IMU_DRAIN_MAX_ITERATIONS
#define ICM_IMU_DRAIN_MAX_ITERATIONS 12u
#endif
#define ICM_IMU_DXL_PENDING_DRAIN_MAX_ITERATIONS 1u
#define ICM_REALTIME_PROOF_FLAG_CYCLE_COUNTER (1u << 0)
#define ICM_REALTIME_PROOF_FLAG_IMU_CHECK_DEADLINE_MISS (1u << 1)
#define ICM_REALTIME_PROOF_FLAG_IMU_EVENT_DEADLINE_MISS (1u << 2)
#define ICM_REALTIME_PROOF_FLAG_DXL_REALTIME_BUDGET_EXHAUSTED (1u << 3)
#define ICM_REALTIME_PROOF_FLAG_DXL_BACKGROUND_OVER_DEADLINE (1u << 4)
#define ICM_REALTIME_PROOF_FLAG_CONTROL_SERVICE_TIMEOUT (1u << 5)
#define ICM_CORE_CLOCK_HZ 240000000u
#define ICM_IMU_TIMER_TRIGGER_HZ ICM_IMU_SERVICE_HZ
#define ICM_IMU_TIMER_MAX_PERIOD_TICKS 60000u
#define ICM_IMU_TIMER_PRESCALER 4u
#define ICM_IMU_TIMER_PERIOD_TICKS 48000u
#define ICM_IMU_TIMER_PROGRESS_READ_LIMIT 128u
#define ICM_STARTUP_FATAL_DXL_CRC UINT32_C(0x44584352)
#define ICM_STARTUP_FATAL_CORDIC_BASE UINT32_C(0x434f5200)

_Static_assert(
    ICM_CORE_CLOCK_HZ %
            ((ICM_IMU_TIMER_PRESCALER + 1u) *
             ICM_IMU_TIMER_TRIGGER_HZ) ==
        0u,
    "TIM15 trigger clock must divide exactly");
_Static_assert(
    ICM_CORE_CLOCK_HZ /
            ((ICM_IMU_TIMER_PRESCALER + 1u) *
             ICM_IMU_TIMER_TRIGGER_HZ) ==
        ICM_IMU_TIMER_PERIOD_TICKS,
    "TIM15 trigger register constants do not produce 1 kHz");

/*
 * The v48 control-table pose ABI is physical PCB/reference FLU while the
 * calibration engine is sensor-native. Keep the numeric ABI aligned so the
 * immutable package-to-PCB frame boundary cannot silently reinterpret an
 * enum after either header changes. This metadata deliberately does not pass
 * through the separately persisted PCB-to-robot mount alignment.
 */
_Static_assert(ICM_ACCEL_CAL_POSE_NONE == IMU_ACCEL_CAL_POSE_NONE,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_POS_X == IMU_ACCEL_CAL_POSE_POS_X,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_NEG_X == IMU_ACCEL_CAL_POSE_NEG_X,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_POS_Y == IMU_ACCEL_CAL_POSE_POS_Y,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_NEG_Y == IMU_ACCEL_CAL_POSE_NEG_Y,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_POS_Z == IMU_ACCEL_CAL_POSE_POS_Z,
               "accel pose ABI mismatch");
_Static_assert(ICM_ACCEL_CAL_POSE_NEG_Z == IMU_ACCEL_CAL_POSE_NEG_Z,
               "accel pose ABI mismatch");
_Static_assert(ICM_MOUNT_SOURCE_IDENTITY ==
                   ICM_MOUNT_ALIGNMENT_SOURCE_NONE,
               "persisted identity mount source ABI mismatch");
_Static_assert(ICM_MOUNT_SOURCE_LEVEL ==
                   ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL,
               "persisted level mount source ABI mismatch");
_Static_assert(ICM_MOUNT_SOURCE_MANUAL ==
                   ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL,
               "persisted manual mount source ABI mismatch");
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
_Static_assert(ICM_MOUNT_SOURCE_IDENTITY ==
                   IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY,
               "mount source ABI mismatch");
_Static_assert(ICM_MOUNT_SOURCE_LEVEL ==
                   IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL,
               "mount source ABI mismatch");
_Static_assert(ICM_MOUNT_SOURCE_MANUAL ==
                   IMU_MOUNT_ALIGNMENT_SOURCE_MANUAL,
               "mount source ABI mismatch");
_Static_assert((int)ICM_MOUNT_ALIGNMENT_SOURCE_NONE ==
                   (int)IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY,
               "persisted mount source ABI mismatch");
_Static_assert((int)ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ==
                   (int)IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL,
               "persisted mount source ABI mismatch");
_Static_assert((int)ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL ==
                   (int)IMU_MOUNT_ALIGNMENT_SOURCE_MANUAL,
               "persisted mount source ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_NONE ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_OK ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_MOTION_REJECTED ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_PREREQUISITE_INVALID ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_PREREQUISITE,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_INVALID_CANDIDATE ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CANDIDATE,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_IMU_OFFLINE ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_TIMEOUT ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_EXCESS_ANGLE ==
                   IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_EXCESS_TILT,
               "mount result ABI mismatch");
_Static_assert(ICM_MOUNT_RESULT_TIMEOUT ==
                   ICM_MOUNT_RESULT_IMU_OFFLINE + 1u &&
                   ICM_MOUNT_RESULT_EXCESS_ANGLE ==
                   ICM_MOUNT_RESULT_TIMEOUT + 1u,
               "mount prerequisite result range must remain contiguous");
#endif

_Static_assert(DXL_MAX_PARAM_SIZE >= ICM_CT_RAW_NATIVE_END,
               "The complete dashboard must fit one read");
_Static_assert(DXL_TX_BUFFER_SIZE >= DXL_MAX_STUFFED_STATUS_SIZE,
               "Reserve byte stuffing space for every accepted read");

static const cyclo_dxl_runtime_profile_t icm_dxl_runtime_profile = {
  .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
  .profile_id = ICM_MODEL_NUMBER,
  .timing = {
    .process_byte_budget = ICM_DXL_PROCESS_BYTE_BUDGET,
    .fast_packet_max = ICM_DXL_PACKET_MAX,
    .idle_drain_iterations = ICM_DXL_IDLE_DRAIN_ITERATIONS,
    .service_drain_iterations = ICM_DXL_SAMPLE_DRAIN_ITERATIONS,
    .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
  },
  .normal_status_build_byte_budget = ICM_DXL_STATUS_BUILD_BYTE_BUDGET,
  .normal_status_crc_byte_budget = ICM_DXL_STATUS_CRC_BYTE_BUDGET,
  .normal_status_build_cycle_budget = ICM_DXL_BACKGROUND_STATUS_CYCLE_BUDGET,
  .streaming_process_chunk_byte_budget = ICM_DXL_REALTIME_CHUNK_BYTE_BUDGET,
  .streaming_process_cycle_budget = ICM_DXL_REALTIME_CYCLE_BUDGET,
  .realtime_drain_iterations = ICM_DXL_REALTIME_DRAIN_ITERATIONS,
  .default_return_delay_us = 0u,
  .reset_guard_us = ICM_DXL_RESET_GUARD_US,
  /*
   * Persistent settings are rare maintenance writes.  Their synchronous hook
   * commits and verifies storage while the WRITE still uses the old link
   * settings, instead of requiring a one-second traffic gap that may never
   * occur under continuous controller reads.
   */
  .persist_idle_ms = 0u,
  .persist_max_pending_ms = 0u,
  .persist_flags = 0u,
  .deferred_response_policy = CYCLO_DXL_DEFERRED_RESPONSE_SNOOP,
  .deferred_slot_us = 0u,
  .diagnostics_level = CYCLO_DXL_DIAGNOSTICS_LEVEL_BASIC,
};

static const icm42670p_async_io_t icm_imu_async_io = {
  .start_read = icm_spi_dma_start_read,
  .ready = icm_spi_dma_ready,
  .complete = icm_spi_dma_complete,
  .abort = icm_spi_dma_abort,
  .user = NULL,
};
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/*
 * Debugger-visible boot-stop reason. It is written before Error_Handler()
 * while UART/DXL communication is still disabled.
 */
__attribute__((used)) volatile uint32_t icm_startup_fatal_code;
static dxl_slave_t dxl_slave;
static dxl_hal_t dxl_hal;
static dxl_control_table_t dxl_ct;
static cyclo_dxl_device_t cyclo_dxl_device;
static cyclo_runtime_t cyclo_runtime;
static cyclo_runtime_dxl_streaming_service_t dxl_streaming_service;
static cyclo_deferred_notify_t deferred_notify;
static bool deferred_control_service_grant;
static bool deferred_control_slot_consumed;
/*
 * Deliberately exported and retained so an SWD fault capture can inspect the
 * exact pending age, lifetime maximum, blocker history, and counters without
 * requiring the optional diagnostic control-table image.
 */
__attribute__((used))
imu_control_service_liveness_t icm_control_service_liveness;
static volatile uint32_t icm_clock_faults;
static stm32_system_clock_snapshot_t icm_clock_snapshot;
static uint8_t ct_data[ICM_CT_SIZE];
static icm_write_map_t write_map;
static cyclo_ct_memory_read_context_t ct_read_context;
typedef struct {
  cyclo_ct_memory_read_context_t *read_context;
  cyclo_deferred_notify_t *deferred_notify;
  cyclo_dxl_device_t *device;
} icm_ct_callback_context_t;
static icm_ct_callback_context_t ct_callback_context = {
  .read_context = &ct_read_context,
  .deferred_notify = &deferred_notify,
  .device = &cyclo_dxl_device,
};
#if ICM_READ_VIEW_DIAGNOSTICS
static cyclo_dynamic_ct_refresh_context_t read_view_refresh_context;
#endif
static cyclo_ct_snapshot_bank_t realtime_snapshot_bank;
static cyclo_ct_snapshot_slot_t realtime_snapshot_slots[ICM_REALTIME_SNAPSHOT_COUNT];
static cyclo_ct_publish_gate_t realtime_ct_publish_gate;
static bool realtime_ct_mirror_pending;
static cyclo_ct_snapshot_dxl_capture_release_t realtime_snapshot_capture_release_state;
static cyclo_ct_snapshot_dxl_capture_release_t realtime_ct_read_capture_release_state;
static icm_realtime_snapshot_t realtime_snapshots[ICM_REALTIME_SNAPSHOT_COUNT];
static uint8_t realtime_snapshot_direct_view[DXL_MAX_PARAM_SIZE];
static uint8_t realtime_snapshot_indirect_view[ICM_CT_INDIRECT_DATA_LEN];
static uint8_t realtime_snapshot_direct_capture_view[DXL_MAX_PARAM_SIZE];
static uint8_t realtime_snapshot_indirect_capture_view[ICM_CT_INDIRECT_DATA_LEN];
#if ICM_MIXED_READ_PLAN
static icm_mixed_read_t mixed_read;
static cyclo_ct_snapshot_segment_t realtime_snapshot_read_view_segments[ICM_MIXED_READ_SEGMENTS];
#else
static cyclo_ct_snapshot_segment_t realtime_snapshot_read_view_segments[ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT];
#endif
static cyclo_ct_snapshot_dxl_struct_read_view_provider_t realtime_snapshot_read_view_provider;
static uint32_t realtime_snapshot_sequence;

static icm_persist_params_t saved_params;
static icm_persist_params_t link_apply_rollback_params;
static icm_persist_params_t factory_reset_staged_params;
static icm_persist_storage_status_t persistence_storage_status;
static bool persistence_latched_fault;
static bool link_apply_transaction_pending;
static bool factory_reset_prepared;
static uint8_t cal_backup_uid[12];
static bool cal_backup_reboot_required;
static uint8_t cal_backup_last_result;
static bool imu_application_fifo_gap_pending;
static uint8_t factory_reset_prepared_option;
static icm42670p_t imu;
static uint8_t mcu_reset_rejected_count;
static imu_frontend_config_t imu_frontend_config;
/*
 * The immutable frontend transform ends in physical PCB/reference FLU. This
 * separate, reboot-only alignment rotates that reference frame into the
 * robot-body FLU frame consumed by every estimator and public output.
 */
static imu_mount_alignment_t base_mount_alignment;
static imu_mount_alignment_t active_manual_trim;
static imu_mount_alignment_t active_mount_alignment;
static imu_mount_alignment_runtime_rotation_t
    active_mount_rotation;
static const icm_sample_transforms_t sample_transforms = {
  .sensor_to_board = &imu_frontend_config,
  .board_to_robot = &active_mount_rotation,
};
static bool active_mount_alignment_from_persistence;
static bool active_mount_alignment_load_fault;
static imu_mount_alignment_active_provenance_t
    active_mount_alignment_provenance;
/*
 * Boot-latched authorization gate. A present-but-rejected mount record may
 * never silently authorize the identity fallback as robot-body data.
 */
static bool mount_alignment_load_invalid;
static bool manual_trim_from_persistence;
static bool manual_trim_load_invalid;
static bool manual_trim_candidate_valid;
static bool manual_trim_eeprom_saved;
static bool manual_trim_reboot_required;
static bool manual_trim_save_error;
static uint8_t manual_trim_result;
static uint32_t manual_trim_generation;
static imu_mount_alignment_t manual_trim_candidate;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static imu_mount_alignment_capture_t mount_alignment_capture;
static imu_precision_level_service_t precision_level_service;
#endif
static bool mount_alignment_eeprom_saved;
static bool mount_alignment_reboot_required;
static bool mount_alignment_save_error;
static bool mount_alignment_dependency_invalid;
static uint8_t mount_alignment_result;
static imu_pipeline_t production_pipeline;
static imu_pipeline_output_t production_output = {
  .q_wb = {1.0f, 0.0f, 0.0f, 0.0f},
  .profile_id = (uint16_t)ICM_IMU_PROFILE_ID,
  .health_state = IMU_HEALTH_BOOT,
};
static imu_pipeline_coordinator_t production_pipeline_coordinator;
static imu_calibration_admission_t calibration_admission;
static icm_sample_history_t production_history;
static bool production_gyro_calibration_from_persistence;
static bool production_accel_calibration_from_persistence;
static imu_gyro_calibration_t gyro_calibration;
static imu_accel_calibration_t accel_calibration;
static float gyro_bias_base_rad_s[3];
static uint8_t gyro_cal_status;
static uint32_t accel_cal_update_count;
static bool accel_cal_save_error;
static uint8_t accel_cal_result;
#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS
static cyclo_diag_timing_window_t dxl_sparse_indirect_profile_timing;
static uint32_t dxl_sparse_indirect_fail_count;
static uint16_t dxl_sparse_indirect_last_len;
static uint16_t dxl_sparse_indirect_max_len;
static cyclo_diag_timing_window_t dxl_direct_snapshot_profile_timing;
static uint32_t dxl_direct_snapshot_fail_count;
static uint16_t dxl_direct_snapshot_last_len;
static uint16_t dxl_direct_snapshot_max_len;
static uint32_t dxl_realtime_slice_count;
static uint32_t dxl_realtime_last_processed_bytes;
static uint32_t dxl_realtime_max_processed_bytes;
static uint32_t dxl_realtime_last_pending_before;
static uint32_t dxl_realtime_max_pending_before;
static uint32_t dxl_realtime_last_pending_after;
static uint32_t dxl_realtime_max_pending_after;
static uint32_t dxl_realtime_last_chunk_count;
static uint32_t dxl_realtime_max_chunk_count;
static uint32_t dxl_realtime_budget_exhausted_count;
static cyclo_diag_timing_window_t dxl_realtime_slice_timing;
static cyclo_diag_timing_window_t dxl_background_dispatch_timing;
static uint32_t dxl_status_build_last_cycles;
static uint32_t dxl_status_build_max_cycles;
#endif
#if ICM_READ_VIEW_DIAGNOSTICS
static uint32_t orientation_dt_last_us;
static uint32_t orientation_dt_min_us;
static uint32_t orientation_dt_max_us;
static uint32_t orientation_sample_delta_last;
static uint32_t orientation_sample_delta_max;
#endif
#if ICM_DXL_LATENCY_DIAGNOSTICS
static uint32_t dxl_latency_diag_last_update_ms;
#endif
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
static uint32_t imu_scheduler_diag_last_update_ms;
#endif
static cyclo_status_led_t status_led;
static uint32_t led_error_since_ms;
static uint8_t led_output_state = 0xffu;
static uint32_t led_last_update_ms;
static volatile uint8_t dxl_irq_event_pending;
static cyclo_service_event_t imu_service_int1_event;
#if ICM42688_ENABLE_INT2_FIFO_FULL
static cyclo_service_event_t imu_service_int2_event;
static volatile uint32_t imu_service_int2_irq_count;
static volatile uint32_t imu_service_int2_poll_request_count;
#endif
static cyclo_service_event_t imu_service_watchdog_event;
static volatile bool imu_service_watchdog_armed;
static imu_service_acquisition_epoch_t imu_service_acquisition_epoch;
static uint32_t imu_service_missed_event_count;
static uint32_t imu_service_fallback_count;
static uint32_t imu_service_poll_count;
static uint32_t imu_service_no_sample_count;
static uint32_t imu_service_sample_count;
static uint32_t imu_service_monitor_start_us;
static uint32_t imu_service_last_fresh_sample_us;
static uint32_t imu_service_last_stale_fault_us;
static bool imu_service_have_fresh_sample;
static bool imu_service_have_stale_fault;
static uint32_t imu_service_last_event_batch;
static uint32_t imu_service_max_event_batch;
static uint8_t imu_service_max_samples_per_poll;
static uint32_t imu_service_watchdog_last_age_us;
#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS
static uint32_t imu_service_exti_to_poll_last_cycles;
static uint32_t imu_service_exti_to_poll_max_cycles;
static cyclo_diag_timing_window_t imu_service_poll_timing;
static cyclo_diag_timing_window_t imu_service_sample_timing;
static cyclo_diag_timing_window_t imu_service_run_timing;
static cyclo_diag_timing_window_t imu_service_pending_timing;
#if ICM_RUNTIME_DIAGNOSTICS
static uint32_t imu_service_check_last_cycle;
#endif
static uint32_t imu_service_check_gap_last_cycles;
static uint32_t imu_service_check_gap_max_cycles;
static uint32_t imu_service_check_deadline_miss_count;
static uint32_t imu_service_event_deadline_miss_count;
static imu_fifo_schedule_t fifo_schedule;
#endif
static bool gyro_cal_eeprom_saved;
static bool gyro_cal_save_error;
static uint8_t gyro_cal_result;
static bool accel_cal_eeprom_saved;

typedef enum {
  ICM_IMU_SAMPLE_JOB_IDLE = 0,
  ICM_IMU_SAMPLE_JOB_ADMISSION,
  ICM_IMU_SAMPLE_JOB_GYRO_CALIBRATION,
  ICM_IMU_SAMPLE_JOB_ACCEL_CALIBRATION,
  ICM_IMU_SAMPLE_JOB_FRONTEND,
  ICM_IMU_SAMPLE_JOB_COMPARATOR, /* Reserved stage ID in production. */
  ICM_IMU_SAMPLE_JOB_PIPELINE_BEGIN,
  ICM_IMU_SAMPLE_JOB_PIPELINE_STEP,
  ICM_IMU_SAMPLE_JOB_COMMIT,
} icm_imu_sample_job_stage_t;

/*
 * One statically allocated sample transaction. Calibration, provenance,
 * estimator, and public output all advance on private candidates. The main
 * scheduler may run multiple bounded stages while idle, but checks for
 * realtime DXL work between every stage; only COMMIT changes authoritative
 * state.
 */
typedef struct {
  icm_imu_sample_job_stage_t stage;
  /* Last decoded sample, also used by foreground calibration commands.
   * Stable throughout a job. Finish and cancel retain it until the next pop. */
  icm42670p_sample_t sample;
  icm_sample_calibration_t calibration;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  bool quick_capture_active;
  bool precision_capture_active;
  imu_mount_alignment_capture_t mount_alignment_capture;
  imu_precision_level_service_t precision_level_service;
#endif
  icm_sample_frame_t frame;
  imu_pipeline_coordinator_transaction_t coordinator_transaction;
  imu_pipeline_coordinator_result_t coordinator_result;
#if ICM_IMU_JOB_TIMING
  uint32_t processing_cycles;
#endif
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  uint8_t mount_alignment_result;
#endif
  bool accel_cal_eeprom_saved;
  bool accel_cal_save_error;
  bool fault_aborted;
} icm_imu_sample_job_t;

static icm_imu_sample_job_t imu_sample_job;
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
static uint32_t imu_sample_job_epoch_abort_count;
static uint32_t imu_sample_job_freshness_abort_count;
typedef struct {
  uint32_t job_start_cycle;
  uint32_t previous_stage_exit_cycle;
  uint32_t completed_count;
  uint32_t last_wall_cycles;
  uint32_t max_wall_cycles;
  uint32_t last_cpu_cycles;
  uint32_t max_cpu_cycles;
  uint32_t max_interstage_gap_cycles;
  uint32_t max_interstage_path;
  uint32_t max_stage_cycles;
  uint32_t max_stage_id;
  uint32_t previous_stage_id;
} icm_imu_scheduler_diagnostics_t;

static icm_imu_scheduler_diagnostics_t imu_scheduler_diagnostics;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void dxl_setup(void);
static void icm_validate_clock_config(void);
static void icm_configure_irq_priorities(void);
static uint16_t icm_dxl_rx_pending(void *user);
static void icm_dxl_begin_budget(uint16_t byte_budget, void *user);
static uint32_t icm_dxl_cycle_now(void *user);
static uint32_t icm_irq_guard_lock(void *user);
static void icm_irq_guard_unlock(uint32_t state, void *user);
#if ICM_DXL_LATENCY_TEST_NO_IMU
#define ICM_NO_IMU_TEST_UNUSED __attribute__((unused))
#else
#define ICM_NO_IMU_TEST_UNUSED
#endif
#if ICM_RUNTIME_DIAGNOSTICS
static void icm_dxl_streaming_observe(
    dxl_dispatch_context_t context,
    uint16_t processed,
    const cyclo_runtime_dxl_fast_result_t *result,
    void *user);
static void icm_framework_observe_background_cycles(uint32_t cycles, void *user);
#endif
void icm_dxl_note_uart_irq(void);
void icm_imu_int1_irq(void);
#if ICM42688_ENABLE_INT2_FIFO_FULL
void icm_imu_int2_irq(void);
#endif
void icm_imu_service_timer_trigger_irq(void);
void icm_imu_service_watchdog_irq(void);
static void ICM_NO_IMU_TEST_UNUSED imu_service_int1_setup(void);
#if ICM42688_ENABLE_INT2_FIFO_FULL
static void imu_service_int2_setup(void);
static uint32_t imu_service_take_int2_events(
    uint32_t *last_event_cycle,
    bool *last_event_cycle_valid);
#endif
static void ICM_NO_IMU_TEST_UNUSED imu_service_timer_setup(void);
static uint32_t imu_service_take_events(
    uint32_t *last_event_cycle,
    bool *last_event_cycle_valid);
static uint32_t imu_service_take_watchdog_ticks(void);
static bool imu_service_watchdog_due(void);
static bool imu_service_has_pending_samples(void);
static bool imu_service_acquisition_event_pending(void);
static bool imu_service_driver_completion_ready(void);
static bool imu_service_acquisition_admission_safe(void);
static bool imu_service_work_ready(void);
static bool imu_service_deferred_control_slot_available(void);
#if !ICM_DXL_LATENCY_TEST_NO_IMU
static bool imu_service_control_grant_should_yield(void);
#endif
static imu_control_service_blocker_mask_t
control_service_liveness_blockers(void);
static bool control_service_liveness_begin_now(
    bool persistence_expected);
static void control_service_liveness_finish_now(void);
static void control_service_liveness_observe_now(void);
static bool imu_service_work_ready_for_scheduler(void);
static bool icm_dxl_should_yield(void *user);
static bool imu_service_work_ready_cb(void *user);
static bool imu_service_run_once_cb(void *user);
static bool imu_service_stop_requested_cb(void *user);
static bool imu_service_poll_once_cb(void *user);
static bool imu_service_process_pending_samples_cb(void *user);
static bool imu_service_run_due(void);
static void imu_service_run_and_drain_due_for_scheduler(void);
static bool imu_service_run_due_impl(void);
static bool imu_service_process_pending_samples(void);
static bool imu_service_poll_once(void);
static bool imu_service_publish_stale_fault(bool immediate);
#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS || ICM_IMU_SCHEDULER_DIAGNOSTICS
static uint32_t realtime_proof_deadline_cycles(void);
#endif
#if ICM_RUNTIME_DIAGNOSTICS
static void realtime_proof_observe_imu_check(uint32_t now_cycles);
static void realtime_proof_observe_imu_event_latency(uint32_t latency_cycles);
#endif
#if ICM_IMU_PROFILE_DETAIL
static void scheduler_imu_drain_profiled(uint32_t phase);
#else
#define scheduler_imu_drain_profiled(phase) imu_service_run_and_drain_due_for_scheduler()
#endif
static uint16_t dxl_service_realtime(bool imu_ready_before);
static bool dxl_realtime_work_pending(void);
static bool dxl_response_work_pending(void);
static bool dxl_physical_tx_busy(void);
static bool scheduler_new_rx_fenced(void);
static void dxl_service_response_slice(void);
static bool dxl_service_committed_control(void *user);
static void dxl_service_slow_housekeeping(void *user);
static bool scheduler_dxl_realtime_pending(void *user);
static bool scheduler_dxl_response_pending(void *user);
static bool scheduler_realtime_work_ready(void *user);
static uint16_t scheduler_process_dxl_realtime(bool realtime_ready_before, void *user);
static void scheduler_process_dxl_response_slice(void *user);
static void scheduler_drain_realtime_work(cyclo_runtime_realtime_drain_phase_t phase,
                                          void *user);
static void scheduler_service_housekeeping(void *user);
static void scheduler_process_slow_service(void *user);
static void ICM_NO_IMU_TEST_UNUSED imu_setup(void);
static void imu_configure_spi_bus(SPI_TypeDef *spi,
                                  GPIO_TypeDef *cs_port,
                                  uint32_t cs_pin);
static bool imu_sample_job_active(void);
static void imu_sample_job_start(void);
static bool imu_sample_job_run_stage(bool *completed);
static void imu_sample_job_cancel(void);
static void imu_sample_job_finish_success(void);
static bool imu_sample_job_pipeline_begin(void);
static bool imu_sample_job_commit(void);
static bool imu_sample_job_source_epoch_valid(void);
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static bool imu_sample_job_update_mount_capture(void);
#endif
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
static void imu_scheduler_diagnostics_init(void);
static void imu_scheduler_diagnostics_note_job_start(
    uint32_t start_cycle,
    uint32_t start_cycles);
static void imu_scheduler_diagnostics_note_stage_start(
    icm_imu_sample_job_stage_t stage,
    uint32_t start_cycle);
static void imu_scheduler_diagnostics_note_stage_end(
    icm_imu_sample_job_stage_t stage,
    uint32_t end_cycle,
    uint32_t elapsed_cycles);
static void imu_scheduler_diagnostics_note_job_complete(
    uint32_t end_cycle,
    uint32_t cpu_cycles);
static void imu_scheduler_diagnostics_update_ct(void);
#endif
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static bool imu_mount_alignment_stationary_evidence_snapshot(
    const imu_pipeline_t *pipeline,
    imu_mount_alignment_stationary_evidence_t *evidence);
static bool mount_alignment_capture_is_collecting(
    const imu_mount_alignment_capture_t *capture);
static bool precision_level_session_active(
    const imu_precision_level_service_t *service);
static void precision_level_update_ct(
    const imu_precision_level_service_t *service);
#endif
static void mount_alignment_control_init(void);
static void ICM_COLD_SIZE_OPT
mount_alignment_update_ct(bool update_staging_rpy);
static void mount_alignment_handle_command(uint8_t command);
static void mount_alignment_refresh_dependency_status(void);
static void manual_trim_control_init(void);
static void manual_trim_update_ct(void);
static void manual_trim_handle_command(uint8_t command);
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static void mount_alignment_invalidate_level_candidate(void);
#endif
static void imu_calibration_apply_rejection(
    imu_calibration_reject_flags_t reject_flags);
static uint8_t imu_hw_error_from_sample(const icm42670p_sample_t *sample);
static uint8_t imu_production_hw_error(
    const icm42670p_sample_t *sample);
static void gyro_calibration_setup(void);
static void gyro_calibration_save_current(void);
static void gyro_calibration_clear_saved(void);
static void accel_calibration_setup(void);
static void accel_calibration_update_ct(const icm42670p_sample_t *sample, uint8_t status);
static bool accel_calibration_solve_current(void);
static bool accel_calibration_save_current(void);
static bool accel_calibration_solve_and_save_current(void);
static void accel_calibration_clear_live(void);
static void accel_calibration_clear_current(void);
static float q20_to_float(int32_t value);
static int32_t value_to_q20(float value);
static void realtime_snapshot_publish(const icm42670p_sample_t *sample, uint8_t hw_error);
#if ICM_RUNTIME_DIAGNOSTICS
static void dxl_sparse_indirect_profile_observe(uint16_t length,
                                                uint32_t cycles,
                                                bool success);
static void dxl_direct_snapshot_profile_observe(uint16_t length,
                                                uint32_t cycles,
                                                bool success);
static void dxl_realtime_profile_observe(uint16_t processed,
                                         const cyclo_runtime_dxl_fast_result_t *result);
#endif
static int32_t scaled_value_to_i32(double value, double scale);
static void led_apply_from_ct(void);
static void led_service_run_due(void);
static void led_status_update(void);
static cyclo_status_led_state_t led_auto_status(void);
static void led_set(uint8_t enabled);
static int16_t icm_ct_read_cb(uint16_t address,
                              uint8_t *data,
                              uint16_t length,
                              void *user_data);
static void icm_ct_write_notify_cb(uint16_t address,
                                   uint16_t length,
                                   void *user_data);
static int16_t ct_write_cb(uint16_t address, const uint8_t *data, uint16_t length, void *user_data);
static void icm_framework_board_write_notify(uint16_t address, uint16_t length, void *user);
static void icm_framework_apply_id(uint8_t id, void *user);
static bool icm_framework_apply_baud(uint8_t baud_index, void *user);
static void icm_framework_apply_return_delay(uint8_t return_delay, void *user);
static bool icm_framework_persist_now(void *user);
static void icm_framework_request_reboot(void *user);
static void icm_framework_request_bootloader(void *user);
static bool icm_prepare_mcu_reset(void);
static void icm_request_mcu_reset(bool enter_bootloader);
static uint32_t icm_framework_now_ms(void *user);
#if ICM_RUNTIME_DIAGNOSTICS
static uint32_t realtime_snapshot_read_view_cycle_now(void *user);
static void realtime_snapshot_read_view_observe(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    bool prepared,
    cyclo_ct_snapshot_fast_view_source_t source,
    uint32_t cycles,
    void *user);
#endif
#if ICM_DXL_LATENCY_DIAGNOSTICS
static void dxl_latency_diagnostics_update_ct(void);
#endif
static uint8_t dxl_baud_index_sanitize(uint8_t index);
static uint32_t dxl_baudrate_from_index(uint8_t index);
static uint16_t dxl_effective_return_delay_us(void);
static void icm_status_led_gpio_init(void);
static void persistence_status_refresh(void);
static void persistence_restore_durable_common(void);
static bool persist_params(void);
static void reboot_cb(dxl_slave_t *slave);
static void bootloader_entry_cb(dxl_slave_t *slave);
static uint8_t factory_reset_prepare_cb(
    dxl_slave_t *slave,
    uint8_t option);
static void factory_reset_cb(dxl_slave_t *slave, uint8_t option);
static void cal_backup_update_ct(void);
static void calibration_source_update_ct(void);
static void cal_backup_handle_command(uint32_t command);
#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS
static void dxl_status_build_profile_observe(const icm_dxl_uart_profile_t *profile);
#endif
static void ct_store8(uint16_t address, uint8_t value);
static void ct_store16(uint16_t address, uint16_t value);
static void ct_store32(uint16_t address, uint32_t value);
static void configure_default_fast_packet_map(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static const cyclo_dxl_device_hooks_t cyclo_dxl_hooks = {
  .refresh_dynamic_ct = NULL,
  .on_fast_write = icm_framework_board_write_notify,
  .apply_id = icm_framework_apply_id,
  .apply_baud = icm_framework_apply_baud,
  .apply_return_delay = icm_framework_apply_return_delay,
  .apply_status_return_level = NULL,
  .persist_now = icm_framework_persist_now,
  .factory_defaults = NULL,
  .request_reboot = icm_framework_request_reboot,
  .request_bootloader = icm_framework_request_bootloader,
  .now_ms = icm_framework_now_ms,
  .delay_us = NULL,
};

static cyclo_service_event_guard_t icm_irq_guard;
static cyclo_dxl_read_view_chain_t icm_read_view_chain;
static cyclo_runtime_realtime_loop_config_t realtime_loop_config;
static cyclo_runtime_slow_service_config_t slow_service_config;
static cyclo_runtime_realtime_work_service_t imu_realtime_work_service;

static void ct_store8(uint16_t address, uint8_t value)
{
  if (address < ICM_CT_SIZE) {
    ct_data[address] = value;
  }
}

static void ct_store16(uint16_t address, uint16_t value)
{
  if (address + 2u <= ICM_CT_SIZE) {
    ct_data[address + 0u] = (uint8_t)(value & 0xFFu);
    ct_data[address + 1u] = (uint8_t)((value >> 8) & 0xFFu);
  }
}

static void ct_store32(uint16_t address, uint32_t value)
{
  if (address + 4u <= ICM_CT_SIZE) {
    ct_data[address + 0u] = (uint8_t)(value & 0xFFu);
    ct_data[address + 1u] = (uint8_t)((value >> 8) & 0xFFu);
    ct_data[address + 2u] = (uint8_t)((value >> 16) & 0xFFu);
    ct_data[address + 3u] = (uint8_t)((value >> 24) & 0xFFu);
  }
}

static void configure_default_fast_packet_map(void)
{
  uint16_t index = 0u;

  for (uint16_t offset = 0u;
       offset < ICM_FAST_PACKET_SOURCE_PREFIX_LEN;
       offset++, index++) {
    dxl_ct_write16(&dxl_ct,
                   (uint16_t)(ICM_CT_INDIRECT_ADDRESS_BASE + index * 2u),
                   (uint16_t)(ICM_FAST_PACKET_SOURCE_PREFIX_ADDR + offset));
  }
  for (uint16_t offset = 0u;
       offset < ICM_FAST_PACKET_SOURCE_QUAT_LEN;
       offset++, index++) {
    dxl_ct_write16(&dxl_ct,
                   (uint16_t)(ICM_CT_INDIRECT_ADDRESS_BASE + index * 2u),
                   (uint16_t)(ICM_FAST_PACKET_SOURCE_QUAT_ADDR + offset));
  }
  for (uint16_t offset = 0u;
       offset < ICM_FAST_PACKET_SOURCE_STATUS_LEN;
       offset++, index++) {
    dxl_ct_write16(&dxl_ct,
                   (uint16_t)(ICM_CT_INDIRECT_ADDRESS_BASE + index * 2u),
                   (uint16_t)(ICM_FAST_PACKET_SOURCE_STATUS_ADDR + offset));
  }
}

/*
 * Keep persistence failures both boot-latched and visible through the
 * standard hardware-error byte. This is deliberately out of line: the same
 * fail-closed transition is used by every configuration transaction, and
 * duplicating it at each cold error path wastes flash and invites drift.
 */
static void ICM_COLD_SIZE_OPT persistence_latch_public_fault(void)
{
  persistence_latched_fault = true;
  ct_data[ICM_CT_HW_ERROR] =
      (uint8_t)(ct_data[ICM_CT_HW_ERROR] |
                ICM_HW_ERR_PERSISTENCE);
}

#if ICM_READ_VIEW_DIAGNOSTICS
static uint32_t imu_service_event_overrun_total(void)
{
  uint32_t int1_overrun =
      cyclo_service_event_overrun_count(&imu_service_int1_event);
  uint32_t watchdog_overrun =
      cyclo_service_event_overrun_count(&imu_service_watchdog_event);
#if ICM42688_ENABLE_INT2_FIFO_FULL
  uint32_t int2_overrun =
      cyclo_service_event_overrun_count(&imu_service_int2_event);

  if (UINT32_MAX - int1_overrun < int2_overrun) {
    return UINT32_MAX;
  }
  int1_overrun += int2_overrun;
#endif
  if (UINT32_MAX - int1_overrun < watchdog_overrun) {
    return UINT32_MAX;
  }
  return int1_overrun + watchdog_overrun;
}

static void icm_dynamic_refresh_imu_service(void *user)
{
  (void)user;
  cyclo_service_event_snapshot_t int1_event;
#if ICM42688_ENABLE_INT2_FIFO_FULL
  cyclo_service_event_snapshot_t int2_event;
#endif
  cyclo_service_event_snapshot_t watchdog_event;
  cyclo_diag_timing_window_snapshot_t poll_timing;
  cyclo_diag_timing_window_snapshot_t sample_timing;
  uint32_t overrun_count;
  uint8_t status = 0u;

  cyclo_service_event_snapshot(&imu_service_int1_event, &int1_event);
#if ICM42688_ENABLE_INT2_FIFO_FULL
  cyclo_service_event_snapshot(&imu_service_int2_event, &int2_event);
#endif
  cyclo_service_event_snapshot(&imu_service_watchdog_event, &watchdog_event);
  cyclo_diag_timing_window_snapshot(&imu_service_poll_timing, &poll_timing);
  cyclo_diag_timing_window_snapshot(&imu_service_sample_timing, &sample_timing);
  overrun_count = imu_service_event_overrun_total();

  if (cyclo_stm32_timebase_has_cycle_counter()) {
    status |= ICM_IMU_SERVICE_STATUS_CYCLE_COUNTER;
  }
  if (int1_event.pending_count != 0u ||
#if ICM42688_ENABLE_INT2_FIFO_FULL
      int2_event.pending_count != 0u ||
#endif
      watchdog_event.pending_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_PENDING_EVENT;
  }
  if (imu_service_missed_event_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_MISSED_EVENT;
  }
  if (overrun_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_EVENT_OVERRUN;
  }
  if (imu_service_no_sample_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_NO_SAMPLE;
  }
  if (int1_event.signal_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_INT1_ACTIVE;
  }
  if (imu_service_fallback_count != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_FALLBACK_USED;
  }
  if (LL_GPIO_IsInputPinSet(ICM_INT1_GPIO_Port, ICM_INT1_Pin) != 0u) {
    status |= ICM_IMU_SERVICE_STATUS_PB1_HIGH;
  }

  ct_store32(ICM_CT_IMU_SERVICE_RATE_HZ, ICM_IMU_SERVICE_HZ);
  ct_store32(ICM_CT_IMU_SERVICE_INT1_IRQ_COUNT, int1_event.signal_count);
  ct_store32(ICM_CT_IMU_SERVICE_PENDING_EVENTS, int1_event.pending_count);
  ct_store32(ICM_CT_IMU_SERVICE_MISSED_EVENTS, imu_service_missed_event_count);
  ct_store32(ICM_CT_IMU_SERVICE_OVERRUN_COUNT, overrun_count);
  ct_store32(ICM_CT_IMU_SERVICE_POLL_COUNT, imu_service_poll_count);
  ct_store32(ICM_CT_IMU_SERVICE_NO_SAMPLE_COUNT, imu_service_no_sample_count);
  ct_store32(ICM_CT_IMU_SERVICE_SAMPLE_COUNT, imu_service_sample_count);
  ct_store32(ICM_CT_IMU_SERVICE_LAST_EVENT_BATCH, imu_service_last_event_batch);
  ct_store32(ICM_CT_IMU_SERVICE_MAX_EVENT_BATCH, imu_service_max_event_batch);
  ct_store32(ICM_CT_IMU_SERVICE_MAX_SAMPLES_PER_POLL,
               imu_service_max_samples_per_poll);
  ct_store32(ICM_CT_IMU_SERVICE_POLL_LAST_CYCLES, poll_timing.last_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_POLL_MAX_CYCLES, poll_timing.max_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_POLL_AVG_CYCLES, poll_timing.avg_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_SAMPLE_LAST_CYCLES, sample_timing.last_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_SAMPLE_MAX_CYCLES, sample_timing.max_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_SAMPLE_AVG_CYCLES, sample_timing.avg_cycles);
  ct_store8(ICM_CT_IMU_SERVICE_STATUS, status);
  ct_store8(ICM_CT_IMU_SERVICE_TRIGGER_MODE, (uint8_t)ICM_IMU_TRIGGER_MODE);
  ct_store8(ICM_CT_IMU_SERVICE_PB1_LEVEL,
              LL_GPIO_IsInputPinSet(ICM_INT1_GPIO_Port, ICM_INT1_Pin) != 0u ? 1u : 0u);
  ct_store32(ICM_CT_IMU_SERVICE_WATCHDOG_IRQ_COUNT,
               watchdog_event.signal_count);
  ct_store32(ICM_CT_IMU_SERVICE_FALLBACK_COUNT, imu_service_fallback_count);
  ct_store32(ICM_CT_IMU_SERVICE_INT1_LAST_INTERVAL_CYCLES,
               int1_event.last_interval_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_INT1_MIN_INTERVAL_CYCLES,
               int1_event.min_interval_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_INT1_MAX_INTERVAL_CYCLES,
               int1_event.max_interval_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_EXTI_TO_POLL_LAST_CYCLES,
               imu_service_exti_to_poll_last_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_EXTI_TO_POLL_MAX_CYCLES,
               imu_service_exti_to_poll_max_cycles);
  ct_store32(ICM_CT_IMU_SERVICE_WATCHDOG_LAST_AGE_US,
               imu_service_watchdog_last_age_us);
  ct_store32(ICM_CT_IMU_ORIENTATION_DT_LAST_US,
               orientation_dt_last_us);
  ct_store32(ICM_CT_IMU_ORIENTATION_DT_MIN_US,
               orientation_dt_min_us);
  ct_store32(ICM_CT_IMU_ORIENTATION_DT_MAX_US,
               orientation_dt_max_us);
  ct_store32(ICM_CT_IMU_ORIENTATION_SAMPLE_DELTA_LAST,
               orientation_sample_delta_last);
  ct_store32(ICM_CT_IMU_ORIENTATION_SAMPLE_DELTA_MAX,
               orientation_sample_delta_max);
}

static void icm_dynamic_refresh_realtime_proof(void *user)
{
  (void)user;
  icm_dxl_uart_profile_t profile;
  cyclo_diag_timing_window_snapshot_t imu_run;
  cyclo_diag_timing_window_snapshot_t dxl_realtime;
  cyclo_diag_timing_window_snapshot_t dxl_background;
  cyclo_diag_timing_window_snapshot_t direct_snapshot;
  cyclo_diag_timing_window_snapshot_t sparse_indirect;
  uint32_t cycles_per_us = cyclo_stm32_timebase_cycles_per_us();
  uint32_t deadline_cycles = realtime_proof_deadline_cycles();
  uint32_t flags = 0u;
  uint16_t address = ICM_CT_REALTIME_PROOF_BASE;

  icm_dxl_uart_get_profile(&profile);
  dxl_status_build_profile_observe(&profile);
  cyclo_diag_timing_window_snapshot(&imu_service_run_timing, &imu_run);
  cyclo_diag_timing_window_snapshot(&dxl_realtime_slice_timing,
                                    &dxl_realtime);
  cyclo_diag_timing_window_snapshot(&dxl_background_dispatch_timing,
                                    &dxl_background);
  cyclo_diag_timing_window_snapshot(&dxl_direct_snapshot_profile_timing,
                                    &direct_snapshot);
  cyclo_diag_timing_window_snapshot(&dxl_sparse_indirect_profile_timing,
                                    &sparse_indirect);

  if (cyclo_stm32_timebase_has_cycle_counter()) {
    flags |= ICM_REALTIME_PROOF_FLAG_CYCLE_COUNTER;
  }
  if (imu_service_check_deadline_miss_count != 0u) {
    flags |= ICM_REALTIME_PROOF_FLAG_IMU_CHECK_DEADLINE_MISS;
  }
  if (imu_service_event_deadline_miss_count != 0u) {
    flags |= ICM_REALTIME_PROOF_FLAG_IMU_EVENT_DEADLINE_MISS;
  }
  if (dxl_realtime_budget_exhausted_count != 0u) {
    flags |= ICM_REALTIME_PROOF_FLAG_DXL_REALTIME_BUDGET_EXHAUSTED;
  }
  if (deadline_cycles != 0u &&
      dxl_background.max_cycles > deadline_cycles) {
    flags |= ICM_REALTIME_PROOF_FLAG_DXL_BACKGROUND_OVER_DEADLINE;
  }
  if (imu_control_service_liveness_timeout_latched(
          &icm_control_service_liveness)) {
    flags |= ICM_REALTIME_PROOF_FLAG_CONTROL_SERVICE_TIMEOUT;
  }

  ct_store32(address, cycles_per_us); address = (uint16_t)(address + 4u);
  ct_store32(address, deadline_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_service_check_gap_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_service_check_gap_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_service_check_deadline_miss_count); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_service_event_deadline_miss_count); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_run.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_run.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, imu_run.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_background.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_background.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_background.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, direct_snapshot.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_status_build_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_status_build_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, flags);
}

static void icm_dynamic_refresh_realtime_phase(void *user)
{
  (void)user;
  cyclo_diag_timing_window_snapshot_t pending;
  cyclo_diag_timing_window_snapshot_t poll;
  cyclo_diag_timing_window_snapshot_t sample;
  icm42670p_profile_t profile;
  uint32_t flags = 0u;
  uint16_t address = ICM_CT_REALTIME_PHASE_BASE;

  cyclo_diag_timing_window_snapshot(&imu_service_pending_timing, &pending);
  cyclo_diag_timing_window_snapshot(&imu_service_poll_timing, &poll);
  cyclo_diag_timing_window_snapshot(&imu_service_sample_timing, &sample);
  icm42670p_get_profile(&imu, &profile);

  if (cyclo_stm32_timebase_has_cycle_counter()) {
    flags |= ICM_REALTIME_PROOF_FLAG_CYCLE_COUNTER;
  }

  ct_store32(address, pending.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, pending.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, pending.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, poll.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, poll.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, poll.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sample.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sample.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sample.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_count_phase_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_count_phase_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_data_complete_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_data_complete_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_count); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_samples_last); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fifo_decode_samples_max); address = (uint16_t)(address + 4u);
  ct_store32(address, flags);
}

static void icm_dynamic_refresh_spi_dma_profile(void *user)
{
  (void)user;
  icm_spi_dma_profile_t profile;
  uint16_t address = ICM_CT_SPI_DMA_PROFILE_BASE;

  icm_spi_dma_get_profile(&profile);

  ct_store32(address, profile.start_total_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_total_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_prepare_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_prepare_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_dma_reset_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_dma_reset_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_spi_reset_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_spi_reset_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_rx_config_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_rx_config_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_tx_config_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_tx_config_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_enable_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.start_enable_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_total_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_total_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_stop_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_stop_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_copy_last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.complete_copy_max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.transfer_last_bytes); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.transfer_max_bytes); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.transfer_count); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.flags);
}

static void icm_dynamic_refresh_fifo_backlog_context(void *user)
{
  (void)user;
  imu_fifo_trace_publish_backlog(ct_store32);
}

static void icm_dynamic_refresh_fifo_decode_histogram(void *user)
{
  (void)user;
  imu_fifo_trace_publish_histogram(ct_store32, &imu);
}

static void icm_dynamic_refresh_fifo_burst_trace(void *user)
{
  (void)user;
  icm_spi_dma_profile_t spi;
  icm_spi_dma_get_profile(&spi);
  imu_fifo_trace_publish_burst(ct_store32, &imu, &fifo_schedule, &spi,
                               cyclo_stm32_timebase_has_cycle_counter());
}

static void icm_dynamic_refresh_fifo_precount_trace(void *user)
{
  (void)user;
  imu_fifo_trace_publish_precount(ct_store32, &imu, cyclo_stm32_timebase_has_cycle_counter());
}

static void icm_dynamic_refresh_fifo_seq_trace(void *user)
{
  (void)user;
  imu_fifo_trace_publish_sequence(ct_store32, cyclo_stm32_timebase_has_cycle_counter());
}

static void icm_dynamic_refresh_fifo_gap_trace(void *user)
{
  (void)user;
  fifo_gap_trace_update_ct(ct_store32);
}

static void icm_dynamic_refresh_dxl_diagnostics(void *user)
{
  (void)user;
  icm_dxl_uart_diagnostics_t uart_diag;
  icm_dxl_uart_profile_t profile;
  cyclo_diag_timing_window_snapshot_t sparse_indirect;
  cyclo_diag_timing_window_snapshot_t direct_snapshot;
  cyclo_diag_timing_window_snapshot_t background_dispatch;
  uint16_t address = ICM_CT_DXL_DIAG_BASE;

  icm_dxl_uart_get_diagnostics(&uart_diag);
  icm_dxl_uart_get_profile(&profile);
  dxl_status_build_profile_observe(&profile);
  cyclo_diag_timing_window_snapshot(&dxl_sparse_indirect_profile_timing,
                                    &sparse_indirect);
  cyclo_diag_timing_window_snapshot(&dxl_direct_snapshot_profile_timing,
                                    &direct_snapshot);
  cyclo_diag_timing_window_snapshot(&dxl_background_dispatch_timing,
                                    &background_dispatch);

  ct_store32(ICM_CT_DXL_FAST_RESIDUE_TIMEOUT,
               dxl_slave_get_fast_residue_timeout_count(&dxl_slave));

  ct_store32(address, dxl_slave.rx_packet_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.tx_packet_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.rx_error_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_deferred_wait_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_snoop_byte_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_deferred_send_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_tail_drain_byte_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_tail_drain_incomplete_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.overrun_error_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.framing_error_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.noise_error_count); address = (uint16_t)(address + 4u);
  ct_store32(address, 0u); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.tx_timeout_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.fast_chain_validation_error_count); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.count); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.min_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, sparse_indirect.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_sparse_indirect_last_len); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_sparse_indirect_max_len); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_sparse_indirect_fail_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.tx_start_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.tx_complete_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_start_cycle); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_complete_cycle); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_duration_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_length); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_rx_idle_cycle); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_rx_idle_pending); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_error_cycle); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_error_flags); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_rx_consume_length); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.last_rx_error_reason); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.last_rx_error_detail0); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.last_rx_error_detail1); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.last_rx_error_detail2); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.last_rx_error_detail3);

  address = ICM_CT_DXL_DIRECT_SNAPSHOT_PROFILE_BASE;
  ct_store32(address, direct_snapshot.count); address = (uint16_t)(address + 4u);
  ct_store32(address, direct_snapshot.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, direct_snapshot.min_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, direct_snapshot.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, direct_snapshot.avg_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_direct_snapshot_last_len); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_direct_snapshot_max_len); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_direct_snapshot_fail_count);

  address = ICM_CT_DXL_REALTIME_PROFILE_BASE;
  ct_store32(address, dxl_realtime_slice_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_last_processed_bytes); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_max_processed_bytes); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_last_pending_before); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_max_pending_before); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_last_pending_after); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_max_pending_after); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_last_chunk_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_max_chunk_count); address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_realtime_budget_exhausted_count);

  address = ICM_CT_SNAPSHOT_PROFILE_BASE;
  ct_store32(address, realtime_snapshot_bank.publish_count); address = (uint16_t)(address + 4u);
  ct_store32(address, ICM_CT_PUBLISH_RATE_HZ); address = (uint16_t)(address + 4u);
  ct_store32(address, ICM_CT_PUBLISH_DIVIDER); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.active); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.write); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.hold_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.max_hold_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.acquire_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.release_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.publish_hold_skip_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_bank.invalid_release_count); address = (uint16_t)(address + 4u);
  ct_store32(address, realtime_snapshot_sequence);

  ct_store32(ICM_CT_DXL_PROFILE_TX_START_IDLE_DELTA_CYCLES,
               uart_diag.last_tx_start_idle_delta_cycles);

  address = ICM_CT_DXL_BACKGROUND_DISPATCH_PROFILE_BASE;
  ct_store32(address, background_dispatch.last_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, background_dispatch.min_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, background_dispatch.max_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, background_dispatch.avg_cycles);

  for (uint8_t i = 0u; i < 3u; i++) {
    address = (uint16_t)(ICM_CT_DXL_PROFILE_TX_CTX_BASE + (uint16_t)(i * 12u));
    ct_store32(address, profile.tx_ctx_idle_delta_count[i]);
    ct_store32((uint16_t)(address + 4u), profile.tx_ctx_idle_delta_min_cycles[i]);
    ct_store32((uint16_t)(address + 8u), profile.tx_ctx_idle_delta_max_cycles[i]);
  }

  address = ICM_CT_DXL_PROFILE_DMA_BASE;
  ct_store32(address, profile.dir_to_tx_start_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_setup_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_setup_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_transfer_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_enable_idle_delta_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_enable_cycle); address = (uint16_t)(address + 4u);
  for (uint8_t i = 0u; i < 3u; i++) {
    ct_store32(address, profile.dma_ctx_idle_delta_count[i]); address = (uint16_t)(address + 4u);
    ct_store32(address, profile.dma_ctx_idle_delta_min_cycles[i]); address = (uint16_t)(address + 4u);
    ct_store32(address, profile.dma_ctx_idle_delta_max_cycles[i]); address = (uint16_t)(address + 4u);
  }

  address = ICM_CT_DXL_UART_RECOVERY_BASE;
  ct_store32(address, uart_diag.tx_stall_recovery_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.rx_muted_recovery_count); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.rx_reack_timeout_count);

  address = ICM_CT_DXL_COMM_STAGE_BASE;
  ct_store32(address, profile.irq_idle_to_fast_enter_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fast_enter_to_packet_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.packet_to_request_crc_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.crc_to_dispatch_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.dispatch_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.read_view_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.status_build_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.dir_to_tx_start_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.tx_start_call_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.tx_started_to_done_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.last_profile_event); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.last_profile_cycle);

  address = ICM_CT_DXL_COMM_DETAIL_BASE;
  ct_store32(address, profile.fast_sync_parse_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fast_sync_prepare_send_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.status_dir_to_payload_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.status_payload_to_crc_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.status_crc_to_tx_begin_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_write_entry_cycle); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_write_entry_to_start_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_write_entry_to_dma_enable_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, uart_diag.last_tx_dma_setup_cycles); address = (uint16_t)(address + 4u);
  ct_store32(address, profile.fast_sync_parse_cycles +
                       profile.read_view_cycles +
                       profile.fast_sync_prepare_send_cycles);

  address = ICM_CT_DXL_COMPLETE_CTX_BASE;
  for (uint8_t i = 0u; i < 3u; i++) {
    ct_store32(address, profile.complete_ctx_idle_delta_count[i]); address = (uint16_t)(address + 4u);
    ct_store32(address, profile.complete_ctx_idle_delta_min_cycles[i]); address = (uint16_t)(address + 4u);
    ct_store32(address, profile.complete_ctx_idle_delta_max_cycles[i]); address = (uint16_t)(address + 4u);
  }

  address = ICM_CT_DXL_DISPATCH_POLICY_BASE;
  ct_store32(address, dxl_slave_has_deferred_instruction(&dxl_slave) ? 1u : 0u);
  address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.deferred_instruction_count);
  address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.deferred_instruction_process_count);
  address = (uint16_t)(address + 4u);
  ct_store32(address, dxl_slave.deferred_instruction_overflow_count);

  icm_dynamic_refresh_realtime_proof(user);
  icm_dynamic_refresh_realtime_phase(user);
  icm_dynamic_refresh_spi_dma_profile(user);
}

static const cyclo_dynamic_ct_region_t icm_dynamic_ct_regions[] = {
  { ICM_CT_DXL_FAST_RESIDUE_TIMEOUT, 4u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_DIAG_BASE, 152u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_DIRECT_SNAPSHOT_PROFILE_BASE,
    ICM_CT_DXL_DIRECT_SNAPSHOT_PROFILE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_REALTIME_PROFILE_BASE,
    ICM_CT_DXL_REALTIME_PROFILE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_SNAPSHOT_PROFILE_BASE, ICM_CT_SNAPSHOT_PROFILE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_PROFILE_TX_START_IDLE_DELTA_CYCLES, 4u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_BACKGROUND_DISPATCH_PROFILE_BASE,
    ICM_CT_DXL_BACKGROUND_DISPATCH_PROFILE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_PROFILE_TX_CTX_BASE, 36u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_PROFILE_DMA_BASE, 60u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_UART_RECOVERY_BASE, 12u,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_COMM_STAGE_BASE, ICM_CT_DXL_COMM_STAGE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_COMM_DETAIL_BASE, ICM_CT_DXL_COMM_DETAIL_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_COMPLETE_CTX_BASE, ICM_CT_DXL_COMPLETE_CTX_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_DISPATCH_POLICY_BASE, ICM_CT_DXL_DISPATCH_POLICY_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_DXL_CRC_PROFILE_BASE, ICM_CT_DXL_CRC_PROFILE_LEN,
    icm_dynamic_refresh_dxl_diagnostics, NULL },
  { ICM_CT_IMU_SERVICE_BASE, ICM_CT_IMU_SERVICE_LEN,
    icm_dynamic_refresh_imu_service, NULL },
  { ICM_CT_REALTIME_PROOF_BASE, ICM_CT_REALTIME_PROOF_LEN,
    icm_dynamic_refresh_realtime_proof, NULL },
  { ICM_CT_REALTIME_PHASE_BASE, ICM_CT_REALTIME_PHASE_LEN,
    icm_dynamic_refresh_realtime_phase, NULL },
  { ICM_CT_SPI_DMA_PROFILE_BASE, ICM_CT_SPI_DMA_PROFILE_LEN,
    icm_dynamic_refresh_spi_dma_profile, NULL },
  { ICM_CT_FIFO_BACKLOG_CONTEXT_BASE, ICM_CT_FIFO_BACKLOG_CONTEXT_LEN,
    icm_dynamic_refresh_fifo_backlog_context, NULL },
  { ICM_CT_FIFO_DECODE_HIST_BASE, ICM_CT_FIFO_DECODE_HIST_LEN,
    icm_dynamic_refresh_fifo_decode_histogram, NULL },
  { ICM_CT_FIFO_BURST_TRACE_BASE, ICM_CT_FIFO_BURST_TRACE_LEN,
    icm_dynamic_refresh_fifo_burst_trace, NULL },
  { ICM_CT_FIFO_PRECOUNT_TRACE_BASE, ICM_CT_FIFO_PRECOUNT_TRACE_LEN,
    icm_dynamic_refresh_fifo_precount_trace, NULL },
  { ICM_CT_FIFO_GAP_TRACE_BASE, ICM_CT_FIFO_GAP_TRACE_LEN,
    icm_dynamic_refresh_fifo_gap_trace, NULL },
  { ICM_CT_FIFO_SEQ_TRACE_BASE, ICM_CT_FIFO_SEQ_TRACE_LEN,
    icm_dynamic_refresh_fifo_seq_trace, NULL },
};
#endif

static uint32_t icm_irq_guard_lock(void *user)
{
  uint32_t primask;

  (void)user;
  primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void icm_irq_guard_unlock(uint32_t state, void *user)
{
  (void)user;
  if (state == 0u) {
    __enable_irq();
  }
}

#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS || ICM_IMU_SCHEDULER_DIAGNOSTICS
static uint32_t realtime_proof_deadline_cycles(void)
{
  uint32_t cycles_per_us = cyclo_stm32_timebase_cycles_per_us();

  if (cycles_per_us == 0u ||
      ICM_REALTIME_PROOF_IMU_DEADLINE_US > UINT32_MAX / cycles_per_us) {
    return 0u;
  }
  return ICM_REALTIME_PROOF_IMU_DEADLINE_US * cycles_per_us;
}
#endif

#if ICM_RUNTIME_DIAGNOSTICS
static void realtime_proof_observe_imu_check(uint32_t now_cycles)
{
  uint32_t deadline_cycles = realtime_proof_deadline_cycles();

  if (imu_service_check_last_cycle != 0u) {
    imu_service_check_gap_last_cycles =
        now_cycles - imu_service_check_last_cycle;
    if (imu_service_check_gap_last_cycles >
        imu_service_check_gap_max_cycles) {
      imu_service_check_gap_max_cycles =
          imu_service_check_gap_last_cycles;
    }
    if (deadline_cycles != 0u &&
        imu_service_check_gap_last_cycles > deadline_cycles) {
      imu_service_check_deadline_miss_count++;
    }
  }
  imu_service_check_last_cycle = now_cycles;
}

static void realtime_proof_observe_imu_event_latency(uint32_t latency_cycles)
{
  uint32_t deadline_cycles = realtime_proof_deadline_cycles();

  if (deadline_cycles != 0u && latency_cycles > deadline_cycles) {
    imu_service_event_deadline_miss_count++;
  }
}
#endif

#if ICM_IMU_PROFILE_DETAIL
static void scheduler_imu_drain_profiled(uint32_t phase)
{
  bool dxl_pending_before = dxl_realtime_work_pending();
  uint32_t start_cycles = cyclo_stm32_timebase_cycles_now();
  bool dxl_pending_after;
  uint32_t cycles;

  imu_service_run_and_drain_due_for_scheduler();

  dxl_pending_after = dxl_realtime_work_pending();
  cycles = cyclo_stm32_timebase_cycles_now() - start_cycles;
  if (dxl_pending_before || dxl_pending_after) {
    sched_profile_observe(phase, cycles);
  }
}
#endif

#if ICM_DXL_LATENCY_DIAGNOSTICS
static void ICM_COLD_SIZE_OPT dxl_latency_diagnostics_update_ct(void)
{
  icm_dxl_uart_latency_diagnostics_t diagnostics;
  uint32_t words[ICM_CT_DXL_LATENCY_DIAG_LEN / sizeof(uint32_t)];

  icm_dxl_uart_get_latency_diagnostics(&diagnostics);

  words[0] = 1u;
  words[1] = diagnostics.cycle_frequency_hz;
  words[2] = diagnostics.foreground_count;
  words[3] = diagnostics.foreground_min_cycles;
  words[4] = diagnostics.foreground_max_cycles;
  words[5] = diagnostics.fast_bulk_count;
  words[6] = diagnostics.fast_bulk_min_cycles;
  words[7] = diagnostics.fast_bulk_max_cycles;
  words[8] = diagnostics.unmatched_fast_bulk_count;
  words[9] = diagnostics.overwritten_idle_count;
  words[10] = diagnostics.uart_rx_error_count;
  words[11] = diagnostics.validity_flags;

  _Static_assert(
      ICM_CT_DXL_LATENCY_DIAG_BASE == ICM_CT_IMUDBG_ARM_END,
      "DXL latency diagnostics must begin after the IMUDBG arm block");
  _Static_assert(
      ICM_CT_DXL_LATENCY_DIAG_END == ICM_CT_SPECIAL_DIAG_END,
      "DXL latency diagnostics must end at the special diagnostic tail");
  _Static_assert(
      sizeof(words) == ICM_CT_DXL_LATENCY_DIAG_LEN,
      "DXL latency diagnostics must cover the complete reserved block");
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "DXL latency diagnostics require a little-endian target"
#endif
  memcpy(&ct_data[ICM_CT_DXL_LATENCY_DIAG_BASE],
         words,
         sizeof(words));
}
#endif

#if ICM_IMU_SCHEDULER_DIAGNOSTICS
#define ICM_IMU_SCHEDULER_DIAG_SCHEMA_VERSION 1u
#define ICM_IMU_SCHEDULER_DIAG_STAGE_START 0x100u
#define ICM_IMU_SCHEDULER_DIAG_FLAG_CYCLE_COUNTER (1u << 0)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_COUNTER_RUNNING (1u << 1)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_COMPLETED (1u << 2)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_ACTIVE (1u << 3)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_WALL_DEADLINE_MISS (1u << 4)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_CPU_WALL_INCONSISTENT (1u << 5)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_EPOCH_ABORT (1u << 6)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_FIFO_RESET (1u << 7)
#define ICM_IMU_SCHEDULER_DIAG_FLAG_FRESHNESS_ABORT (1u << 8)

static void imu_scheduler_diagnostics_init(void)
{
  memset(&imu_scheduler_diagnostics, 0,
         sizeof(imu_scheduler_diagnostics));
  imu_scheduler_diagnostics.previous_stage_id =
      ICM_IMU_SCHEDULER_DIAG_STAGE_START;
}

static void imu_scheduler_diagnostics_note_job_start(
    uint32_t start_cycle,
    uint32_t start_cycles)
{
  const uint32_t end_cycle = start_cycle + start_cycles;

  imu_scheduler_diagnostics.job_start_cycle = start_cycle;
  imu_scheduler_diagnostics.previous_stage_exit_cycle =
      end_cycle;
  imu_scheduler_diagnostics.previous_stage_id =
      ICM_IMU_SCHEDULER_DIAG_STAGE_START;
  if (start_cycles >
      imu_scheduler_diagnostics.max_stage_cycles) {
    imu_scheduler_diagnostics.max_stage_cycles =
        start_cycles;
    imu_scheduler_diagnostics.max_stage_id =
        ICM_IMU_SCHEDULER_DIAG_STAGE_START;
  }
}

static void imu_scheduler_diagnostics_note_stage_start(
    icm_imu_sample_job_stage_t stage,
    uint32_t start_cycle)
{
  const uint32_t gap_cycles =
      start_cycle -
      imu_scheduler_diagnostics.previous_stage_exit_cycle;

  if (gap_cycles >
      imu_scheduler_diagnostics.max_interstage_gap_cycles) {
    imu_scheduler_diagnostics.max_interstage_gap_cycles =
        gap_cycles;
    imu_scheduler_diagnostics.max_interstage_path =
        ((imu_scheduler_diagnostics.previous_stage_id &
          0xffffu) << 16u) |
        ((uint32_t)stage & 0xffffu);
  }
}

static void imu_scheduler_diagnostics_note_stage_end(
    icm_imu_sample_job_stage_t stage,
    uint32_t end_cycle,
    uint32_t elapsed_cycles)
{
  if (elapsed_cycles >
      imu_scheduler_diagnostics.max_stage_cycles) {
    imu_scheduler_diagnostics.max_stage_cycles =
        elapsed_cycles;
    imu_scheduler_diagnostics.max_stage_id =
        (uint32_t)stage;
  }
  imu_scheduler_diagnostics.previous_stage_exit_cycle =
      end_cycle;
  imu_scheduler_diagnostics.previous_stage_id =
      (uint32_t)stage;
}

static void imu_scheduler_diagnostics_note_job_complete(
    uint32_t end_cycle,
    uint32_t cpu_cycles)
{
  const uint32_t wall_cycles =
      end_cycle -
      imu_scheduler_diagnostics.job_start_cycle;

  imu_scheduler_diagnostics.last_wall_cycles =
      wall_cycles;
  if (wall_cycles >
      imu_scheduler_diagnostics.max_wall_cycles) {
    imu_scheduler_diagnostics.max_wall_cycles =
        wall_cycles;
  }
  imu_scheduler_diagnostics.last_cpu_cycles =
      cpu_cycles;
  if (cpu_cycles >
      imu_scheduler_diagnostics.max_cpu_cycles) {
    imu_scheduler_diagnostics.max_cpu_cycles =
        cpu_cycles;
  }
  if (imu_scheduler_diagnostics.completed_count <
      UINT32_MAX) {
    imu_scheduler_diagnostics.completed_count++;
  }
}

static void ICM_COLD_SIZE_OPT
imu_scheduler_diagnostics_update_ct(void)
{
  uint32_t words[
      ICM_CT_IMU_SCHEDULER_DIAG_LEN /
      sizeof(uint32_t)];
  uint32_t flags = 0u;
  uint32_t active_age_cycles = 0u;

  if (cyclo_stm32_timebase_has_cycle_counter()) {
    flags |= ICM_IMU_SCHEDULER_DIAG_FLAG_CYCLE_COUNTER;
  }
  if (cyclo_stm32_timebase_cycle_counter_running()) {
    flags |=
        ICM_IMU_SCHEDULER_DIAG_FLAG_COUNTER_RUNNING;
  }
  if (imu_scheduler_diagnostics.completed_count != 0u) {
    flags |= ICM_IMU_SCHEDULER_DIAG_FLAG_COMPLETED;
  }
  if (imu_sample_job_active()) {
    active_age_cycles =
        cyclo_stm32_timebase_cycles_now() -
        imu_scheduler_diagnostics.job_start_cycle;
    flags |= ICM_IMU_SCHEDULER_DIAG_FLAG_ACTIVE;
  }
  if (imu_scheduler_diagnostics.max_wall_cycles >
      realtime_proof_deadline_cycles()) {
    flags |=
        ICM_IMU_SCHEDULER_DIAG_FLAG_WALL_DEADLINE_MISS;
  }
  if (imu_scheduler_diagnostics.last_cpu_cycles >
      imu_scheduler_diagnostics.last_wall_cycles) {
    flags |=
        ICM_IMU_SCHEDULER_DIAG_FLAG_CPU_WALL_INCONSISTENT;
  }
  if (imu_sample_job_epoch_abort_count != 0u) {
    flags |= ICM_IMU_SCHEDULER_DIAG_FLAG_EPOCH_ABORT;
  }
  if (imu.fifo_reset_count != 0u) {
    flags |= ICM_IMU_SCHEDULER_DIAG_FLAG_FIFO_RESET;
  }
  if (imu_sample_job_freshness_abort_count != 0u) {
    flags |=
        ICM_IMU_SCHEDULER_DIAG_FLAG_FRESHNESS_ABORT;
  }

  words[0] = ICM_IMU_SCHEDULER_DIAG_SCHEMA_VERSION;
  words[1] =
      cyclo_stm32_timebase_cycles_per_us() * 1000000u;
  words[2] = imu_scheduler_diagnostics.completed_count;
  words[3] = imu_scheduler_diagnostics.last_wall_cycles;
  words[4] = imu_scheduler_diagnostics.max_wall_cycles;
  words[5] = imu_scheduler_diagnostics.last_cpu_cycles;
  words[6] = imu_scheduler_diagnostics.max_cpu_cycles;
  words[7] =
      imu_scheduler_diagnostics.max_interstage_gap_cycles;
  words[8] = imu_scheduler_diagnostics.max_interstage_path;
  words[9] = imu_scheduler_diagnostics.max_stage_cycles;
  words[10] = imu_scheduler_diagnostics.max_stage_id;
  words[11] = active_age_cycles;
  words[12] = (uint32_t)imu_sample_job.stage;
  words[13] = imu_sample_job_epoch_abort_count;
  words[14] = imu.fifo_reset_count;
  words[15] = flags;

  _Static_assert(
      ICM_CT_IMU_SCHEDULER_DIAG_BASE ==
          ICM_CT_IMUDBG_ARM_BASE,
      "IMU scheduler diagnostics must begin at the special diagnostic tail");
  _Static_assert(
      ICM_CT_IMU_SCHEDULER_DIAG_END ==
          ICM_CT_SPECIAL_DIAG_END,
      "IMU scheduler diagnostics must cover the special diagnostic tail");
  _Static_assert(
      sizeof(words) == ICM_CT_IMU_SCHEDULER_DIAG_LEN,
      "IMU scheduler diagnostics must cover the complete reserved block");
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "IMU scheduler diagnostics require a little-endian target"
#endif
  memcpy(&ct_data[ICM_CT_IMU_SCHEDULER_DIAG_BASE],
         words,
         sizeof(words));
}
#endif

#if ICM_RUNTIME_DIAGNOSTICS
static void dxl_sparse_indirect_profile_observe(uint16_t length,
                                                uint32_t cycles,
                                                bool success)
{
  cyclo_diag_timing_window_observe(&dxl_sparse_indirect_profile_timing, cycles);
  dxl_sparse_indirect_last_len = length;
  if (length > dxl_sparse_indirect_max_len) {
    dxl_sparse_indirect_max_len = length;
  }
  if (!success) {
    dxl_sparse_indirect_fail_count++;
  }
}

static void dxl_direct_snapshot_profile_observe(uint16_t length,
                                                uint32_t cycles,
                                                bool success)
{
  cyclo_diag_timing_window_observe(&dxl_direct_snapshot_profile_timing, cycles);
  dxl_direct_snapshot_last_len = length;
  if (length > dxl_direct_snapshot_max_len) {
    dxl_direct_snapshot_max_len = length;
  }
  if (!success) {
    dxl_direct_snapshot_fail_count++;
  }
}
#endif

#if ICM_RUNTIME_DIAGNOSTICS || ICM_READ_VIEW_DIAGNOSTICS
static void dxl_status_build_profile_observe(const icm_dxl_uart_profile_t *profile)
{
  if (profile == NULL || profile->status_build_cycles == 0u) {
    return;
  }

  dxl_status_build_last_cycles = profile->status_build_cycles;
  if (profile->status_build_cycles > dxl_status_build_max_cycles) {
    dxl_status_build_max_cycles = profile->status_build_cycles;
  }
}
#endif

#if ICM_RUNTIME_DIAGNOSTICS
static void dxl_realtime_profile_observe(uint16_t processed,
                                         const cyclo_runtime_dxl_fast_result_t *result)
{
  if (result == NULL ||
      (processed == 0u &&
       result->pending_before == 0u &&
       result->pending_after == 0u)) {
    return;
  }

  dxl_realtime_slice_count++;
  dxl_realtime_last_processed_bytes = processed;
  if (processed > dxl_realtime_max_processed_bytes) {
    dxl_realtime_max_processed_bytes = processed;
  }

  dxl_realtime_last_pending_before = result->pending_before;
  if (result->pending_before > dxl_realtime_max_pending_before) {
    dxl_realtime_max_pending_before = result->pending_before;
  }

  dxl_realtime_last_pending_after = result->pending_after;
  if (result->pending_after > dxl_realtime_max_pending_after) {
    dxl_realtime_max_pending_after = result->pending_after;
  }

  dxl_realtime_last_chunk_count = result->chunk_count;
  if (result->chunk_count > dxl_realtime_max_chunk_count) {
    dxl_realtime_max_chunk_count = result->chunk_count;
  }

  if (result->budget_exhausted != 0u) {
    dxl_realtime_budget_exhausted_count++;
  }
}
#endif

static void icm_validate_clock_config(void)
{
  stm32_system_clock_expectation_t expectation;

  if (!stm32_system_clock_expect_all_equal(
          &expectation,
          ICM_CORE_CLOCK_HZ,
          LL_RCC_SYS_CLKSOURCE_STATUS_PLL1,
          STM32_SYSTEM_CLOCK_READY_HSE |
              STM32_SYSTEM_CLOCK_READY_PSIS)) {
    icm_clock_faults = STM32_SYSTEM_CLOCK_FAULT_ARGUMENT;
    Error_Handler();
  }

  icm_clock_faults =
      stm32_system_clock_validate(&expectation, &icm_clock_snapshot);
  if (icm_clock_faults != STM32_SYSTEM_CLOCK_FAULT_NONE) {
    Error_Handler();
  }
}

static void icm_configure_irq_priorities(void)
{
  static const stm32_system_irq_priority_t priorities[] = {
      {UART5_IRQn, 9u, 0u},
      {ICM_BOARD_IMU_INT1_IRQn, 6u, 0u},
#if ICM42688_ENABLE_INT2_FIFO_FULL
      {ICM_BOARD_IMU_INT2_IRQn, 6u, 0u},
#endif
      {TIM15_IRQn, 7u, 0u},
      {SysTick_IRQn, 15u, 0u},
      {SPI2_IRQn, 8u, 0u},
      {GPDMA1_Channel0_IRQn, 8u, 0u},
      {GPDMA1_Channel1_IRQn, 8u, 0u},
      {GPDMA1_Channel2_IRQn, 8u, 0u},
      {GPDMA1_Channel3_IRQn, 8u, 0u},
      {GPDMA2_Channel0_IRQn, 8u, 0u},
  };

  if (!stm32_system_configure_irq_priorities(
          priorities, sizeof(priorities) / sizeof(priorities[0]))) {
    Error_Handler();
  }
}

void icm_dxl_note_uart_irq(void)
{
  dxl_irq_event_pending = 1u;
}

void icm_imu_int1_irq(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return;
#else
  uint32_t event_cycle = 0u;

  if (cyclo_stm32_timebase_capture_cycles(&event_cycle)) {
    cyclo_service_event_signal(&imu_service_int1_event,
                               event_cycle);
  } else {
    cyclo_service_event_signal_no_timestamp(
        &imu_service_int1_event);
  }
#endif
}

#if ICM42688_ENABLE_INT2_FIFO_FULL
void icm_imu_int2_irq(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return;
#else
  uint32_t event_cycle = 0u;

  if (imu_service_int2_irq_count != UINT32_MAX) {
    imu_service_int2_irq_count++;
  }
  /*
   * INT2 is an exception wakeup only. Keep its timestamp in a separate event
   * so it can never replace an acquisition anchor captured by INT1. It may
   * provide the anchor when INT2 is the sole trigger.
   */
  if (cyclo_stm32_timebase_capture_cycles(&event_cycle)) {
    cyclo_service_event_signal(&imu_service_int2_event,
                               event_cycle);
  } else {
    cyclo_service_event_signal_no_timestamp(
        &imu_service_int2_event);
  }
#endif
}
#endif

void icm_imu_service_watchdog_irq(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return;
#else
  if (imu_service_watchdog_armed) {
    cyclo_service_event_signal_no_timestamp(
        &imu_service_watchdog_event);
  }
#endif
}

void icm_imu_service_timer_trigger_irq(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return;
#elif ICM_IMU_TRIGGER_MODE == ICM_IMU_TRIGGER_MODE_SYNCHRONIZED_TIMER
  uint32_t event_cycle = 0u;

  if (cyclo_stm32_timebase_capture_cycles(&event_cycle)) {
    cyclo_service_event_signal(
        &imu_service_int1_event, event_cycle);
  } else {
    cyclo_service_event_signal_no_timestamp(
        &imu_service_int1_event);
  }
#endif
}

void HAL_CORTEX_SYSTICK_Callback(void)
{
  /*
   * Keep the stale-data watchdog independent of both acquisition sources.
   * INT1 or TIM15 may disappear while SysTick continues to drive the bounded
   * age check; the resulting fallback intentionally carries invalid timestamp
   * provenance and latches a public fault.
   */
  icm_imu_service_watchdog_irq();
}

static void imu_service_int1_setup(void)
{
  bool exti_ready;

  LL_AHB2_GRP1_EnableClock(ICM_BOARD_IMU_GPIO_CLOCKS);

  LL_GPIO_SetPinMode(ICM_INT1_GPIO_Port, ICM_INT1_Pin, LL_GPIO_MODE_INPUT);
  LL_GPIO_SetPinPull(ICM_INT1_GPIO_Port, ICM_INT1_Pin, LL_GPIO_PULL_NO);

#if ICM_IMU_TRIGGER_MODE == ICM_IMU_TRIGGER_MODE_SYNCHRONIZED_TIMER
  exti_ready = stm32_system_configure_gpio_exti_irq(
                                                      ICM_BOARD_IMU_INT1_EXTI_LINE,
                                                      ICM_BOARD_IMU_INT1_EXTI_PORT,
                                                      ICM_BOARD_IMU_INT1_EXTI_PIN,
                                                      ICM_BOARD_IMU_INT1_IRQn,
                                                      0u,
                                                      false);
  if (!exti_ready) {
    Error_Handler();
  }
  return;
#else
  exti_ready = stm32_system_configure_gpio_exti_irq(
      ICM_BOARD_IMU_INT1_EXTI_LINE,
      ICM_BOARD_IMU_INT1_EXTI_PORT,
      ICM_BOARD_IMU_INT1_EXTI_PIN,
      ICM_BOARD_IMU_INT1_IRQn,
      STM32_SYSTEM_EXTI_TRIGGER_RISING,
      true);
  if (!exti_ready) {
    Error_Handler();
  }

  if (LL_GPIO_IsInputPinSet(ICM_INT1_GPIO_Port, ICM_INT1_Pin) != 0u) {
    icm_imu_int1_irq();
  }
#endif
}

#if ICM42688_ENABLE_INT2_FIFO_FULL
static void imu_service_int2_setup(void)
{
  bool exti_ready;

  LL_AHB2_GRP1_EnableClock(ICM_BOARD_IMU_GPIO_CLOCKS);
  LL_GPIO_SetPinMode(ICM_INT2_GPIO_Port, ICM_INT2_Pin, LL_GPIO_MODE_INPUT);
  LL_GPIO_SetPinPull(ICM_INT2_GPIO_Port, ICM_INT2_Pin, LL_GPIO_PULL_NO);

  exti_ready = stm32_system_configure_gpio_exti_irq(
      ICM_BOARD_IMU_INT2_EXTI_LINE,
      ICM_BOARD_IMU_INT2_EXTI_PORT,
      ICM_BOARD_IMU_INT2_EXTI_PIN,
      ICM_BOARD_IMU_INT2_IRQn,
      STM32_SYSTEM_EXTI_TRIGGER_RISING,
      true);
  if (!exti_ready) {
    Error_Handler();
  }

  if (LL_GPIO_IsInputPinSet(ICM_INT2_GPIO_Port, ICM_INT2_Pin) != 0u) {
    icm_imu_int2_irq();
  }
}
#endif

static void imu_service_timer_setup(void)
{
#if ICM_IMU_TRIGGER_MODE == ICM_IMU_TRIGGER_MODE_SYNCHRONIZED_TIMER
  const uint32_t timer_clock_hz =
      stm32_system_pclk2_timer_clock_hz();
  bool counter_progressed = false;
  uint32_t first_counter;

  if (timer_clock_hz != ICM_CORE_CLOCK_HZ ||
      !stm32_system_configure_update_irq_timer(
          TIM15,
          TIM15_IRQn,
          timer_clock_hz,
          ICM_IMU_TIMER_TRIGGER_HZ,
          ICM_IMU_TIMER_MAX_PERIOD_TICKS) ||
      LL_TIM_GetPrescaler(TIM15) != ICM_IMU_TIMER_PRESCALER ||
      LL_TIM_GetAutoReload(TIM15) !=
          ICM_IMU_TIMER_PERIOD_TICKS - 1u ||
      LL_TIM_IsEnabledCounter(TIM15) == 0u ||
      LL_TIM_IsEnabledIT_UPDATE(TIM15) == 0u ||
      NVIC_GetEnableIRQ(TIM15_IRQn) == 0u) {
    Error_Handler();
    return;
  }

  first_counter = LL_TIM_GetCounter(TIM15);
  for (uint32_t attempt = 0u;
       attempt < ICM_IMU_TIMER_PROGRESS_READ_LIMIT;
       ++attempt) {
    __NOP();
    if (LL_TIM_GetCounter(TIM15) != first_counter) {
      counter_progressed = true;
      break;
    }
  }
  if (!counter_progressed) {
    Error_Handler();
  }
#else
  stm32_system_stop_update_irq_timer(TIM15, TIM15_IRQn);
#endif
}

static uint32_t imu_service_take_events(
    uint32_t *last_event_cycle,
    bool *last_event_cycle_valid)
{
  return cyclo_service_event_take_pending_ex(
      &imu_service_int1_event,
      last_event_cycle,
      last_event_cycle_valid,
      &icm_irq_guard);
}

#if ICM42688_ENABLE_INT2_FIFO_FULL
static uint32_t imu_service_take_int2_events(
    uint32_t *last_event_cycle,
    bool *last_event_cycle_valid)
{
  return cyclo_service_event_take_pending_ex(
      &imu_service_int2_event,
      last_event_cycle,
      last_event_cycle_valid,
      &icm_irq_guard);
}
#endif

static uint32_t imu_service_take_watchdog_ticks(void)
{
  return cyclo_service_event_take_pending(&imu_service_watchdog_event,
                                          NULL,
                                          &icm_irq_guard);
}

static bool imu_service_watchdog_due(void)
{
  return cyclo_service_event_watchdog_due(
      &imu_service_int1_event,
      &icm_irq_guard,
      cyclo_stm32_timebase_cycles_now(),
      cyclo_stm32_timebase_cycles_per_us(),
      ICM_IMU_WATCHDOG_TIMEOUT_US,
      &imu_service_watchdog_last_age_us);
}

static bool imu_service_has_pending_samples(void)
{
  return
      imu_sample_job_active() ||
      imu.pending_index < imu.pending_count;
}

static bool imu_service_acquisition_event_pending(void)
{
  return cyclo_service_event_has_pending(&imu_service_int1_event) ||
#if ICM42688_ENABLE_INT2_FIFO_FULL
         cyclo_service_event_has_pending(&imu_service_int2_event) ||
#endif
         cyclo_service_event_has_pending(&imu_service_watchdog_event);
}

static bool imu_service_driver_completion_ready(void)
{
  return icm42670p_service_pending(&imu) &&
         icm42670p_service_ready(&imu);
}

static bool imu_service_acquisition_admission_safe(void)
{
  /*
   * Do not hide estimator backlog behind a larger decoded queue. A new FIFO
   * transaction may begin only after every previously decoded sample has been
   * removed from the driver's queue. The active estimator job owns a by-value
   * sample outside this queue, so watermark=1 acquisition can still overlap
   * its bounded stages without allowing older queued samples to accumulate.
   *
   * This restores the proven FW47 freshness policy. The production drain
   * remains large enough to complete the current staged transaction when DXL
   * work is absent; IRQ events remain latched while the queue drains.
   */
  return !icm42670p_service_pending(&imu) &&
         imu_service_decoded_queue_empty(
             imu.pending_count, imu.pending_index);
}

static bool imu_service_work_ready(void)
{
  const bool driver_pending =
      icm42670p_service_pending(&imu);

  if (driver_pending && icm42670p_service_ready(&imu)) {
    return true;
  }
  if (imu_service_has_pending_samples()) {
    return true;
  }
  if (driver_pending) {
    /*
     * Keep IRQ events latched while DMA owns the driver. With no independent
     * staged sample work available, yielding avoids a foreground busy poll.
     */
    return false;
  }
  return imu_service_acquisition_event_pending() ||
         (icm42670p_service_pending(&imu) && icm42670p_service_ready(&imu));
}

static bool icm_dxl_should_yield(void *user)
{
  (void)user;
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return false;
#else
  /*
   * Only the scheduler callback below may create a control-service grant.
   * DXL streaming and ordinary background slices retain the strict IMU yield
   * predicate until that explicit post-commit boundary has been selected.
   * Once selected, hold the one bounded slow-service sequence together even
   * after taking the deferred range clears its pending flag.
   */
  if (deferred_control_service_grant) {
    return imu_service_control_grant_should_yield();
  }
  return imu_service_work_ready();
#endif
}

static bool imu_service_deferred_control_work_pending(void)
{
  return cyclo_deferred_notify_pending(&deferred_notify) ||
         cyclo_dxl_device_has_pending_control_work(
             &cyclo_dxl_device);
}

static bool imu_service_deferred_control_slot_available(void)
{
  /*
   * The response generated by the accepted write, including its physical
   * UART transmission, is an ordering fence. Newer RX is intentionally not a
   * fence: once the response is complete, bytes already buffered for later
   * requests wait behind this one committed-control transaction.
   */
  if (dxl_response_work_pending() ||
      dxl_physical_tx_busy()) {
    return false;
  }

  return imu_service_deferred_control_slot_due(
      imu_service_deferred_control_work_pending(),
      imu_sample_job_active(),
      imu_service_driver_completion_ready(),
      imu_service_work_ready(),
      deferred_control_slot_consumed);
}

#if !ICM_DXL_LATENCY_TEST_NO_IMU
static bool imu_service_control_grant_should_yield(void)
{
  /*
   * A latched IRQ/watchdog and new UART RX are losslessly retained for the
   * next scheduler turn. A completed DMA, private sample transaction, or
   * unfinished response/TX fence still cancels entry.
   */
  return imu_service_deferred_control_grant_should_yield(
      imu_sample_job_active(),
      imu_service_driver_completion_ready(),
      dxl_response_work_pending(),
      dxl_physical_tx_busy());
}
#endif

static imu_control_service_blocker_mask_t
control_service_liveness_blockers(void)
{
  imu_control_service_blocker_mask_t blockers = 0u;

  if (dxl_response_work_pending()) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_RESPONSE;
  }
  if (dxl_physical_tx_busy()) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_TX;
  }
  if (imu_sample_job_active()) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_SAMPLE;
  }
  if (imu_service_driver_completion_ready()) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_DMA;
  }
  if (deferred_control_slot_consumed &&
      imu_service_work_ready()) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_FAIRNESS;
  }
  return blockers;
}

static void control_service_liveness_publish_timeout(
    bool timeout_started)
{
  if (timeout_started) {
    /*
     * Preserve the evidence through every later realtime snapshot. A timeout
     * never consumes or clears the caller-owned transaction.
     */
    ct_data[ICM_CT_HW_ERROR] =
        (uint8_t)(ct_data[ICM_CT_HW_ERROR] |
                  ICM_HW_ERR_CONTROL_SERVICE);
  }
}

static bool control_service_liveness_begin_now(
    bool persistence_expected)
{
  imu_control_service_blocker_mask_t blockers =
      IMU_CONTROL_SERVICE_BLOCKER_HANDLER;

  if (imu_control_service_liveness_is_pending(
          &icm_control_service_liveness)) {
    /*
     * Indirect writes can recursively enter the CT callback once per mapped
     * byte. They belong to the active packet transaction and must neither
     * restart its clock nor gain authority to finish it on a sub-write error.
     */
    return false;
  }
  if (persistence_expected) {
    blockers |= IMU_CONTROL_SERVICE_BLOCKER_PERSISTENCE;
  }
  (void)imu_control_service_liveness_observe(
      &icm_control_service_liveness,
      true,
      cyclo_stm32_timebase_micros(),
      blockers);
  return true;
}

static void control_service_liveness_finish_now(void)
{
  control_service_liveness_publish_timeout(
      imu_control_service_liveness_observe(
          &icm_control_service_liveness,
          false,
          cyclo_stm32_timebase_micros(),
          0u));
}

static void control_service_liveness_observe_now(void)
{
  /*
   * Queue state may explain why an owned transaction is delayed, but it never
   * creates or completes one. This avoids missing a broadcast/no-status write
   * whose notification is created and consumed within one scheduler turn.
   */
  if (imu_control_service_liveness_is_pending(
          &icm_control_service_liveness)) {
    control_service_liveness_publish_timeout(
        imu_control_service_liveness_observe(
            &icm_control_service_liveness,
            true,
            cyclo_stm32_timebase_micros(),
            control_service_liveness_blockers()));
  }
}

static bool imu_service_work_ready_for_scheduler(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return false;
#else
  /*
   * The staged estimator deliberately keeps a sample transaction private
   * until COMMIT. Once that transaction is idle, however, a continuously
   * nonempty decoded queue must not starve a write that was already
   * acknowledged and placed in deferred_notify. Report one safe idle slot to
   * the shared realtime loop; its normal response/RX guards then run exactly
   * one slow-service pass before the next queued sample starts.
   *
   * A completed SPI transfer still wins so its bounded DMA result is reaped
   * before any potentially persistent control operation.
   */
  if (imu_service_deferred_control_slot_available()) {
    return false;
  }
  return imu_service_work_ready();
#endif
}

static void imu_service_run_and_drain_due_for_scheduler(void)
{
#if !ICM_DXL_LATENCY_TEST_NO_IMU
  (void)cyclo_runtime_drain_realtime_work_service(
      &imu_realtime_work_service,
      NULL);
#else
  return;
#endif
}

static bool imu_service_work_ready_cb(void *user)
{
  (void)user;
  return imu_service_work_ready();
}

static bool imu_service_run_once_cb(void *user)
{
  bool ran;

  (void)user;
  ran = imu_service_run_due();
  if (ran) {
    /*
     * A forced control slice must buy at most one foreground turn. Once any
     * real IMU state-machine step makes progress, a still-pending control
     * operation may compete for the following safe post-commit boundary.
     */
    deferred_control_slot_consumed = false;
  }
  return ran;
}

static bool imu_service_stop_requested_cb(void *user)
{
  (void)user;
#if DXL_ENABLE_FAST_SYNC_OPT
  if (icm_dxl_capture_timer_ready()) return true;
#endif
  return dxl_realtime_work_pending();
}

static bool imu_service_poll_once_cb(void *user)
{
  (void)user;
  return imu_service_poll_once();
}

static bool imu_service_process_pending_samples_cb(void *user)
{
  (void)user;
  return imu_service_process_pending_samples();
}

static bool imu_service_run_due(void)
{
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t start_cycles = cyclo_stm32_timebase_cycles_now();
#endif
  bool ran;

#if ICM_RUNTIME_DIAGNOSTICS
  realtime_proof_observe_imu_check(start_cycles);
#endif
  ran = imu_service_run_due_impl();
#if ICM_RUNTIME_DIAGNOSTICS
  cyclo_diag_timing_window_observe(&imu_service_run_timing,
                                   cyclo_stm32_timebase_cycles_now() -
                                   start_cycles);
#endif
  return ran;
}

static bool imu_service_run_due_impl(void)
{
  uint32_t last_event_cycle = 0u;
  uint32_t events = 0u;
#if ICM42688_ENABLE_INT2_FIFO_FULL
  uint32_t int2_events = 0u;
  uint32_t int2_last_event_cycle = 0u;
  bool int2_last_event_cycle_valid = false;
#endif
  uint32_t watchdog_ticks;
  uint32_t irq_time_us = 0u;
  uint32_t data_ready_event_count = 0u;
  uint32_t now_cycle;
  bool last_event_cycle_valid = false;
  bool pending = icm42670p_service_pending(&imu);
  bool acquisition_admission_safe =
      !pending && imu_service_acquisition_admission_safe();
  bool irq_event_pending;
  bool irq_timestamp_valid = false;
  bool watchdog_due;
  imu_service_acquisition_decision_t acquisition_decision =
      IMU_SERVICE_ACQUISITION_NONE;

  watchdog_ticks = imu_service_take_watchdog_ticks();
  /*
   * An asynchronous FIFO transaction already has an IRQ timestamp and batch
   * anchor. Leave later acquisition events latched until the driver returns to
   * IDLE; taking them here would clear their count/latest timestamp without
   * being able to start the corresponding acquisition.
   *
   * Watchdog ticks remain independent and bounded: they are consumed above,
   * but cannot start a fallback poll while an asynchronous transfer is active.
   */
  if (acquisition_admission_safe) {
    events = imu_service_take_events(
        &last_event_cycle, &last_event_cycle_valid);
#if ICM42688_ENABLE_INT2_FIFO_FULL
    int2_events = imu_service_take_int2_events(
        &int2_last_event_cycle,
        &int2_last_event_cycle_valid);
    if (UINT32_MAX - imu_service_int2_poll_request_count < int2_events) {
      imu_service_int2_poll_request_count = UINT32_MAX;
    } else {
      imu_service_int2_poll_request_count += int2_events;
    }
#endif
  }

  irq_event_pending = events != 0u
#if ICM42688_ENABLE_INT2_FIFO_FULL
      || int2_events != 0u
#endif
      ;
  if (irq_event_pending) {
#if ICM42688_ENABLE_INT2_FIFO_FULL
    const imu_service_event_anchor_t anchor =
        imu_service_select_event_anchor(
            events != 0u,
            last_event_cycle,
            last_event_cycle_valid,
            int2_events != 0u,
            int2_last_event_cycle,
            int2_last_event_cycle_valid);

    if (anchor.cycle_valid) {
      irq_timestamp_valid =
          cyclo_stm32_timebase_micros_at_cycles(
              anchor.cycle, &irq_time_us);
    }
#else
    if (last_event_cycle_valid) {
      irq_timestamp_valid =
          cyclo_stm32_timebase_micros_at_cycles(
              last_event_cycle, &irq_time_us);
    }
#endif
    if (!irq_timestamp_valid) {
      irq_time_us = cyclo_stm32_timebase_micros();
    }
  }

  watchdog_due =
      watchdog_ticks != 0u && imu_service_watchdog_due();
  now_cycle = cyclo_stm32_timebase_cycles_now();
  if (acquisition_admission_safe) {
    acquisition_decision =
        imu_service_acquisition_epoch_decide(
            &imu_service_acquisition_epoch,
            imu.state == ICM42670P_STATE_RUNNING,
            imu.reset_count,
            irq_event_pending,
            irq_timestamp_valid,
            watchdog_due,
            now_cycle,
            cyclo_stm32_timebase_cycles_per_us(),
            ICM_IMU_WATCHDOG_TIMEOUT_US);
  }

  if (acquisition_decision ==
          IMU_SERVICE_ACQUISITION_FALLBACK) {
    /*
     * This is a genuine missing-IRQ fallback after the bounded RUNNING fence,
     * or a later runtime watchdog expiry. Preserve invalid provenance so the
     * existing pipeline latches the timestamp fault.
     */
    irq_time_us = cyclo_stm32_timebase_micros();
    irq_timestamp_valid = false;
    if (imu_service_fallback_count != UINT32_MAX) {
      imu_service_fallback_count++;
    }
  }
  if (acquisition_decision == IMU_SERVICE_ACQUISITION_IRQ ||
      acquisition_decision ==
          IMU_SERVICE_ACQUISITION_FALLBACK) {
#if ICM_IMU_TRIGGER_MODE == ICM_IMU_TRIGGER_MODE_INT1 && \
    ICM42688_ODR_HZ == 1000u
    /*
     * At 1 kHz INT1 is UI_DRDY, so each physical edge represents one FIFO
     * sample. Preserve the edge count through the driver; only an exact match
     * with the authoritative decoded batch count may authorize a backlog
     * batch-end clock anchor. Timer, fallback, and INT2-only acquisitions
     * deliberately retain zero provenance.
     */
    if (acquisition_decision == IMU_SERVICE_ACQUISITION_IRQ &&
        irq_timestamp_valid && events != 0u
#if ICM42688_ENABLE_INT2_FIFO_FULL
        && int2_events == 0u
#endif
        ) {
      data_ready_event_count = events;
    }
#endif
    icm42670p_set_irq_timestamp_us(
        &imu, irq_time_us, irq_timestamp_valid,
        data_ready_event_count);
  }

  if (events != 0u) {
    imu_service_last_event_batch = events;
    if (events > imu_service_max_event_batch) {
      imu_service_max_event_batch = events;
    }
    if (events > 1u) {
      imu_service_missed_event_count += events - 1u;
    }
    if (last_event_cycle_valid) {
#if ICM_RUNTIME_DIAGNOSTICS
      imu_service_exti_to_poll_last_cycles =
          cyclo_stm32_timebase_cycles_now() - last_event_cycle;
      if (imu_service_exti_to_poll_last_cycles >
          imu_service_exti_to_poll_max_cycles) {
        imu_service_exti_to_poll_max_cycles =
            imu_service_exti_to_poll_last_cycles;
      }
      realtime_proof_observe_imu_event_latency(
          imu_service_exti_to_poll_last_cycles);
#endif
    }
  }

  return imu_service_execute_one(
      acquisition_decision != IMU_SERVICE_ACQUISITION_NONE,
      acquisition_admission_safe,
      pending,
      icm42670p_service_ready(&imu),
      imu_service_has_pending_samples(),
      imu_service_poll_once_cb,
      imu_service_process_pending_samples_cb,
      NULL);
}

static bool imu_service_process_pending_samples(void)
{
  bool completed = false;

  if (!imu_sample_job_active()) {
    /*
     * Pop directly into the idle job. SPI DMA owns a separate raw buffer.
     * Only this foreground service can replace the decoded sample, including
     * a discarded FIFO remainder observed by calibration commands.
     */
    if (!icm42670p_pop_sample(&imu, &imu_sample_job.sample)) {
      return false;
    }
    if (imu_service_fifo_gap_action(
            imu_application_fifo_gap_pending,
            imu_sample_job.sample.fifo_batch_index,
            imu_sample_job.sample.fifo_batch_count) ==
        IMU_SERVICE_FIFO_DISCARD_REMAINDER) {
      return true;
    }
    imu_sample_job_start();
  }

  if (!imu_sample_job_run_stage(&completed)) {
    imu_sample_job_cancel();
    Error_Handler();
    return false;
  }
  if (!completed) {
    return true;
  }

  if (imu_sample_job.fault_aborted) {
    imu_sample_job_cancel();
    return true;
  }

#if ICM_RUNTIME_DIAGNOSTICS
  cyclo_diag_timing_window_observe(
      &imu_service_sample_timing,
      imu_sample_job.processing_cycles);
  cyclo_diag_timing_window_observe(
      &imu_service_pending_timing,
      imu_sample_job.processing_cycles);
  fifo_gap_trace_add_imu_samples(
      imu_sample_job.processing_cycles, 1u);
#endif
  imu_service_sample_count++;
  /*
   * Anchor liveness to the physical sample time, never dequeue or commit
   * time. Otherwise draining an old FIFO batch can make stale attitude look
   * healthy simply because foreground work is still progressing.
   */
  imu_service_last_fresh_sample_us =
      imu_sample_job.sample.irq_timestamp_us -
      ((uint32_t)imu_sample_job.sample.fifo_batch_count - 1u -
       (uint32_t)imu_sample_job.sample.fifo_batch_index) *
          (uint32_t)imu_sample_job.sample.sample_period_us;
  imu_service_have_fresh_sample = true;
  if (imu_service_max_samples_per_poll < 1u) {
    imu_service_max_samples_per_poll = 1u;
  }
  imu_sample_job_finish_success();
  return true;
}

static bool imu_service_poll_once(void)
{
  bool imu_updated;
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t poll_start_cycles = cyclo_stm32_timebase_cycles_now();
  uint8_t pending_before = imu.pending_count;
  uint8_t pending_index_before = imu.pending_index;
  uint8_t async_before = imu.async_phase;
  bool service_pending_before = icm42670p_service_pending(&imu);
  uint32_t poll_cycles;
#endif

  imu_service_poll_count++;
  imu_updated = icm42670p_poll(&imu);
  /*
   * Observe the transition at the poll that actually enters RUNNING. This
   * starts the first-IRQ deadline from the acquisition epoch boundary, not
   * from boot time or from a later watchdog visit. Any recovery transition
   * through a non-RUNNING state rearms the same bounded fence.
   */
  imu_service_acquisition_epoch_observe_driver(
      &imu_service_acquisition_epoch,
      imu.state == ICM42670P_STATE_RUNNING,
      imu.reset_count,
      cyclo_stm32_timebase_cycles_now());
#if ICM_RUNTIME_DIAGNOSTICS
  poll_cycles = cyclo_stm32_timebase_cycles_now() - poll_start_cycles;
  cyclo_diag_timing_window_observe(&imu_service_poll_timing,
                                   poll_cycles);
  const uint8_t events = imu_fifo_trace_select(&imu);
  if (events != 0u) {
    cyclo_service_event_snapshot_t irq;
    icm_spi_dma_profile_t spi;
    const imu_fifo_poll_t poll = {
      .cycle = cyclo_stm32_timebase_cycles_now(),
      .poll_cycles = poll_cycles,
      .exti_to_poll_last_cycles = imu_service_exti_to_poll_last_cycles,
      .exti_to_poll_max_cycles = imu_service_exti_to_poll_max_cycles,
      .last_event_batch = imu_service_last_event_batch,
      .max_event_batch = imu_service_max_event_batch,
      .missed_event_count = imu_service_missed_event_count,
      .no_sample_count = imu_service_no_sample_count,
      .poll_count = imu_service_poll_count,
      .sample_count = imu_service_sample_count,
      .pending_before = pending_before,
      .pending_index_before = pending_index_before,
      .async_before = async_before,
      .service_pending_before = service_pending_before,
      .updated = imu_updated,
      .dxl_irq_pending = dxl_irq_event_pending != 0u,
    };
    cyclo_service_event_snapshot_guarded(&imu_service_int1_event, &irq, &icm_irq_guard);
    icm_spi_dma_get_profile(&spi);
    imu_fifo_trace_capture(events, &imu, &poll, &fifo_schedule, &irq, &spi);
  }
  if (async_before == ICM_IMU_ASYNC_PHASE_IDLE &&
      imu.async_phase == ICM_IMU_ASYNC_PHASE_WAIT_COUNT) {
    fifo_gap_trace_add_imu_poll(poll_cycles);
    fifo_gap_trace_note_count_start(&imu, &imu_service_int1_event, async_before);
  }
  fifo_gap_trace_note_decode(&imu);
#endif

  if (imu_updated) {
    /*
     * Driver service and sample processing are deliberately separate
     * scheduler actions. The next visit may process an immutable queued
     * sample even while a later FIFO DMA is in flight; only driver polling
     * waits for that transfer to become ready.
     */
    return true;
  }

  if (icm42670p_service_pending(&imu)) {
    /*
     * An idle->WAIT_COUNT or WAIT_COUNT->WAIT_DATA transition is useful
     * progress.  The work-ready predicate will wait for DMA readiness before
     * polling again.
     */
    return true;
  }

  imu_service_no_sample_count++;
  return imu_service_publish_stale_fault(
      imu.state == ICM42670P_STATE_ERROR ||
      imu.state == ICM42670P_STATE_SELF_TEST_FAILED ||
      (imu.status & (ICM42670P_STATUS_XFER_ERROR |
                     ICM42670P_STATUS_FIFO_ERROR |
                     ICM42670P_STATUS_CFG_ERROR)) != 0u);
}

static uint16_t dxl_service_realtime(bool imu_ready_before)
{
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t start_cycles = cyclo_stm32_timebase_cycles_now();
#endif
  uint16_t processed;
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t cycles;
  icm_dxl_uart_profile_t profile;
#endif

  if (dxl_irq_event_pending != 0u) {
    dxl_irq_event_pending = 0u;
  }
  processed = cyclo_runtime_drain_dxl(
      &cyclo_runtime,
      icm_dxl_runtime_profile.realtime_drain_iterations);
#if ICM_RUNTIME_DIAGNOSTICS
  cycles = cyclo_stm32_timebase_cycles_now() - start_cycles;
  fifo_gap_trace_add_dxl_rt(cycles);
  cyclo_diag_timing_window_observe(&dxl_realtime_slice_timing,
                                   cycles);
  if (imu_ready_before) {
    fifo_schedule.imu_ready_before_dxl_rt_count++;
    fifo_schedule.dxl_rt_while_imu_ready_last_cycles = cycles;
    if (cycles > fifo_schedule.dxl_rt_while_imu_ready_max_cycles) {
      fifo_schedule.dxl_rt_while_imu_ready_max_cycles = cycles;
    }
    fifo_schedule.dxl_rt_while_imu_ready_last_processed = processed;
    if ((uint32_t)processed > fifo_schedule.dxl_rt_while_imu_ready_max_processed) {
      fifo_schedule.dxl_rt_while_imu_ready_max_processed = processed;
    }
  }
  icm_dxl_uart_get_profile(&profile);
  dxl_status_build_profile_observe(&profile);
#else
  (void)imu_ready_before;
#endif
  return processed;
}

static bool dxl_response_work_pending(void)
{
  return cyclo_runtime_has_dxl_response_work(&cyclo_runtime);
}

static bool dxl_physical_tx_busy(void)
{
  return dxl_hal.tx_busy != NULL &&
         dxl_hal.tx_busy(&dxl_hal);
}

static bool scheduler_new_rx_fenced(void)
{
  /*
   * Response construction and physical transmission own the half-duplex
   * endpoint. Never route that work through the raw streaming path: it can
   * execute deferred side effects and admit a successor request.
   */
  return imu_service_new_rx_fenced(
      dxl_response_work_pending(),
      dxl_physical_tx_busy(),
      imu_service_deferred_control_work_pending());
}

static bool dxl_realtime_work_pending(void)
{
  return cyclo_runtime_has_dxl_realtime_work(
      &cyclo_runtime,
      dxl_irq_event_pending != 0u);
}

static void dxl_service_response_slice(void)
{
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t start_cycles = cyclo_stm32_timebase_cycles_now();
  icm_dxl_uart_profile_t profile;

  if (imu_service_work_ready_for_scheduler()) {
    fifo_schedule.slow_enter_while_imu_ready_count++;
  }
#endif

  /* Only advance an already captured Fast continuation while a sample is
   * active. The normal background service may also execute queued writes. */
  if (!imu_service_dxl_background_allowed(imu_sample_job_active())) {
    if (
#if DXL_ENABLE_FAST_SYNC_OPT
        icm_dxl_capture_timer_ready() ||
#endif
        icm_dxl_sample_can_service_chain(&dxl_slave)) {
      icm_dxl_uart_begin_process_budget(ICM_DXL_REALTIME_CHUNK_BYTE_BUDGET);
      (void)dxl_slave_process_deferred_response_streaming(
          &dxl_slave, ICM_DXL_REALTIME_CHUNK_BYTE_BUDGET);
    }
    return;
  }

  /*
   * This callback owns only work already accepted by the protocol engine.
   * New RX is handled by the realtime streaming callback on a later scheduler
   * turn, after the response/TX fence and any committed control transaction.
   */
  (void)cyclo_runtime_process_dxl_response_work(
      &cyclo_runtime, NULL);
#if ICM_RUNTIME_DIAGNOSTICS
  if (imu_service_work_ready_for_scheduler()) {
    fifo_schedule.imu_ready_after_background_count++;
  }
  icm_dxl_uart_get_profile(&profile);
  dxl_status_build_profile_observe(&profile);
  fifo_gap_trace_add_dxl_slow(cyclo_stm32_timebase_cycles_now() -
                              start_cycles);
#endif
}

static void dxl_service_slow_housekeeping(void *user)
{
  (void)user;
#if ICM_DXL_LATENCY_DIAGNOSTICS
  {
    const uint32_t now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - dxl_latency_diag_last_update_ms) >=
        ICM_DIAG_PERIOD_MS) {
      dxl_latency_diag_last_update_ms = now_ms;
      dxl_latency_diagnostics_update_ct();
    }
  }
#endif
#if ICM_RUNTIME_DIAGNOSTICS
  if (imu_service_work_ready_for_scheduler()) {
    fifo_schedule.imu_ready_after_slow_count++;
  }
#endif
}

static bool dxl_service_committed_control(void *user)
{
  uint8_t processed;

  (void)user;
  processed = cyclo_runtime_process_committed_control(
      &slow_service_config,
      !dxl_response_work_pending() &&
          !dxl_physical_tx_busy(),
      NULL);
  if (processed != 0u &&
      !imu_service_deferred_control_work_pending() &&
      !link_apply_transaction_pending) {
    /*
     * This is the explicit ownership release point. The accepted write's
     * response has drained and both the deferred board notification and
     * framework device follow-up are resolved.
     */
    control_service_liveness_finish_now();
  }
  return processed != 0u;
}

static bool scheduler_dxl_realtime_pending(void *user)
{
  (void)user;
  if (scheduler_new_rx_fenced()) {
    /*
     * Once a request creates response or committed-control work, only the
     * dedicated response/control paths may advance it. Later RX stays in the
     * UART ring, including while the accepted response is still transmitting.
     */
    return false;
  }
  return dxl_realtime_work_pending();
}

static bool scheduler_dxl_response_pending(void *user)
{
  (void)user;
  if (!imu_service_dxl_background_allowed(
          imu_sample_job_active())) {
#if DXL_ENABLE_FAST_SYNC_OPT
    if (icm_dxl_capture_timer_ready()) return true;
#endif
    return icm_dxl_sample_can_service_chain(&dxl_slave);
  }
  return dxl_response_work_pending();
}

static bool scheduler_realtime_work_ready(void *user)
{
  (void)user;
  return imu_service_work_ready_for_scheduler();
}

static uint16_t scheduler_process_dxl_realtime(bool realtime_ready_before,
                                               void *user)
{
  (void)user;
  /*
   * The shared loop probes this callback once even at an apparently idle
   * tail. Recheck the barrier so that probe cannot admit a newer packet just
   * before the committed-control callback.
   */
  if (scheduler_new_rx_fenced()) {
    return 0u;
  }
  return dxl_service_realtime(realtime_ready_before);
}

static void scheduler_process_dxl_response_slice(void *user)
{
  (void)user;
  dxl_service_response_slice();
}

static void scheduler_drain_realtime_work(cyclo_runtime_realtime_drain_phase_t phase,
                                          void *user)
{
#if ICM_IMU_PROFILE_DETAIL
  uint32_t profile_phase;
#endif

  (void)user;
#if ICM_IMU_PROFILE_DETAIL
  switch (phase) {
    case CYCLO_RUNTIME_REALTIME_DRAIN_PRE_DXL:
      profile_phase = ICM_SCHED_PROFILE_PRE_DXL_DRAIN1;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_URGENT_STATUS:
      profile_phase = ICM_SCHED_PROFILE_URGENT_STATUS_DRAIN;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL:
      profile_phase = ICM_SCHED_PROFILE_POST_DXL_DRAIN;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_BACKGROUND_STATUS:
      profile_phase = ICM_SCHED_PROFILE_BACKGROUND_STATUS_DRAIN;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_SLOW:
      profile_phase = ICM_SCHED_PROFILE_SLOW_DRAIN;
      break;
    default:
      return;
  }
  scheduler_imu_drain_profiled(profile_phase);
#else
  (void)phase;
  scheduler_imu_drain_profiled(0u);
#endif
}

static void scheduler_service_housekeeping(void *user)
{
  (void)user;
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  {
    const uint32_t now_ms = HAL_GetTick();

    /*
     * Scheduler diagnostics must remain observable while the 1 kHz IMU is
     * continuously ready. The production slow-service tail is intentionally
     * idle-only unless committed control work owns a forced safe slot, so
     * publishing from that tail can freeze forever without indicating an IMU
     * failure. Realtime housekeeping is bounded and runs after foreground
     * drains; the period gate keeps the diagnostic copy off the hot path.
     */
    if ((uint32_t)(now_ms -
                   imu_scheduler_diag_last_update_ms) >=
        ICM_DIAG_PERIOD_MS) {
      imu_scheduler_diag_last_update_ms = now_ms;
      imu_scheduler_diagnostics_update_ct();
    }
  }
#endif
  led_service_run_due();
}

static void scheduler_process_slow_service(void *user)
{
  bool control_slot_granted = false;
  bool control_processed = false;

  (void)user;
  /*
   * The shared scheduler calls this function only after checking response and
   * RX guards. Recheck them and every IMU boundary condition here to close the
   * interrupt race between that check and service entry. The grant exists for
   * exactly this one bounded slow-service call.
   */
  control_slot_granted =
      imu_service_deferred_control_slot_available();
  deferred_control_service_grant =
      control_slot_granted;
  /*
   * Production never calls the ordinary slow runtime here: that API admits
   * raw UART RX, including bytes that can arrive after the scheduler's final
   * pending-work check. The callback set below contains no raw-RX capability,
   * so those bytes remain queued for scheduler_process_dxl_realtime().
   */
  control_processed = imu_service_execute_production_slow(
      control_slot_granted,
      dxl_service_committed_control,
      dxl_service_slow_housekeeping,
      NULL);
  if (control_processed) {
    deferred_control_slot_consumed = true;
  }
  deferred_control_service_grant = false;
  if (realtime_ct_mirror_pending &&
      icm_realtime_snapshot_flush_ct(&realtime_ct_publish_gate,
          &realtime_snapshots[cyclo_ct_snapshot_bank_active(&realtime_snapshot_bank)], ct_data)) {
    realtime_ct_mirror_pending = false;
  }
}

static uint16_t icm_dxl_rx_pending(void *user)
{
  (void)user;
  return icm_dxl_uart_rx_pending();
}

static void icm_dxl_begin_budget(uint16_t byte_budget, void *user)
{
  (void)user;
  icm_dxl_uart_begin_process_budget(byte_budget);
}

static uint32_t icm_dxl_cycle_now(void *user)
{
  (void)user;
  return cyclo_stm32_timebase_cycles_now();
}

#if ICM_RUNTIME_DIAGNOSTICS
static void icm_dxl_streaming_observe(
    dxl_dispatch_context_t context,
    uint16_t processed,
    const cyclo_runtime_dxl_fast_result_t *result,
    void *user)
{
  (void)user;
  if (context == DXL_DISPATCH_CONTEXT_REALTIME) {
    dxl_realtime_profile_observe(processed, result);
  }
}

static void icm_framework_observe_background_cycles(uint32_t cycles, void *user)
{
  (void)user;
  cyclo_diag_timing_window_observe(&dxl_background_dispatch_timing, cycles);
}
#endif

static void icm_status_led_gpio_init(void)
{
#if LED_R_Pin != 0u
  LL_AHB2_GRP1_EnableClock(ICM_BOARD_LED_GPIO_CLOCKS);
#if ICM_STATUS_LED_ACTIVE_LOW
  LL_GPIO_SetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
#else
  LL_GPIO_ResetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
#endif
  LL_GPIO_SetPinSpeed(LED_R_GPIO_Port, LED_R_Pin, LL_GPIO_SPEED_FREQ_HIGH);
  LL_GPIO_SetPinOutputType(LED_R_GPIO_Port, LED_R_Pin, LL_GPIO_OUTPUT_PUSHPULL);
  LL_GPIO_SetPinPull(LED_R_GPIO_Port, LED_R_Pin, LL_GPIO_PULL_NO);
  LL_GPIO_SetPinMode(LED_R_GPIO_Port, LED_R_Pin, LL_GPIO_MODE_OUTPUT);
#endif
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  if (mx_system_init() != SYSTEM_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN 2 */
  icm_validate_clock_config();
  /*
   * Every production IRQ/DMA timestamp is derived from CYCCNT. Prove once,
   * before enabling any IMU interrupt, that the counter exists and advances.
   * A millisecond fallback is diagnostic-only and cannot qualify attitude.
   */
  cyclo_stm32_timebase_init();
  if (!cyclo_stm32_timebase_cycle_counter_running()) {
    Error_Handler();
  }
  if (!stm32_system_configure_systick_1ms(
          SystemCoreClock,
          STM32_SYSTEM_IRQ_PRIORITY_LOWEST)) {
    Error_Handler();
  }
  icm_status_led_gpio_init();
#if STM32C5_CORDIC_MATH
  if (!stm32_cordic_math_init()) {
    stm32_cordic_math_fatal(
        stm32_cordic_math_first_fault());
  }
#endif
#if STM32C5_CORDIC_HIL
  /*
   * The explicitly noncanonical HIL image stops here and is controlled only
   * through its bounded SRAM/SWD mailbox. It never starts DXL, SPI, DMA, IMU,
   * persistence, or the production scheduler.
   */
  stm32c5_cordic_hil_run();
#endif
  icm_configure_irq_priorities();
  imu_profile_detail_init();
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  imu_scheduler_diagnostics_init();
#endif
  dxl_setup();
#if DXL_ENABLE_FAST_SYNC_OPT
  icm_dxl_capture_timer_init(&dxl_slave, &realtime_snapshot_bank, realtime_snapshots);
#endif
#if ICM_DXL_LATENCY_TEST_NO_IMU
  stm32_system_stop_exti_irq(ICM_BOARD_IMU_INT1_EXTI_LINE,
                               ICM_BOARD_IMU_INT1_IRQn);
#if ICM42688_ENABLE_INT2_FIFO_FULL
  stm32_system_stop_exti_irq(ICM_BOARD_IMU_INT2_EXTI_LINE,
                               ICM_BOARD_IMU_INT2_IRQn);
#endif
  stm32_system_stop_update_irq_timer(TIM15, TIM15_IRQn);
#else
  imu_setup();
  imu_service_int1_setup();
#if ICM42688_ENABLE_INT2_FIFO_FULL
  imu_service_int2_setup();
#endif
  imu_service_timer_setup();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /*
     * Observe both sides of the bounded scheduler turn. This includes time
     * spent inside a control handler and detects a command that completes late
     * without relying on another loop iteration.
     */
    control_service_liveness_observe_now();
    cyclo_runtime_process_realtime_loop_once(&realtime_loop_config, NULL);
    control_service_liveness_observe_now();
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */
static void dxl_setup(void)
{
  cyclo_dxl_device_config_t cyclo_config;
  cyclo_dxl_slave_setup_config_t slave_setup;
  cyclo_runtime_dxl_stack_config_t runtime_stack_config;
  cyclo_runtime_realtime_stack_config_t realtime_stack_config;
#if ICM_READ_VIEW_DIAGNOSTICS
  cyclo_dxl_read_view_observer_cb_t read_view_observer =
      cyclo_dynamic_ct_refresh_observer_cb;
  void *read_view_observer_user = &read_view_refresh_context;
#else
  cyclo_dxl_read_view_observer_cb_t read_view_observer = NULL;
  void *read_view_observer_user = NULL;
#endif

  if (!rev07_read_device_uid(cal_backup_uid)) {
    Error_Handler();
    return;
  }
  (void)icm_persist_load_with_sensor_backup(&saved_params, cal_backup_uid);
  persistence_status_refresh();
  active_mount_alignment_from_persistence = false;
  active_mount_alignment_load_fault = false;
  manual_trim_from_persistence = false;
  manual_trim_load_invalid = false;
  manual_trim_generation = 0u;
  imu_mount_alignment_init_identity(&base_mount_alignment);
  imu_mount_alignment_init_identity(&active_manual_trim);
  imu_mount_alignment_init_identity(&active_mount_alignment);
  if (saved_params.mount_alignment_valid) {
    const imu_mount_alignment_q30_t encoded = {
      .w = saved_params.mount_q_robot_from_board_q30[0],
      .x = saved_params.mount_q_robot_from_board_q30[1],
      .y = saved_params.mount_q_robot_from_board_q30[2],
      .z = saved_params.mount_q_robot_from_board_q30[3],
    };

    if (imu_mount_alignment_decode_q30(
            &encoded, &base_mount_alignment) ==
        IMU_MOUNT_ALIGNMENT_OK) {
      active_mount_alignment_from_persistence = true;
    } else {
      /*
       * Persistence already performed integer semantic validation. A second,
       * independent float-domain rejection is an internal consistency fault;
       * keep identity active but never hide the failed record.
       */
      active_mount_alignment_load_fault = true;
      persistence_latched_fault = true;
      saved_params.mount_alignment_valid = false;
      imu_mount_alignment_init_identity(&base_mount_alignment);
    }
  }
  imu_mount_alignment_active_provenance_capture(
      &active_mount_alignment_provenance,
      &saved_params,
      active_mount_alignment_from_persistence);
  mount_alignment_load_invalid =
      imu_mount_alignment_load_gate_required(
          persistence_storage_status
              .mount_alignment_record_present,
          persistence_storage_status
              .mount_alignment_rejected,
          active_mount_alignment_from_persistence);
  manual_trim_load_invalid =
      persistence_storage_status.manual_trim_rejected ||
      (persistence_storage_status.manual_trim_record_present &&
       !saved_params.manual_trim_valid);
  if (saved_params.manual_trim_valid) {
    const imu_mount_alignment_q30_t encoded_trim = {
      .w = saved_params.manual_trim_q_robot_from_base_q30[0],
      .x = saved_params.manual_trim_q_robot_from_base_q30[1],
      .y = saved_params.manual_trim_q_robot_from_base_q30[2],
      .z = saved_params.manual_trim_q_robot_from_base_q30[3],
    };

    if (imu_mount_alignment_decode_q30(
            &encoded_trim, &active_manual_trim) ==
            IMU_MOUNT_ALIGNMENT_OK &&
        imu_mount_alignment_compose_trim(
            &base_mount_alignment,
            &active_manual_trim,
            &active_mount_alignment) ==
            IMU_MOUNT_ALIGNMENT_OK) {
      manual_trim_from_persistence = true;
      manual_trim_generation = 1u;
    } else {
      manual_trim_load_invalid = true;
      persistence_latched_fault = true;
      saved_params.manual_trim_valid = false;
      imu_mount_alignment_init_identity(&active_manual_trim);
      active_mount_alignment = base_mount_alignment;
    }
  } else {
    active_mount_alignment = base_mount_alignment;
  }
  if (!imu_mount_alignment_runtime_rotation_prepare(
          &active_mount_rotation,
          &active_mount_alignment)) {
    active_mount_alignment_load_fault = true;
    persistence_latched_fault = true;
    led_set(1u);
    Error_Handler();
    return;
  }

  dxl_ct_init(&dxl_ct, ct_data, ICM_CT_SIZE);
  configure_default_fast_packet_map();
  if (!icm_write_map_init(&dxl_ct, &write_map)) {
    Error_Handler();
    return;
  }
#if ICM_READ_VIEW_DIAGNOSTICS
  cyclo_ct_memory_read_context_init(
      &ct_read_context,
      &dxl_ct,
      icm_dynamic_ct_regions,
      (uint16_t)(sizeof(icm_dynamic_ct_regions) /
                 sizeof(icm_dynamic_ct_regions[0])));
  cyclo_dynamic_ct_refresh_context_init(
      &read_view_refresh_context,
      icm_dynamic_ct_regions,
      (uint16_t)(sizeof(icm_dynamic_ct_regions) /
                 sizeof(icm_dynamic_ct_regions[0])));
#else
  cyclo_ct_memory_read_context_init(&ct_read_context, &dxl_ct, NULL, 0u);
#endif
  dxl_ct_set_read_callback(&dxl_ct,
                           icm_ct_read_cb,
                           &ct_callback_context);
  dxl_ct_set_write_callback(&dxl_ct,
                            ct_write_cb,
                            &ct_callback_context);
  cyclo_deferred_notify_init(&deferred_notify);
  deferred_control_service_grant = false;
  deferred_control_slot_consumed = false;
  if (!imu_control_service_liveness_init(
          &icm_control_service_liveness,
          ICM_CONTROL_SERVICE_DEADLINE_US)) {
    Error_Handler();
  }
  if (!cyclo_ct_snapshot_bank_init_slots(&realtime_snapshot_bank, realtime_snapshot_slots,
                                         ICM_REALTIME_SNAPSHOT_COUNT)) {
    Error_Handler();
  }
  cyclo_ct_publish_gate_init(&realtime_ct_publish_gate);
  realtime_ct_mirror_pending = false;
  dxl_ct_write16(&dxl_ct, ICM_CT_MODEL_NUMBER, ICM_MODEL_NUMBER);
  dxl_ct_write8(&dxl_ct, ICM_CT_FIRMWARE_VERSION, ICM_FIRMWARE_VERSION);
  dxl_ct_write8(&dxl_ct, ICM_CT_ID, saved_params.id);
  dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, saved_params.baud_rate);
  dxl_ct_write8(&dxl_ct, ICM_CT_RETURN_DELAY, saved_params.return_delay);
  dxl_ct_write8(&dxl_ct, ICM_CT_LED, CYCLO_LED_MODE_AUTO);
  dxl_ct_write8(&dxl_ct, ICM_CT_STATUS_RETURN_LEVEL, saved_params.status_return_level);
  (void)icm_persist_cal_backup_migrate(cal_backup_uid);
  retained_h562_factory_snapshot(ICM_MODEL_NUMBER, &ct_data[FACTORY_DATA_CT_BASE]);
  cal_backup_update_ct();
  /* Legacy LPF registers read zero. VQF filters acceleration internally. */
  dxl_ct_write16(&dxl_ct, ICM_CT_GYRO_LPF_CUTOFF_HZ, 0u);
  dxl_ct_write32(&dxl_ct, ICM_CT_ORI_GYRO_SOURCE_CHANGES, 0u);
  mount_alignment_control_init();
  manual_trim_control_init();
  dxl_ct_write32(&dxl_ct, ICM_CT_ACCEL_SCALE_X_Q20, (uint32_t)ICM_ACCEL_Q20_ONE);
  dxl_ct_write32(&dxl_ct, ICM_CT_ACCEL_SCALE_Y_Q20, (uint32_t)ICM_ACCEL_Q20_ONE);
  dxl_ct_write32(&dxl_ct, ICM_CT_ACCEL_SCALE_Z_Q20, (uint32_t)ICM_ACCEL_Q20_ONE);
  dxl_crc16_init();
#if DXL_CRC_STM32_STRICT_HW
  if (dxl_crc16_accel_mode() != DXL_CRC_ACCEL_MODE_HW) {
    icm_startup_fatal_code = ICM_STARTUP_FATAL_DXL_CRC;
    led_set(1u);
    Error_Handler();
    return;
  }
#endif
  {
    cyclo_status_led_config_t led_config;
    cyclo_status_led_config_defaults(&led_config);
    led_config.normal_heartbeat = true;
    led_config.heartbeat_period_ms = 2000u;
    led_config.heartbeat_on_ms = 40u;
    if (!cyclo_status_led_init(&status_led, &led_config)) {
      Error_Handler();
    }
  }
  led_apply_from_ct();
  realtime_snapshot_publish(&imu_sample_job.sample, 0u);

  saved_params.baud_rate = dxl_baud_index_sanitize(saved_params.baud_rate);

  if (!icm_dxl_uart_setup(&dxl_hal, dxl_baudrate_from_index(saved_params.baud_rate))) {
    Error_Handler();
  }

  memset(&slave_setup, 0, sizeof(slave_setup));
  slave_setup.slave = &dxl_slave;
  slave_setup.hal = &dxl_hal;
  slave_setup.ct = &dxl_ct;
  slave_setup.id = saved_params.id;
  slave_setup.model_number = ICM_MODEL_NUMBER;
  slave_setup.firmware_version = ICM_FIRMWARE_VERSION;
  slave_setup.status_return_level = saved_params.status_return_level;
  slave_setup.return_delay_us = dxl_effective_return_delay_us();
  slave_setup.runtime_profile = &icm_dxl_runtime_profile;
  slave_setup.reboot_cb = reboot_cb;
  slave_setup.bootloader_entry_cb = bootloader_entry_cb;
  slave_setup.reset_prepare_cb = factory_reset_prepare_cb;
  slave_setup.reset_cb = factory_reset_cb;
  slave_setup.fast_read_cb = NULL;
  slave_setup.fast_write_notify_cb =
      cyclo_deferred_notify_dxl_fast_write_cb;
  slave_setup.fast_user_data = &deferred_notify;
  slave_setup.dispatch_policy_cb =
      icm_dxl_realtime_dispatch_policy;
  slave_setup.dispatch_policy_user_data = NULL;
  if (!cyclo_dxl_device_setup_slave(&slave_setup)) {
    Error_Handler();
  }
  cyclo_ct_snapshot_dxl_struct_read_view_provider_init(
      &realtime_snapshot_read_view_provider,
      &dxl_ct,
      &realtime_snapshot_bank,
      realtime_snapshots,
      sizeof(realtime_snapshots[0]),
      ICM_REALTIME_SNAPSHOT_COUNT,
      realtime_snapshot_segment_layout,
      (uint8_t)(sizeof(realtime_snapshot_segment_layout) /
                sizeof(realtime_snapshot_segment_layout[0])),
      realtime_snapshot_read_view_segments,
      (uint8_t)(sizeof(realtime_snapshot_read_view_segments) /
                sizeof(realtime_snapshot_read_view_segments[0])),
      realtime_snapshot_direct_view,
      (uint16_t)sizeof(realtime_snapshot_direct_view),
      realtime_snapshot_indirect_view,
      (uint16_t)sizeof(realtime_snapshot_indirect_view),
      realtime_snapshot_direct_capture_view,
      (uint16_t)sizeof(realtime_snapshot_direct_capture_view),
      realtime_snapshot_indirect_capture_view,
      (uint16_t)sizeof(realtime_snapshot_indirect_capture_view),
      &realtime_ct_publish_gate,
      &realtime_snapshot_capture_release_state,
#if ICM_RUNTIME_DIAGNOSTICS
      realtime_snapshot_read_view_cycle_now,
      NULL,
      realtime_snapshot_read_view_observe,
      NULL
#else
      NULL,
      NULL,
      NULL,
      NULL
#endif
  );
#if ICM_MIXED_READ_PLAN
  icm_mixed_read_init(&mixed_read, &realtime_snapshot_read_view_provider, &dxl_slave);
#endif
  cyclo_dxl_device_attach_read_view_chain(&dxl_slave,
                                          &icm_read_view_chain,
                                          &cyclo_dxl_device,
#if ICM_MIXED_READ_PLAN
                                          icm_mixed_read_view, &mixed_read,
#else
                                          cyclo_ct_snapshot_dxl_struct_read_view_provider_cb,
                                          &realtime_snapshot_read_view_provider,
#endif
                                          read_view_observer,
                                          read_view_observer_user);

  cyclo_dxl_device_config_init(&cyclo_config,
                               &dxl_slave,
                               &dxl_hal,
                               &dxl_ct,
                               ct_data,
                               ICM_CT_SIZE,
                               ICM_CT_ID,
                               ICM_CT_BAUD_RATE,
                               ICM_CT_RETURN_DELAY,
                               ICM_CT_STATUS_RETURN_LEVEL);
  cyclo_config.read_capture_gate = &realtime_ct_publish_gate;
  cyclo_config.read_capture_release_state = &realtime_ct_read_capture_release_state;
  cyclo_dxl_device_apply_runtime_profile(&cyclo_config,
                                          &icm_dxl_runtime_profile);
  /*
   * ct_write_cb owns the synchronous commit-before-ack transaction.  The
   * shared device wrapper owns only the post-response live ID/baud apply.
   */
  cyclo_config.persistence_mode = CYCLO_DXL_PERSISTENCE_EXTERNAL;
  cyclo_config.hooks = &cyclo_dxl_hooks;
  cyclo_config.user = NULL;
  if (!cyclo_dxl_device_init(&cyclo_dxl_device, &cyclo_config)) {
    Error_Handler();
  }

  cyclo_runtime_dxl_stack_config_init(&runtime_stack_config,
                                      &dxl_streaming_service,
                                      &cyclo_runtime,
                                      &slow_service_config,
                                      &dxl_slave,
                                      &icm_dxl_runtime_profile,
                                      icm_dxl_rx_pending,
                                      icm_dxl_begin_budget,
                                      icm_dxl_cycle_now,
                                      icm_dxl_should_yield,
#if ICM_RUNTIME_DIAGNOSTICS
                                      icm_dxl_streaming_observe,
                                      icm_framework_observe_background_cycles,
#else
                                      NULL,
                                      NULL,
#endif
                                      &deferred_notify,
                                      cyclo_dxl_device_notify_write_cb,
                                      &cyclo_dxl_device,
                                      &cyclo_dxl_device);
  if (!cyclo_runtime_dxl_stack_init(&runtime_stack_config)) {
    Error_Handler();
  }
  cyclo_runtime_realtime_stack_config_init(
      &realtime_stack_config,
      &imu_realtime_work_service,
      &realtime_loop_config,
      imu_service_work_ready_cb,
      imu_service_run_once_cb,
      imu_service_stop_requested_cb,
      ICM_IMU_DRAIN_MAX_ITERATIONS,
      ICM_IMU_DXL_PENDING_DRAIN_MAX_ITERATIONS,
      NULL,
      scheduler_dxl_realtime_pending,
      scheduler_dxl_response_pending,
      scheduler_realtime_work_ready,
      scheduler_process_dxl_realtime,
      scheduler_process_dxl_response_slice,
      scheduler_drain_realtime_work,
      scheduler_service_housekeeping,
      scheduler_process_slow_service,
      NULL);
  if (!cyclo_runtime_realtime_stack_init(&realtime_stack_config)) {
    Error_Handler();
  }
  dxl_ct_set_notify_callback(&dxl_ct,
                             icm_ct_write_notify_cb,
                             &ct_callback_context);
#if ICM_DXL_LATENCY_DIAGNOSTICS
  dxl_latency_diagnostics_update_ct();
#endif
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  imu_scheduler_diagnostics_update_ct();
#endif
}

static void imu_setup(void)
{
  imu_pipeline_calibration_meaning_t initial_calibration_meaning;
  imu_pipeline_config_t pipeline_config;
#if ICM42688_USE_CLKIN_32KHZ
  static const icm42670p_external_clock_io_t sensor_clock_io = {
    .start = icm_sensor_clock_start,
    .stop = icm_sensor_clock_stop,
    .is_running = icm_sensor_clock_is_running,
    .user = NULL,
  };
#endif

  cyclo_service_event_guard_init(&icm_irq_guard,
                                 icm_irq_guard_lock,
                                 icm_irq_guard_unlock,
                                 NULL);
  cyclo_service_event_init(&imu_service_int1_event);
#if ICM42688_ENABLE_INT2_FIFO_FULL
  cyclo_service_event_init(&imu_service_int2_event);
  imu_service_int2_irq_count = 0u;
  imu_service_int2_poll_request_count = 0u;
#endif
  cyclo_service_event_init(&imu_service_watchdog_event);
  imu_service_watchdog_armed = true;
#if ICM42688_USE_CLKIN_32KHZ
  if (!icm_sensor_clock_prepare()) {
    Error_Handler();
    return;
  }
#endif
  imu_configure_spi_bus(SPI2, ICM1_NSS_GPIO_Port, ICM1_NSS_Pin);

  icm_spi_dma_setup();
  icm42670p_init(&imu, SPI2, ICM1_NSS_GPIO_Port, ICM1_NSS_Pin);
  imu_service_acquisition_epoch_init(
      &imu_service_acquisition_epoch, imu.reset_count);
  icm42670p_set_async_io(&imu, &icm_imu_async_io);
#if ICM42688_USE_CLKIN_32KHZ
  if (!icm42670p_set_external_clock_io(&imu, &sensor_clock_io)) {
    Error_Handler();
    return;
  }
#endif
  icm42670p_start(&imu);

  imu_service_monitor_start_us = cyclo_stm32_timebase_micros();
  imu_service_last_fresh_sample_us = 0u;
  imu_service_last_stale_fault_us = 0u;
  imu_service_have_fresh_sample = false;
  imu_service_have_stale_fault = false;

  {
    static const int8_t expected_sensor_to_body[3][3] =
        ICM_BOARD_SENSOR_TO_BODY_INITIALIZER;
    const imu_build_manifest_t *build_manifest =
        imu_build_manifest_get();

    if (build_manifest == NULL) {
      Error_Handler();
      return;
    }
    if (build_manifest->magic != IMU_BUILD_MANIFEST_MAGIC ||
        build_manifest->schema_version !=
            IMU_BUILD_MANIFEST_SCHEMA_VERSION ||
        build_manifest->struct_size !=
            (uint16_t)sizeof(*build_manifest) ||
        build_manifest->board_profile_id !=
            (uint16_t)ICM_BOARD_PROFILE_ID ||
        build_manifest->sensor_to_body_transform_id !=
            ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID ||
        memcmp(build_manifest->sensor_to_body,
               expected_sensor_to_body,
               sizeof(expected_sensor_to_body)) != 0) {
      Error_Handler();
      return;
    }
    memcpy(imu_frontend_config.sensor_to_body,
           build_manifest->sensor_to_body,
           sizeof(imu_frontend_config.sensor_to_body));
  }
  if (!imu_frontend_config_valid(&imu_frontend_config)) {
    Error_Handler();
    return;
  }
  if (!active_mount_rotation.valid) {
    active_mount_alignment_load_fault = true;
    persistence_latched_fault = true;
    Error_Handler();
    return;
  }
  imu_calibration_admission_init(&calibration_admission);
  gyro_calibration_setup();
  accel_calibration_setup();

  imu_pipeline_default_config(&pipeline_config,
                              ICM_IMU_ACTUAL_ODR_HZ,
                              (uint16_t)ICM_IMU_PROFILE_ID);
#if !ICM42688_ENABLE_SELF_TEST
  pipeline_config.health.skip_self_test = true;
#endif
  /*
   * Keep estimator tuning a build-identified choice. Non-default tauAcc
   * images use the generic VQF initializer; the fixed 1 kHz initializer is
   * intentionally limited to the pinned 3 s production default.
   */
  if (!imu_vqf_apply_build_tau_acc(
          &pipeline_config,
          (uint32_t)ICM_VQF_TAU_ACC_MS,
          IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ != 0)) {
    Error_Handler();
    return;
  }
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  {
    imu_mount_alignment_capture_config_t capture_config;

    imu_mount_alignment_capture_default_config(&capture_config);
    capture_config.stationary = pipeline_config.stationary;
    if (!imu_mount_alignment_capture_config_retime(
            &capture_config,
            ICM_IMU_ACTUAL_ODR_HZ,
            pipeline_config.output_hz) ||
        imu_mount_alignment_capture_init(
            &mount_alignment_capture,
            &capture_config) !=
            IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK ||
        !imu_precision_level_service_init(
            &precision_level_service, &capture_config,
            ICM_IMU_ACTUAL_ODR_HZ)) {
      persistence_latched_fault = true;
      Error_Handler();
      return;
    }
    mount_alignment_update_ct(false);
  }
#endif
  if (!imu_pipeline_init(&production_pipeline, &pipeline_config)) {
    Error_Handler();
  }
  production_output = production_pipeline.output;
  icm_sample_history_init(&production_history, &imu);
  production_gyro_calibration_from_persistence =
      gyro_cal_eeprom_saved &&
      imu_gyro_calibration_bias_valid(&gyro_calibration);
  production_accel_calibration_from_persistence =
      accel_cal_eeprom_saved &&
      imu_accel_calibration_valid(&accel_calibration);
  (void)icm_sample_calibration_snapshot(
      &initial_calibration_meaning, &sample_transforms, NULL,
      &gyro_calibration, &accel_calibration);
  if (!imu_pipeline_coordinator_init(
          &production_pipeline_coordinator,
          &production_pipeline,
          &initial_calibration_meaning,
          1u)) {
    Error_Handler();
  }
  imu_pipeline_coordinator_transaction_init(
      &imu_sample_job.coordinator_transaction);
}

static void imu_configure_spi_bus(SPI_TypeDef *spi,
                                  GPIO_TypeDef *cs_port,
                                  uint32_t cs_pin)
{
  const uint32_t cfg1_config = LL_SPI_DATA_WIDTH_8_BIT | LL_SPI_BAUD_RATE_PRESCALER_16;
  const uint32_t cfg2_config = LL_SPI_MODE_MASTER |
                               LL_SPI_FULL_DUPLEX |
                               LL_SPI_CLOCK_POLARITY_HIGH |
                               LL_SPI_CLOCK_PHASE_2_EDGE |
                               LL_SPI_MSB_FIRST |
                               LL_SPI_NSS_SOFT;
  const uint32_t nss_config = LL_SPI_NSS_PULSE_DISABLE |
                              LL_SPI_NSS_POLARITY_LOW |
                              LL_SPI_MSSI_DELAY_0_CYCLE;

  LL_SPI_Disable(spi);
  /* Match H5 HAL ordering: software NSS must be inactive before MASTER is
   * selected, otherwise mode fault can clear MASTER before the first read. */
  LL_SPI_SetInternalSSLevel(spi, LL_SPI_SS_LEVEL_HIGH);
  WRITE_REG(spi->CFG1, cfg1_config);
  WRITE_REG(spi->CFG2, cfg2_config | nss_config);

  LL_GPIO_SetOutputPin(cs_port, cs_pin);
  LL_GPIO_SetPinOutputType(cs_port, cs_pin, LL_GPIO_OUTPUT_PUSHPULL);
  LL_GPIO_SetPinPull(cs_port, cs_pin, LL_GPIO_PULL_UP);
  LL_GPIO_SetPinSpeed(cs_port, cs_pin, LL_GPIO_SPEED_FREQ_HIGH);
  LL_GPIO_SetPinMode(cs_port, cs_pin, LL_GPIO_MODE_OUTPUT);
}

static bool imu_service_publish_stale_fault(bool immediate)
{
  /*
   * A staged sample owns the committed pipeline generation until it commits
   * or explicitly aborts on a source-epoch change. Defer the periodic stale
   * publication so it cannot invalidate an otherwise healthy transaction.
   */
  if (imu_sample_job_active()) {
    return false;
  }
  icm42670p_sample_t stale_sample;
  imu_pipeline_fault_event_t event;
  imu_faults_t faults;
  uint32_t now_us = cyclo_stm32_timebase_micros();
  uint32_t reference_us = imu_service_have_fresh_sample ?
                          imu_service_last_fresh_sample_us :
                          imu_service_monitor_start_us;
  uint32_t timeout_us = imu_service_have_fresh_sample ?
                        ICM_IMU_WATCHDOG_TIMEOUT_US :
                        ICM_IMU_STARTUP_FAULT_TIMEOUT_US;
  bool fault_reported;
  uint8_t hw_error;

  if (!immediate &&
      (uint32_t)(now_us - reference_us) < timeout_us) {
    return false;
  }
  if (imu_service_have_stale_fault &&
      (uint32_t)(now_us - imu_service_last_stale_fault_us) <
          ICM_IMU_STALE_FAULT_PERIOD_US) {
    return false;
  }

  icm42670p_self_test_status_t self_test;
  icm42670p_get_self_test_status(&imu, &self_test);
  faults = icm_stale_faults(&production_history, &imu, &self_test);

  event.mcu_time_us = now_us;
  event.reset_generation = imu.reset_count;
  event.faults = faults;
  fault_reported =
      imu_pipeline_report_fault_event(&production_pipeline, &event);
  if (!fault_reported ||
      !imu_pipeline_take_output(&production_pipeline, &production_output)) {
    return false;
  }

  icm42670p_get_sample(&imu, &stale_sample);
  stale_sample.status &= (uint8_t)~ICM42670P_STATUS_ONLINE;
  stale_sample.status |= ICM42670P_STATUS_XFER_ERROR;
  stale_sample.fifo_timing_status |=
      ICM42670P_TIMING_STATUS_FALLBACK_PERIOD;
  stale_sample.irq_timestamp_us = now_us;
  stale_sample.dma_complete_timestamp_us = now_us;
  stale_sample.reset_generation = imu.reset_count;
  imu_calibration_apply_rejection(
      IMU_CALIBRATION_REJECT_OFFLINE |
      IMU_CALIBRATION_REJECT_TRANSFER |
      IMU_CALIBRATION_REJECT_FIFO_GAP |
      IMU_CALIBRATION_REJECT_TIMESTAMP);
  hw_error = imu_production_hw_error(&stale_sample);
  realtime_snapshot_publish(&stale_sample, hw_error);

  imu_service_last_stale_fault_us = now_us;
  imu_service_have_stale_fault = true;
  return true;
}

static void imu_calibration_apply_rejection(
    imu_calibration_reject_flags_t reject_flags)
{
  imu_calibration_admission_result_t result =
      imu_calibration_admission_reject(
          &calibration_admission, reject_flags);

  if (result.reset_gyro_evidence) {
    imu_gyro_calibration_reset_evidence(&gyro_calibration);
  }
  if (result.reset_accel_evidence) {
    imu_accel_calibration_reset_evidence(&accel_calibration);
  }
}

static bool imu_sample_job_active(void)
{
  return imu_sample_job.stage != ICM_IMU_SAMPLE_JOB_IDLE;
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static bool mount_alignment_capture_is_collecting(
    const imu_mount_alignment_capture_t *capture)
{
  const imu_mount_alignment_capture_state_t state =
      imu_mount_alignment_capture_get_state(capture);

  return state ==
             IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY ||
         state ==
             IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING;
}

static bool precision_level_session_active(
    const imu_precision_level_service_t *service)
{
  return service != NULL &&
         (service->state ==
              IMU_PRECISION_LEVEL_STATE_WAIT_POSE ||
          service->state ==
              IMU_PRECISION_LEVEL_STATE_WAIT_STATIONARY ||
          service->state ==
              IMU_PRECISION_LEVEL_STATE_AVERAGING ||
          service->state ==
              IMU_PRECISION_LEVEL_STATE_SOLVING);
}

static bool imu_mount_alignment_stationary_evidence_snapshot(
    const imu_pipeline_t *pipeline,
    imu_mount_alignment_stationary_evidence_t *evidence)
{
  imu_mount_alignment_stationary_evidence_t candidate;
  const imu_stationary_detector_t *detector;

  if (pipeline == NULL || !pipeline->initialized ||
      evidence == NULL) {
    return false;
  }
  detector = &pipeline->stationary_detector;
  if (!detector->initialized) {
    return false;
  }

  memset(&candidate, 0, sizeof(candidate));
  candidate.epoch = pipeline->stationary_evidence_epoch;
  candidate.completed_window_count =
      detector->completed_window_count;
  candidate.window_sample_count =
      detector->window_sample_count;
  candidate.gyro_mean_norm_rad_s =
      detector->last_gyro_mean_norm_rad_s;
  candidate.gyro_vibration_rad_s =
      detector->last_gyro_vibration_rad_s;
  candidate.accel_norm_error_m_s2 =
      detector->last_accel_norm_error_m_s2;
  candidate.accel_vibration_m_s2 =
      detector->last_accel_vibration_m_s2;
  candidate.initialized = true;
  *evidence = candidate;
  return true;
}

static uint8_t mount_alignment_capture_result_to_public(
    imu_mount_alignment_capture_result_t result,
    bool sensor_online)
{
  switch (result) {
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK:
      return ICM_MOUNT_RESULT_OK;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_MOTION:
      return ICM_MOUNT_RESULT_MOTION_REJECTED;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_PREREQUISITE:
      return ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_INVALID_CANDIDATE:
      return ICM_MOUNT_RESULT_INVALID_CANDIDATE;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_SOURCE_INVALID:
      return sensor_online ?
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID :
          ICM_MOUNT_RESULT_IMU_OFFLINE;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_TIMEOUT:
      return ICM_MOUNT_RESULT_TIMEOUT;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_EXCESS_TILT:
      return ICM_MOUNT_RESULT_EXCESS_ANGLE;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_WAITING:
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_AVERAGING:
      return ICM_MOUNT_RESULT_NONE;
    case IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE:
      return ICM_MOUNT_RESULT_NONE;
    default:
      return ICM_MOUNT_RESULT_INVALID_CANDIDATE;
  }
}

static uint8_t precision_level_result_to_public(
    imu_precision_level_service_result_t result)
{
  switch (result) {
    case IMU_PRECISION_LEVEL_SERVICE_OK:
      return ICM_MOUNT_RESULT_OK;
    case IMU_PRECISION_LEVEL_SERVICE_MOTION:
      return ICM_MOUNT_RESULT_MOTION_REJECTED;
    case IMU_PRECISION_LEVEL_SERVICE_WRONG_POSE:
      return ICM_MOUNT_RESULT_WRONG_POSE;
    case IMU_PRECISION_LEVEL_SERVICE_YAW_CONTINUITY_LOST:
      return ICM_MOUNT_RESULT_YAW_CONTINUITY_LOST;
    case IMU_PRECISION_LEVEL_SERVICE_CLOSURE_MISMATCH:
      return ICM_MOUNT_RESULT_CLOSURE_MISMATCH;
    case IMU_PRECISION_LEVEL_SERVICE_PAIR_MISMATCH:
      return ICM_MOUNT_RESULT_PAIR_MISMATCH;
    case IMU_PRECISION_LEVEL_SERVICE_SURFACE_TILT:
      return ICM_MOUNT_RESULT_SURFACE_TILT_EXCESSIVE;
    case IMU_PRECISION_LEVEL_SERVICE_GENERATION_CHANGED:
      return ICM_MOUNT_RESULT_SESSION_GENERATION_CHANGED;
    case IMU_PRECISION_LEVEL_SERVICE_TIMEOUT:
      return ICM_MOUNT_RESULT_TIMEOUT;
    case IMU_PRECISION_LEVEL_SERVICE_SOURCE_INVALID:
      return ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    case IMU_PRECISION_LEVEL_SERVICE_REJECTED:
    case IMU_PRECISION_LEVEL_SERVICE_BUSY:
    case IMU_PRECISION_LEVEL_SERVICE_INVALID_ARGUMENT:
    case IMU_PRECISION_LEVEL_SERVICE_INVALID_CONFIG:
      return ICM_MOUNT_RESULT_SOLUTION_REJECTED;
    case IMU_PRECISION_LEVEL_SERVICE_NONE:
    case IMU_PRECISION_LEVEL_SERVICE_WAITING:
    case IMU_PRECISION_LEVEL_SERVICE_AVERAGING:
    default:
      return ICM_MOUNT_RESULT_NONE;
  }
}
#endif

static void imu_sample_job_start(void)
{
#if ICM_IMU_JOB_TIMING
  const uint32_t start_cycle = cyclo_stm32_timebase_cycles_now();
#endif
  /*
   * Every candidate field consumed by a later stage is assigned below or by
   * that stage. Avoid clearing the nested multi-kilobyte pipeline transaction
   * immediately before transaction_begin overwrites its candidate.
   */
  imu_sample_job.calibration.admission = calibration_admission;
  imu_sample_job.calibration.gyro = gyro_calibration;
  imu_sample_job.calibration.accel = accel_calibration;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  /* Only a collecting service can change in this sample transaction. */
  imu_sample_job.quick_capture_active =
      mount_alignment_capture_is_collecting(&mount_alignment_capture);
  imu_sample_job.precision_capture_active =
      precision_level_session_active(&precision_level_service);
  if (imu_sample_job.quick_capture_active) {
    imu_sample_job.mount_alignment_capture = mount_alignment_capture;
  }
  if (imu_sample_job.precision_capture_active) {
    imu_sample_job.precision_level_service = precision_level_service;
  }
#endif
  imu_sample_job.calibration.gyro_eeprom_saved = gyro_cal_eeprom_saved;
  imu_sample_job.calibration.gyro_save_error = gyro_cal_save_error;
  imu_sample_job.accel_cal_eeprom_saved =
      accel_cal_eeprom_saved;
  imu_sample_job.accel_cal_save_error =
      accel_cal_save_error;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  imu_sample_job.mount_alignment_result =
      mount_alignment_result;
#endif
  imu_sample_job.calibration.accel_update_count = accel_cal_update_count;
#if ICM_IMU_JOB_TIMING
  const uint32_t start_elapsed_cycles = cyclo_stm32_timebase_cycles_now() - start_cycle;
  imu_sample_job.processing_cycles =
      start_elapsed_cycles;
#endif
  imu_sample_job.fault_aborted = false;
  imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_ADMISSION;
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_JOB_START,
      start_elapsed_cycles);
#endif
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  imu_scheduler_diagnostics_note_job_start(
      start_cycle, start_elapsed_cycles);
#endif
}

static bool imu_sample_job_source_epoch_valid(void)
{
  const icm42670p_sample_t *sample =
      &imu_sample_job.sample;

  /*
   * Later FIFO acquisition is allowed to overlap staged estimator work, but
   * a transport recovery or queue loss makes publication of the older
   * candidate unsafe at the current realtime boundary. FIFO reset is tracked
   * separately because it does not necessarily advance reset_count.
   */
  return imu.state == ICM42670P_STATE_RUNNING &&
         imu.reset_count == sample->reset_generation &&
         imu.fifo_reset_count == sample->fifo_reset_count &&
         imu.fifo_skipped_sample_count ==
             sample->fifo_skipped_sample_count;
}

typedef enum {
  IMU_JOB_SOURCE_CHANGED,
  IMU_JOB_SAMPLE_EXPIRED
} imu_job_abort_reason_t;

static bool imu_sample_job_abort(imu_job_abort_reason_t reason)
{
  icm42670p_sample_t fault_sample =
      imu_sample_job.sample;
  imu_pipeline_fault_event_t event;
  imu_calibration_reject_flags_t reject_flags =
      IMU_CALIBRATION_REJECT_FIFO_GAP |
      IMU_CALIBRATION_REJECT_TIMESTAMP;
  imu_faults_t faults = IMU_FAULT_FIFO_GAP |
                        IMU_FAULT_TIMESTAMP |
                        IMU_FAULT_DATA_INVALID;
  const uint32_t now_us =
      cyclo_stm32_timebase_micros();
  uint8_t hw_error;

  imu_pipeline_coordinator_transaction_cancel(
      &imu_sample_job.coordinator_transaction);

  if (reason == IMU_JOB_SOURCE_CHANGED) {
    if (imu.state != ICM42670P_STATE_RUNNING ||
        imu.spi_recovery_failed ||
        imu.bad_transfer_count !=
            imu_sample_job.sample.bad_transfer_count) {
      faults |= IMU_FAULT_COMMUNICATION;
      reject_flags |= IMU_CALIBRATION_REJECT_OFFLINE |
                      IMU_CALIBRATION_REJECT_TRANSFER;
    }
    if (imu.config_error_count !=
            imu_sample_job.sample.config_error_count ||
        (imu.status & ICM42670P_STATUS_CFG_ERROR) != 0u) {
      faults |= IMU_FAULT_CONFIGURATION;
      reject_flags |= IMU_CALIBRATION_REJECT_CONFIG;
    }
    if (imu.fifo_overflow_count !=
        imu_sample_job.sample.fifo_overflow_count) {
      faults |= IMU_FAULT_FIFO_OVERFLOW;
      reject_flags |=
          IMU_CALIBRATION_REJECT_FIFO_OVERFLOW;
    }
    if (imu.state == ICM42670P_STATE_SELF_TEST_FAILED) {
      faults |= IMU_FAULT_SELF_TEST;
    }
    if (imu.state == ICM42670P_STATE_ERROR &&
        imu.recovery_attempt_count >=
            ICM42688_MAX_RECOVERY_ATTEMPTS) {
      faults |= IMU_FAULT_RECOVERY_TIMEOUT;
    }
  }
  imu_calibration_apply_rejection(reject_flags);
  imu_application_fifo_gap_pending = true;
  event.mcu_time_us = now_us;
  event.reset_generation = imu.reset_count;
  event.faults = faults;
  if (!imu_pipeline_report_fault_event(
          &production_pipeline, &event) ||
      !imu_pipeline_take_output(
          &production_pipeline, &production_output)) {
    return false;
  }

  /*
   * Publish the explicit invalid boundary with the historical sample payload,
   * never with a newer queued sample that the estimator has not consumed.
   */
  /* Preserve the rejected payload for diagnosis. No rejected job may
   * advance the estimator, calibration or the liveness timestamp. */
  fault_sample.timestamp_us = now_us;
  fault_sample.irq_timestamp_us = now_us;
  fault_sample.dma_complete_timestamp_us = now_us;
  fault_sample.irq_timestamp_valid = false;
  fault_sample.dma_complete_timestamp_valid = false;
  fault_sample.fifo_timing_status |=
      ICM42670P_TIMING_STATUS_FALLBACK_PERIOD |
      ICM42670P_TIMING_STATUS_MCU_TIME_INVALID;
  if (reason == IMU_JOB_SOURCE_CHANGED) {
    if (imu.fifo_reset_count !=
        imu_sample_job.sample.fifo_reset_count) {
      fault_sample.fifo_timing_status |=
          ICM42670P_TIMING_STATUS_FIFO_RESET;
    }
    if (imu.state != ICM42670P_STATE_RUNNING) {
      fault_sample.status &=
          (uint8_t)~ICM42670P_STATUS_ONLINE;
      fault_sample.status |=
          ICM42670P_STATUS_XFER_ERROR;
    }
    fault_sample.bad_transfer_count =
        imu.bad_transfer_count;
    fault_sample.config_error_count =
        imu.config_error_count;
    fault_sample.fifo_overflow_count =
        imu.fifo_overflow_count;
    fault_sample.fifo_reset_count =
        imu.fifo_reset_count;
    fault_sample.fifo_skipped_sample_count =
        imu.fifo_skipped_sample_count;
    fault_sample.reset_generation = imu.reset_count;
    fault_sample.driver_state = imu.state;
    fault_sample.recovery_attempt_count =
        imu.recovery_attempt_count;
    fault_sample.spi_recovery_failed =
        imu.spi_recovery_failed;
  } else {
    fault_sample.fifo_timing_status |= ICM42670P_TIMING_STATUS_BACKLOG_WARNING;
  }
  fault_sample.status |= ICM42670P_STATUS_FIFO_ERROR;
  hw_error = imu_production_hw_error(&fault_sample);
  realtime_snapshot_publish(&fault_sample, hw_error);

#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  uint32_t *count = reason == IMU_JOB_SOURCE_CHANGED ?
      &imu_sample_job_epoch_abort_count : &imu_sample_job_freshness_abort_count;
  if (*count < UINT32_MAX) {
    ++*count;
  }
#endif
  imu_sample_job.fault_aborted = true;
  return true;
}

#if ICM_IMU_PROFILE_DETAIL
static uint32_t imu_sample_job_profile_phase(
    icm_imu_sample_job_stage_t stage)
{
  switch (stage) {
    case ICM_IMU_SAMPLE_JOB_ADMISSION:
      return ICM_IMU_PROFILE_ADMISSION;
    case ICM_IMU_SAMPLE_JOB_GYRO_CALIBRATION:
      return ICM_IMU_PROFILE_GYRO_CALIBRATION;
    case ICM_IMU_SAMPLE_JOB_ACCEL_CALIBRATION:
      return ICM_IMU_PROFILE_ACCEL_CALIBRATION;
    case ICM_IMU_SAMPLE_JOB_FRONTEND:
      return ICM_IMU_PROFILE_FRONTEND;
    case ICM_IMU_SAMPLE_JOB_COMPARATOR:
      return ICM_IMU_PROFILE_COMPARATOR;
    case ICM_IMU_SAMPLE_JOB_PIPELINE_BEGIN:
      return ICM_IMU_PROFILE_PIPELINE_BEGIN;
    case ICM_IMU_SAMPLE_JOB_PIPELINE_STEP:
      switch (imu_pipeline_coordinator_transaction_phase(
          &imu_sample_job.coordinator_transaction)) {
        case IMU_PIPELINE_TRANSACTION_PHASE_INGEST:
          return ICM_IMU_PROFILE_PIPELINE_INGEST;
        case IMU_PIPELINE_TRANSACTION_PHASE_VQF_GYRO:
          return ICM_IMU_PROFILE_PIPELINE_VQF_GYRO;
        case IMU_PIPELINE_TRANSACTION_PHASE_CONFIDENCE_STATIONARY:
          return ICM_IMU_PROFILE_PIPELINE_CONFIDENCE_STATIONARY;
        case IMU_PIPELINE_TRANSACTION_PHASE_VQF_ACCEL:
          return ICM_IMU_PROFILE_PIPELINE_VQF_ACCEL;
        case IMU_PIPELINE_TRANSACTION_PHASE_PUBLISH_HEALTH:
          return ICM_IMU_PROFILE_PIPELINE_PUBLISH_HEALTH;
        case IMU_PIPELINE_TRANSACTION_PHASE_IDLE:
        case IMU_PIPELINE_TRANSACTION_PHASE_COMMIT_READY:
        default:
          return ICM_IMU_PROFILE_PIPELINE_OTHER;
      }
    case ICM_IMU_SAMPLE_JOB_COMMIT:
      return ICM_IMU_PROFILE_COMMIT_TOTAL;
    case ICM_IMU_SAMPLE_JOB_IDLE:
    default:
      return ICM_IMU_PROFILE_PIPELINE_OTHER;
  }
}
#endif

static bool imu_sample_job_advance(bool *completed)
{
  imu_pipeline_transaction_step_result_t step_result;

  if (!imu_sample_job_source_epoch_valid()) {
    *completed = true;
    return imu_sample_job_abort(IMU_JOB_SOURCE_CHANGED);
  }

  /*
   * Re-check age at every preemption boundary. A sample that was fresh when
   * dequeued may become late while high-priority DXL work runs between
   * estimator stages. Invalid timestamp/batch metadata also fails closed.
   */
  if (imu_service_classify_sample_freshness(
          cyclo_stm32_timebase_micros(),
          imu_sample_job.sample.irq_timestamp_us,
          imu_sample_job.sample.irq_timestamp_valid &&
              imu_sample_job.sample.irq_timestamp_sensor_edge,
          imu_sample_job.sample.fifo_batch_index,
          imu_sample_job.sample.fifo_batch_count,
          imu_sample_job.sample.sample_period_us,
          ICM_IMU_WATCHDOG_TIMEOUT_US,
          NULL) != IMU_SERVICE_SAMPLE_FRESHNESS_FRESH) {
    *completed = true;
    return imu_sample_job_abort(IMU_JOB_SAMPLE_EXPIRED);
  }

  switch (imu_sample_job.stage) {
    case ICM_IMU_SAMPLE_JOB_ADMISSION:
      icm_sample_calibration_admit(&imu_sample_job.calibration, &imu_sample_job.sample);
      imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_GYRO_CALIBRATION;
      break;

    case ICM_IMU_SAMPLE_JOB_GYRO_CALIBRATION:
      icm_sample_calibration_gyro(&imu_sample_job.calibration, &imu_sample_job.sample);
      imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_ACCEL_CALIBRATION;
      break;

    case ICM_IMU_SAMPLE_JOB_ACCEL_CALIBRATION:
      icm_sample_calibration_accel(&imu_sample_job.calibration, &imu_sample_job.sample);
      imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_FRONTEND;
      break;

    case ICM_IMU_SAMPLE_JOB_FRONTEND:
      icm_sample_frame_prepare(
          &imu_sample_job.frame, &sample_transforms, &imu_sample_job.sample,
          &imu_sample_job.calibration.gyro, &imu_sample_job.calibration.accel,
          mount_alignment_load_invalid || manual_trim_load_invalid ||
              mount_alignment_dependency_invalid);
      imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_PIPELINE_BEGIN;
      break;

    case ICM_IMU_SAMPLE_JOB_PIPELINE_BEGIN:
      if (!imu_sample_job_pipeline_begin()) {
        return false;
      }
      imu_sample_job.stage =
          ICM_IMU_SAMPLE_JOB_PIPELINE_STEP;
      break;

    case ICM_IMU_SAMPLE_JOB_PIPELINE_STEP:
      step_result =
          imu_pipeline_coordinator_transaction_step(
              &imu_sample_job.coordinator_transaction);
      if (step_result ==
          IMU_PIPELINE_TRANSACTION_STEP_INVALID) {
        return false;
      }
      if (step_result ==
          IMU_PIPELINE_TRANSACTION_STEP_READY) {
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
        if (!imu_sample_job_update_mount_capture()) {
          return false;
        }
#endif
        imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_COMMIT;
      }
      break;

    case ICM_IMU_SAMPLE_JOB_COMMIT:
      if (!imu_sample_job_commit()) {
        return false;
      }
      imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_IDLE;
      *completed = true;
      break;

    case ICM_IMU_SAMPLE_JOB_IDLE:
    default:
      return false;
  }

  return true;
}

static bool imu_sample_job_run_stage(bool *completed)
{
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  icm_imu_sample_job_stage_t stage_before;
#endif
#if ICM_IMU_PROFILE_DETAIL
  uint32_t profile_phase;
#endif
#if ICM_IMU_JOB_TIMING
  uint32_t start_cycles;
  uint32_t end_cycles;
  uint32_t elapsed_cycles;
#endif

  if (completed == NULL || !imu_sample_job_active()) {
    return false;
  }
  *completed = false;
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  stage_before = imu_sample_job.stage;
#endif
#if ICM_IMU_PROFILE_DETAIL
  profile_phase =
      imu_sample_job_profile_phase(imu_sample_job.stage);
#endif
#if ICM_IMU_JOB_TIMING
  start_cycles = cyclo_stm32_timebase_cycles_now();
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  imu_scheduler_diagnostics_note_stage_start(
      stage_before, start_cycles);
#endif
#endif
  if (!imu_sample_job_advance(completed)) {
    return false;
  }
#if ICM_IMU_JOB_TIMING
  end_cycles = cyclo_stm32_timebase_cycles_now();
  elapsed_cycles = end_cycles - start_cycles;
  imu_sample_job.processing_cycles += elapsed_cycles;
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
  imu_scheduler_diagnostics_note_stage_end(
      stage_before, end_cycles, elapsed_cycles);
#endif
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      profile_phase, elapsed_cycles);
#endif
  if (*completed && !imu_sample_job.fault_aborted) {
    imu_profile_detail_observe(
        ICM_IMU_PROFILE_JOB_TOTAL,
        imu_sample_job.processing_cycles);
#if ICM_IMU_SCHEDULER_DIAGNOSTICS
    imu_scheduler_diagnostics_note_job_complete(
        end_cycles, imu_sample_job.processing_cycles);
#endif
  }
#endif
  return true;
}

static void imu_sample_job_cancel(void)
{
  imu_pipeline_coordinator_transaction_cancel(
      &imu_sample_job.coordinator_transaction);
  imu_sample_job_finish_success();
}

static void imu_sample_job_finish_success(void)
{
  /*
   * A successful coordinator commit leaves its generation-guarded pipeline
   * candidate identical to authoritative state. Retain that cache for the
   * next sample. Error and source-epoch paths use imu_sample_job_cancel(),
   * which invalidates it before reaching this common job-state cleanup.
   */
  imu_sample_job.stage = ICM_IMU_SAMPLE_JOB_IDLE;
#if ICM_IMU_JOB_TIMING
  imu_sample_job.processing_cycles = 0u;
#endif
  imu_sample_job.fault_aborted = false;
}

static bool imu_sample_job_pipeline_begin(void)
{
  const icm42670p_sample_t *sample =
      &imu_sample_job.sample;
  const icm_sample_frame_t *frame = &imu_sample_job.frame;
  const imu_calibration_reject_flags_t
      calibration_reject_flags =
          imu_sample_job.calibration.decision.reject_flags;
  imu_pipeline_input_t input;
  imu_pipeline_calibration_meaning_t current_calibration_meaning;
#if ICM_IMU_PROFILE_DETAIL
  uint32_t profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif

  const imu_pipeline_input_flags_t calibration_flags =
      icm_sample_calibration_snapshot(
          &current_calibration_meaning, &sample_transforms, frame,
          &imu_sample_job.calibration.gyro, &imu_sample_job.calibration.accel);

  memset(&input, 0, sizeof(input));
  input.sequence = sample->sample_count;
  input.sensor_timestamp_us = sample->timestamp_us;
  input.irq_timestamp_us = sample->irq_timestamp_us;
  input.dma_complete_timestamp_us = sample->dma_complete_timestamp_us;
  input.irq_timestamp_valid = sample->irq_timestamp_valid;
  input.dma_complete_timestamp_valid =
      sample->dma_complete_timestamp_valid;
  input.reset_generation = sample->reset_generation;
  input.calibration_generation =
      production_pipeline_coordinator.calibration_generation;
  input.fifo_batch_sequence = sample->fifo_batch_sequence;
  input.fifo_batch_index = sample->fifo_batch_index;
  input.fifo_batch_count = sample->fifo_batch_count;
  input.flags = calibration_flags | icm_sample_input_flags(
      &production_history, sample, calibration_reject_flags,
      imu_application_fifo_gap_pending);
  if (frame->robot_valid) {
    input.gyro_flu_rad_s = frame->gyro_robot_rad_s;
    input.specific_force_flu_m_s2 = frame->specific_force_robot_m_s2;
  } else {
    input.gyro_flu_rad_s = imu_vec3f(NAN, NAN, NAN);
    input.specific_force_flu_m_s2 =
        imu_vec3f(NAN, NAN, NAN);
  }
  input.temperature_c =
      (float)sample->temperature_cdeg * 0.01f;

  if (frame->internal_error) {
    input.flags |= IMU_PIPELINE_INPUT_CONFIG_ERROR |
                   IMU_PIPELINE_INPUT_INTERNAL_ERROR;
  }
  /* A latched storage anomaly or invalid mounting reference must reach the
   * high-rate health packet even when the sensor transfer was clean. */
  if (persistence_latched_fault || mount_alignment_load_invalid ||
      mount_alignment_dependency_invalid || manual_trim_load_invalid) {
    input.flags |= IMU_PIPELINE_INPUT_RUNTIME_CONFIG_ERROR;
  }

#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_PIPELINE_BEGIN_PREPARE,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  /* Begin copies the input. Commit publishes its flags in the coordinator. */
  const bool started = imu_pipeline_coordinator_transaction_begin_cached(
      &imu_sample_job.coordinator_transaction,
      &production_pipeline_coordinator,
      &current_calibration_meaning,
      &input);
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_PIPELINE_BEGIN_TRANSACTION,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
#endif
  return started;
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static bool imu_sample_job_update_mount_capture(void)
{
  const imu_pipeline_t *pipeline_candidate;
  imu_mount_alignment_stationary_evidence_t evidence;
  imu_mount_alignment_capture_result_t capture_result;
  imu_precision_level_service_result_t precision_result;
  imu_precision_level_update_t precision_update;
  imu_quatf_t q_world_from_board;
  uint8_t public_result;
  bool sensor_online;
  bool capture_input_valid;
  const bool quick_collecting = imu_sample_job.quick_capture_active;
  const bool precision_active = imu_sample_job.precision_capture_active;

  if (!quick_collecting && !precision_active) {
    return true;
  }

  pipeline_candidate =
      imu_pipeline_coordinator_transaction_pipeline_candidate(
          &imu_sample_job.coordinator_transaction);
  if (!imu_mount_alignment_stationary_evidence_snapshot(
          pipeline_candidate, &evidence)) {
    return false;
  }

  sensor_online =
      (imu_sample_job.sample.status &
       ICM42670P_STATUS_ONLINE) != 0u;
  capture_input_valid =
      imu_sample_job.frame.board_valid &&
      sensor_online &&
#if ICM42688_ENABLE_SELF_TEST
      imu_sample_job.sample.self_test_complete &&
      imu_sample_job.sample.self_test_passed &&
#endif
      production_gyro_calibration_from_persistence &&
      production_accel_calibration_from_persistence &&
      imu_sample_job.calibration.decision.reject_flags == 0u &&
      imu_sample_job.sample.fifo_timestamp_delta_us != 0u;
  if (quick_collecting) {
    capture_result =
        imu_mount_alignment_capture_update(
            &imu_sample_job.mount_alignment_capture,
            &imu_sample_job.frame.board
                 .specific_force_body_m_s2,
            &evidence,
            imu_sample_job.sample.fifo_timestamp_delta_us,
            capture_input_valid);
    public_result =
        mount_alignment_capture_result_to_public(
            capture_result, sensor_online);
    if (public_result != ICM_MOUNT_RESULT_NONE) {
      imu_sample_job.mount_alignment_result = public_result;
    }
  }
  if (precision_active) {
    q_world_from_board = imu_quatf_multiply(
        pipeline_candidate->output.q_wb,
        active_mount_alignment.q_robot_from_board);
    memset(&precision_update, 0, sizeof(precision_update));
    precision_update.specific_force_board_m_s2 =
        imu_sample_job.frame.board.specific_force_body_m_s2;
    precision_update.q_world_from_board = q_world_from_board;
    precision_update.stationary_evidence = &evidence;
    precision_update.dt_us =
        imu_sample_job.sample.fifo_timestamp_delta_us;
    precision_update.calibration_generation =
        pipeline_candidate->calibration_generation;
    precision_update.reset_generation =
        pipeline_candidate->reset_generation;
    precision_update.estimator_generation =
        pipeline_candidate->estimator_generation;
    precision_update.source_valid = capture_input_valid;
    precision_update.attitude_valid =
        (pipeline_candidate->output.validity &
         (IMU_PIPELINE_VALID_ATTITUDE |
          IMU_PIPELINE_VALID_YAW_RELATIVE)) ==
        (IMU_PIPELINE_VALID_ATTITUDE |
         IMU_PIPELINE_VALID_YAW_RELATIVE);
    precision_result = imu_precision_level_service_update(
        &imu_sample_job.precision_level_service,
        &precision_update);
    public_result =
        precision_level_result_to_public(precision_result);
    if (public_result != ICM_MOUNT_RESULT_NONE) {
      imu_sample_job.mount_alignment_result = public_result;
    }
  }
  return true;
}
#endif

static bool imu_sample_job_commit(void)
{
  uint8_t hw_error;
#if ICM_IMU_PROFILE_DETAIL
  uint32_t profile_start_cycles;
#endif
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  const imu_mount_alignment_capture_state_t
      mount_capture_state_before =
          imu_mount_alignment_capture_get_state(
              &mount_alignment_capture);
  const imu_precision_level_state_t
      precision_state_before = precision_level_service.state;
  const uint8_t mount_result_before =
      mount_alignment_result;
#endif

#if ICM_IMU_PROFILE_DETAIL
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  /* The coordinator writes the output only on a successful take. Readers
   * see the old bank until realtime_snapshot_publish finishes below. */
  imu_sample_job.coordinator_result =
      imu_pipeline_coordinator_transaction_commit(
          &imu_sample_job.coordinator_transaction,
          &production_pipeline_coordinator,
          &production_output);
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_COMMIT_COORDINATOR,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
#endif
  if (imu_sample_job.coordinator_result ==
          IMU_PIPELINE_COORDINATOR_INVALID ||
      imu_sample_job.coordinator_result ==
          IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR) {
    return false;
  }

#if ICM_IMU_PROFILE_DETAIL
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  /*
   * Commit the complete calibration domain in the same scheduler slice as
   * the pipeline/coordinator candidate. No DXL dispatch or driver poll occurs
   * between these stores and the public snapshot publication below.
   */
  calibration_admission = imu_sample_job.calibration.admission;
  gyro_calibration = imu_sample_job.calibration.gyro;
  accel_calibration = imu_sample_job.calibration.accel;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  if (imu_sample_job.quick_capture_active) {
    mount_alignment_capture = imu_sample_job.mount_alignment_capture;
  }
  if (imu_sample_job.precision_capture_active) {
    precision_level_service = imu_sample_job.precision_level_service;
  }
#endif
  gyro_cal_eeprom_saved = imu_sample_job.calibration.gyro_eeprom_saved;
  gyro_cal_save_error = imu_sample_job.calibration.gyro_save_error;
  accel_cal_eeprom_saved =
      imu_sample_job.accel_cal_eeprom_saved;
  accel_cal_save_error =
      imu_sample_job.accel_cal_save_error;
  /* Only a successfully mounted, committed sample can replace the last bias. */
  if (imu_sample_job.frame.robot_valid) {
    gyro_bias_base_rad_s[0] = imu_sample_job.frame.gyro_bias_robot_rad_s.x;
    gyro_bias_base_rad_s[1] = imu_sample_job.frame.gyro_bias_robot_rad_s.y;
    gyro_bias_base_rad_s[2] = imu_sample_job.frame.gyro_bias_robot_rad_s.z;
  }
  gyro_cal_status = imu_sample_job.calibration.gyro_status;
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  mount_alignment_result =
      imu_sample_job.mount_alignment_result;
  {
    const imu_mount_alignment_capture_state_t
        mount_capture_state_after =
            imu_mount_alignment_capture_get_state(
                &mount_alignment_capture);
    const imu_precision_level_state_t
        precision_state_after = precision_level_service.state;

    if (mount_capture_state_before !=
            mount_capture_state_after ||
        precision_state_before != precision_state_after ||
      mount_result_before != mount_alignment_result) {
      mount_alignment_update_ct(
          (mount_capture_state_before !=
               IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY &&
           mount_capture_state_after ==
               IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY) ||
          (precision_state_before !=
               IMU_PRECISION_LEVEL_STATE_CANDIDATE &&
           precision_state_after ==
               IMU_PRECISION_LEVEL_STATE_CANDIDATE));
    }
  }
#endif
  accel_cal_update_count = imu_sample_job.calibration.accel_update_count;


  if (imu_sample_job.coordinator_result ==
          IMU_PIPELINE_COORDINATOR_NO_OUTPUT ||
      imu_sample_job.coordinator_result ==
          IMU_PIPELINE_COORDINATOR_OUTPUT) {
    /*
     * A transition-rejected sample was not consumed by the pipeline. Preserve
     * its driver evidence for the following attempt exactly as before.
     */
    icm_sample_history_commit(&production_history, &imu_sample_job.sample);
  }
  if (production_pipeline_coordinator
          .last_calibration_committed) {
    if (production_pipeline_coordinator
            .last_gyro_meaning_changed) {
      production_gyro_calibration_from_persistence = false;
    }
    if (production_pipeline_coordinator
            .last_accel_meaning_changed) {
      production_accel_calibration_from_persistence = false;
    }
  }

  if (imu_application_fifo_gap_pending &&
      (imu_sample_job.coordinator_result == IMU_PIPELINE_COORDINATOR_OUTPUT ||
       imu_sample_job.coordinator_result == IMU_PIPELINE_COORDINATOR_NO_OUTPUT) &&
      (production_pipeline_coordinator.last_input_flags &
       IMU_PIPELINE_INPUT_FIFO_GAP) != 0u &&
      production_pipeline.last_input_sequence == imu_sample_job.sample.sample_count &&
      imu_fifo_batch_result_is_accepted(
          production_pipeline.last_fifo_result)) {
    imu_application_fifo_gap_pending = false;
  }

#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_COMMIT_STATE,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
#endif
  if (!imu_pipeline_coordinator_result_has_output(
          imu_sample_job.coordinator_result)) {
    /* Calibration collection is committed even when no controller interval
     * is emitted. Never leave a completed capture or timeout hidden in RAM. */
    accel_calibration_update_ct(
        &imu_sample_job.sample,
        imu_accel_calibration_get_status(&accel_calibration));
    /* Publish source diagnostics without marking old controller output fresh. */
    if (imu_sample_job.coordinator_result == IMU_PIPELINE_COORDINATOR_NO_OUTPUT) {
      realtime_snapshot_publish(&imu_sample_job.sample,
          imu_production_hw_error(&imu_sample_job.sample));
    }
    return true;
  }

#if ICM_IMU_PROFILE_DETAIL
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  accel_calibration_update_ct(
      &imu_sample_job.sample,
      imu_accel_calibration_get_status(
          &accel_calibration));
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_COMMIT_AUX_CT,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  hw_error =
      imu_production_hw_error(&imu_sample_job.sample);
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_COMMIT_HW_ERROR,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
  profile_start_cycles =
      cyclo_stm32_timebase_cycles_now();
#endif
  realtime_snapshot_publish(
      &imu_sample_job.sample, hw_error);
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(
      ICM_IMU_PROFILE_COMMIT_SNAPSHOT_TOTAL,
      cyclo_stm32_timebase_cycles_now() -
          profile_start_cycles);
#endif
  return true;
}

static uint8_t imu_hw_error_from_sample(const icm42670p_sample_t *sample)
{
  uint8_t hw_error = 0u;

  if (sample == NULL) {
    return ICM_HW_ERR_IMU_OFFLINE;
  }

  if ((sample->status & ICM42670P_STATUS_FIFO_ERROR) != 0u) {
    hw_error |= ICM_HW_ERR_IMU_FIFO;
  }
  if ((sample->status & ICM42670P_STATUS_XFER_ERROR) != 0u) {
    hw_error |= ICM_HW_ERR_IMU_TRANSFER;
  }
  if ((sample->status & ICM42670P_STATUS_CFG_ERROR) != 0u) {
    hw_error |= ICM_HW_ERR_IMU_CONFIG;
  }
  if (sample->driver_state == ICM42670P_STATE_ERROR ||
      sample->driver_state ==
          ICM42670P_STATE_SELF_TEST_FAILED ||
      sample->spi_recovery_failed ||
      (sample->status & ICM42670P_STATUS_ONLINE) == 0u) {
    hw_error |= ICM_HW_ERR_IMU_OFFLINE;
  }

  return hw_error;
}

static uint8_t imu_production_hw_error(
    const icm42670p_sample_t *sample)
{
  uint8_t hw_error = imu_hw_error_from_sample(sample);
  hw_error |= icm_imu_public_hardware_error(production_output.active_faults);
  if (persistence_latched_fault ||
      cyclo_dxl_device.persist_state == CYCLO_DXL_PERSIST_STATE_STARVED ||
      cyclo_dxl_device.persist_state == CYCLO_DXL_PERSIST_STATE_FAILED ||
      cyclo_dxl_device.persist_failure_count != 0u ||
      cyclo_dxl_device.persist_starvation_count != 0u ||
      cyclo_dxl_device.baud_apply_failure_count != 0u) {
    hw_error |= ICM_HW_ERR_PERSISTENCE;
  }
  if (imu_control_service_liveness_timeout_latched(
          &icm_control_service_liveness)) {
    hw_error |= ICM_HW_ERR_CONTROL_SERVICE;
  }
  return hw_error;
}

static void gyro_calibration_setup(void)
{
  float bias_rad_s[3];

  imu_gyro_calibration_init(&gyro_calibration);
  gyro_cal_eeprom_saved = false;
  gyro_cal_save_error = false;
  gyro_cal_result = ICM_GYRO_CAL_RESULT_NONE;

  if (!saved_params.gyro_cal_valid) {
    return;
  }

  for (uint8_t i = 0u; i < 3u; i++) {
    bias_rad_s[i] = q20_to_float(saved_params.gyro_bias_q20[i]);
  }

  gyro_cal_eeprom_saved = imu_gyro_calibration_set_bias(&gyro_calibration,
                                                        bias_rad_s[0],
                                                        bias_rad_s[1],
                                                        bias_rad_s[2]);
  if (!gyro_cal_eeprom_saved) {
    /*
     * Persistence already admitted this record. A second-domain rejection is
     * an internal schema/validator mismatch, not an ordinary uncalibrated
     * state, and must never silently degrade to defaults.
     */
    persistence_latch_public_fault();
    saved_params.gyro_cal_valid = false;
    saved_params.gyro_cal_saved_version = 0u;
  }
}

static void gyro_calibration_save_current(void)
{
  icm_persist_params_t candidate;
  icm_persist_calibration_save_result_t persist_result;

  if (!imu_gyro_calibration_bias_valid(&gyro_calibration) ||
      !imu_calibration_admission_gyro_save_allowed(
          &calibration_admission)) {
    gyro_cal_save_error = true;
    gyro_cal_result =
        ICM_GYRO_CAL_RESULT_PRECONDITION_REJECTED;
    return;
  }

  float gyro_bias_rad_s[3];
  imu_gyro_calibration_get_bias(&gyro_calibration,
                                &gyro_bias_rad_s[0],
                                &gyro_bias_rad_s[1],
                                &gyro_bias_rad_s[2]);

  candidate = saved_params;
  candidate.gyro_cal_valid = true;
  candidate.gyro_cal_saved_version = 1u;
  for (uint8_t i = 0u; i < 3u; i++) {
    candidate.gyro_bias_q20[i] =
        value_to_q20(gyro_bias_rad_s[i]);
  }

  persist_result =
      icm_persist_save_gyro_calibration_checked(&candidate);
  gyro_cal_result =
      imu_calibration_persist_gyro_result_to_public(
          persist_result);
  gyro_cal_eeprom_saved =
      persist_result == ICM_PERSIST_CAL_SAVE_OK;
  gyro_cal_save_error = !gyro_cal_eeprom_saved;
  if (gyro_cal_eeprom_saved) {
    saved_params.gyro_cal_source = ICM_CAL_SOURCE_ACTIVE_EEPROM;
    saved_params.gyro_cal_valid =
        candidate.gyro_cal_valid;
    saved_params.gyro_cal_saved_version =
        candidate.gyro_cal_saved_version;
    memcpy(saved_params.gyro_bias_q20,
           candidate.gyro_bias_q20,
           sizeof(saved_params.gyro_bias_q20));
  } else if (
      imu_calibration_persist_result_quarantines_key(
          persist_result)) {
    saved_params.gyro_cal_valid = false;
    saved_params.gyro_cal_saved_version = 0u;
  }
  if (imu_calibration_persist_result_is_storage_failure(
          persist_result)) {
    persistence_latch_public_fault();
  }
}

static void gyro_calibration_clear_saved(void)
{
  icm_persist_calibration_save_result_t persist_result =
      icm_persist_clear_gyro_calibration_checked();

  gyro_cal_result =
      imu_calibration_persist_gyro_result_to_public(
          persist_result);
  if (persist_result != ICM_PERSIST_CAL_SAVE_OK) {
    gyro_cal_save_error = true;
    if (imu_calibration_persist_result_is_storage_failure(
            persist_result)) {
      persistence_latch_public_fault();
    }
    return;
  }

  saved_params.gyro_cal_valid = false;
  saved_params.gyro_cal_saved_version = 0u;
  saved_params.gyro_bias_q20[0] = 0;
  saved_params.gyro_bias_q20[1] = 0;
  saved_params.gyro_bias_q20[2] = 0;
  gyro_cal_eeprom_saved = false;
  gyro_cal_save_error = false;
}


static void accel_calibration_setup(void)
{
  float bias_g[3];
  float scale[3];

  imu_accel_calibration_init(&accel_calibration);
  accel_cal_update_count = 0u;
  accel_cal_eeprom_saved = false;
  accel_cal_save_error = false;
  accel_cal_result = ICM_ACCEL_CAL_RESULT_NONE;

  if (saved_params.accel_cal_valid) {
    /*
     * Persistence v1 is and remains sensor-native. The public body-pose
     * contract changes only metadata at the frontend boundary, so existing
     * bias/scale records load without permutation, sign change, or rewrite.
     */
    for (uint8_t i = 0u; i < 3u; i++) {
      bias_g[i] = q20_to_float(saved_params.accel_bias_q20[i]);
      scale[i] = q20_to_float(saved_params.accel_scale_q20[i]);
    }
    accel_cal_eeprom_saved = imu_accel_calibration_set(&accel_calibration,
                                                       bias_g,
                                                       scale,
                                                       saved_params.accel_cal_pose_mask);
    if (!accel_cal_eeprom_saved) {
      /*
       * The persistence validator and runtime setter must accept the same
       * schema. Preserve fail-closed data output and make any drift visible.
       */
      persistence_latch_public_fault();
      saved_params.accel_cal_valid = false;
      saved_params.accel_cal_saved_version = 0u;
    }
  }

  accel_calibration_update_ct(
      &imu_sample_job.sample,
      imu_accel_calibration_get_status(&accel_calibration));
}

static void accel_calibration_update_ct(const icm42670p_sample_t *sample, uint8_t status)
{
  float bias_g[3];
  float scale[3];
  uint8_t current_body_pose = IMU_ACCEL_CAL_POSE_NONE;
  uint8_t captured_body_pose_mask = 0u;
  uint32_t timestamp = (sample != NULL) ? sample->timestamp_us : 0u;

  calibration_source_update_ct();

  if (accel_cal_eeprom_saved && imu_accel_calibration_valid(&accel_calibration)) {
    status |= IMU_ACCEL_CAL_STATUS_EEP_SAVED;
  }
  if (accel_cal_save_error) {
    status |= IMU_ACCEL_CAL_STATUS_SOLVE_ERROR;
  }
  /*
   * Collection, solve, and persistence stay sensor-native. Only pose metadata
   * crosses into the physical PCB/reference FLU contract here. It does not
   * pass through the installation alignment. Mapping failure is fail-closed
   * (NONE/zero) and visible as a calibration error.
   */
  if (!imu_frontend_accel_pose_sensor_to_body(
          &imu_frontend_config,
          imu_accel_calibration_get_current_pose(&accel_calibration),
          &current_body_pose) ||
      !imu_frontend_accel_pose_mask_sensor_to_body(
          &imu_frontend_config,
          imu_accel_calibration_get_captured_pose_mask(&accel_calibration),
          &captured_body_pose_mask)) {
    current_body_pose = IMU_ACCEL_CAL_POSE_NONE;
    captured_body_pose_mask = 0u;
    status |= IMU_ACCEL_CAL_STATUS_SOLVE_ERROR;
  }

  imu_accel_calibration_get_bias(&accel_calibration, &bias_g[0], &bias_g[1], &bias_g[2]);
  imu_accel_calibration_get_scale(&accel_calibration, &scale[0], &scale[1], &scale[2]);

  ct_store32(ICM_CT_ACCEL_CAL_TIMESTAMP, timestamp);
  ct_store32(ICM_CT_ACCEL_BIAS_X_Q20, (uint32_t)value_to_q20(bias_g[0]));
  ct_store32(ICM_CT_ACCEL_BIAS_Y_Q20, (uint32_t)value_to_q20(bias_g[1]));
  ct_store32(ICM_CT_ACCEL_BIAS_Z_Q20, (uint32_t)value_to_q20(bias_g[2]));
  ct_store32(ICM_CT_ACCEL_SCALE_X_Q20, (uint32_t)value_to_q20(scale[0]));
  ct_store32(ICM_CT_ACCEL_SCALE_Y_Q20, (uint32_t)value_to_q20(scale[1]));
  ct_store32(ICM_CT_ACCEL_SCALE_Z_Q20, (uint32_t)value_to_q20(scale[2]));
  ct_store16(ICM_CT_ACCEL_CAL_SAMPLE_COUNT,
             imu_accel_calibration_get_sample_count(&accel_calibration));
  ct_store8(ICM_CT_ACCEL_CAL_CURRENT_POSE,
            current_body_pose);
  ct_store8(ICM_CT_ACCEL_CAL_CAPTURED_MASK,
            captured_body_pose_mask);
  ct_store8(ICM_CT_ACCEL_CAL_STATUS, status);
  _Static_assert(
      (IMU_CALIBRATION_REJECT_SAMPLE_MASK & ~UINT16_MAX) == 0u,
      "accelerometer calibration reject flags must fit the public u16");
  ct_store16(
      ICM_CT_ACCEL_CAL_REJECT_FLAGS,
      (uint16_t)calibration_admission.accel.reject_flags_latched);
  ct_store8(ICM_CT_ACCEL_CAL_RESULT, accel_cal_result);
  ct_store32(ICM_CT_ACCEL_CAL_UPDATE_COUNT, accel_cal_update_count);
  ct_store16(ICM_CT_ACCEL_CAL_SAVED_VERSION,
             accel_cal_eeprom_saved ? saved_params.accel_cal_saved_version : 0u);
}

static bool accel_calibration_qualify_solve(
    imu_accel_calibration_t *calibration_candidate,
    imu_calibration_admission_t *admission_candidate)
{
  return calibration_candidate != NULL &&
         admission_candidate != NULL &&
         imu_calibration_admission_accel_completion_allowed(
             admission_candidate) &&
         imu_accel_calibration_solve(calibration_candidate) &&
         imu_calibration_admission_complete_accel(
             admission_candidate);
}

static void accel_calibration_activate_solved_candidate(
    const imu_accel_calibration_t *calibration_candidate,
    const imu_calibration_admission_t *admission_candidate)
{
  if (calibration_candidate == NULL ||
      admission_candidate == NULL) {
    return;
  }

  accel_calibration = *calibration_candidate;
  calibration_admission = *admission_candidate;
  accel_cal_eeprom_saved = false;
  accel_cal_save_error = false;
  accel_cal_result = ICM_ACCEL_CAL_RESULT_NONE;
  /*
   * A pending level candidate was computed with the previous accelerometer
   * solution. Invalidate it synchronously with the live calibration change;
   * otherwise a checked save arriving before the next pipeline transaction
   * could attach the stale quaternion to the newly persisted calibration
   * provenance.
   */
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  mount_alignment_invalidate_level_candidate();
#endif
  if (active_mount_alignment_provenance
          .loaded_from_persistence &&
      (active_mount_alignment_provenance.source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
       active_mount_alignment_provenance.source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL)) {
    /*
     * A level-derived mount record is tied to the exact accelerometer
     * calibration used to derive it. The newly solved live calibration is
     * not that persisted dependency until checked save succeeds.
     */
    mount_alignment_dependency_invalid = true;
    mount_alignment_update_ct(false);
  }
}

static bool accel_calibration_solve_current(void)
{
  imu_accel_calibration_t calibration_candidate =
      accel_calibration;
  imu_calibration_admission_t admission_candidate =
      calibration_admission;

  if (!accel_calibration_qualify_solve(
          &calibration_candidate,
          &admission_candidate)) {
    accel_cal_save_error = true;
    accel_cal_result =
        ICM_ACCEL_CAL_RESULT_SOLVE_REJECTED;
    return false;
  }

  /*
   * Solve and provenance completion are one transaction. A failed
   * qualification attempt must never leave a numerically valid but
   * unqualified calibration active in the estimator.
   */
  accel_calibration_activate_solved_candidate(
      &calibration_candidate, &admission_candidate);
  return true;
}

static int16_t mount_alignment_radians_to_cdeg(float radians)
{
  const double cdeg_per_radian =
      18000.0 / 3.14159265358979323846;
  int32_t cdeg =
      scaled_value_to_i32((double)radians, cdeg_per_radian);

  if (cdeg > 18000) {
    cdeg = 18000;
  } else if (cdeg < -18000) {
    cdeg = -18000;
  }
  return (int16_t)cdeg;
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static uint16_t precision_level_radians_to_unsigned(
    float radians, double units_per_radian)
{
  int32_t value = scaled_value_to_i32(
      (double)fabsf(radians), units_per_radian);

  if (value < 0) {
    value = 0;
  } else if (value > (int32_t)UINT16_MAX) {
    value = (int32_t)UINT16_MAX;
  }
  return (uint16_t)value;
}

static void precision_level_update_ct(
    const imu_precision_level_service_t *service)
{
  const double cdeg_per_radian =
      18000.0 / 3.14159265358979323846;
  const double mdeg_per_radian =
      180000.0 / 3.14159265358979323846;

  if (service == NULL) {
    return;
  }
  ct_store8(ICM_CT_PRECISION_LEVEL_SCHEMA,
            IMU_PRECISION_LEVEL_SCHEMA_VERSION);
  ct_store8(ICM_CT_PRECISION_LEVEL_STATE,
            (uint8_t)service->state);
  ct_store8(ICM_CT_PRECISION_LEVEL_EXPECTED_POSE,
            service->expected_pose);
  ct_store8(ICM_CT_PRECISION_LEVEL_CAPTURED_MASK,
            service->captured_mask);
  ct_store32(ICM_CT_PRECISION_LEVEL_SESSION,
             service->session_id);
  ct_store32(ICM_CT_PRECISION_LEVEL_CAL_GENERATION,
             service->calibration_generation);
  ct_store32(ICM_CT_PRECISION_LEVEL_RESET_GENERATION,
             service->reset_generation);
  ct_store32(ICM_CT_PRECISION_LEVEL_ESTIMATOR_GENERATION,
             service->estimator_generation);
  for (uint8_t pose = 0u;
       pose < IMU_PRECISION_LEVEL_POSE_COUNT; ++pose) {
    ct_store16(
        (uint16_t)(ICM_CT_PRECISION_LEVEL_YAW_0_CDEG +
                   (uint16_t)pose * sizeof(uint16_t)),
        precision_level_radians_to_unsigned(
            service->relative_yaw_rad[pose],
            cdeg_per_radian));
  }
  ct_store16(
      ICM_CT_PRECISION_LEVEL_TABLE_ROLL_CDEG,
      (uint16_t)mount_alignment_radians_to_cdeg(
          service->solution.table_roll_rad));
  ct_store16(
      ICM_CT_PRECISION_LEVEL_TABLE_PITCH_CDEG,
      (uint16_t)mount_alignment_radians_to_cdeg(
          service->solution.table_pitch_rad));
  ct_store16(ICM_CT_PRECISION_LEVEL_CLOSURE_MDEG,
             precision_level_radians_to_unsigned(
                 service->solution.closure_error_rad,
                 mdeg_per_radian));
  ct_store16(ICM_CT_PRECISION_LEVEL_PAIR_AXIS_MDEG,
             precision_level_radians_to_unsigned(
                 service->solution.pair_axis_error_rad,
                 mdeg_per_radian));
  ct_store16(ICM_CT_PRECISION_LEVEL_PAIR_SLOPE_MDEG,
             precision_level_radians_to_unsigned(
                 service->solution.pair_slope_error_rad,
                 mdeg_per_radian));
  ct_store16(ICM_CT_PRECISION_LEVEL_MAX_YAW_ERROR_CDEG,
             precision_level_radians_to_unsigned(
                 service->max_yaw_error_rad,
                 cdeg_per_radian));
  ct_store16(ICM_CT_PRECISION_LEVEL_CANDIDATE_TILT_CDEG,
             precision_level_radians_to_unsigned(
                 service->solution.candidate_tilt_rad,
                 cdeg_per_radian));
  ct_store32(ICM_CT_PRECISION_LEVEL_ACCEPTED_SAMPLES,
             service->accepted_sample_count);
  ct_store32(ICM_CT_PRECISION_LEVEL_REJECTED_SAMPLES,
             service->rejected_sample_count);
  ct_store32(ICM_CT_PRECISION_LEVEL_RESTART_COUNT,
             service->restart_count);
  ct_store32(ICM_CT_PRECISION_LEVEL_REJECTION_FLAGS,
             service->rejection_flags);
  ct_store32(ICM_CT_PRECISION_LEVEL_SOLVER_FLAGS,
             service->solver_flags);
}

static float mount_alignment_cdeg_to_radians(int16_t cdeg)
{
  return (float)cdeg *
         (3.14159265358979323846f / 18000.0f);
}

static void mount_alignment_clear_saved_params(void)
{
  saved_params.mount_alignment_valid = false;
  saved_params.mount_alignment_source =
      ICM_MOUNT_ALIGNMENT_SOURCE_NONE;
  saved_params.mount_alignment_saved_version = 0u;
  saved_params.mount_board_transform_id =
      ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
  saved_params.mount_q_robot_from_board_q30[0] =
      INT32_C(1073741824);
  saved_params.mount_q_robot_from_board_q30[1] = 0;
  saved_params.mount_q_robot_from_board_q30[2] = 0;
  saved_params.mount_q_robot_from_board_q30[3] = 0;
  saved_params.mount_accel_cal_saved_version = 0u;
  saved_params.mount_accel_cal_pose_mask = 0u;
  memset(saved_params.mount_accel_bias_q20,
         0,
         sizeof(saved_params.mount_accel_bias_q20));
  memset(saved_params.mount_accel_scale_q20,
         0,
         sizeof(saved_params.mount_accel_scale_q20));
}
#endif

static void mount_alignment_refresh_dependency_status(void)
{
  mount_alignment_dependency_invalid =
      imu_mount_alignment_dependency_gate_required(
          &active_mount_alignment_provenance,
          &saved_params,
          persistence_storage_status
              .mount_alignment_dependency_mismatch);
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static void mount_alignment_invalidate_level_candidate(void)
{
  imu_mount_alignment_t candidate;
  imu_mount_alignment_source_t source =
      IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;

  if (imu_precision_level_service_has_candidate(
          &precision_level_service)) {
    (void)imu_precision_level_service_cancel(
        &precision_level_service);
    mount_alignment_result =
        ICM_MOUNT_RESULT_DEPENDENCY_INVALID;
    mount_alignment_update_ct(false);
    return;
  }
  if (imu_mount_alignment_capture_get_candidate(
          &mount_alignment_capture,
          &candidate,
          &source) != IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK ||
      source != IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL) {
    return;
  }

  if (imu_mount_alignment_capture_clear_candidate(
          &mount_alignment_capture) ==
      IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_DEPENDENCY_INVALID;
  } else {
    /*
     * Mutual exclusion makes BUSY unreachable here. Keep an unexpected
     * lifecycle inconsistency visible instead of retaining a stale candidate.
     */
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
  }
  mount_alignment_update_ct(false);
}
#endif

static void mount_alignment_write_staging_rpy(
    const imu_mount_alignment_t *alignment)
{
  float roll_rad;
  float pitch_rad;
  float yaw_rad;

  if (alignment == NULL ||
      imu_mount_alignment_to_rpy(
          alignment,
          &roll_rad,
          &pitch_rad,
          &yaw_rad) != IMU_MOUNT_ALIGNMENT_OK) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
    return;
  }
  ct_store16(
      ICM_CT_MOUNT_ROLL_STAGING_CDEG,
      (uint16_t)mount_alignment_radians_to_cdeg(roll_rad));
  ct_store16(
      ICM_CT_MOUNT_PITCH_STAGING_CDEG,
      (uint16_t)mount_alignment_radians_to_cdeg(pitch_rad));
  ct_store16(
      ICM_CT_MOUNT_YAW_STAGING_CDEG,
      (uint16_t)mount_alignment_radians_to_cdeg(yaw_rad));
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static void ICM_COLD_SIZE_OPT
mount_alignment_update_ct(bool update_staging_rpy)
{
  const imu_mount_alignment_capture_state_t capture_state =
      imu_mount_alignment_capture_get_state(
          &mount_alignment_capture);
  imu_mount_alignment_t candidate;
  imu_mount_alignment_source_t candidate_source =
      IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY;
  bool candidate_ready;
  uint8_t public_state;
  uint8_t public_source;
  uint8_t status = 0u;

  if (imu_precision_level_service_get_candidate(
          &precision_level_service, &candidate)) {
    candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL;
    candidate_ready = true;
  } else {
    candidate_ready =
        imu_mount_alignment_capture_get_candidate(
            &mount_alignment_capture,
            &candidate,
            &candidate_source) ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK;
  }

  if (precision_level_session_active(
          &precision_level_service) ||
      capture_state ==
          IMU_MOUNT_ALIGNMENT_CAPTURE_WAIT_STATIONARY ||
      capture_state ==
          IMU_MOUNT_ALIGNMENT_CAPTURE_AVERAGING) {
    public_state = ICM_MOUNT_STATE_COLLECTING;
  } else if (candidate_ready) {
    public_state = ICM_MOUNT_STATE_CANDIDATE;
  } else if (precision_level_service.state ==
                 IMU_PRECISION_LEVEL_STATE_REJECTED ||
             capture_state ==
                 IMU_MOUNT_ALIGNMENT_CAPTURE_REJECTED) {
    public_state = ICM_MOUNT_STATE_REJECTED;
  } else if (mount_alignment_load_invalid ||
             mount_alignment_dependency_invalid) {
    public_state = ICM_MOUNT_STATE_REJECTED;
  } else {
    public_state =
        active_mount_alignment_from_persistence ?
            ICM_MOUNT_STATE_ACTIVE :
            ICM_MOUNT_STATE_IDENTITY;
  }

  if (candidate_ready) {
    public_source = (uint8_t)candidate_source;
    if (update_staging_rpy) {
      mount_alignment_write_staging_rpy(&candidate);
    }
  } else {
    public_source =
        active_mount_alignment_from_persistence ?
            active_mount_alignment_provenance.source :
            ICM_MOUNT_SOURCE_IDENTITY;
  }

  if (imu_mount_alignment_runtime_output_authorized(
          active_mount_rotation.valid,
          mount_alignment_load_invalid ||
              manual_trim_load_invalid,
          mount_alignment_dependency_invalid)) {
    status |= ICM_MOUNT_STATUS_ACTIVE_VALID;
  }
  if (public_state == ICM_MOUNT_STATE_COLLECTING) {
    status |= ICM_MOUNT_STATUS_COLLECTING;
  }
  if (mount_alignment_result ==
      ICM_MOUNT_RESULT_MOTION_REJECTED) {
    status |= ICM_MOUNT_STATUS_MOTION_REJECT;
  }
  if (mount_alignment_result ==
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID ||
      mount_alignment_result ==
          ICM_MOUNT_RESULT_INVALID_CANDIDATE ||
      (mount_alignment_result >=
           ICM_MOUNT_RESULT_IMU_OFFLINE &&
       mount_alignment_result <=
           ICM_MOUNT_RESULT_EXCESS_ANGLE) ||
      (mount_alignment_result >=
           ICM_MOUNT_RESULT_WRONG_POSE &&
       mount_alignment_result <=
           ICM_MOUNT_RESULT_SOLUTION_REJECTED)) {
    status |= ICM_MOUNT_STATUS_PREREQ_INVALID;
  }
  if (mount_alignment_dependency_invalid) {
    status |= ICM_MOUNT_STATUS_DEPENDENCY_INVALID;
  }
  if (mount_alignment_reboot_required) {
    status |= ICM_MOUNT_STATUS_REBOOT_REQUIRED;
  }
  if (mount_alignment_save_error) {
    status |= ICM_MOUNT_STATUS_SAVE_ERROR;
  }
  if (imu_mount_alignment_eeprom_saved_visible(
          candidate_ready,
          mount_alignment_eeprom_saved,
          saved_params.mount_alignment_valid,
          active_mount_alignment_from_persistence)) {
    status |= ICM_MOUNT_STATUS_EEPROM_SAVED;
  }

  ct_store8(ICM_CT_MOUNT_ALIGNMENT_STATE, public_state);
  ct_store8(ICM_CT_MOUNT_ALIGNMENT_SOURCE, public_source);
  ct_store8(
      ICM_CT_MOUNT_ALIGNMENT_RESULT, mount_alignment_result);
  ct_store8(ICM_CT_MOUNT_ALIGNMENT_STATUS, status);
  ct_store8(
      ICM_CT_MOUNT_ALIGNMENT_COMMAND, ICM_MOUNT_CMD_NONE);
  /*
   * The mount state and the precision-level state form one public
   * transaction. In particular, BEGIN_PRECISION_LEVEL changes the mount state
   * to COLLECTING and the precision state to WAIT_POSE synchronously. Publish
   * both here so a controller can never observe COLLECTING with stale IDLE
   * precision telemetry and deadlock waiting for a hidden capture command.
   */
  precision_level_update_ct(&precision_level_service);
}
#else
static void ICM_COLD_SIZE_OPT
mount_alignment_update_ct(bool update_staging_rpy)
{
  uint8_t status = 0u;
  uint8_t public_state;
  uint8_t public_source;

  (void)update_staging_rpy;
  if (mount_alignment_load_invalid ||
      mount_alignment_dependency_invalid) {
    public_state = ICM_MOUNT_STATE_REJECTED;
  } else {
    public_state =
        active_mount_alignment_from_persistence ?
            ICM_MOUNT_STATE_ACTIVE :
            ICM_MOUNT_STATE_IDENTITY;
  }
  public_source =
      active_mount_alignment_from_persistence ?
          active_mount_alignment_provenance.source :
          ICM_MOUNT_SOURCE_IDENTITY;

  if (imu_mount_alignment_runtime_output_authorized(
          active_mount_rotation.valid,
          mount_alignment_load_invalid ||
              manual_trim_load_invalid,
          mount_alignment_dependency_invalid)) {
    status |= ICM_MOUNT_STATUS_ACTIVE_VALID;
  }
  if (mount_alignment_result ==
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID ||
      mount_alignment_result ==
          ICM_MOUNT_RESULT_INVALID_CANDIDATE ||
      (mount_alignment_result >=
           ICM_MOUNT_RESULT_IMU_OFFLINE &&
       mount_alignment_result <=
           ICM_MOUNT_RESULT_EXCESS_ANGLE)) {
    status |= ICM_MOUNT_STATUS_PREREQ_INVALID;
  }
  if (mount_alignment_dependency_invalid) {
    status |= ICM_MOUNT_STATUS_DEPENDENCY_INVALID;
  }
  if (mount_alignment_reboot_required) {
    status |= ICM_MOUNT_STATUS_REBOOT_REQUIRED;
  }
  if (mount_alignment_save_error) {
    status |= ICM_MOUNT_STATUS_SAVE_ERROR;
  }
  if (imu_mount_alignment_eeprom_saved_visible(
          false,
          false,
          saved_params.mount_alignment_valid,
          active_mount_alignment_from_persistence)) {
    status |= ICM_MOUNT_STATUS_EEPROM_SAVED;
  }

  ct_store8(ICM_CT_MOUNT_ALIGNMENT_STATE, public_state);
  ct_store8(ICM_CT_MOUNT_ALIGNMENT_SOURCE, public_source);
  ct_store8(
      ICM_CT_MOUNT_ALIGNMENT_RESULT, mount_alignment_result);
  ct_store8(ICM_CT_MOUNT_ALIGNMENT_STATUS, status);
  ct_store8(
      ICM_CT_MOUNT_ALIGNMENT_COMMAND, ICM_MOUNT_CMD_NONE);
}
#endif

static void mount_alignment_control_init(void)
{
  mount_alignment_eeprom_saved =
      saved_params.mount_alignment_valid;
  mount_alignment_reboot_required = false;
  mount_alignment_save_error = false;
  mount_alignment_result = ICM_MOUNT_RESULT_NONE;
  mount_alignment_refresh_dependency_status();

  if (active_mount_alignment_load_fault ||
      mount_alignment_load_invalid) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
  } else if (mount_alignment_dependency_invalid) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_DEPENDENCY_INVALID;
  }
  mount_alignment_write_staging_rpy(
      &base_mount_alignment);
  mount_alignment_update_ct(false);
}

static uint8_t manual_trim_persist_result_to_public(
    icm_persist_calibration_save_result_t result)
{
  switch (result) {
  case ICM_PERSIST_CAL_SAVE_OK:
    return ICM_MANUAL_TRIM_RESULT_OK;
  case ICM_PERSIST_CAL_SAVE_NOT_READY:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_NOT_READY;
  case ICM_PERSIST_CAL_SAVE_INVALID_RECORD:
    return ICM_MANUAL_TRIM_RESULT_INVALID_CANDIDATE;
  case ICM_PERSIST_CAL_SAVE_WRITE_FAILED:
  case ICM_PERSIST_CAL_SAVE_WRITE_FAILED_QUARANTINED:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_WRITE_FAILED;
  case ICM_PERSIST_CAL_SAVE_READBACK_FAILED:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_READBACK_FAILED;
  case ICM_PERSIST_CAL_SAVE_READBACK_LENGTH_MISMATCH:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_LENGTH_MISMATCH;
  case ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_SEMANTIC_INVALID;
  case ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_DATA_MISMATCH;
  case ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED:
    return ICM_MANUAL_TRIM_RESULT_PERSIST_INVALIDATION_FAILED;
  default:
    return ICM_MANUAL_TRIM_RESULT_INVALID_CANDIDATE;
  }
}

static uint32_t manual_trim_hash_u32(
    uint32_t hash, uint32_t value)
{
  for (uint8_t shift = 0u; shift < 32u; shift += 8u) {
    hash ^= (uint8_t)(value >> shift);
    hash *= UINT32_C(16777619);
  }
  return hash;
}

static uint32_t manual_trim_base_dependency_hash(void)
{
  uint32_t hash = UINT32_C(2166136261);

  hash = manual_trim_hash_u32(
      hash, ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID);
  hash = manual_trim_hash_u32(
      hash,
      active_mount_alignment_from_persistence ?
          active_mount_alignment_provenance.source :
          ICM_MOUNT_ALIGNMENT_SOURCE_NONE);
  hash = manual_trim_hash_u32(
      hash,
      active_mount_alignment_from_persistence ?
          saved_params.mount_alignment_saved_version : 0u);
  for (uint8_t axis = 0u; axis < 4u; ++axis) {
    const int32_t value =
        active_mount_alignment_from_persistence ?
            saved_params.mount_q_robot_from_board_q30[axis] :
            (axis == 0u ? INT32_C(1073741824) : 0);
    hash = manual_trim_hash_u32(hash, (uint32_t)value);
  }
  return hash;
}

static void manual_trim_clear_saved_params(void)
{
  saved_params.manual_trim_valid = false;
  saved_params.manual_trim_saved_version = 0u;
  saved_params.manual_trim_board_transform_id =
      ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
  saved_params.manual_trim_q_robot_from_base_q30[0] =
      INT32_C(1073741824);
  saved_params.manual_trim_q_robot_from_base_q30[1] = 0;
  saved_params.manual_trim_q_robot_from_base_q30[2] = 0;
  saved_params.manual_trim_q_robot_from_base_q30[3] = 0;
  saved_params.manual_trim_base_source =
      ICM_MOUNT_ALIGNMENT_SOURCE_NONE;
  saved_params.manual_trim_base_saved_version = 0u;
  saved_params.manual_trim_base_q_robot_from_board_q30[0] =
      INT32_C(1073741824);
  saved_params.manual_trim_base_q_robot_from_board_q30[1] = 0;
  saved_params.manual_trim_base_q_robot_from_board_q30[2] = 0;
  saved_params.manual_trim_base_q_robot_from_board_q30[3] = 0;
}

static void manual_trim_store_rpy(
    uint16_t roll_address,
    uint16_t pitch_address,
    const imu_mount_alignment_t *trim)
{
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;

  if (trim != NULL &&
      imu_mount_alignment_to_rpy(
          trim, &roll, &pitch, &yaw) ==
          IMU_MOUNT_ALIGNMENT_OK) {
    ct_store16(
        roll_address,
        (uint16_t)mount_alignment_radians_to_cdeg(roll));
    ct_store16(
        pitch_address,
        (uint16_t)mount_alignment_radians_to_cdeg(pitch));
  } else {
    ct_store16(roll_address, 0u);
    ct_store16(pitch_address, 0u);
  }
}

static void manual_trim_update_ct(void)
{
  imu_mount_alignment_q30_t encoded = {
    .w = INT32_C(1073741824),
    .x = 0,
    .y = 0,
    .z = 0,
  };
  uint8_t state;
  uint8_t status = 0u;

  if (manual_trim_load_invalid) {
    state = ICM_MANUAL_TRIM_STATE_REJECTED;
    status |= ICM_MANUAL_TRIM_STATUS_LOAD_REJECTED;
  } else if (manual_trim_reboot_required) {
    state = ICM_MANUAL_TRIM_STATE_REBOOT_PENDING;
  } else if (manual_trim_candidate_valid) {
    state = ICM_MANUAL_TRIM_STATE_CANDIDATE;
  } else if (manual_trim_from_persistence) {
    state = ICM_MANUAL_TRIM_STATE_ACTIVE;
  } else {
    state = ICM_MANUAL_TRIM_STATE_INACTIVE;
  }

  if (manual_trim_from_persistence &&
      !manual_trim_load_invalid) {
    status |= ICM_MANUAL_TRIM_STATUS_ACTIVE_VALID;
  }
  if (manual_trim_candidate_valid) {
    status |= ICM_MANUAL_TRIM_STATUS_CANDIDATE_VALID;
  }
  if (manual_trim_eeprom_saved) {
    status |= ICM_MANUAL_TRIM_STATUS_EEPROM_SAVED;
  }
  if (manual_trim_reboot_required) {
    status |= ICM_MANUAL_TRIM_STATUS_REBOOT_REQUIRED;
  }
  if (persistence_storage_status
          .manual_trim_dependency_mismatch) {
    status |= ICM_MANUAL_TRIM_STATUS_DEPENDENCY_INVALID;
  }
  if (manual_trim_save_error) {
    status |= ICM_MANUAL_TRIM_STATUS_SAVE_ERROR;
  }

  (void)imu_mount_alignment_encode_q30(
      &active_manual_trim, &encoded);
  ct_store8(
      ICM_CT_MANUAL_TRIM_SCHEMA,
      ICM_MANUAL_TRIM_SCHEMA_VERSION);
  ct_store8(ICM_CT_MANUAL_TRIM_STATE, state);
  ct_store8(ICM_CT_MANUAL_TRIM_RESULT, manual_trim_result);
  ct_store8(ICM_CT_MANUAL_TRIM_STATUS, status);
  ct_store8(
      ICM_CT_MANUAL_TRIM_COMMAND,
      ICM_MANUAL_TRIM_CMD_NONE);
  manual_trim_store_rpy(
      ICM_CT_MANUAL_TRIM_ACTIVE_ROLL_CDEG,
      ICM_CT_MANUAL_TRIM_ACTIVE_PITCH_CDEG,
      manual_trim_from_persistence ?
          &active_manual_trim : NULL);
  manual_trim_store_rpy(
      ICM_CT_MANUAL_TRIM_CANDIDATE_ROLL_CDEG,
      ICM_CT_MANUAL_TRIM_CANDIDATE_PITCH_CDEG,
      manual_trim_candidate_valid ?
          &manual_trim_candidate : NULL);
  ct_store16(
      ICM_CT_MANUAL_TRIM_SAVED_VERSION,
      manual_trim_eeprom_saved ?
          saved_params.manual_trim_saved_version : 0u);
  ct_store32(
      ICM_CT_MANUAL_TRIM_ACTIVE_Q30_W,
      (uint32_t)encoded.w);
  ct_store32(
      ICM_CT_MANUAL_TRIM_ACTIVE_Q30_X,
      (uint32_t)encoded.x);
  ct_store32(
      ICM_CT_MANUAL_TRIM_ACTIVE_Q30_Y,
      (uint32_t)encoded.y);
  ct_store32(
      ICM_CT_MANUAL_TRIM_ACTIVE_Q30_Z,
      (uint32_t)encoded.z);
  ct_store8(
      ICM_CT_MANUAL_TRIM_BASE_SOURCE,
      active_mount_alignment_from_persistence ?
          active_mount_alignment_provenance.source :
          ICM_MOUNT_ALIGNMENT_SOURCE_NONE);
  ct_store32(
      ICM_CT_MANUAL_TRIM_GENERATION,
      manual_trim_generation);
  ct_store32(
      ICM_CT_MANUAL_TRIM_DEPENDENCY_HASH,
      manual_trim_base_dependency_hash());
}

static void manual_trim_control_init(void)
{
  manual_trim_candidate_valid = false;
  manual_trim_eeprom_saved =
      saved_params.manual_trim_valid;
  manual_trim_reboot_required = false;
  manual_trim_save_error = false;
  manual_trim_result =
      manual_trim_load_invalid ?
          ICM_MANUAL_TRIM_RESULT_DEPENDENCY_INVALID :
          ICM_MANUAL_TRIM_RESULT_NONE;
  ct_store16(ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG, 0u);
  ct_store16(ICM_CT_MANUAL_TRIM_PITCH_STAGING_CDEG, 0u);
  manual_trim_update_ct();
}

static bool manual_trim_build_persist_candidate(
    icm_persist_params_t *candidate)
{
  imu_mount_alignment_q30_t encoded;

  if (candidate == NULL || !manual_trim_candidate_valid ||
      imu_mount_alignment_encode_q30(
          &manual_trim_candidate, &encoded) !=
          IMU_MOUNT_ALIGNMENT_OK) {
    return false;
  }

  *candidate = saved_params;
  candidate->manual_trim_valid = true;
  candidate->manual_trim_saved_version = 1u;
  candidate->manual_trim_board_transform_id =
      ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
  candidate->manual_trim_q_robot_from_base_q30[0] = encoded.w;
  candidate->manual_trim_q_robot_from_base_q30[1] = encoded.x;
  candidate->manual_trim_q_robot_from_base_q30[2] = encoded.y;
  candidate->manual_trim_q_robot_from_base_q30[3] = encoded.z;
  candidate->manual_trim_base_source =
      active_mount_alignment_from_persistence ?
          active_mount_alignment_provenance.source :
          ICM_MOUNT_ALIGNMENT_SOURCE_NONE;
  candidate->manual_trim_base_saved_version =
      active_mount_alignment_from_persistence ?
          saved_params.mount_alignment_saved_version : 0u;
  for (uint8_t axis = 0u; axis < 4u; ++axis) {
    candidate->manual_trim_base_q_robot_from_board_q30[axis] =
        active_mount_alignment_from_persistence ?
            saved_params.mount_q_robot_from_board_q30[axis] :
            (axis == 0u ? INT32_C(1073741824) : 0);
  }
  return true;
}

static void manual_trim_handle_command(uint8_t command)
{
  manual_trim_save_error = false;
  if (command != ICM_MANUAL_TRIM_CMD_NONE &&
      command != ICM_MANUAL_TRIM_CMD_CHECKED_CLEAR &&
      (manual_trim_reboot_required ||
       manual_trim_load_invalid ||
       mount_alignment_reboot_required)) {
    /*
     * Only checked-clear is meaningful while either layer awaits reboot or a
     * saved trim failed validation. Do not accept a candidate whose dependency
     * cannot become the active base described by the current process.
     */
    manual_trim_result =
        ICM_MANUAL_TRIM_RESULT_DEPENDENCY_INVALID;
    manual_trim_update_ct();
    return;
  }
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  if (command != ICM_MANUAL_TRIM_CMD_NONE &&
      (mount_alignment_capture_is_collecting(
           &mount_alignment_capture) ||
       precision_level_session_active(
           &precision_level_service))) {
    manual_trim_result =
        ICM_MANUAL_TRIM_RESULT_DEPENDENCY_INVALID;
    manual_trim_update_ct();
    return;
  }
#endif
  switch (command) {
  case ICM_MANUAL_TRIM_CMD_STAGE: {
    const int16_t roll_cdeg =
        (int16_t)dxl_ct_read16(
            &dxl_ct,
            ICM_CT_MANUAL_TRIM_ROLL_STAGING_CDEG);
    const int16_t pitch_cdeg =
        (int16_t)dxl_ct_read16(
            &dxl_ct,
            ICM_CT_MANUAL_TRIM_PITCH_STAGING_CDEG);
    const imu_mount_alignment_result_t result =
        imu_mount_alignment_trim_from_roll_pitch(
            (float)roll_cdeg *
                (3.14159265358979323846f / 18000.0f),
            (float)pitch_cdeg *
                (3.14159265358979323846f / 18000.0f),
            &manual_trim_candidate);

    manual_trim_candidate_valid =
        result == IMU_MOUNT_ALIGNMENT_OK;
    manual_trim_result =
        manual_trim_candidate_valid ?
            ICM_MANUAL_TRIM_RESULT_OK :
            ICM_MANUAL_TRIM_RESULT_INVALID_CANDIDATE;
    break;
  }
  case ICM_MANUAL_TRIM_CMD_CHECKED_SAVE: {
    icm_persist_params_t persist_candidate;
    icm_persist_calibration_save_result_t result;

    if (mount_alignment_reboot_required) {
      manual_trim_result =
          ICM_MANUAL_TRIM_RESULT_BASE_REBOOT_PENDING;
      break;
    }
    if (mount_alignment_load_invalid ||
        mount_alignment_dependency_invalid ||
        manual_trim_load_invalid ||
        !manual_trim_build_persist_candidate(
            &persist_candidate)) {
      manual_trim_result =
          ICM_MANUAL_TRIM_RESULT_DEPENDENCY_INVALID;
      break;
    }
    result = icm_persist_save_manual_trim_checked(
        &persist_candidate);
    persistence_status_refresh();
    manual_trim_result =
        manual_trim_persist_result_to_public(result);
    if (result == ICM_PERSIST_CAL_SAVE_OK) {
      saved_params = persist_candidate;
      manual_trim_eeprom_saved = true;
      manual_trim_reboot_required = true;
      manual_trim_save_error = false;
    } else {
      manual_trim_save_error = true;
      if (imu_calibration_persist_result_quarantines_key(
              result)) {
        manual_trim_clear_saved_params();
        manual_trim_eeprom_saved = false;
      }
      if (imu_calibration_persist_result_is_storage_failure(
              result)) {
        persistence_latch_public_fault();
      }
    }
    break;
  }
  case ICM_MANUAL_TRIM_CMD_CHECKED_CLEAR: {
    const icm_persist_calibration_save_result_t result =
        icm_persist_clear_manual_trim_checked();

    persistence_status_refresh();
    manual_trim_result =
        manual_trim_persist_result_to_public(result);
    if (result == ICM_PERSIST_CAL_SAVE_OK) {
      manual_trim_clear_saved_params();
      manual_trim_candidate_valid = false;
      manual_trim_eeprom_saved = false;
      manual_trim_save_error = false;
      manual_trim_reboot_required =
          manual_trim_from_persistence ||
          manual_trim_load_invalid;
    } else {
      manual_trim_save_error = true;
      if (imu_calibration_persist_result_is_storage_failure(
              result)) {
        persistence_latch_public_fault();
      }
    }
    break;
  }
  case ICM_MANUAL_TRIM_CMD_NONE:
    break;
  default:
    manual_trim_result =
        ICM_MANUAL_TRIM_RESULT_INVALID_CANDIDATE;
    break;
  }
  manual_trim_update_ct();
}

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
static bool mount_alignment_build_persist_candidate(
    const imu_mount_alignment_t *alignment,
    imu_mount_alignment_source_t source,
    icm_persist_params_t *candidate)
{
  imu_mount_alignment_q30_t encoded;

  if (alignment == NULL || candidate == NULL ||
      imu_mount_alignment_encode_q30(
          alignment, &encoded) !=
          IMU_MOUNT_ALIGNMENT_OK) {
    return false;
  }

  *candidate = saved_params;
  candidate->mount_alignment_valid = true;
  candidate->mount_alignment_source = (uint8_t)source;
  candidate->mount_alignment_saved_version = 2u;
  candidate->mount_board_transform_id =
      ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
  candidate->mount_q_robot_from_board_q30[0] = encoded.w;
  candidate->mount_q_robot_from_board_q30[1] = encoded.x;
  candidate->mount_q_robot_from_board_q30[2] = encoded.y;
  candidate->mount_q_robot_from_board_q30[3] = encoded.z;
  candidate->mount_accel_cal_saved_version = 0u;
  candidate->mount_accel_cal_pose_mask = 0u;
  memset(candidate->mount_accel_bias_q20,
         0,
         sizeof(candidate->mount_accel_bias_q20));
  memset(candidate->mount_accel_scale_q20,
         0,
         sizeof(candidate->mount_accel_scale_q20));

  if (source == IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
      source ==
          IMU_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL) {
    candidate->mount_accel_cal_saved_version =
        candidate->accel_cal_saved_version;
    candidate->mount_accel_cal_pose_mask =
        candidate->accel_cal_pose_mask;
    memcpy(candidate->mount_accel_bias_q20,
           candidate->accel_bias_q20,
           sizeof(candidate->mount_accel_bias_q20));
    memcpy(candidate->mount_accel_scale_q20,
           candidate->accel_scale_q20,
           sizeof(candidate->mount_accel_scale_q20));
  }
  return true;
}

static void mount_alignment_note_storage_failure(void)
{
  mount_alignment_save_error = true;
  persistence_latch_public_fault();
}

static void mount_alignment_save_candidate(void)
{
  imu_mount_alignment_t candidate_alignment;
  imu_mount_alignment_source_t candidate_source;
  icm_persist_params_t persist_candidate;
  icm_persist_calibration_save_result_t persist_result;

  if (imu_precision_level_service_get_candidate(
          &precision_level_service, &candidate_alignment)) {
    candidate_source =
        IMU_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL;
  } else {
    if (imu_mount_alignment_capture_get_candidate(
            &mount_alignment_capture,
            &candidate_alignment,
            &candidate_source) !=
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_INVALID_CANDIDATE;
      return;
    }
  }

  if (candidate_source ==
      IMU_MOUNT_ALIGNMENT_SOURCE_IDENTITY) {
    icm_persist_calibration_save_result_t clear_result;

    mount_alignment_eeprom_saved = false;
    clear_result =
        icm_persist_clear_mount_alignment_checked();
    mount_alignment_result =
        imu_calibration_persist_mount_result_to_public(
            clear_result);
    if (clear_result != ICM_PERSIST_CAL_SAVE_OK) {
      mount_alignment_save_error = true;
      if (imu_calibration_persist_result_is_storage_failure(
              clear_result)) {
        mount_alignment_note_storage_failure();
      }
      return;
    }
    mount_alignment_clear_saved_params();
    mount_alignment_eeprom_saved = false;
    mount_alignment_save_error = false;
    mount_alignment_refresh_dependency_status();
    mount_alignment_reboot_required =
        active_mount_alignment_from_persistence ||
        mount_alignment_load_invalid ||
        mount_alignment_dependency_invalid;
    mount_alignment_result = ICM_MOUNT_RESULT_OK;
    return;
  }

  if ((candidate_source ==
           IMU_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
       candidate_source ==
           IMU_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL) &&
      (!production_gyro_calibration_from_persistence ||
       !production_accel_calibration_from_persistence ||
       !saved_params.accel_cal_valid)) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    return;
  }

  if (!mount_alignment_build_persist_candidate(
          &candidate_alignment,
          candidate_source,
          &persist_candidate)) {
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
    return;
  }
  mount_alignment_eeprom_saved = false;
  persist_result =
      icm_persist_save_mount_alignment_checked(
          &persist_candidate);
  mount_alignment_result =
      imu_calibration_persist_mount_result_to_public(
          persist_result);
  if (persist_result == ICM_PERSIST_CAL_SAVE_OK) {
    saved_params = persist_candidate;
    mount_alignment_eeprom_saved = true;
    mount_alignment_save_error = false;
    /*
     * Every non-identity checked save requires reboot verification, including
     * an unchanged-value short circuit. Persistence does not expose whether a
     * physical flash commit occurred, and the authoritative transform is
     * deliberately boot-latched rather than hot-activated.
     */
    mount_alignment_reboot_required = true;
    mount_alignment_refresh_dependency_status();
    return;
  }

  if (imu_calibration_persist_result_quarantines_key(
          persist_result)) {
    mount_alignment_clear_saved_params();
    mount_alignment_eeprom_saved = false;
    mount_alignment_reboot_required =
        active_mount_alignment_from_persistence ||
        mount_alignment_load_invalid ||
        mount_alignment_dependency_invalid;
  }
  if (imu_calibration_persist_result_is_storage_failure(
          persist_result)) {
    mount_alignment_note_storage_failure();
  } else {
    mount_alignment_save_error = true;
  }
}

static void mount_alignment_clear_saved(void)
{
  imu_mount_alignment_capture_result_t stage_result;
  icm_persist_calibration_save_result_t persist_result =
      icm_persist_clear_mount_alignment_checked();

  mount_alignment_result =
      imu_calibration_persist_mount_result_to_public(
          persist_result);
  if (persist_result != ICM_PERSIST_CAL_SAVE_OK) {
    mount_alignment_save_error = true;
    if (imu_calibration_persist_result_is_storage_failure(
            persist_result)) {
      mount_alignment_note_storage_failure();
    }
    return;
  }
  mount_alignment_clear_saved_params();
  mount_alignment_eeprom_saved = false;
  mount_alignment_save_error = false;
  mount_alignment_refresh_dependency_status();
  mount_alignment_reboot_required =
      active_mount_alignment_from_persistence ||
      mount_alignment_load_invalid ||
      mount_alignment_dependency_invalid;
  stage_result =
      imu_mount_alignment_capture_stage_identity(
          &mount_alignment_capture);
  mount_alignment_result =
      mount_alignment_capture_result_to_public(
          stage_result, true);
}

static void mount_alignment_handle_command(uint8_t command)
{
  imu_mount_alignment_capture_result_t capture_result =
      IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_NONE;

  mount_alignment_save_error = false;
  if (command != ICM_MOUNT_CMD_NONE &&
      (manual_trim_from_persistence ||
       saved_params.manual_trim_valid ||
       manual_trim_candidate_valid ||
       manual_trim_reboot_required ||
       manual_trim_load_invalid)) {
    /*
     * A trim record is cryptographically bound to the exact base mount
     * quaternion. Require checked-clear plus reboot before changing that
     * base; never create a record that is guaranteed to be rejected at the
     * next boot.
     */
    mount_alignment_result =
        ICM_MOUNT_RESULT_DEPENDENCY_INVALID;
    mount_alignment_update_ct(false);
    return;
  }
  if (command != ICM_MOUNT_CMD_NONE &&
      mount_alignment_capture_is_collecting(
          &mount_alignment_capture)) {
    /*
     * Validate again at the durable-mutation boundary. Normal DXL validation
     * rejects this state, but a future dispatch path must not let CHECKED_CLEAR
     * erase EEPROM and only then discover that identity staging is BUSY.
     */
    mount_alignment_result =
        ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    mount_alignment_update_ct(false);
    return;
  }
  if (precision_level_session_active(
          &precision_level_service) &&
      command != ICM_MOUNT_CMD_CAPTURE_NEXT_POSE &&
      command != ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL) {
    mount_alignment_result =
        precision_level_result_to_public(
            imu_precision_level_service_abort_generation_change(
                &precision_level_service));
    mount_alignment_update_ct(false);
    return;
  }
  switch (command) {
  case ICM_MOUNT_CMD_CAPTURE_LEVEL: {
    imu_mount_alignment_stationary_evidence_t
        stationary_evidence;
    const bool sensor_online =
        production_history.have_sample &&
        (imu_sample_job.sample.status & ICM42670P_STATUS_ONLINE) != 0u;
    const bool gyro_calibration_active =
        calibration_admission.gyro.active ||
        (imu_gyro_calibration_get_status(
             &gyro_calibration) &
         IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u;
    const bool accel_calibration_active =
        calibration_admission.accel.active ||
        (imu_accel_calibration_get_status(
             &accel_calibration) &
         IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u;

    if (!sensor_online) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_IMU_OFFLINE;
    } else if (gyro_calibration_active ||
               accel_calibration_active) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    } else if (
        !production_gyro_calibration_from_persistence ||
        !production_accel_calibration_from_persistence ||
        !saved_params.gyro_cal_valid ||
        !saved_params.accel_cal_valid) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    } else if (!active_mount_rotation.valid) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_INVALID_CANDIDATE;
    } else if (
        !imu_mount_alignment_stationary_evidence_snapshot(
            &production_pipeline, &stationary_evidence)) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    } else {
      (void)imu_precision_level_service_cancel(
          &precision_level_service);
      capture_result =
          imu_mount_alignment_capture_start_level(
              &mount_alignment_capture,
              &base_mount_alignment,
              &stationary_evidence);
      mount_alignment_result =
          mount_alignment_capture_result_to_public(
              capture_result, true);
      if (capture_result ==
          IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
        mount_alignment_eeprom_saved = false;
      }
    }
    break;
  }
  case ICM_MOUNT_CMD_STAGE_IDENTITY:
    (void)imu_precision_level_service_cancel(
        &precision_level_service);
    capture_result =
        imu_mount_alignment_capture_stage_identity(
            &mount_alignment_capture);
    mount_alignment_result =
        mount_alignment_capture_result_to_public(
            capture_result, true);
    if (capture_result ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
      mount_alignment_eeprom_saved = false;
    }
    break;
  case ICM_MOUNT_CMD_SAVE_CANDIDATE:
    mount_alignment_save_candidate();
    break;
  case ICM_MOUNT_CMD_CLEAR_SAVED:
    (void)imu_precision_level_service_cancel(
        &precision_level_service);
    mount_alignment_clear_saved();
    break;
  case ICM_MOUNT_CMD_STAGE_MANUAL_RPY: {
    const int16_t roll_cdeg =
        (int16_t)dxl_ct_read16(
            &dxl_ct,
            ICM_CT_MOUNT_ROLL_STAGING_CDEG);
    const int16_t pitch_cdeg =
        (int16_t)dxl_ct_read16(
            &dxl_ct,
            ICM_CT_MOUNT_PITCH_STAGING_CDEG);
    const int16_t yaw_cdeg =
        (int16_t)dxl_ct_read16(
            &dxl_ct,
            ICM_CT_MOUNT_YAW_STAGING_CDEG);

    (void)imu_precision_level_service_cancel(
        &precision_level_service);
    capture_result =
        imu_mount_alignment_capture_stage_manual_rpy(
            &mount_alignment_capture,
            mount_alignment_cdeg_to_radians(roll_cdeg),
            mount_alignment_cdeg_to_radians(pitch_cdeg),
            mount_alignment_cdeg_to_radians(yaw_cdeg));
    mount_alignment_result =
        mount_alignment_capture_result_to_public(
            capture_result, true);
    if (capture_result ==
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
      mount_alignment_eeprom_saved = false;
    }
    break;
  }
  case ICM_MOUNT_CMD_BEGIN_PRECISION_LEVEL: {
    const bool sensor_online =
        production_history.have_sample &&
        (imu_sample_job.sample.status & ICM42670P_STATUS_ONLINE) != 0u;
    const bool calibration_active =
        calibration_admission.gyro.active ||
        calibration_admission.accel.active ||
        (imu_gyro_calibration_get_status(
             &gyro_calibration) &
         IMU_GYRO_CAL_STATUS_CALIBRATING) != 0u ||
        (imu_accel_calibration_get_status(
             &accel_calibration) &
         IMU_ACCEL_CAL_STATUS_COLLECTING) != 0u;
    imu_precision_level_service_result_t result;

    if (!sensor_online) {
      mount_alignment_result = ICM_MOUNT_RESULT_IMU_OFFLINE;
    } else if (calibration_active ||
               !production_gyro_calibration_from_persistence ||
               !production_accel_calibration_from_persistence ||
               !saved_params.gyro_cal_valid ||
               !saved_params.accel_cal_valid) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    } else {
      (void)imu_mount_alignment_capture_clear_candidate(
          &mount_alignment_capture);
      result = imu_precision_level_service_begin(
          &precision_level_service,
          &base_mount_alignment,
          production_pipeline.calibration_generation,
          production_pipeline.reset_generation,
          production_pipeline.estimator_generation);
      mount_alignment_result =
          precision_level_result_to_public(result);
      mount_alignment_eeprom_saved = false;
    }
    break;
  }
  case ICM_MOUNT_CMD_CAPTURE_NEXT_POSE: {
    imu_mount_alignment_stationary_evidence_t evidence;
    imu_precision_level_service_result_t result;

    if (!imu_mount_alignment_stationary_evidence_snapshot(
            &production_pipeline, &evidence)) {
      mount_alignment_result =
          ICM_MOUNT_RESULT_PREREQUISITE_INVALID;
    } else {
      result = imu_precision_level_service_capture_next(
          &precision_level_service, &evidence);
      mount_alignment_result =
          precision_level_result_to_public(result);
    }
    break;
  }
  case ICM_MOUNT_CMD_CANCEL_PRECISION_LEVEL:
    mount_alignment_result =
        precision_level_result_to_public(
            imu_precision_level_service_cancel(
                &precision_level_service));
    break;
  case ICM_MOUNT_CMD_NONE:
    break;
  default:
    /*
     * The write validator rejects out-of-range commands. Keep the command
     * consumer independently fail-visible so an alternate/internal dispatch
     * path can never turn an unknown nonzero command into a silent no-op.
     */
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
    break;
  }

  mount_alignment_update_ct(
      imu_mount_alignment_capture_get_state(
          &mount_alignment_capture) ==
      IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY);
}
#else
static void mount_alignment_handle_command(uint8_t command)
{
  if (command != ICM_MOUNT_CMD_NONE) {
    mount_alignment_result = ICM_MOUNT_RESULT_ROLE_LOCKED;
  }
  mount_alignment_update_ct(false);
}
#endif

static void accel_calibration_build_persist_candidate(
    const imu_accel_calibration_t *calibration,
    icm_persist_params_t *candidate)
{
  float bias_g[3];
  float scale[3];

  if (calibration == NULL || candidate == NULL) {
    return;
  }

  *candidate = saved_params;
  imu_accel_calibration_get_bias(
      calibration, &bias_g[0], &bias_g[1], &bias_g[2]);
  imu_accel_calibration_get_scale(
      calibration, &scale[0], &scale[1], &scale[2]);

  candidate->accel_cal_valid = true;
  candidate->accel_cal_pose_mask =
      imu_accel_calibration_get_captured_pose_mask(calibration);
  candidate->accel_cal_saved_version =
      ICM_ACCEL_CAL_SAVED_VERSION;
  for (uint8_t i = 0u; i < 3u; i++) {
    candidate->accel_bias_q20[i] =
        value_to_q20(bias_g[i]);
    candidate->accel_scale_q20[i] =
        value_to_q20(scale[i]);
  }
}

static void accel_calibration_commit_persist_candidate(
    const icm_persist_params_t *candidate)
{
  if (candidate == NULL) {
    return;
  }

  saved_params.accel_cal_valid =
      candidate->accel_cal_valid;
  saved_params.accel_cal_source = ICM_CAL_SOURCE_ACTIVE_EEPROM;
  saved_params.accel_cal_pose_mask =
      candidate->accel_cal_pose_mask;
  saved_params.accel_cal_saved_version =
      candidate->accel_cal_saved_version;
  memcpy(saved_params.accel_bias_q20,
         candidate->accel_bias_q20,
         sizeof(saved_params.accel_bias_q20));
  memcpy(saved_params.accel_scale_q20,
         candidate->accel_scale_q20,
         sizeof(saved_params.accel_scale_q20));
}

static void accel_calibration_apply_persist_result(
    icm_persist_calibration_save_result_t persist_result,
    const icm_persist_params_t *candidate)
{
  accel_cal_eeprom_saved =
      persist_result == ICM_PERSIST_CAL_SAVE_OK;
  accel_cal_save_error = !accel_cal_eeprom_saved;
  accel_cal_result =
      imu_calibration_persist_accel_result_to_public(
          persist_result);
  if (accel_cal_eeprom_saved) {
    accel_calibration_commit_persist_candidate(candidate);
  } else if (
      imu_calibration_persist_result_quarantines_key(
          persist_result)) {
    /*
     * Verified quarantine removes the key. INVALIDATION_FAILED is uncertain,
     * so the in-RAM persistence claim is also cleared fail-closed.
     */
    saved_params.accel_cal_valid = false;
    saved_params.accel_cal_pose_mask = 0u;
    saved_params.accel_cal_saved_version = 0u;
  }
  if (imu_calibration_persist_result_is_storage_failure(
          persist_result)) {
    persistence_latch_public_fault();
  }
  mount_alignment_refresh_dependency_status();
  mount_alignment_update_ct(false);
}

static bool accel_calibration_save_current(void)
{
  icm_persist_params_t candidate;
  icm_persist_calibration_save_result_t persist_result;

  if (!imu_accel_calibration_valid(&accel_calibration) ||
      !imu_calibration_admission_accel_save_allowed(
          &calibration_admission)) {
    accel_cal_save_error = true;
    accel_cal_eeprom_saved = false;
    accel_cal_result =
        ICM_ACCEL_CAL_RESULT_NO_QUALIFIED_SOLUTION;
    accel_calibration_update_ct(
        &imu_sample_job.sample,
        imu_accel_calibration_get_status(&accel_calibration));
    return false;
  }

  accel_calibration_build_persist_candidate(
      &accel_calibration, &candidate);
  persist_result =
      icm_persist_save_accel_calibration_checked(&candidate);
  accel_calibration_apply_persist_result(
      persist_result, &candidate);
  accel_calibration_update_ct(
      &imu_sample_job.sample,
      imu_accel_calibration_get_status(&accel_calibration));
  return accel_cal_eeprom_saved;
}

static bool accel_calibration_solve_and_save_current(void)
{
  imu_accel_calibration_t calibration_candidate =
      accel_calibration;
  imu_calibration_admission_t admission_candidate =
      calibration_admission;
  icm_persist_params_t persist_candidate;
  icm_persist_calibration_save_result_t persist_result;

  if (!accel_calibration_qualify_solve(
          &calibration_candidate,
          &admission_candidate)) {
    accel_cal_save_error = true;
    accel_cal_result =
        ICM_ACCEL_CAL_RESULT_SOLVE_REJECTED;
    return false;
  }

  accel_calibration_build_persist_candidate(
      &calibration_candidate, &persist_candidate);
  persist_result =
      icm_persist_save_accel_calibration_checked(
          &persist_candidate);
  if (persist_result != ICM_PERSIST_CAL_SAVE_OK) {
    /*
     * Command 5 is all-or-none for authoritative live calibration state.
     * Persistence diagnostics still report the exact failed stage.
     */
    accel_calibration_apply_persist_result(
        persist_result, &persist_candidate);
    return false;
  }

  accel_calibration_activate_solved_candidate(
      &calibration_candidate, &admission_candidate);
  accel_calibration_apply_persist_result(
      persist_result, &persist_candidate);
  return true;
}

static void accel_calibration_clear_live(void)
{
  imu_accel_calibration_clear(&accel_calibration);
  saved_params.accel_cal_valid = false;
  saved_params.accel_cal_pose_mask = 0u;
  saved_params.accel_cal_saved_version = 0u;
  saved_params.accel_bias_q20[0] = 0;
  saved_params.accel_bias_q20[1] = 0;
  saved_params.accel_bias_q20[2] = 0;
  saved_params.accel_scale_q20[0] = ICM_ACCEL_Q20_ONE;
  saved_params.accel_scale_q20[1] = ICM_ACCEL_Q20_ONE;
  saved_params.accel_scale_q20[2] = ICM_ACCEL_Q20_ONE;
  accel_cal_eeprom_saved = false;
  accel_cal_save_error = false;
  accel_cal_result = ICM_ACCEL_CAL_RESULT_NONE;
  imu_calibration_admission_cancel_accel(&calibration_admission);
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  mount_alignment_invalidate_level_candidate();
#endif
  dxl_ct_write8(&dxl_ct, ICM_CT_ACCEL_CAL_TARGET_POSE, ICM_ACCEL_CAL_POSE_NONE);
  if (active_mount_alignment_provenance
          .loaded_from_persistence &&
      (active_mount_alignment_provenance.source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL ||
       active_mount_alignment_provenance.source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL)) {
    mount_alignment_dependency_invalid = true;
  } else {
    mount_alignment_refresh_dependency_status();
  }
  mount_alignment_update_ct(false);
  accel_calibration_update_ct(
      &imu_sample_job.sample,
      imu_accel_calibration_get_status(&accel_calibration));
}

static void accel_calibration_clear_current(void)
{
  icm_persist_calibration_save_result_t persist_result;

  /*
   * A clear command is a persistence transaction.  Preserve the currently
   * authoritative live calibration when the tombstone cannot be committed;
   * otherwise a reboot would silently resurrect a calibration that the
   * running firmware claimed to have cleared.
   */
  persist_result =
      icm_persist_clear_accel_calibration_checked();
  if (persist_result != ICM_PERSIST_CAL_SAVE_OK) {
    accel_cal_save_error = true;
    accel_cal_result =
        imu_calibration_persist_accel_result_to_public(
            persist_result);
    if (imu_calibration_persist_result_is_storage_failure(
            persist_result)) {
      persistence_latch_public_fault();
    }
    accel_calibration_update_ct(
        &imu_sample_job.sample,
        imu_accel_calibration_get_status(&accel_calibration));
    return;
  }

  accel_calibration_clear_live();
}


static void realtime_snapshot_publish(const icm42670p_sample_t *sample, uint8_t hw_error)
{
  if (sample == NULL) {
    return;
  }
  const uint8_t next = cyclo_ct_snapshot_bank_next_write(&realtime_snapshot_bank);
  if (next == UINT8_MAX) {
    realtime_snapshot_bank.publish_hold_skip_count++;
    return;
  }

#if ICM_IMU_PROFILE_DETAIL
  uint32_t start = cyclo_stm32_timebase_cycles_now();
#endif
  icm_realtime_snapshot_t *snapshot = &realtime_snapshots[next];
  const icm_snapshot_calibration_t calibration = {
    .bias_rad_s = gyro_bias_base_rad_s,
    .sample_count = imu_gyro_calibration_get_sample_count(&gyro_calibration),
    .status = gyro_cal_status,
    .result = gyro_cal_result,
  };
  snapshot->sequence = ++realtime_snapshot_sequence;
  snapshot->hw_error = hw_error;
  icm_realtime_pack(snapshot, sample, &production_output, &calibration);
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(ICM_IMU_PROFILE_SNAPSHOT_PACK,
                             cyclo_stm32_timebase_cycles_now() - start);
  start = cyclo_stm32_timebase_cycles_now();
#endif
#if DXL_ENABLE_FAST_SYNC_OPT
  __DMB(); /* Finish writing this bank before making it visible to TIM2. */
#endif
  if (!cyclo_ct_snapshot_bank_publish_try(&realtime_snapshot_bank, next)) {
    return;
  }
  /* A reader can hold the CT while the sample banks continue rotating. */
  realtime_ct_mirror_pending = !cyclo_ct_publish_gate_note_publish(&realtime_ct_publish_gate);
  if (!realtime_ct_mirror_pending) {
    icm_realtime_snapshot_copy_to_ct(snapshot, ct_data, 0u);
  }
#if ICM_IMU_PROFILE_DETAIL
  imu_profile_detail_observe(ICM_IMU_PROFILE_SNAPSHOT_PUBLISH,
                             cyclo_stm32_timebase_cycles_now() - start);
#endif
}

#if ICM_RUNTIME_DIAGNOSTICS
static uint32_t realtime_snapshot_read_view_cycle_now(void *user)
{
  (void)user;
  return cyclo_stm32_timebase_cycles_now();
}

static void realtime_snapshot_read_view_observe(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    bool prepared,
    cyclo_ct_snapshot_fast_view_source_t source,
    uint32_t cycles,
    void *user)
{
  (void)address;
  (void)force_unstuffed;
  (void)context;
  (void)user;

  switch (source) {
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE:
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH:
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_CHUNKED_CAPTURE:
      dxl_direct_snapshot_profile_observe(length, cycles, prepared);
      break;
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_STABLE:
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_SCRATCH:
    case CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE:
      dxl_sparse_indirect_profile_observe(length, cycles, prepared);
      break;
    default:
      dxl_direct_snapshot_profile_observe(length, cycles, prepared);
      break;
  }
}
#endif

static int32_t scaled_value_to_i32(double value, double scale)
{
  double scaled;

  if (!isfinite(value) || !isfinite(scale) || scale <= 0.0) {
    return 0;
  }
  scaled = value * scale;
  /*
   * Clamp before adding the half-unit rounding bias. Checking only against
   * INT32_{MIN,MAX} would leave the final cast undefined in the outer
   * half-open intervals next to either limit.
   */
  if (scaled >= (double)INT32_MAX - 0.5) {
    return INT32_MAX;
  }
  if (scaled <= (double)INT32_MIN + 0.5) {
    return INT32_MIN;
  }
  return (int32_t)(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
}

static float q20_to_float(int32_t value)
{
  return (float)value / ICM_ACCEL_Q20_SCALE;
}

static int32_t value_to_q20(float value)
{
  return icm_imu_public_float_to_q20(value);
}

static void led_apply_from_ct(void)
{
  uint8_t led = dxl_ct_read8(&dxl_ct, ICM_CT_LED);

  if (led > CYCLO_LED_MODE_AUTO) {
    led = CYCLO_LED_MODE_AUTO;
  }
  dxl_ct_write8(&dxl_ct, ICM_CT_LED, led);
  led_output_state = 0xffu;
  led_status_update();
}

static void led_service_run_due(void)
{
  uint32_t now_ms = HAL_GetTick();
#if ICM_RUNTIME_DIAGNOSTICS
  uint32_t led_start_cycles;
#endif

  if ((uint32_t)(now_ms - led_last_update_ms) < ICM_LED_SERVICE_PERIOD_MS) {
    return;
  }

  led_last_update_ms = now_ms;
#if ICM_RUNTIME_DIAGNOSTICS
  led_start_cycles = cyclo_stm32_timebase_cycles_now();
#endif
  led_status_update();
#if ICM_RUNTIME_DIAGNOSTICS
  fifo_gap_trace_add_led(cyclo_stm32_timebase_cycles_now() - led_start_cycles);
#endif
}

static void led_status_update(void)
{
  uint8_t led_mode = dxl_ct_read8(&dxl_ct, ICM_CT_LED);
  uint8_t output_state;

  if (led_mode > CYCLO_LED_MODE_AUTO) {
    led_apply_from_ct();
    return;
  }

  output_state = cyclo_status_led_compute(&status_led,
                                          led_mode,
                                          led_auto_status(),
                                          HAL_GetTick());
  if (output_state != led_output_state) {
    led_output_state = output_state;
    led_set(led_output_state);
  }
}

static cyclo_status_led_state_t led_auto_status(void)
{
  uint8_t accel_status = dxl_ct_read8(&dxl_ct, ICM_CT_ACCEL_CAL_STATUS);
  uint8_t gyro_status = dxl_ct_read8(&dxl_ct, ICM_CT_GYRO_CAL_STATUS);
  uint8_t hw_error = dxl_ct_read8(&dxl_ct, ICM_CT_HW_ERROR);
  uint32_t now_ms = HAL_GetTick();

  if (imu.state == ICM42670P_STATE_ERROR ||
      imu.state == ICM42670P_STATE_SELF_TEST_FAILED) {
    led_error_since_ms = 0u;
    return CYCLO_STATUS_LED_SENSOR_ERROR;
  }

  if (hw_error != 0u && imu.state == ICM42670P_STATE_RUNNING) {
    if (led_error_since_ms == 0u) {
      led_error_since_ms = now_ms == 0u ? 1u : now_ms;
    }
    if ((uint32_t)(now_ms - led_error_since_ms) >= ICM_LED_ERROR_DEBOUNCE_MS) {
      return CYCLO_STATUS_LED_SENSOR_ERROR;
    }
  } else {
    led_error_since_ms = 0u;
  }

  if ((accel_status & ICM_ACCEL_CAL_STATUS_COLLECTING) != 0u ||
      (gyro_status & ICM_GYRO_CAL_STATUS_CALIBRATING) != 0u) {
    return CYCLO_STATUS_LED_CAL_REQUIRED;
  }

  if (imu.state != ICM42670P_STATE_RUNNING ||
      (dxl_ct_read8(&dxl_ct, ICM_CT_IMU_STATUS) & ICM42670P_STATUS_ONLINE) == 0u) {
    return CYCLO_STATUS_LED_BOOTING;
  }

  if ((accel_status & IMU_ACCEL_CAL_STATUS_VALID) == 0u ||
      (gyro_status & ICM_GYRO_CAL_STATUS_VALID) == 0u) {
    return CYCLO_STATUS_LED_CAL_REQUIRED;
  }

  return CYCLO_STATUS_LED_OK;
}

static void led_set(uint8_t enabled)
{
  (void)enabled;
#if LED_R_Pin != 0u
#if ICM_PROFILE_ORIENTATION_LED
  LL_GPIO_SetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
#else
#if ICM_STATUS_LED_ACTIVE_LOW
  if (enabled != 0u) {
    LL_GPIO_ResetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
  } else {
    LL_GPIO_SetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
  }
#else
  if (enabled != 0u) {
    LL_GPIO_SetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
  } else {
    LL_GPIO_ResetOutputPin(LED_R_GPIO_Port, LED_R_Pin);
  }
#endif
#endif
#endif
}

#if STM32C5_CORDIC_MATH
__attribute__((noreturn))
void stm32_cordic_math_fatal(stm32_cordic_math_fault_t fault)
{
  icm_startup_fatal_code =
      ICM_STARTUP_FATAL_CORDIC_BASE |
      ((uint32_t)fault & UINT32_C(0xff));
  led_set(1u);
  Error_Handler();
  __builtin_unreachable();
}
#endif

static void persistence_status_refresh(void)
{
  icm_persist_get_storage_status(&persistence_storage_status);
  if (!persistence_storage_status.eeprom_ready ||
      persistence_storage_status.storage_anomaly_latched ||
      persistence_storage_status.legacy_migration_failed ||
      persistence_storage_status.redundancy_repair_failed ||
      persistence_storage_status.outcome_unknown_latched ||
      persistence_storage_status.auxiliary_save_failed ||
      persistence_storage_status.namespace_reset_failed ||
      persistence_storage_status.common_load_result ==
          CYCLO_PERSIST_DXL_RESULT_INVALID ||
      persistence_storage_status.common_load_result ==
          CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID) {
    persistence_latched_fault = true;
  }
}

static void persistence_restore_durable_common(void)
{
  if (persistence_storage_status.durable_common_fields_valid) {
    saved_params.id =
        persistence_storage_status.durable_common_fields.id;
    saved_params.baud_rate =
        persistence_storage_status.durable_common_fields.baud_rate;
    saved_params.return_delay =
        persistence_storage_status.durable_common_fields.return_delay;
    saved_params.status_return_level =
        persistence_storage_status.durable_common_fields.status_return_level;
  }

  dxl_ct_write8(&dxl_ct, ICM_CT_ID, saved_params.id);
  dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, saved_params.baud_rate);
  dxl_ct_write8(
      &dxl_ct, ICM_CT_RETURN_DELAY, saved_params.return_delay);
  dxl_ct_write8(
      &dxl_ct,
      ICM_CT_STATUS_RETURN_LEVEL,
      saved_params.status_return_level);
}

static bool persistence_durable_common_matches(
    const icm_persist_params_t *params)
{
  return params != NULL &&
         persistence_storage_status.durable_common_fields_valid &&
         persistence_storage_status.durable_common_fields.id ==
             params->id &&
         persistence_storage_status.durable_common_fields.baud_rate ==
             params->baud_rate &&
         persistence_storage_status.durable_common_fields.return_delay ==
             params->return_delay &&
         persistence_storage_status.durable_common_fields
                 .status_return_level ==
             params->status_return_level;
}

static bool persist_params(void)
{
  icm_persist_params_t candidate = saved_params;
  icm_persist_params_t previous = saved_params;
  bool link_changed;
  bool ok;

  candidate.id = dxl_ct_read8(&dxl_ct, ICM_CT_ID);
  candidate.baud_rate =
      dxl_baud_index_sanitize(
          dxl_ct_read8(&dxl_ct, ICM_CT_BAUD_RATE));
  candidate.return_delay =
      dxl_ct_read8(&dxl_ct, ICM_CT_RETURN_DELAY);
  candidate.status_return_level =
      dxl_ct_read8(&dxl_ct, ICM_CT_STATUS_RETURN_LEVEL);
  link_changed = candidate.id != previous.id ||
                 candidate.baud_rate != previous.baud_rate;
  dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, candidate.baud_rate);
  ok = icm_persist_save(&candidate);
  persistence_status_refresh();
  if (!ok) {
    const bool previous_tuple_proven =
        persistence_durable_common_matches(&previous);

    persistence_latch_public_fault();

    /*
     * A failed flash call may have crossed the physical commit point.  Drive
     * RAM from the tuple verified by reconciliation; if no durable tuple can
     * be proven, retain the last known live configuration and keep the
     * persistence fault latched for maintenance recovery.
     */
    persistence_restore_durable_common();
    if (!previous_tuple_proven) {
      /*
       * No evidence proves that the endpoint/configuration acknowledged on the
       * previous boot remains durable.  This includes an unknown flash outcome
       * and a later auxiliary failure after the common tuple committed.
       * Serialize all further configuration and block a normal reboot; fixed
       * 115200 bootloader entry and an explicit factory reset remain the
       * recovery paths.
       */
      link_apply_rollback_params = previous;
      link_apply_transaction_pending = true;
    }
    return false;
  }

  saved_params = candidate;
  if (link_changed) {
    link_apply_rollback_params = previous;
    link_apply_transaction_pending = true;
  }
  return true;
}

static void calibration_source_update_ct(void)
{
  const uint8_t gyro = saved_params.gyro_cal_valid ?
    (saved_params.gyro_cal_source == ICM_CAL_SOURCE_RETAINED ? 1u :
     saved_params.gyro_cal_source == ICM_CAL_SOURCE_ACTIVE_EEPROM ? 4u : 0u) : 0u;
  const uint8_t accel = saved_params.accel_cal_valid ?
    (saved_params.accel_cal_source == ICM_CAL_SOURCE_RETAINED ? 2u :
     saved_params.accel_cal_source == ICM_CAL_SOURCE_ACTIVE_EEPROM ? 8u : 0u) : 0u;
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_SOURCE_FLAGS, gyro | accel);
}

static void cal_backup_update_ct(void)
{
  icm_cal_backup_info_t info;
  icm_persist_storage_status_t status;
  const icm_cal_backup_result_t result = icm_persist_cal_backup_info(cal_backup_uid, &info);
  icm_persist_get_storage_status(&status);
  uint8_t state = result == ICM_CAL_BACKUP_OK ? 1u :
                  result == ICM_CAL_BACKUP_NOT_FOUND ? 0u : 2u;
  if (cal_backup_reboot_required) state = 3u;
  if (status.calibration_restore_incomplete) state = 4u;
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_BACKUP_SCHEMA, 1u);
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_BACKUP_STATE, state);
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_BACKUP_RESULT, cal_backup_last_result);
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_BACKUP_COMPONENTS, info.components);
  dxl_ct_write32(&dxl_ct, ICM_CT_CAL_BACKUP_GENERATION, info.generation);
  dxl_ct_write32(&dxl_ct, ICM_CT_CAL_BACKUP_TRANSFORM, info.board_transform_id);
  dxl_ct_write16(&dxl_ct, ICM_CT_CAL_BACKUP_FIRMWARE, info.firmware_version);
  dxl_ct_write8(&dxl_ct, ICM_CT_CAL_BACKUP_REBOOT, cal_backup_reboot_required ? 1u : 0u);
  memcpy(&ct_data[ICM_CT_CAL_BACKUP_UID], cal_backup_uid, sizeof(cal_backup_uid));
  dxl_ct_write32(&dxl_ct, ICM_CT_CAL_BACKUP_CRC, info.crc32);
  calibration_source_update_ct();
}

static void cal_backup_handle_command(uint32_t command)
{
  icm_cal_backup_result_t result = ICM_CAL_BACKUP_INVALID;
  if (command == ICM_CAL_BACKUP_CMD_SAVE) {
    result = icm_persist_cal_backup_save(cal_backup_uid, ICM_FIRMWARE_VERSION);
  } else if (command == ICM_CAL_BACKUP_CMD_RESTORE) {
    result = icm_persist_cal_backup_restore(cal_backup_uid);
    if (result == ICM_CAL_BACKUP_OK) cal_backup_reboot_required = true;
  } else if (command == ICM_CAL_BACKUP_CMD_CLEAR) {
    result = icm_persist_cal_backup_clear();
    if (result == ICM_CAL_BACKUP_OK) {
      if (saved_params.gyro_cal_source == ICM_CAL_SOURCE_RETAINED) {
        saved_params.gyro_cal_source = ICM_CAL_SOURCE_NONE;
        gyro_cal_eeprom_saved = false;
      }
      if (saved_params.accel_cal_source == ICM_CAL_SOURCE_RETAINED) {
        saved_params.accel_cal_source = ICM_CAL_SOURCE_NONE;
        accel_cal_eeprom_saved = false;
      }
    }
  }
  cal_backup_last_result = (uint8_t)result;
  if (result == ICM_CAL_BACKUP_WRITE_FAILED || result == ICM_CAL_BACKUP_VERIFY_FAILED) {
    persistence_latch_public_fault();
  }
  dxl_ct_write32(&dxl_ct, ICM_CT_CAL_BACKUP_COMMAND, 0u);
  cal_backup_update_ct();
}

static int16_t icm_ct_read_cb(uint16_t address,
                              uint8_t *data,
                              uint16_t length,
                              void *user_data)
{
  const icm_ct_callback_context_t *context =
      (const icm_ct_callback_context_t *)user_data;

  if (context == NULL || context->read_context == NULL) {
    return -1;
  }
  return cyclo_ct_memory_read_cb(
      address, data, length, context->read_context);
}

static void icm_ct_write_notify_cb(uint16_t address,
                                   uint16_t length,
                                   void *user_data)
{
  const icm_ct_callback_context_t *context =
      (const icm_ct_callback_context_t *)user_data;

  if (context == NULL) {
    Error_Handler();
    return;
  }

  /*
   * An accepted ordinary WRITE has already updated the table and may have a
   * response in flight. Queue its authoritative side effect for the same
   * bounded slow service used by optimized writes.
   */
  cyclo_deferred_notify_ct_write_cb(
      address, length, context->deferred_notify);
}

static void icm_framework_board_write_notify(uint16_t address, uint16_t length, void *user)
{
  (void)user;

  /*
   * Production control mutations are normally delivered by the deferred
   * notification service after the private sample transaction commits. Keep
   * this guard as a fail-safe for any future/direct dispatch path: preserve
   * the accepted range and execute it exactly once at the next idle boundary.
   */
  if (!imu_service_dxl_background_allowed(
          imu_sample_job_active())) {
    if (!cyclo_deferred_notify_queue(
            &deferred_notify, address, length)) {
      Error_Handler();
    }
    return;
  }

  if (address <= ICM_CT_LED &&
      (address + length) > ICM_CT_LED) {
    led_apply_from_ct();
  }

  if (address == ICM_CT_CAL_BACKUP_COMMAND && length == 4u) {
    if (dxl_physical_tx_busy() || dxl_response_work_pending()) {
      if (!cyclo_deferred_notify_queue(&deferred_notify, address, length)) Error_Handler();
      return;
    }
    cal_backup_handle_command(dxl_ct_read32(&dxl_ct, ICM_CT_CAL_BACKUP_COMMAND));
  }

  if (address <= ICM_CT_GYRO_CAL_COMMAND &&
      (address + length) > ICM_CT_GYRO_CAL_COMMAND) {
    uint8_t command = dxl_ct_read8(&dxl_ct, ICM_CT_GYRO_CAL_COMMAND);
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
    if (command != ICM_GYRO_CAL_CMD_NONE &&
        precision_level_session_active(
            &precision_level_service)) {
      mount_alignment_result =
          precision_level_result_to_public(
              imu_precision_level_service_abort_generation_change(
                  &precision_level_service));
      mount_alignment_update_ct(false);
    }
#endif
    if (command == ICM_GYRO_CAL_CMD_RESTART) {
      gyro_cal_eeprom_saved = false;
      gyro_cal_save_error = false;
      gyro_cal_result = ICM_GYRO_CAL_RESULT_NONE;
      imu_gyro_calibration_start(&gyro_calibration);
      imu_calibration_admission_start_gyro(
          &calibration_admission);
    } else if (command == ICM_GYRO_CAL_CMD_CLEAR) {
      gyro_cal_eeprom_saved = false;
      gyro_cal_save_error = false;
      gyro_cal_result = ICM_GYRO_CAL_RESULT_NONE;
      imu_gyro_calibration_clear_bias(&gyro_calibration);
      imu_calibration_admission_cancel_gyro(
          &calibration_admission);
    } else if (command == ICM_GYRO_CAL_CMD_SAVE) {
      gyro_calibration_save_current();
    } else if (command == ICM_GYRO_CAL_CMD_CLEAR_SAVED) {
      gyro_calibration_clear_saved();
    }
    dxl_ct_write8(&dxl_ct, ICM_CT_GYRO_CAL_COMMAND, ICM_GYRO_CAL_CMD_NONE);
  }

  if (address <= ICM_CT_GYRO_LPF_CUTOFF_HZ + 1u &&
      (address + length) > ICM_CT_GYRO_LPF_CUTOFF_HZ) {
    /* Accept legacy writes without changing VQF. */
    dxl_ct_write16(&dxl_ct, ICM_CT_GYRO_LPF_CUTOFF_HZ, 0u);
    dxl_ct_write32(&dxl_ct, ICM_CT_ORI_GYRO_SOURCE_CHANGES, 0u);
  }

  if (address <= ICM_CT_ACCEL_CAL_TARGET_POSE &&
      (address + length) > ICM_CT_ACCEL_CAL_TARGET_POSE) {
    uint8_t pose = dxl_ct_read8(&dxl_ct, ICM_CT_ACCEL_CAL_TARGET_POSE);
    if (pose > ICM_ACCEL_CAL_POSE_NEG_Z) {
      dxl_ct_write8(&dxl_ct, ICM_CT_ACCEL_CAL_TARGET_POSE, ICM_ACCEL_CAL_POSE_NONE);
    }
  }

  if (address <= ICM_CT_ACCEL_CAL_COMMAND &&
      (address + length) > ICM_CT_ACCEL_CAL_COMMAND) {
    uint8_t command = dxl_ct_read8(&dxl_ct, ICM_CT_ACCEL_CAL_COMMAND);
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
    if (command != ICM_ACCEL_CAL_CMD_NONE &&
        precision_level_session_active(
            &precision_level_service)) {
      mount_alignment_result =
          precision_level_result_to_public(
              imu_precision_level_service_abort_generation_change(
                  &precision_level_service));
      mount_alignment_update_ct(false);
    }
#endif
    uint8_t body_pose = dxl_ct_read8(&dxl_ct, ICM_CT_ACCEL_CAL_TARGET_POSE);

    if (command == ICM_ACCEL_CAL_CMD_CAPTURE) {
      uint8_t sensor_pose = IMU_ACCEL_CAL_POSE_NONE;

      /*
       * Target Pose is physical PCB/reference FLU. Convert only its enum; raw
       * collection remains sensor-native and the actual sample is still
       * transformed exactly once later by imu_frontend_process_physical().
       * The persisted PCB-to-robot alignment is intentionally not involved
       * in sensor calibration.
       */
      if (imu_frontend_accel_pose_body_to_sensor(
              &imu_frontend_config, body_pose, &sensor_pose) &&
          imu_accel_calibration_start_pose(&accel_calibration, sensor_pose)) {
        const bool existing_pose_evidence =
            imu_accel_calibration_get_captured_pose_mask(
                &accel_calibration) != 0u;

        imu_calibration_admission_start_accel(
            &calibration_admission, existing_pose_evidence);
        accel_cal_eeprom_saved = false;
        if (!existing_pose_evidence) {
          accel_cal_save_error = false;
          accel_cal_result =
              ICM_ACCEL_CAL_RESULT_NONE;
        }
      }
    } else if (command == ICM_ACCEL_CAL_CMD_SOLVE) {
      (void)accel_calibration_solve_current();
    } else if (command == ICM_ACCEL_CAL_CMD_CLEAR) {
      accel_calibration_clear_current();
    } else if (command == ICM_ACCEL_CAL_CMD_SAVE) {
      (void)accel_calibration_save_current();
    } else if (command ==
               ICM_ACCEL_CAL_CMD_SOLVE_AND_SAVE) {
      (void)accel_calibration_solve_and_save_current();
    }
    dxl_ct_write8(&dxl_ct, ICM_CT_ACCEL_CAL_COMMAND, ICM_ACCEL_CAL_CMD_NONE);
    accel_calibration_update_ct(
        &imu_sample_job.sample,
        imu_accel_calibration_get_status(&accel_calibration));
  }

  if (address <= ICM_CT_MOUNT_ALIGNMENT_COMMAND &&
      (address + length) >
          ICM_CT_MOUNT_ALIGNMENT_COMMAND) {
    mount_alignment_handle_command(
        dxl_ct_read8(
            &dxl_ct,
            ICM_CT_MOUNT_ALIGNMENT_COMMAND));
  }
  if (address <= ICM_CT_MANUAL_TRIM_COMMAND &&
      (address + length) >
          ICM_CT_MANUAL_TRIM_COMMAND) {
    manual_trim_handle_command(
        dxl_ct_read8(
            &dxl_ct,
            ICM_CT_MANUAL_TRIM_COMMAND));
  }

}

static void icm_framework_apply_id(uint8_t id, void *user)
{
  (void)id;
  (void)user;
  link_apply_transaction_pending = false;
}

static bool icm_framework_apply_baud(uint8_t baud_index, void *user)
{
  uint8_t sanitized = dxl_baud_index_sanitize(baud_index);
  uint8_t rollback_baud;
  uint32_t requested_baudrate;
  uint32_t rollback_baudrate;
  bool durable_rollback_ok;
  bool uart_rollback_ok;
  bool rollback_resolved;
  bool ok;

  (void)user;
  dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, sanitized);
  requested_baudrate = dxl_baudrate_from_index(sanitized);

  /*
   * A same-effective-baud WRITE is a true no-op.  In particular, an atomic
   * ID+baud WRITE may change only the ID; restarting RX DMA for an unchanged
   * baud would add an avoidable communications gap after a verified commit.
   */
  if (dxl_hal.get_baudrate != NULL &&
      dxl_hal.get_baudrate(&dxl_hal) == requested_baudrate) {
    dxl_slave_set_return_delay(&dxl_slave, dxl_effective_return_delay_us());
    return true;
  }

  ok = dxl_hal.set_baudrate(&dxl_hal, requested_baudrate);
  if (!ok && link_apply_transaction_pending) {
    rollback_baud =
        dxl_baud_index_sanitize(link_apply_rollback_params.baud_rate);
    rollback_baudrate = dxl_baudrate_from_index(rollback_baud);
    uart_rollback_ok =
        dxl_hal.set_baudrate(
            &dxl_hal, rollback_baudrate);
    if (!uart_rollback_ok &&
        dxl_hal.get_baudrate != NULL &&
        dxl_hal.get_baudrate(&dxl_hal) == rollback_baudrate) {
      /*
       * A driver error, like a flash error, may be reported after the hardware
       * crossed its transition point.  Trust the observable postcondition.
       */
      uart_rollback_ok = true;
    }
    durable_rollback_ok =
        icm_persist_save(&link_apply_rollback_params);
    persistence_status_refresh();

    /*
     * Keep the previously working endpoint live even when durable rollback
     * cannot be proven.  In that case the latched fault and pending transaction
     * deliberately block further configuration changes and reboot requests.
     */
    saved_params = link_apply_rollback_params;
    saved_params.baud_rate = rollback_baud;
    dxl_ct_write8(&dxl_ct, ICM_CT_ID, saved_params.id);
    dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, saved_params.baud_rate);
    dxl_ct_write8(
        &dxl_ct, ICM_CT_RETURN_DELAY, saved_params.return_delay);
    dxl_ct_write8(
        &dxl_ct,
        ICM_CT_STATUS_RETURN_LEVEL,
        saved_params.status_return_level);
    dxl_slave_set_id(&dxl_slave, saved_params.id);
    dxl_slave_set_return_delay(
        &dxl_slave, dxl_effective_return_delay_us());
    dxl_slave_set_status_return_level(
        &dxl_slave, saved_params.status_return_level);

    persistence_latch_public_fault();
    rollback_resolved = durable_rollback_ok && uart_rollback_ok;
    link_apply_transaction_pending = !rollback_resolved;

    /*
     * true means the post-response link transition is resolved, not that the
     * requested baud became active.  Returning true after a verified rollback
     * lets the framework drain its restored ID/baud pending tuple instead of
     * permanently wedging all later ID-only changes.  The latched fault keeps
     * the failed request observable.
     */
    return rollback_resolved;
  }
  if (ok) {
    /*
     * When ID and baud changed atomically, keep the transaction guarded until
     * the immediately following infallible ID apply hook completes.
     */
    if (cyclo_dxl_device.id_apply_pending == 0u) {
      link_apply_transaction_pending = false;
    }
  }
  dxl_slave_set_return_delay(&dxl_slave, dxl_effective_return_delay_us());
  return ok;
}

static void icm_framework_apply_return_delay(uint8_t return_delay, void *user)
{
  (void)return_delay;
  (void)user;
  dxl_slave_set_return_delay(&dxl_slave, dxl_effective_return_delay_us());
}

static bool icm_framework_persist_now(void *user)
{
  (void)user;
  return persist_params();
}

static bool icm_prepare_mcu_reset(void)
{
#if ICM_DXL_LATENCY_TEST_NO_IMU
  return true;
#else
  bool prepared = false;

  /*
   * Prevent a new FIFO transaction, then abort any transfer already owned by
   * the driver before it performs the blocking RTC_MODE clear/readback.
   */
  stm32_system_stop_exti_irq(ICM_BOARD_IMU_INT1_EXTI_LINE,
                               ICM_BOARD_IMU_INT1_IRQn);
#if ICM42688_ENABLE_INT2_FIFO_FULL
  stm32_system_stop_exti_irq(ICM_BOARD_IMU_INT2_EXTI_LINE,
                               ICM_BOARD_IMU_INT2_IRQn);
#endif
  stm32_system_stop_update_irq_timer(TIM15, TIM15_IRQn);
  for (uint32_t attempt = 0u;
       attempt < ICM_MCU_RESET_PREPARE_ATTEMPTS;
       ++attempt) {
    if (icm42670p_prepare_mcu_reset(&imu)) {
      prepared = true;
      break;
    }
  }
  if (!prepared) {
    /*
     * Keep communications alive so the latched failure can be observed.
     * The driver remains in ERROR and may recover only if its clock-safety
     * contract can subsequently be proved.
     */
    imu_service_int1_setup();
#if ICM42688_ENABLE_INT2_FIFO_FULL
    imu_service_int2_setup();
#endif
    imu_service_timer_setup();
  }
  return prepared;
#endif
}

static void icm_request_mcu_reset(bool enter_bootloader)
{
  if (!icm_prepare_mcu_reset()) {
    /*
     * Resetting now could remove CLKIN while the separately powered sensor
     * still requires it, or could electrically contend with reset-default
     * INT2. Reject this reset while leaving diagnostics/communications alive.
     */
    if (mcu_reset_rejected_count < UINT8_C(31)) {
      ++mcu_reset_rejected_count;
    }
    return;
  }
  if (enter_bootloader) {
    ICM_ArmBootloaderEntry();
  }
  __disable_irq();
  __DSB();
  __ISB();
  NVIC_SystemReset();
}

static void icm_framework_request_reboot(void *user)
{
  (void)user;
  icm_request_mcu_reset(false);
}

static void icm_framework_request_bootloader(void *user)
{
  (void)user;
  icm_request_mcu_reset(true);
}

static uint32_t icm_framework_now_ms(void *user)
{
  (void)user;
  return HAL_GetTick();
}

static uint8_t dxl_baud_index_sanitize(uint8_t index)
{
  return cyclo_dxl_baud_sanitize_index(index,
                                       ICM_DXL_BAUD_DEFAULT_INDEX,
                                       ICM_DXL_BAUD_SUPPORTED_MASK);
}

static uint32_t dxl_baudrate_from_index(uint8_t index)
{
  const uint8_t sanitized = dxl_baud_index_sanitize(index);
  return cyclo_dxl_baudrate_from_index(sanitized, 6000000u);
}

static uint16_t dxl_effective_return_delay_us(void)
{
  return cyclo_dxl_effective_return_delay_us(dxl_ct_read8(&dxl_ct, ICM_CT_RETURN_DELAY),
                                             dxl_baud_index_sanitize(dxl_ct_read8(&dxl_ct,
                                                                                  ICM_CT_BAUD_RATE)));
}

static int16_t ct_write_cb(uint16_t address, const uint8_t *data, uint16_t length, void *user_data)
{
  (void)user_data;
  const icm_write_state_t state = {
    .link_pending = link_apply_transaction_pending,
    .backup_reboot_required = cal_backup_reboot_required,
    .sample_in_progress = imu_sample_job_active(),
    .calibration_admitted = calibration_admission.gyro.active || calibration_admission.accel.active,
    .trim_clear_required = manual_trim_reboot_required || manual_trim_load_invalid ||
                           mount_alignment_reboot_required,
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
    .mount_collecting = mount_alignment_capture_is_collecting(&mount_alignment_capture),
    .precision_level_active = precision_level_session_active(&precision_level_service),
    .calibration_running =
        (imu_gyro_calibration_get_status(&gyro_calibration) & IMU_GYRO_CAL_STATUS_CALIBRATING) ||
        (imu_accel_calibration_get_status(&accel_calibration) & IMU_ACCEL_CAL_STATUS_COLLECTING),
#endif
  };
  icm_write_plan_t plan;
  if (!icm_plan_write(&dxl_ct, &state, address, data, length, &plan)) {
    return -1;
  }

  /*
   * Start ownership after all non-mutating admission checks, but before any
   * accepted control-table, calibration-candidate, or flash mutation. An
   * already active monitor denotes a recursive indirect-data sub-write; only
   * the invocation that started it may finish it on local rejection.
   */
  const bool liveness_started_here = control_service_liveness_begin_now(plan.persistent);

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  if (plan.mount_changed &&
      imu_mount_alignment_capture_get_state(
          &mount_alignment_capture) ==
          IMU_MOUNT_ALIGNMENT_CAPTURE_CANDIDATE_READY) {
    /*
     * Staging bytes are not the candidate itself. Editing them starts a new
     * manual transaction and must synchronously revoke any older candidate;
     * otherwise CHECKED_SAVE could persist an old quaternion while the public
     * RPY fields display unrelated values.
     */
    if (imu_mount_alignment_capture_clear_candidate(
            &mount_alignment_capture) !=
        IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
      if (liveness_started_here) {
        control_service_liveness_finish_now();
      }
      return -1;
    }
    mount_alignment_result = ICM_MOUNT_RESULT_NONE;
    mount_alignment_update_ct(false);
  }
#endif

  if (manual_trim_candidate_valid && plan.trim_changed) {
    manual_trim_candidate_valid = false;
    manual_trim_result = ICM_MANUAL_TRIM_RESULT_NONE;
    manual_trim_update_ct();
  }

  memcpy(&ct_data[address], data, length);
  if (plan.persistent && !persist_params()) {
    /*
     * persist_params() restored the last committed tuple and latched the
     * storage fault.  Returning failure makes this WRITE status fail instead
     * of acknowledging a RAM-only configuration.
     */
    if (liveness_started_here) {
      control_service_liveness_finish_now();
    }
    return -1;
  }
  if (plan.apply_led) {
    led_apply_from_ct();
  }
  return (int16_t)length;
}

static void reboot_cb(dxl_slave_t *slave)
{
  (void)slave;
  if (link_apply_transaction_pending) {
    persistence_latch_public_fault();
    return;
  }
  cyclo_dxl_device_guarded_reboot(&cyclo_dxl_device);
}

static void bootloader_entry_cb(dxl_slave_t *slave)
{
  (void)slave;
  /*
   * Do not reset into any other image while the durable link tuple is
   * unresolved.  The bootloader has a fixed UART baud, but it still consumes
   * the transactional device ID; entering it after a failed/pending commit
   * could therefore make the acknowledged endpoint ambiguous.
   */
  if (link_apply_transaction_pending ||
      !cyclo_dxl_device_persistence_is_resolved(&cyclo_dxl_device)) {
    persistence_latch_public_fault();
    return;
  }
  cyclo_dxl_device_guarded_bootloader_entry(&cyclo_dxl_device);
}

static uint8_t factory_reset_prepare_cb(
    dxl_slave_t *slave,
    uint8_t option)
{
  icm_persist_params_t defaults;
  icm_persist_params_t live_before_reset;
  uint8_t retained_id;
  uint8_t retained_baud;

  (void)slave;
  factory_reset_prepared = false;
  if (option != DXL_RESET_ALL &&
      option != DXL_RESET_EXCEPT_ID &&
      option != DXL_RESET_EXCEPT_ID_BAUD) {
    return DXL_ERR_DATA_RANGE;
  }

  /*
   * Factory reset is an explicit recovery transaction.  During an unresolved
   * configuration write the control table may reflect a durable candidate
   * while the live endpoint deliberately remains on the previous tuple.
   * "Except ID/baud" must retain that reachable endpoint.
   */
  live_before_reset = link_apply_transaction_pending ?
      link_apply_rollback_params :
      saved_params;
  if (!link_apply_transaction_pending) {
    live_before_reset.id = dxl_slave.id;
    live_before_reset.baud_rate =
        dxl_ct_read8(&dxl_ct, ICM_CT_BAUD_RATE);
    live_before_reset.return_delay =
        dxl_ct_read8(&dxl_ct, ICM_CT_RETURN_DELAY);
    live_before_reset.status_return_level =
        dxl_slave.status_return_level;
  }
  retained_id = link_apply_transaction_pending ?
      link_apply_rollback_params.id :
      live_before_reset.id;
  retained_baud = link_apply_transaction_pending ?
      link_apply_rollback_params.baud_rate :
      live_before_reset.baud_rate;
  icm_persist_defaults(&defaults);

  if (option == DXL_RESET_EXCEPT_ID || option == DXL_RESET_EXCEPT_ID_BAUD) {
    defaults.id = retained_id;
  }
  if (option == DXL_RESET_EXCEPT_ID_BAUD) {
    defaults.baud_rate = retained_baud;
  }

  /*
   * This callback runs before the status packet.  Commit and verify the
   * durable reset now so success is truthful; the post-status callback below
   * performs only live-state changes and the guarded reboot.
   */
  if (!icm_persist_factory_reset(&defaults)) {
    persistence_status_refresh();
    /*
     * Namespace reset or the following tuple commit may have crossed its
     * durable commit point.  Keep the known live endpoint as the recovery
     * tuple and prohibit normal reboot/configuration until a later explicit
     * factory reset or fixed-baud bootloader recovery resolves the outcome.
     */
    link_apply_rollback_params = live_before_reset;
    link_apply_transaction_pending = true;
    persistence_latch_public_fault();
    return DXL_ERR_RESULT_FAIL;
  }
  persistence_status_refresh();
  factory_reset_staged_params = defaults;
  factory_reset_prepared_option = option;
  factory_reset_prepared = true;
  return DXL_ERR_NONE;
}

static void factory_reset_cb(dxl_slave_t *slave, uint8_t option)
{
  icm_persist_params_t defaults;

  (void)slave;
  if (!factory_reset_prepared ||
      factory_reset_prepared_option != option) {
    persistence_latch_public_fault();
    return;
  }
  defaults = factory_reset_staged_params;
  factory_reset_prepared = false;
  cal_backup_reboot_required = false;
  cal_backup_last_result = ICM_CAL_BACKUP_OK;

  saved_params = defaults;
  cal_backup_update_ct();
  link_apply_transaction_pending = false;
  dxl_ct_write8(&dxl_ct, ICM_CT_ID, saved_params.id);
  dxl_ct_write8(&dxl_ct, ICM_CT_BAUD_RATE, saved_params.baud_rate);
  dxl_ct_write8(&dxl_ct, ICM_CT_RETURN_DELAY, saved_params.return_delay);
  dxl_ct_write8(&dxl_ct, ICM_CT_LED, CYCLO_LED_MODE_AUTO);
  dxl_ct_write8(&dxl_ct, ICM_CT_STATUS_RETURN_LEVEL, saved_params.status_return_level);
  dxl_ct_write16(&dxl_ct, ICM_CT_GYRO_LPF_CUTOFF_HZ, 0u);
  dxl_ct_write32(&dxl_ct, ICM_CT_ORI_GYRO_SOURCE_CHANGES, 0u);
  configure_default_fast_packet_map();
  memset(&ct_data[ICM_CT_INDIRECT_DATA_BASE], 0, ICM_CT_INDIRECT_DATA_LEN);
  dxl_ct_rebuild_indirect_map(&dxl_ct);
  led_apply_from_ct();
#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  imu_mount_alignment_capture_result_t mount_stage_result;
#endif

  gyro_cal_eeprom_saved = false;
  gyro_cal_save_error = false;
  gyro_cal_result = ICM_GYRO_CAL_RESULT_NONE;
  imu_gyro_calibration_clear_bias(&gyro_calibration);
  imu_calibration_admission_cancel_gyro(&calibration_admission);
  /*
   * The prepare phase already removed the calibration namespace.  Clear only
   * live state here; appending a second tombstone would add a new failure
   * point after the factory-reset transaction was acknowledged.
   */
  accel_calibration_clear_live();

#if ICM_MOUNT_ALIGNMENT_WORKFLOW
  /*
   * The mount transform is intentionally boot-latched, so keep the old active
   * transform until reset.  However, the durable namespace is already
   * verified clear. Publish that exact split state before requesting reset:
   * an RTC/CLKIN safety rejection must not leave EEPROM_SAVED asserted or
   * conceal that activation of identity still requires a reboot.
   */
  if (mount_alignment_capture_is_collecting(
          &mount_alignment_capture)) {
    (void)imu_mount_alignment_capture_cancel(
        &mount_alignment_capture);
  }
  mount_stage_result =
      imu_mount_alignment_capture_stage_identity(
          &mount_alignment_capture);
  mount_alignment_eeprom_saved = false;
  mount_alignment_save_error = false;
  /*
   * Factory reset has also removed the accelerometer calibration. A
   * boot-latched LEVEL transform therefore loses its exact dependency
   * immediately if the guarded reboot is rejected; a MANUAL transform remains
   * geometrically valid until reboot. Ignore only the now-erased record's
   * boot-time mismatch flag when evaluating this split state.
   */
  mount_alignment_dependency_invalid =
      imu_mount_alignment_dependency_gate_required(
          &active_mount_alignment_provenance,
          &saved_params,
          false);
  mount_alignment_reboot_required =
      active_mount_alignment_from_persistence ||
      mount_alignment_load_invalid;
  mount_alignment_result =
      mount_alignment_capture_result_to_public(
          mount_stage_result, true);
  if (mount_stage_result !=
      IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK) {
    /*
     * This is unreachable after successful runtime initialization and the
     * cancellation above. Fail closed if lifecycle state is nevertheless
     * inconsistent; do not advertise a usable robot frame.
     */
    mount_alignment_load_invalid = true;
    persistence_latched_fault = true;
    mount_alignment_result =
        ICM_MOUNT_RESULT_INVALID_CANDIDATE;
  }
  mount_alignment_update_ct(
      mount_stage_result ==
      IMU_MOUNT_ALIGNMENT_CAPTURE_RESULT_OK);
#else
  /*
   * Factory reset already committed and verified removal of the persisted
   * mount namespace. The boot-latched transform remains active until the
   * guarded reboot, and the diagnostics must expose that split state.
   */
  mount_alignment_eeprom_saved = false;
  mount_alignment_save_error = false;
  mount_alignment_dependency_invalid =
      imu_mount_alignment_dependency_gate_required(
          &active_mount_alignment_provenance,
          &saved_params,
          false);
  mount_alignment_reboot_required =
      active_mount_alignment_from_persistence ||
      mount_alignment_load_invalid;
  mount_alignment_result = ICM_MOUNT_RESULT_ROLE_LOCKED;
  mount_alignment_update_ct(false);
#endif
  manual_trim_candidate_valid = false;
  manual_trim_eeprom_saved = false;
  manual_trim_save_error = false;
  manual_trim_reboot_required =
      manual_trim_from_persistence ||
      manual_trim_load_invalid;
  manual_trim_result = ICM_MANUAL_TRIM_RESULT_OK;
  manual_trim_update_ct();
  dxl_slave_set_return_delay(&dxl_slave, dxl_effective_return_delay_us());
  dxl_slave_set_status_return_level(&dxl_slave, saved_params.status_return_level);
  cyclo_runtime_apply_dxl_slave_profile(&dxl_slave,
                                         &icm_dxl_runtime_profile);
  /*
   * The prepare phase already verified the exact tuple now in the control
   * table. Cancel any superseded deferred write transaction, then reset
   * immediately so the boot path applies that durable endpoint atomically.
   */
  if (!cyclo_dxl_device_reconcile_persisted_live_state(
          &cyclo_dxl_device)) {
    persistence_latch_public_fault();
    return;
  }
  cyclo_dxl_device_guarded_reboot(&cyclo_dxl_device);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  icm_fatal_stop(ICM_FATAL_ERROR_HANDLER);
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
