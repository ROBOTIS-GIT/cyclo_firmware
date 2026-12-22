/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal host-test seam for the target characterization adapter.
 */

#ifndef TEST_FAKE_ICM42670P_H
#define TEST_FAKE_ICM42670P_H

#include <stdbool.h>
#include <stdint.h>

#include "icm42688_self_test_runtime.h"

#ifndef ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
#define ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD 0
#endif

#ifndef ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US
#define ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US UINT32_C(160000)
#endif

typedef struct {
    const uint8_t *raw_fifo;
    uint16_t raw_length;
    uint16_t fifo_count_bytes;
    uint16_t sample_count;
    uint16_t decode_status;
    uint32_t batch_sequence;
    uint32_t reset_generation;
    uint32_t irq_timestamp_us;
    uint32_t dma_complete_timestamp_us;
    bool irq_timestamp_valid;
    bool dma_complete_timestamp_valid;
    uint64_t sensor_time_unwrapped_us;
    uint16_t batch_end_sensor_timestamp_raw;
    int16_t temperature_cdeg;
    uint8_t interrupt_status;
} icm42670p_raw_batch_t;

typedef struct {
    uint32_t reset_generation;
    uint32_t fifo_batch_sequence;
    uint32_t irq_timestamp_us;
    uint8_t fifo_batch_index;
} icm42670p_sample_t;

#define ICM42670P_RAW_DECODE_NOT_ATTEMPTED UINT16_C(0)
#define ICM42670P_RAW_DECODE_OK            UINT16_C(1)
#define ICM42670P_RAW_DECODE_FIFO_FULL     UINT16_C(0x0100)
#define ICM42670P_RAW_DECODE_COUNT_INVALID UINT16_C(0x0101)
#define ICM42670P_RAW_DECODE_NO_PACKETS    UINT16_C(0x0102)
#define ICM42670P_RAW_DECODE_BAD_TIMESTAMP UINT16_C(0x0103)
#define ICM42670P_RAW_DECODE_CODEC_BASE    UINT16_C(0x0200)
#define ICM42688_STARTUP_REGISTER_FENCE_US UINT32_C(200)
#define ICM42688_STARTUP_DISCARD_US        UINT32_C(60000)

typedef bool (*icm42670p_raw_batch_observer_t)(
    void *user,
    const icm42670p_raw_batch_t *batch);

typedef enum {
    ICM42670P_CONFIG_SNAPSHOT_EXPECTED = 1,
    ICM42670P_CONFIG_SNAPSHOT_PHYSICAL = 2,
} icm42670p_config_snapshot_source_t;

typedef enum {
    ICM42670P_CONFIG_SNAPSHOT_BEFORE_CONFIG = 1,
    ICM42670P_CONFIG_SNAPSHOT_AFTER_CONFIG = 2,
    ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE = 3,
} icm42670p_config_snapshot_phase_t;

typedef struct {
    uint64_t mcu_time_us;
    uint32_t reset_generation;
    uint8_t register_bank;
    uint8_t start_address;
    const uint8_t *register_bytes;
    const uint8_t *comparison_masks;
    uint16_t register_length;
    icm42670p_config_snapshot_source_t source;
    icm42670p_config_snapshot_phase_t phase;
    bool complete_set;
    bool in_band_observation;
} icm42670p_config_snapshot_t;

typedef void (*icm42670p_config_snapshot_observer_t)(
    void *user,
    const icm42670p_config_snapshot_t *snapshot);

typedef enum {
    ICM42670P_ACQUISITION_STARTUP_PWR_COMMAND_COMPLETE = 1,
    ICM42670P_ACQUISITION_STARTUP_ACCESS_FENCE_COMPLETE = 2,
    ICM42670P_ACQUISITION_STARTUP_DISCARD_DRAIN_COMPLETE = 3,
    ICM42670P_ACQUISITION_STARTUP_FIFO_FLUSH_COMPLETE = 4,
    ICM42670P_ACQUISITION_STARTUP_READBACK_VERIFIED = 5,
} icm42670p_acquisition_startup_phase_t;

typedef struct {
    uint32_t mcu_time_us;
    uint32_t reset_generation;
    uint32_t detail;
    icm42670p_acquisition_startup_phase_t phase;
    bool success;
} icm42670p_acquisition_startup_event_t;

typedef void (*icm42670p_acquisition_startup_observer_t)(
    void *user,
    const icm42670p_acquisition_startup_event_t *event);

typedef enum {
    ICM42670P_CAPTURE_SNAPSHOT_INVALID = 0,
    ICM42670P_CAPTURE_SNAPSHOT_COMPLETE,
    ICM42670P_CAPTURE_SNAPSHOT_BUSY,
    ICM42670P_CAPTURE_SNAPSHOT_IO_ERROR,
} icm42670p_capture_snapshot_result_t;

typedef struct {
    uint64_t mcu_time_us;
    uint32_t reset_generation;
    uint8_t value;
    bool valid;
} icm42670p_int_status_observation_t;

typedef void (*icm42670p_self_test_observer_t)(
    void *user,
    uint64_t completion_mcu_time_us,
    const icm42688_self_test_runtime_evidence_t *evidence);

typedef struct {
    icm42670p_raw_batch_observer_t raw_batch_observer;
    void *raw_batch_observer_user;
    icm42670p_config_snapshot_observer_t config_snapshot_observer;
    void *config_snapshot_observer_user;
    icm42670p_acquisition_startup_observer_t
        acquisition_startup_observer;
    void *acquisition_startup_observer_user;
    icm42670p_self_test_observer_t self_test_observer;
    void *self_test_observer_user;
    uint32_t raw_batch_drop_count;
    uint32_t capture_end_snapshot_call_count;
    icm42670p_capture_snapshot_result_t capture_end_snapshot_result;
    icm42670p_int_status_observation_t capture_end_observation;
    uint32_t post_self_test_soft_reset_count;
    uint32_t post_self_test_soft_reset_generation;
    uint32_t gyro_ringdown_guard_count;
    uint32_t gyro_ringdown_guard_generation;
    uint32_t gyro_ringdown_guard_requested_us;
    uint32_t gyro_ringdown_guard_actual_us;
    uint32_t gyro_first_enable_command_timestamp_us;
} icm42670p_t;

static inline void icm42670p_set_raw_batch_observer(
    icm42670p_t *device,
    icm42670p_raw_batch_observer_t observer,
    void *user)
{
    if (device != NULL) {
        device->raw_batch_observer = observer;
        device->raw_batch_observer_user = user;
    }
}

static inline void icm42670p_set_config_snapshot_observer(
    icm42670p_t *device,
    icm42670p_config_snapshot_observer_t observer,
    void *user)
{
    if (device != NULL) {
        device->config_snapshot_observer = observer;
        device->config_snapshot_observer_user = user;
    }
}

static inline void icm42670p_set_self_test_observer(
    icm42670p_t *device,
    icm42670p_self_test_observer_t observer,
    void *user)
{
    if (device != NULL) {
        device->self_test_observer = observer;
        device->self_test_observer_user = user;
    }
}

static inline void icm42670p_set_acquisition_startup_observer(
    icm42670p_t *device,
    icm42670p_acquisition_startup_observer_t observer,
    void *user)
{
    if (device != NULL) {
        device->acquisition_startup_observer = observer;
        device->acquisition_startup_observer_user = user;
    }
}

static inline icm42670p_capture_snapshot_result_t
icm42670p_capture_end_register_snapshot(
    icm42670p_t *device,
    const icm42670p_int_status_observation_t *int_status)
{
    if (device == NULL) {
        return ICM42670P_CAPTURE_SNAPSHOT_INVALID;
    }
    device->capture_end_snapshot_call_count++;
    if (int_status != NULL) {
        device->capture_end_observation = *int_status;
    }
    if (int_status == NULL || !int_status->valid) {
        return ICM42670P_CAPTURE_SNAPSHOT_INVALID;
    }
    /*
     * Zero-initialized service tests predate this seam. Treat zero as the
     * normal successful no-op; dedicated cases can request BUSY/IO_ERROR.
     */
    return device->capture_end_snapshot_result ==
               ICM42670P_CAPTURE_SNAPSHOT_INVALID ?
        ICM42670P_CAPTURE_SNAPSHOT_COMPLETE :
        device->capture_end_snapshot_result;
}

#endif
