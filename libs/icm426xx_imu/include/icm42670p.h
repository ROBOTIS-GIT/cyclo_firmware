#ifndef ICM42670P_H
#define ICM42670P_H

#include <stdbool.h>
#include <stdint.h>

#include "icm42688_fifo_codec.h"
#include "icm42688_self_test_runtime.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifdef ICM42670P_ENABLE_LEGACY_42670
#error "ICM-42670-P support was removed; this driver accepts only ICM-42688-P"
#endif

#ifndef ICM42688_ENABLE_SELF_TEST
#define ICM42688_ENABLE_SELF_TEST 0
#endif

/*
 * Raw-capture and qualification observers are a characterization capability,
 * not part of the production acquisition contract. Shared-library builds keep
 * them enabled by default; size-constrained production images must explicitly
 * compile them out. When disabled, their types and setter APIs are absent so a
 * consumer cannot silently attach a no-op observer.
 */
#ifndef ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
#define ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS 1
#endif

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != 0 && \
    ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS != 1
#error "ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS must be 0 or 1"
#endif

#ifndef ICM42688_POST_SELF_TEST_SOFT_RESET
#define ICM42688_POST_SELF_TEST_SOFT_RESET 0
#endif

#ifndef ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
#define ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD 0
#endif

#ifndef ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US
#define ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US UINT32_C(160000)
#endif

#if ICM42688_POST_SELF_TEST_SOFT_RESET != 0 && \
    ICM42688_POST_SELF_TEST_SOFT_RESET != 1
#error "ICM42688_POST_SELF_TEST_SOFT_RESET must be 0 or 1"
#endif

#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD != 0 && \
    ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD != 1
#error "ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD must be 0 or 1"
#endif

#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD && \
    !ICM42688_ENABLE_SELF_TEST
#error "ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD requires ICM42688_ENABLE_SELF_TEST"
#endif

#if ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US <= UINT32_C(150000)
#error "gyro ring-down guard dwell must be strictly greater than 150000 us"
#endif

#if (ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US % UINT32_C(1000)) != 0
#error "gyro ring-down guard dwell must be an integer number of milliseconds"
#endif

#if ICM42688_POST_SELF_TEST_SOFT_RESET && !ICM42688_ENABLE_SELF_TEST
#error "ICM42688_POST_SELF_TEST_SOFT_RESET requires ICM42688_ENABLE_SELF_TEST"
#endif

#ifndef ICM42688_ENABLE_INT2_FIFO_FULL
#define ICM42688_ENABLE_INT2_FIFO_FULL 0
#endif

#ifndef ICM42688_USE_CLKIN_32KHZ
#define ICM42688_USE_CLKIN_32KHZ 0
#endif

#if ICM42688_ENABLE_INT2_FIFO_FULL != 0 && \
    ICM42688_ENABLE_INT2_FIFO_FULL != 1
#error "ICM42688_ENABLE_INT2_FIFO_FULL must be 0 or 1"
#endif

#if ICM42688_USE_CLKIN_32KHZ != 0 && \
    ICM42688_USE_CLKIN_32KHZ != 1
#error "ICM42688_USE_CLKIN_32KHZ must be 0 or 1"
#endif

#if ICM42688_USE_CLKIN_32KHZ && ICM42688_ENABLE_INT2_FIFO_FULL
#error "ICM pin 9 cannot be CLKIN and INT2 simultaneously"
#endif

#ifndef ICM42688_CLKIN_FREQUENCY_HZ
#define ICM42688_CLKIN_FREQUENCY_HZ UINT32_C(32000)
#endif
#ifndef ICM42688_CLKIN_ALWAYS_ON
#define ICM42688_CLKIN_ALWAYS_ON 0
#endif
#if ICM42688_CLKIN_FREQUENCY_HZ < 31000u || ICM42688_CLKIN_FREQUENCY_HZ > 50000u
#error "ICM-42688 external clock must be in the documented 31-50 kHz range"
#endif

#define ICM42688P_WHOAMI             0x47u

#define ICM42670P_STATUS_ONLINE      (1u << 0)
#define ICM42670P_STATUS_DATA_READY  (1u << 1)
#define ICM42670P_STATUS_FIFO_ERROR  (1u << 2)
#define ICM42670P_STATUS_XFER_ERROR  (1u << 3)
#define ICM42670P_STATUS_CFG_ERROR   (1u << 4)

#define ICM42670P_NATIVE_STATUS_ONLINE          (1u << 0)
#define ICM42670P_NATIVE_STATUS_DATA_READY      (1u << 1)
#define ICM42670P_NATIVE_STATUS_FIFO_ERROR      (1u << 2)
#define ICM42670P_NATIVE_STATUS_XFER_ERROR      (1u << 3)
#define ICM42670P_NATIVE_STATUS_CFG_ERROR       (1u << 4)
#define ICM42670P_NATIVE_STATUS_HIGH_RES        (1u << 5)
#define ICM42670P_NATIVE_STATUS_COMPAT_CLIPPED  (1u << 6)

#define ICM42670P_CLIP_ACCEL_X                  (1u << 0)
#define ICM42670P_CLIP_ACCEL_Y                  (1u << 1)
#define ICM42670P_CLIP_ACCEL_Z                  (1u << 2)
#define ICM42670P_CLIP_GYRO_X                   (1u << 3)
#define ICM42670P_CLIP_GYRO_Y                   (1u << 4)
#define ICM42670P_CLIP_GYRO_Z                   (1u << 5)
#define ICM42670P_CLIP_ACCEL_MASK               0x07u
#define ICM42670P_CLIP_GYRO_MASK                0x38u

#define ICM42670P_TIMING_STATUS_FIFO_TS_ACTIVE  (1u << 0)
#define ICM42670P_TIMING_STATUS_FALLBACK_PERIOD (1u << 1)
#define ICM42670P_TIMING_STATUS_BACKLOG_WARNING (1u << 2)
#define ICM42670P_TIMING_STATUS_FIFO_RESET      (1u << 3)
#define ICM42670P_TIMING_STATUS_INVALID_TS      (1u << 4)
#define ICM42670P_TIMING_STATUS_HIGH_RES        (1u << 5)
#define ICM42670P_TIMING_STATUS_MCU_TIME_INVALID (1u << 6)

#define ICM42670P_MAX_PENDING_SAMPLES           32u
#define ICM42670P_MAX_FIFO_READ_SAMPLES         32u
#if ICM42670P_MAX_PENDING_SAMPLES < ICM42670P_MAX_FIFO_READ_SAMPLES
#error "pending queue must reserve one complete maximum FIFO read"
#endif
#define ICM42670P_ASYNC_RAW_LEN \
    (3u + (ICM42670P_MAX_FIFO_READ_SAMPLES * 20u))
/*
 * Recovery drains at most two complete 16-byte SPI FIFO depths. Persistent
 * RXNE is treated as hardware fault evidence, never an unbounded loop.
 */
#define ICM42670P_SPI_RECOVERY_MAX_RX_BYTES     UINT32_C(32)

/*
 * DS-000347 Table 4 permits the first register read/write only 1 ms after
 * power-up. Two observed millisecond tick transitions guarantee at least one
 * complete 1 ms interval even when start() runs immediately before a tick
 * edge. This one-shot fence is independent of the post-command fences below.
 */
#define ICM42688_POWER_ON_REGISTER_FENCE_TICKS   UINT32_C(2)

/*
 * DS-000347 requires no register writes for 200 us after either sensor leaves
 * OFF. The driver uses two observed millisecond tick transitions as a
 * conservative no-SPI fence, then drains and discards FIFO data until a
 * separately measured 60 ms acquisition-settling interval has elapsed.
 */
#define ICM42688_STARTUP_REGISTER_FENCE_US       UINT32_C(200)
#define ICM42688_STARTUP_REGISTER_FENCE_TICKS    UINT32_C(2)
#define ICM42688_STARTUP_DISCARD_US              UINT32_C(60000)
#define ICM42688_STARTUP_DISCARD_TICKS           UINT32_C(61)
#define ICM42688_MIN_GYRO_ON_US                   UINT32_C(45000)
#define ICM42688_MIN_GYRO_ON_TICKS                UINT32_C(46)
#define ICM42688_STARTUP_DRAIN_MAX_SAMPLES       UINT32_C(32)
#define ICM42688_MAX_RECOVERY_ATTEMPTS           UINT8_C(3)

typedef enum {
    ICM42670P_STATE_OFF = 0,
    ICM42670P_STATE_RESET = 1,
    ICM42670P_STATE_WAIT_RESET = 2,
    /* Retired configuration-state value; values 0-8 remain ABI-stable. */
    ICM42670P_STATE_CONFIGURE = 3,
    ICM42670P_STATE_RUNNING = 4,
    ICM42670P_STATE_ERROR = 5,
    ICM42670P_STATE_SELF_TEST = 6,
    ICM42670P_STATE_START_SENSORS = 7,
    ICM42670P_STATE_SELF_TEST_FAILED = 8,
    ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD = 9,
    ICM42670P_STATE_POST_SELF_TEST_SOFT_RESET = 10,
    ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET = 11,
    ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE = 12,
    ICM42670P_STATE_DISCARD_STARTUP_SAMPLES = 13,
    ICM42670P_STATE_FINALIZE_STARTUP = 14,
} icm42670p_state_t;

typedef enum {
    ICM42670P_CHIP_UNKNOWN = 0,
    /* Numeric value retained only because it is externally visible/reserved. */
    ICM42670P_CHIP_42670P,
    ICM42670P_CHIP_42688P,
} icm42670p_chip_t;

typedef struct {
    uint32_t timestamp_us;
    uint32_t sample_count;
    uint32_t native_update_count;
    float accel_g[3];
    float gyro_rad_s[3];
    int16_t accel[3];
    int16_t gyro[3];
    int16_t temperature_cdeg;
    uint8_t status;
    uint8_t native_status;
    uint8_t clip_flags;
    uint8_t who_am_i;
    uint8_t fifo_timing_status;
    uint16_t sample_period_us;
    uint16_t source_rate_hz;
    uint16_t fifo_timestamp_delta_us;
    uint16_t fifo_timestamp_delta_min_us;
    uint16_t fifo_timestamp_delta_max_us;
    uint8_t fifo_max_backlog_samples;
    uint32_t fifo_invalid_timestamp_count;
    uint32_t fifo_backlog_reset_count;
    uint32_t fifo_skipped_sample_count;
    /*
     * Driver evidence captured at the same decode boundary as this sample.
     * The application may process a queued sample while a later FIFO DMA is
     * active, so production fault attribution must never consult mutable live
     * driver counters from a staged estimator transaction.
     */
    uint32_t bad_transfer_count;
    uint32_t config_error_count;
    uint32_t fifo_overflow_count;
    uint32_t fifo_reset_count;
    uint32_t self_test_reset_generation;
    uint32_t reset_generation;
    uint32_t fifo_batch_sequence;
    uint32_t irq_timestamp_us;
    uint32_t dma_complete_timestamp_us;
    bool irq_timestamp_valid;
    bool irq_timestamp_sensor_edge;
    bool dma_complete_timestamp_valid;
    uint64_t fifo_sensor_time_unwrapped_us;
    uint16_t fifo_sensor_timestamp_raw;
    uint8_t fifo_batch_index;
    uint8_t fifo_batch_count;
    icm42670p_chip_t chip;
    icm42670p_state_t driver_state;
    uint8_t recovery_attempt_count;
    bool spi_recovery_failed;
    bool self_test_started;
    bool self_test_complete;
    bool self_test_passed;
} icm42670p_sample_t;

typedef struct {
    bool transfer_ok;
    uint32_t dma_complete_timestamp_us;
    bool dma_complete_timestamp_valid;
} icm42670p_async_completion_t;

typedef struct {
    bool (*start_read)(void *user,
                       SPI_TypeDef *spi,
                       GPIO_TypeDef *cs_port,
                       uint32_t cs_pin,
                       uint8_t reg,
                       uint8_t *data,
                       uint16_t length);
    bool (*ready)(void *user);
    bool (*complete)(void *user,
                     icm42670p_async_completion_t *completion);
    void (*abort)(void *user);
    void *user;
} icm42670p_async_io_t;

/*
 * Board-owned external-clock control. A true start() result means a verified
 * clock is running. A false start() result may represent a partial start, so
 * the driver always follows it with stop() and does not assume the pin is
 * safe. stop() must disable the timer output and return the shared pin to high
 * impedance before returning true. A false stop result is treated as
 * electrically unknown and permanently blocks sensor reset until a later
 * bounded stop attempt succeeds.
 */
typedef struct {
    bool (*start)(void *user);
    bool (*stop)(void *user);
    bool (*is_running)(void *user);
    void *user;
} icm42670p_external_clock_io_t;

#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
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

#define ICM42670P_RAW_DECODE_NOT_ATTEMPTED  UINT16_C(0)
#define ICM42670P_RAW_DECODE_OK             UINT16_C(1)
#define ICM42670P_RAW_DECODE_FIFO_FULL      UINT16_C(0x0100)
#define ICM42670P_RAW_DECODE_COUNT_INVALID  UINT16_C(0x0101)
#define ICM42670P_RAW_DECODE_NO_PACKETS     UINT16_C(0x0102)
#define ICM42670P_RAW_DECODE_BAD_TIMESTAMP  UINT16_C(0x0103)
#define ICM42670P_RAW_DECODE_CODEC_BASE     UINT16_C(0x0200)

/*
 * Called from thread context once per completed FIFO DMA capture, including
 * malformed batches. decode_status records whether the captured bytes were
 * accepted. The callback must copy or consume the bytes before returning and
 * must be bounded/non-blocking. False records a dropped batch but never stalls
 * acquisition.
 */
typedef bool (*icm42670p_raw_batch_observer_t)(
    void *user,
    const icm42670p_raw_batch_t *batch);

/*
 * Configuration evidence is emitted from bounded thread-context operations,
 * never from an ISR. Values and masks remain valid only for the duration of
 * the callback; implementations must copy them if retained.
 */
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
    /*
     * True only when the value was copied from an already-required sensor
     * transaction. No additional register read was issued to create it.
     */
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

/*
 * Startup chronology is emitted from bounded foreground operations. The
 * event pointer is valid only for the duration of the callback.
 */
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

/*
 * Emitted once after the self-test has evaluated, restored every saved
 * register, waited for settling, and attempted the FIFO flush.  The evidence
 * pointer is valid only for the duration of the callback.
 */
typedef void (*icm42670p_self_test_observer_t)(
    void *user,
    uint64_t completion_mcu_time_us,
    const icm42688_self_test_runtime_evidence_t *evidence);
#endif

typedef struct {
    uint32_t reset_generation;
    icm42688_self_test_runtime_result_t result;
    uint32_t fault_flags;
    bool started;
    bool complete;
    bool passed;
} icm42670p_self_test_status_t;

typedef struct {
    uint32_t fifo_count_phase_last_cycles;
    uint32_t fifo_count_phase_max_cycles;
    uint32_t fifo_data_complete_last_cycles;
    uint32_t fifo_data_complete_max_cycles;
    uint32_t fifo_decode_last_cycles;
    uint32_t fifo_decode_max_cycles;
    uint32_t fifo_decode_avg_cycles;
    uint32_t fifo_decode_count;
    uint32_t fifo_decode_samples_last;
    uint32_t fifo_decode_samples_max;
    uint32_t fifo_decode_samples_0_count;
    uint32_t fifo_decode_samples_1_count;
    uint32_t fifo_decode_samples_2_count;
    uint32_t fifo_decode_samples_3_4_count;
    uint32_t fifo_decode_samples_5_8_count;
    uint32_t fifo_decode_samples_9_16_count;
    uint32_t fifo_decode_samples_17_32_count;
    uint32_t fifo_decode_samples_over_32_count;
    uint32_t fifo_decode_samples_sum;
    uint32_t pending_depth_last;
    uint32_t pending_depth_max;
    uint32_t fifo_count_wait_last_cycles;
    uint32_t fifo_count_wait_max_cycles;
    uint32_t fifo_data_wait_last_cycles;
    uint32_t fifo_data_wait_max_cycles;
    uint32_t fifo_count_samples_last;
    uint32_t fifo_count_samples_max;
    uint32_t fifo_data_samples_last;
    uint32_t fifo_data_samples_max;
    uint32_t fifo_count_start_interval_last_cycles;
    uint32_t fifo_count_start_interval_max_cycles;
    uint32_t fifo_decode_interval_last_cycles;
    uint32_t fifo_decode_interval_max_cycles;
    uint32_t running_pre_fifo_last_cycles;
    uint32_t running_pre_fifo_max_cycles;
    uint32_t running_temp_last_cycles;
    uint32_t running_temp_max_cycles;
    uint32_t running_temp_count;
    uint32_t running_reg_check_last_cycles;
    uint32_t running_reg_check_max_cycles;
    uint32_t running_reg_check_count;
} icm42670p_profile_t;

typedef struct {
    SPI_TypeDef *spi;
    GPIO_TypeDef *cs_port;
    uint32_t cs_pin;

    icm42670p_state_t state;
    uint32_t state_tick;
    uint32_t last_temp_tick;
    uint32_t last_reg_check_tick;
    uint32_t last_sample_us;
    uint32_t sample_count;
    uint32_t error_count;
    uint32_t bad_transfer_count;
    uint32_t bad_header_count;
    uint32_t bad_register_count;
    uint32_t fifo_empty_count;
    uint32_t fifo_overflow_count;
    uint32_t fifo_reset_count;
    uint32_t native_update_count;
    uint32_t reset_count;
    uint32_t post_self_test_soft_reset_count;
    uint32_t post_self_test_soft_reset_generation;
    uint32_t gyro_ringdown_guard_count;
    uint32_t gyro_ringdown_guard_generation;
    uint32_t gyro_ringdown_guard_requested_us;
    uint32_t gyro_ringdown_guard_actual_us;
    /*
     * Command-boundary evidence for the initial boot reset and the first
     * self-test gyro low-noise request. These are not physical mode-change
     * timestamps and do not describe the later acquisition enable.
     */
    uint32_t gyro_first_enable_command_timestamp_us;
    uint32_t gyro_reset_command_timestamp_us;
    uint32_t gyro_reset_command_tick_ms;
    bool gyro_reset_command_timestamp_valid;
    uint32_t startup_sequence_count;
    uint32_t startup_sequence_generation;
    uint32_t startup_power_command_timestamp_us;
    uint32_t startup_power_command_tick_ms;
    uint32_t startup_settle_actual_us;
    uint32_t startup_discarded_bytes;
    uint32_t startup_drain_count;
    bool startup_power_command_attempted;
    bool startup_power_command_succeeded;
    bool power_on_register_fence_pending;
    uint32_t config_error_count;
    uint8_t retry;
    uint8_t recovery_attempt_count;
    uint8_t consecutive_errors;
    bool spi_recovery_failed;
    uint8_t config_check_index;
    uint8_t who_am_i;
    uint8_t status;
    uint8_t native_status;
    uint8_t clip_flags;
    uint8_t fifo_timing_status;
    uint8_t reg_bank;
    uint8_t fifo_max_backlog_samples;
    uint16_t sample_period_us;
    uint16_t source_rate_hz;
    uint16_t fifo_timestamp_delta_us;
    uint16_t fifo_timestamp_delta_min_us;
    uint16_t fifo_timestamp_delta_max_us;
    uint32_t fifo_invalid_timestamp_count;
    uint32_t fifo_backlog_reset_count;
    uint32_t fifo_skipped_sample_count;
    uint32_t fifo_batch_sequence;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    uint32_t raw_batch_drop_count;
#endif
    uint32_t next_irq_timestamp_us;
    uint32_t active_irq_timestamp_us;
    uint32_t dma_complete_timestamp_us;
    uint8_t next_irq_data_ready_event_count;
    uint8_t active_irq_data_ready_event_count;
    bool next_irq_timestamp_valid;
    bool active_irq_timestamp_valid;
    bool dma_complete_timestamp_valid;
    uint64_t fifo_sensor_time_unwrapped_us;
    icm42688_fifo_timestamp_accumulator_t
        fifo_timestamp_accumulator;
    uint16_t fifo_sensor_timestamp_raw;
    uint8_t fifo_batch_index;
    uint8_t fifo_batch_count;
    icm42670p_chip_t chip;

    float accel_g[3];
    float gyro_rad_s[3];
    int16_t accel[3];
    int16_t gyro[3];
    int16_t temperature_raw;
    int16_t temperature_cdeg;
    uint8_t pending_count;
    uint8_t pending_index;
    icm42670p_sample_t pending[ICM42670P_MAX_PENDING_SAMPLES];
    icm42670p_async_io_t async_io;
    icm42670p_external_clock_io_t external_clock_io;
    uint32_t external_clock_start_count;
    uint32_t external_clock_stop_count;
    uint32_t external_clock_fault_count;
    bool external_clock_running;
    bool external_clock_rtc_mode_selected;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    icm42670p_raw_batch_observer_t raw_batch_observer;
    void *raw_batch_observer_user;
    icm42670p_config_snapshot_observer_t config_snapshot_observer;
    void *config_snapshot_observer_user;
    icm42670p_acquisition_startup_observer_t
        acquisition_startup_observer;
    void *acquisition_startup_observer_user;
#endif
#if ICM42688_ENABLE_SELF_TEST
    icm42688_self_test_runtime_t self_test_runtime;
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
    icm42670p_self_test_observer_t self_test_observer;
    void *self_test_observer_user;
    uint64_t self_test_completion_mcu_time_us;
    bool self_test_observer_emitted;
#endif
#endif
    uint8_t async_phase;
    uint8_t async_samples;
    uint8_t async_raw[ICM42670P_ASYNC_RAW_LEN];
    uint32_t async_count_start_cycle;
    uint32_t async_data_start_cycle;
    uint32_t profile_last_fifo_decode_cycle;
    uint32_t profile_fifo_count_phase_last_cycles;
    uint32_t profile_fifo_count_phase_max_cycles;
    uint32_t profile_fifo_data_complete_last_cycles;
    uint32_t profile_fifo_data_complete_max_cycles;
    uint32_t profile_fifo_decode_last_cycles;
    uint32_t profile_fifo_decode_max_cycles;
    uint64_t profile_fifo_decode_sum_cycles;
    uint32_t profile_fifo_decode_count;
    uint32_t profile_fifo_decode_samples_last;
    uint32_t profile_fifo_decode_samples_max;
    uint32_t profile_fifo_decode_samples_0_count;
    uint32_t profile_fifo_decode_samples_1_count;
    uint32_t profile_fifo_decode_samples_2_count;
    uint32_t profile_fifo_decode_samples_3_4_count;
    uint32_t profile_fifo_decode_samples_5_8_count;
    uint32_t profile_fifo_decode_samples_9_16_count;
    uint32_t profile_fifo_decode_samples_17_32_count;
    uint32_t profile_fifo_decode_samples_over_32_count;
    uint32_t profile_fifo_decode_samples_sum;
    uint32_t profile_pending_depth_last;
    uint32_t profile_pending_depth_max;
    uint32_t profile_fifo_count_wait_last_cycles;
    uint32_t profile_fifo_count_wait_max_cycles;
    uint32_t profile_fifo_data_wait_last_cycles;
    uint32_t profile_fifo_data_wait_max_cycles;
    uint32_t profile_fifo_count_samples_last;
    uint32_t profile_fifo_count_samples_max;
    uint32_t profile_fifo_data_samples_last;
    uint32_t profile_fifo_data_samples_max;
    uint32_t profile_fifo_count_start_interval_last_cycles;
    uint32_t profile_fifo_count_start_interval_max_cycles;
    uint32_t profile_fifo_decode_interval_last_cycles;
    uint32_t profile_fifo_decode_interval_max_cycles;
    uint32_t profile_fifo_count_start_count;
    uint32_t profile_fifo_count_empty_count;
    uint32_t profile_fifo_count_nonempty_count;
    uint32_t profile_fifo_count_raw_last;
    uint32_t profile_fifo_count_raw_at_decode;
    uint32_t profile_fifo_count_attempts_since_decode;
    uint32_t profile_fifo_count_empty_since_decode;
    uint32_t profile_fifo_count_attempts_last_decode;
    uint32_t profile_fifo_count_empty_last_decode;
    uint32_t profile_fifo_count_start_fail_count;
    uint32_t profile_fifo_data_start_fail_count;
    uint32_t profile_fifo_count_complete_fail_count;
    uint32_t profile_fifo_data_complete_fail_count;
    uint32_t profile_fifo_decode_fail_count;
    uint32_t profile_running_pre_fifo_last_cycles;
    uint32_t profile_running_pre_fifo_max_cycles;
    uint32_t profile_running_temp_last_cycles;
    uint32_t profile_running_temp_max_cycles;
    uint32_t profile_running_temp_count;
    uint32_t profile_running_reg_check_last_cycles;
    uint32_t profile_running_reg_check_max_cycles;
    uint32_t profile_running_reg_check_count;
} icm42670p_t;

void icm42670p_init(icm42670p_t *dev,
                    SPI_TypeDef *spi,
                    GPIO_TypeDef *cs_port,
                    uint32_t cs_pin);
/*
 * Call after the sensor supply has been asserted. The driver performs no
 * register access until the documented power-on access interval has elapsed
 * from this call.
 */
void icm42670p_start(icm42670p_t *dev);
/*
 * Quiesce acquisition before an MCU-only reset. External-clock builds clear
 * and verify RTC_MODE while CLKIN is still present, then prove the shared pin
 * high impedance. A false result forbids the reset.
 */
bool icm42670p_prepare_mcu_reset(icm42670p_t *dev);
void icm42670p_set_async_io(icm42670p_t *dev,
                            const icm42670p_async_io_t *io);
/*
 * Must be installed while the device is OFF, before icm42670p_start().
 * External-CLKIN builds fail closed if the complete callback set is absent.
 */
bool icm42670p_set_external_clock_io(
    icm42670p_t *dev,
    const icm42670p_external_clock_io_t *io);
#if ICM42688_ENABLE_CHARACTERIZATION_OBSERVERS
void icm42670p_set_raw_batch_observer(icm42670p_t *dev,
                                      icm42670p_raw_batch_observer_t observer,
                                      void *user);
void icm42670p_set_config_snapshot_observer(
    icm42670p_t *dev,
    icm42670p_config_snapshot_observer_t observer,
    void *user);
void icm42670p_set_acquisition_startup_observer(
    icm42670p_t *dev,
    icm42670p_acquisition_startup_observer_t observer,
    void *user);
/*
 * Captures the side-effect-safe qualification ranges after the raw producer
 * has been detached. INT_STATUS (bank 0, 0x2d) is supplied from the final
 * logged combined INT_STATUS/FIFO_COUNT/FIFO_DATA transaction because a
 * direct read would clear interrupt state. BUSY is retryable; other failures
 * are terminal for qualification evidence.
 */
icm42670p_capture_snapshot_result_t
icm42670p_capture_end_register_snapshot(
    icm42670p_t *dev,
    const icm42670p_int_status_observation_t *int_status);
void icm42670p_set_self_test_observer(
    icm42670p_t *dev,
    icm42670p_self_test_observer_t observer,
    void *user);
#endif
void icm42670p_get_self_test_status(
    const icm42670p_t *dev,
    icm42670p_self_test_status_t *status);
/*
 * Supplies the MCU timestamp captured at the interrupt which triggered the
 * next FIFO transaction. The driver keeps this batch anchor distinct from
 * DMA completion time; both are copied into every decoded sample.
 *
 * data_ready_event_count is the number of physical UI_DRDY edges represented
 * by the captured timestamp. Pass zero for an MCU timer, watchdog fallback,
 * FIFO-threshold interrupt, or any other source. The driver marks the anchor
 * as a sensor-edge batch-end timestamp only when this count exactly matches
 * the authoritative decoded FIFO batch count.
 */
void icm42670p_set_irq_timestamp_us(icm42670p_t *dev,
                                    uint32_t irq_timestamp_us,
                                    bool timestamp_valid,
                                    uint32_t data_ready_event_count);
bool icm42670p_service_pending(const icm42670p_t *dev);
bool icm42670p_service_ready(const icm42670p_t *dev);
bool icm42670p_poll(icm42670p_t *dev);
void icm42670p_get_sample(const icm42670p_t *dev, icm42670p_sample_t *sample);
bool icm42670p_pop_sample(icm42670p_t *dev, icm42670p_sample_t *sample);
void icm42670p_get_profile(const icm42670p_t *dev, icm42670p_profile_t *profile);
void icm42670p_reset_profile(icm42670p_t *dev);
uint8_t icm42670p_read_reg(icm42670p_t *dev, uint8_t reg);
void icm42670p_write_reg(icm42670p_t *dev, uint8_t reg, uint8_t value);

#ifdef __cplusplus
}
#endif

#endif
