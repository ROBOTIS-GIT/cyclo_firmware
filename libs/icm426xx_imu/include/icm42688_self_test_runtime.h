/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bounded, nonblocking ICM-42688-P self-test sequencer.
 */

#ifndef ICM42688_SELF_TEST_RUNTIME_H
#define ICM42688_SELF_TEST_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "icm42688_self_test_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ICM42688_SELF_TEST_SAVED_REGISTER_COUNT 9u
#define ICM42688_SELF_TEST_MAX_CAPTURE_ATTEMPTS 300u

/*
 * A sample callback represents one bounded attempt to obtain one 16-bit UI
 * sample for the requested sensor. It must not wait for DRDY. VALID must mean
 * that a newly asserted DRDY was consumed; a duplicate or stale sample must
 * never be reported as valid. NOT_READY is expected and consumes one of the
 * 300 bounded attempts.
 */
typedef enum {
    ICM42688_SELF_TEST_SAMPLE_VALID = 0,
    ICM42688_SELF_TEST_SAMPLE_NOT_READY,
    ICM42688_SELF_TEST_SAMPLE_INVALID,
    ICM42688_SELF_TEST_SAMPLE_IO_ERROR,
} icm42688_self_test_sample_status_t;

typedef bool (*icm42688_self_test_read_register_t)(
    void *user, uint8_t bank, uint8_t reg, uint8_t *value);
typedef bool (*icm42688_self_test_write_register_t)(
    void *user, uint8_t bank, uint8_t reg, uint8_t value);
typedef icm42688_self_test_sample_status_t
(*icm42688_self_test_read_ui_sample_t)(
    void *user, icm42688_self_test_capture_id_t capture, int16_t sample[3]);
typedef bool (*icm42688_self_test_fifo_flush_t)(void *user);
/* The unsigned millisecond clock must be monotonic; uint32_t wrap is allowed. */
typedef uint32_t (*icm42688_self_test_now_ms_t)(void *user);

typedef struct {
    icm42688_self_test_read_register_t read_register;
    icm42688_self_test_write_register_t write_register;
    icm42688_self_test_read_ui_sample_t read_ui_sample;
    icm42688_self_test_fifo_flush_t fifo_flush;
    icm42688_self_test_now_ms_t now_ms;
    void *user;
} icm42688_self_test_runtime_io_t;

typedef enum {
    ICM42688_SELF_TEST_RUNTIME_IDLE = 0,
    ICM42688_SELF_TEST_RUNTIME_SAVE_REGISTERS,
    ICM42688_SELF_TEST_RUNTIME_READ_OTP,
    ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO,
    ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE,
    ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_BASELINE,
    ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_OFF,
    ICM42688_SELF_TEST_RUNTIME_ENABLE_GYRO_ST,
    ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_ST,
    ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_ON,
    ICM42688_SELF_TEST_RUNTIME_DISABLE_GYRO_ST,
    ICM42688_SELF_TEST_RUNTIME_CONFIGURE_ACCEL,
    ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_BASELINE,
    ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_OFF,
    ICM42688_SELF_TEST_RUNTIME_ENABLE_ACCEL_ST,
    ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_ST,
    ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_ON,
    ICM42688_SELF_TEST_RUNTIME_EVALUATE,
    ICM42688_SELF_TEST_RUNTIME_RESTORE,
    ICM42688_SELF_TEST_RUNTIME_WAIT_RESTORE,
    ICM42688_SELF_TEST_RUNTIME_FLUSH_FIFO,
    ICM42688_SELF_TEST_RUNTIME_PASSED,
    ICM42688_SELF_TEST_RUNTIME_FAILED,
} icm42688_self_test_runtime_state_t;

typedef enum {
    ICM42688_SELF_TEST_RUNTIME_RESULT_NOT_STARTED = 0,
    ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING,
    ICM42688_SELF_TEST_RUNTIME_RESULT_PASS,
    ICM42688_SELF_TEST_RUNTIME_RESULT_LIMIT_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEOUT,
    ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_ACTIVE_ST_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_RESTORE_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_FIFO_FLUSH_FAILURE,
    ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEBASE_FAILURE,
} icm42688_self_test_runtime_result_t;

#define ICM42688_SELF_TEST_RUNTIME_FAULT_ACTIVE_ST       (UINT32_C(1) << 0)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_IO              (UINT32_C(1) << 1)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEOUT         (UINT32_C(1) << 2)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE  (UINT32_C(1) << 3)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_CORE            (UINT32_C(1) << 4)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_LIMIT           (UINT32_C(1) << 5)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_RESTORE         (UINT32_C(1) << 6)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_FIFO_FLUSH      (UINT32_C(1) << 7)
#define ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE        (UINT32_C(1) << 8)

typedef enum {
    ICM42688_SELF_TEST_RUNTIME_STEP_IDLE = 0,
    ICM42688_SELF_TEST_RUNTIME_STEP_WAITING,
    ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED,
    ICM42688_SELF_TEST_RUNTIME_STEP_IO,
    ICM42688_SELF_TEST_RUNTIME_STEP_TERMINAL,
    ICM42688_SELF_TEST_RUNTIME_STEP_INVALID,
} icm42688_self_test_runtime_step_result_t;

typedef struct {
    uint32_t reset_generation;
    icm42688_self_test_runtime_result_t result;
    uint32_t fault_flags;
    bool evaluation_passed;
    bool restore_succeeded;
    bool fifo_flushed;
    uint16_t capture_attempts[ICM42688_SELF_TEST_CAPTURE_COUNT];
    icm42688_self_test_core_t core;
    icm42688_self_test_otp_codes_t otp_codes;
    icm42688_self_test_report_t report;
} icm42688_self_test_runtime_evidence_t;

/*
 * Fixed-allocation state. Callers allocate this object statically or on their
 * own stack and must not modify fields while a run is active.
 *
 * INTF_CONFIG1 is intentionally saved and restored without an intermediate
 * self-test write. Public ICM-42688-P documentation does not define a distinct
 * self-test value for it, so inventing one would be unsafe. The production
 * configuration path owns AFSR/clock selection and physical readback.
 */
typedef struct {
    icm42688_self_test_runtime_io_t io;
    icm42688_self_test_runtime_state_t state;
    icm42688_self_test_runtime_evidence_t evidence;
    uint8_t saved_registers[ICM42688_SELF_TEST_SAVED_REGISTER_COUNT];
    uint16_t saved_register_mask;
    uint8_t operation_index;
    uint8_t stimulus_write_count;
    uint8_t restore_index;
    icm42688_self_test_capture_id_t active_capture;
    uint32_t wait_started_ms;
    uint32_t capture_started_ms;
    uint32_t last_attempt_ms;
    uint32_t last_now_ms;
    bool have_last_attempt;
    bool have_last_now;
    bool initialized;
} icm42688_self_test_runtime_t;

/*
 * Initializes a runtime and copies the callback table. All callbacks are
 * required. At most one read/write/sample/flush callback is invoked by each
 * subsequent step call; now_ms is a timebase query and is not an I/O action.
 */
bool icm42688_self_test_runtime_init(
    icm42688_self_test_runtime_t *runtime,
    const icm42688_self_test_runtime_io_t *io);

/*
 * Starts a new run and binds all resulting evidence to reset_generation.
 * A completed object may be started again; an active object may not.
 */
bool icm42688_self_test_runtime_start(
    icm42688_self_test_runtime_t *runtime, uint32_t reset_generation);

icm42688_self_test_runtime_step_result_t
icm42688_self_test_runtime_step(icm42688_self_test_runtime_t *runtime);

bool icm42688_self_test_runtime_is_terminal(
    const icm42688_self_test_runtime_t *runtime);

const icm42688_self_test_runtime_evidence_t *
icm42688_self_test_runtime_evidence(
    const icm42688_self_test_runtime_t *runtime);

#ifdef __cplusplus
}
#endif

#endif
