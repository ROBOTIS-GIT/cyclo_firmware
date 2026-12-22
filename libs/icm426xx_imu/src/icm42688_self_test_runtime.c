/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_self_test_runtime.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#define BANK0 UINT8_C(0)
#define BANK1 UINT8_C(1)
#define BANK2 UINT8_C(2)

#define REG_INTF_CONFIG1       UINT8_C(0x4d)
#define REG_PWR_MGMT0          UINT8_C(0x4e)
#define REG_GYRO_CONFIG0       UINT8_C(0x4f)
#define REG_ACCEL_CONFIG0      UINT8_C(0x50)
#define REG_GYRO_CONFIG1       UINT8_C(0x51)
#define REG_GYRO_ACCEL_CONFIG0 UINT8_C(0x52)
#define REG_ACCEL_CONFIG1      UINT8_C(0x53)
#define REG_FIFO_CONFIG1       UINT8_C(0x5f)
#define REG_SELF_TEST_CONFIG   UINT8_C(0x70)

#define SELF_TEST_ACTIVE_MASK UINT8_C(0x7f)
#define GYRO_SELF_TEST_ENABLE UINT8_C(0x07)
#define ACCEL_SELF_TEST_ENABLE UINT8_C(0x78)

#define GYRO_BASELINE_WAIT_MS UINT32_C(60)
#define GYRO_LN_REGISTER_FENCE_TICKS UINT32_C(2)
#define GYRO_ST_WAIT_MS       UINT32_C(200)
#define ACCEL_BASELINE_WAIT_MS UINT32_C(25)
#define ACCEL_ST_WAIT_MS       UINT32_C(25)
#define RESTORE_WAIT_MS        UINT32_C(200)
#define ATTEMPT_PERIOD_MS       UINT32_C(1)
#define CAPTURE_DEADLINE_MS     UINT32_C(300)

enum {
    SAVE_INTF_CONFIG1 = 0,
    SAVE_PWR_MGMT0,
    SAVE_ACCEL_CONFIG0,
    SAVE_ACCEL_CONFIG1,
    SAVE_GYRO_CONFIG0,
    SAVE_GYRO_CONFIG1,
    SAVE_GYRO_ACCEL_CONFIG0,
    SAVE_FIFO_CONFIG1,
    SAVE_SELF_TEST_CONFIG,
};

typedef struct {
    uint8_t bank;
    uint8_t reg;
} register_address_t;

typedef struct {
    uint8_t saved_index;
    uint8_t reg;
} restore_register_t;

static const register_address_t saved_register_addresses[] = {
    {BANK0, REG_INTF_CONFIG1},
    {BANK0, REG_PWR_MGMT0},
    {BANK0, REG_ACCEL_CONFIG0},
    {BANK0, REG_ACCEL_CONFIG1},
    {BANK0, REG_GYRO_CONFIG0},
    {BANK0, REG_GYRO_CONFIG1},
    {BANK0, REG_GYRO_ACCEL_CONFIG0},
    {BANK0, REG_FIFO_CONFIG1},
    {BANK0, REG_SELF_TEST_CONFIG},
};

static const register_address_t otp_register_addresses[] = {
    {ICM42688_SELF_TEST_GYRO_OTP_BANK,
     ICM42688_SELF_TEST_GYRO_OTP_REG_X},
    {ICM42688_SELF_TEST_GYRO_OTP_BANK,
     ICM42688_SELF_TEST_GYRO_OTP_REG_Y},
    {ICM42688_SELF_TEST_GYRO_OTP_BANK,
     ICM42688_SELF_TEST_GYRO_OTP_REG_Z},
    {ICM42688_SELF_TEST_ACCEL_OTP_BANK,
     ICM42688_SELF_TEST_ACCEL_OTP_REG_X},
    {ICM42688_SELF_TEST_ACCEL_OTP_BANK,
     ICM42688_SELF_TEST_ACCEL_OTP_REG_Y},
    {ICM42688_SELF_TEST_ACCEL_OTP_BANK,
     ICM42688_SELF_TEST_ACCEL_OTP_REG_Z},
};

/* TDK's required restore order, deliberately independent of save order. */
static const restore_register_t restore_registers[] = {
    {SAVE_SELF_TEST_CONFIG, REG_SELF_TEST_CONFIG},
    {SAVE_INTF_CONFIG1, REG_INTF_CONFIG1},
    {SAVE_PWR_MGMT0, REG_PWR_MGMT0},
    {SAVE_ACCEL_CONFIG0, REG_ACCEL_CONFIG0},
    {SAVE_ACCEL_CONFIG1, REG_ACCEL_CONFIG1},
    {SAVE_GYRO_CONFIG0, REG_GYRO_CONFIG0},
    {SAVE_GYRO_CONFIG1, REG_GYRO_CONFIG1},
    {SAVE_FIFO_CONFIG1, REG_FIFO_CONFIG1},
    {SAVE_GYRO_ACCEL_CONFIG0, REG_GYRO_ACCEL_CONFIG0},
};

_Static_assert(
    sizeof(saved_register_addresses) / sizeof(saved_register_addresses[0]) ==
        ICM42688_SELF_TEST_SAVED_REGISTER_COUNT,
    "saved register count mismatch");
_Static_assert(
    sizeof(restore_registers) / sizeof(restore_registers[0]) ==
        ICM42688_SELF_TEST_SAVED_REGISTER_COUNT,
    "restore register count mismatch");

static bool is_active_state(icm42688_self_test_runtime_state_t state)
{
    return state >= ICM42688_SELF_TEST_RUNTIME_SAVE_REGISTERS &&
           state <= ICM42688_SELF_TEST_RUNTIME_FLUSH_FIFO;
}

static bool elapsed(uint32_t now, uint32_t start, uint32_t duration)
{
    return (uint32_t)(now - start) >= duration;
}

static void begin_restore(icm42688_self_test_runtime_t *runtime)
{
    runtime->state = ICM42688_SELF_TEST_RUNTIME_RESTORE;
    runtime->restore_index = 0u;
    runtime->evidence.restore_succeeded = true;
}

static void record_failure(
    icm42688_self_test_runtime_t *runtime,
    icm42688_self_test_runtime_result_t result,
    uint32_t fault)
{
    runtime->evidence.fault_flags |= fault;
    if (runtime->evidence.result ==
        ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING) {
        runtime->evidence.result = result;
    }
}

static void fail_and_restore(
    icm42688_self_test_runtime_t *runtime,
    icm42688_self_test_runtime_result_t result,
    uint32_t fault)
{
    record_failure(runtime, result, fault);
    begin_restore(runtime);
}

static void start_wait(icm42688_self_test_runtime_t *runtime,
                       icm42688_self_test_runtime_state_t state,
                       uint32_t now)
{
    runtime->wait_started_ms = now;
    runtime->state = state;
}

static void start_capture(icm42688_self_test_runtime_t *runtime,
                          icm42688_self_test_capture_id_t capture,
                          icm42688_self_test_runtime_state_t state,
                          uint32_t now)
{
    runtime->active_capture = capture;
    runtime->capture_started_ms = now;
    runtime->last_attempt_ms = now;
    runtime->have_last_attempt = false;
    runtime->state = state;
}

static bool write_register(icm42688_self_test_runtime_t *runtime,
                           uint8_t reg, uint8_t value)
{
    return runtime->io.write_register(runtime->io.user, BANK0, reg, value);
}

static uint8_t gyro_config_value(
    const icm42688_self_test_runtime_t *runtime, uint8_t index,
    uint8_t *reg)
{
    switch (index) {
    case 0u:
        *reg = REG_FIFO_CONFIG1;
        return 0u;
    case 1u:
        *reg = REG_PWR_MGMT0;
        return UINT8_C(0x0f);
    case 2u:
        *reg = REG_GYRO_CONFIG0;
        return UINT8_C(0x66);
    case 3u:
        *reg = REG_GYRO_CONFIG1;
        return (uint8_t)(
            (runtime->saved_registers[SAVE_GYRO_CONFIG1] &
             (uint8_t)~UINT8_C(0x0c)) |
            UINT8_C(0x08));
    default:
        *reg = REG_GYRO_ACCEL_CONFIG0;
        return (uint8_t)(
            (runtime->saved_registers[SAVE_GYRO_ACCEL_CONFIG0] &
             UINT8_C(0xf0)) |
            UINT8_C(0x04));
    }
}

static uint8_t accel_config_value(
    const icm42688_self_test_runtime_t *runtime, uint8_t index,
    uint8_t *reg)
{
    switch (index) {
    case 0u:
        *reg = REG_ACCEL_CONFIG0;
        return UINT8_C(0x66);
    case 1u:
        *reg = REG_ACCEL_CONFIG1;
        return (uint8_t)(
            (runtime->saved_registers[SAVE_ACCEL_CONFIG1] &
             (uint8_t)~UINT8_C(0x18)) |
            UINT8_C(0x10));
    default:
        *reg = REG_GYRO_ACCEL_CONFIG0;
        return UINT8_C(0x44);
    }
}

static icm42688_self_test_runtime_step_result_t
capture_step(icm42688_self_test_runtime_t *runtime, uint32_t now,
             icm42688_self_test_runtime_state_t next_state)
{
    int16_t sample[ICM42688_SELF_TEST_AXIS_COUNT] = {0, 0, 0};
    int64_t sample_i64[ICM42688_SELF_TEST_AXIS_COUNT];
    icm42688_self_test_sample_status_t sample_status;
    uint16_t *attempts;

    if (runtime->active_capture >= ICM42688_SELF_TEST_CAPTURE_COUNT) {
        fail_and_restore(runtime,
                         ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                         ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
    }
    attempts =
        &runtime->evidence.capture_attempts[runtime->active_capture];

    if (elapsed(now, runtime->capture_started_ms,
                CAPTURE_DEADLINE_MS + 1u) ||
        *attempts >= ICM42688_SELF_TEST_MAX_CAPTURE_ATTEMPTS) {
        fail_and_restore(runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEOUT,
                         ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEOUT);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
    }
    if (runtime->have_last_attempt &&
        !elapsed(now, runtime->last_attempt_ms, ATTEMPT_PERIOD_MS)) {
        return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
    }

    sample_status = runtime->io.read_ui_sample(
        runtime->io.user, runtime->active_capture, sample);
    runtime->have_last_attempt = true;
    runtime->last_attempt_ms = now;
    ++(*attempts);

    if (sample_status == ICM42688_SELF_TEST_SAMPLE_NOT_READY) {
        if (*attempts >= ICM42688_SELF_TEST_MAX_CAPTURE_ATTEMPTS) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEOUT,
                ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEOUT);
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }
    if (sample_status == ICM42688_SELF_TEST_SAMPLE_IO_ERROR) {
        fail_and_restore(runtime,
                         ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                         ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }
    if (sample_status == ICM42688_SELF_TEST_SAMPLE_INVALID) {
        fail_and_restore(
            runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE,
            ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }
    if (sample_status != ICM42688_SELF_TEST_SAMPLE_VALID) {
        fail_and_restore(
            runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE,
            ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }
    for (uint8_t axis = 0u; axis < ICM42688_SELF_TEST_AXIS_COUNT; ++axis) {
        if (sample[axis] == INT16_MIN) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        sample_i64[axis] = sample[axis];
    }
    if (!icm42688_self_test_capture_add_i64(
            &runtime->evidence.core, runtime->active_capture, sample_i64)) {
        fail_and_restore(runtime,
                         ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                         ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }
    if (runtime->evidence.core.capture[runtime->active_capture].sample_count ==
        ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE) {
        runtime->operation_index = 0u;
        runtime->stimulus_write_count = 0u;
        runtime->state = next_state;
    }
    return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
}

bool icm42688_self_test_runtime_init(
    icm42688_self_test_runtime_t *runtime,
    const icm42688_self_test_runtime_io_t *io)
{
    if (runtime == NULL || io == NULL || io->read_register == NULL ||
        io->write_register == NULL || io->read_ui_sample == NULL ||
        io->fifo_flush == NULL || io->now_ms == NULL) {
        return false;
    }
    memset(runtime, 0, sizeof(*runtime));
    runtime->io = *io;
    runtime->state = ICM42688_SELF_TEST_RUNTIME_IDLE;
    runtime->evidence.result =
        ICM42688_SELF_TEST_RUNTIME_RESULT_NOT_STARTED;
    runtime->evidence.report.code = ICM42688_SELF_TEST_RESULT_NULL;
    runtime->initialized = true;
    return true;
}

bool icm42688_self_test_runtime_start(
    icm42688_self_test_runtime_t *runtime, uint32_t reset_generation)
{
    icm42688_self_test_runtime_io_t io;

    if (runtime == NULL || !runtime->initialized ||
        is_active_state(runtime->state)) {
        return false;
    }
    io = runtime->io;
    memset(runtime, 0, sizeof(*runtime));
    runtime->io = io;
    runtime->initialized = true;
    runtime->state = ICM42688_SELF_TEST_RUNTIME_SAVE_REGISTERS;
    runtime->evidence.reset_generation = reset_generation;
    runtime->evidence.result = ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING;
    runtime->evidence.report.code =
        ICM42688_SELF_TEST_RESULT_INCOMPLETE;
    icm42688_self_test_core_init(&runtime->evidence.core);
    return true;
}

icm42688_self_test_runtime_step_result_t
icm42688_self_test_runtime_step(icm42688_self_test_runtime_t *runtime)
{
    uint32_t now;

    if (runtime == NULL || !runtime->initialized) {
        return ICM42688_SELF_TEST_RUNTIME_STEP_INVALID;
    }
    if (runtime->state == ICM42688_SELF_TEST_RUNTIME_IDLE) {
        return ICM42688_SELF_TEST_RUNTIME_STEP_IDLE;
    }
    if (runtime->state == ICM42688_SELF_TEST_RUNTIME_PASSED ||
        runtime->state == ICM42688_SELF_TEST_RUNTIME_FAILED) {
        return ICM42688_SELF_TEST_RUNTIME_STEP_TERMINAL;
    }
    now = runtime->io.now_ms(runtime->io.user);
    if (runtime->have_last_now &&
        ((runtime->evidence.fault_flags &
          ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE) == 0u ||
         runtime->state ==
             ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE) &&
        (uint32_t)(now - runtime->last_now_ms) > (uint32_t)INT32_MAX) {
        runtime->last_now_ms = now;
        if (runtime->state ==
            ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE) {
            /*
             * Do not enter restore yet: its first callback could write a
             * register inside the mandatory quiet interval. Restart the
             * conservative fence from the newly observed clock value and
             * restore only after two trustworthy tick transitions.
             */
            record_failure(
                runtime,
                ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEBASE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE);
            runtime->wait_started_ms = now;
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        fail_and_restore(
            runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEBASE_FAILURE,
            ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
    }
    runtime->last_now_ms = now;
    runtime->have_last_now = true;

    switch (runtime->state) {
    case ICM42688_SELF_TEST_RUNTIME_SAVE_REGISTERS: {
        const uint8_t index = runtime->operation_index;
        register_address_t address;
        uint8_t value = 0u;

        if (index >= ICM42688_SELF_TEST_SAVED_REGISTER_COUNT) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        address = saved_register_addresses[index];
        if (!runtime->io.read_register(runtime->io.user, address.bank,
                                       address.reg, &value)) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        runtime->saved_registers[index] = value;
        runtime->saved_register_mask |=
            (uint16_t)(UINT16_C(1) << index);
        ++runtime->operation_index;
        if (runtime->operation_index >=
            ICM42688_SELF_TEST_SAVED_REGISTER_COUNT) {
            runtime->operation_index = 0u;
            if ((runtime->saved_registers[SAVE_SELF_TEST_CONFIG] &
                 SELF_TEST_ACTIVE_MASK) != 0u) {
                fail_and_restore(
                    runtime,
                    ICM42688_SELF_TEST_RUNTIME_RESULT_ACTIVE_ST_FAILURE,
                    ICM42688_SELF_TEST_RUNTIME_FAULT_ACTIVE_ST);
            } else {
                runtime->state = ICM42688_SELF_TEST_RUNTIME_READ_OTP;
            }
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }

    case ICM42688_SELF_TEST_RUNTIME_READ_OTP: {
        const uint8_t index = runtime->operation_index;
        register_address_t address;
        uint8_t value = 0u;

        if (index >= 2u * ICM42688_SELF_TEST_AXIS_COUNT) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        address = otp_register_addresses[index];
        if (!runtime->io.read_register(runtime->io.user, address.bank,
                                       address.reg, &value)) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        if (index < ICM42688_SELF_TEST_AXIS_COUNT) {
            runtime->evidence.otp_codes.gyro[index] = value;
        } else {
            runtime->evidence.otp_codes.accel[
                index - ICM42688_SELF_TEST_AXIS_COUNT] = value;
        }
        ++runtime->operation_index;
        if (runtime->operation_index >=
            2u * ICM42688_SELF_TEST_AXIS_COUNT) {
            runtime->operation_index = 0u;
            runtime->state =
                ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO;
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }

    case ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO: {
        uint8_t reg = 0u;
        uint8_t value;
        bool write_succeeded;

        if (runtime->operation_index >= 5u) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        value =
            gyro_config_value(runtime, runtime->operation_index, &reg);
        write_succeeded = write_register(runtime, reg, value);
        if (runtime->operation_index == 1u) {
            /*
             * PWR_MGMT0 changes the gyro from OFF to low-noise mode. TDK
             * requires a quiet interval before the following configuration
             * write. Treat an I/O error as possibly having reached the
             * device, so even its cleanup path observes the same fence.
             */
            if (!write_succeeded) {
                record_failure(
                    runtime,
                    ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                    ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            }
            runtime->operation_index = 2u;
            start_wait(
                runtime,
                ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE, now);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        if (!write_succeeded) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        ++runtime->operation_index;
        if (runtime->operation_index >= 5u) {
            runtime->operation_index = 0u;
            start_wait(
                runtime,
                ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_BASELINE, now);
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }

    case ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE:
        if (runtime->operation_index != 2u) {
            /*
             * Fail closed without issuing a cleanup write inside the fence.
             * The next step may begin restore only after the quiet interval.
             */
            record_failure(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
        }
        if (!elapsed(now, runtime->wait_started_ms,
                     GYRO_LN_REGISTER_FENCE_TICKS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        if (runtime->evidence.result !=
                ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING ||
            runtime->evidence.fault_flags != 0u) {
            begin_restore(runtime);
        } else {
            runtime->state =
                ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO;
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_BASELINE:
        if (!elapsed(now, runtime->wait_started_ms,
                     GYRO_BASELINE_WAIT_MS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        start_capture(runtime, ICM42688_SELF_TEST_GYRO_OFF,
                      ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_OFF, now);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_OFF:
        return capture_step(
            runtime, now, ICM42688_SELF_TEST_RUNTIME_ENABLE_GYRO_ST);

    case ICM42688_SELF_TEST_RUNTIME_ENABLE_GYRO_ST:
        if (!write_register(
                runtime, REG_SELF_TEST_CONFIG,
                (uint8_t)(
                    runtime->saved_registers[SAVE_SELF_TEST_CONFIG] |
                    GYRO_SELF_TEST_ENABLE))) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        ++runtime->stimulus_write_count;
        if (runtime->stimulus_write_count >= 2u) {
            runtime->stimulus_write_count = 0u;
            start_wait(runtime,
                       ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_ST, now);
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;

    case ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_ST:
        if (!elapsed(now, runtime->wait_started_ms, GYRO_ST_WAIT_MS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        start_capture(runtime, ICM42688_SELF_TEST_GYRO_ON,
                      ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_ON, now);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_CAPTURE_GYRO_ON:
        return capture_step(
            runtime, now, ICM42688_SELF_TEST_RUNTIME_DISABLE_GYRO_ST);

    case ICM42688_SELF_TEST_RUNTIME_DISABLE_GYRO_ST:
        if (!write_register(
                runtime, REG_SELF_TEST_CONFIG,
                runtime->saved_registers[SAVE_SELF_TEST_CONFIG])) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        runtime->operation_index = 0u;
        runtime->state = ICM42688_SELF_TEST_RUNTIME_CONFIGURE_ACCEL;
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;

    case ICM42688_SELF_TEST_RUNTIME_CONFIGURE_ACCEL: {
        uint8_t reg = 0u;
        uint8_t value;

        if (runtime->operation_index >= 3u) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        value =
            accel_config_value(runtime, runtime->operation_index, &reg);
        if (!write_register(runtime, reg, value)) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        ++runtime->operation_index;
        if (runtime->operation_index >= 3u) {
            runtime->operation_index = 0u;
            start_wait(
                runtime,
                ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_BASELINE, now);
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
    }

    case ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_BASELINE:
        if (!elapsed(now, runtime->wait_started_ms,
                     ACCEL_BASELINE_WAIT_MS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        start_capture(runtime, ICM42688_SELF_TEST_ACCEL_OFF,
                      ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_OFF, now);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_OFF:
        return capture_step(
            runtime, now, ICM42688_SELF_TEST_RUNTIME_ENABLE_ACCEL_ST);

    case ICM42688_SELF_TEST_RUNTIME_ENABLE_ACCEL_ST:
        if (!write_register(
                runtime, REG_SELF_TEST_CONFIG,
                (uint8_t)(
                    runtime->saved_registers[SAVE_SELF_TEST_CONFIG] |
                    ACCEL_SELF_TEST_ENABLE))) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO);
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        ++runtime->stimulus_write_count;
        if (runtime->stimulus_write_count >= 2u) {
            runtime->stimulus_write_count = 0u;
            start_wait(runtime,
                       ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_ST, now);
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_IO;

    case ICM42688_SELF_TEST_RUNTIME_WAIT_ACCEL_ST:
        if (!elapsed(now, runtime->wait_started_ms, ACCEL_ST_WAIT_MS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        start_capture(runtime, ICM42688_SELF_TEST_ACCEL_ON,
                      ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_ON, now);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_CAPTURE_ACCEL_ON:
        return capture_step(
            runtime, now, ICM42688_SELF_TEST_RUNTIME_EVALUATE);

    case ICM42688_SELF_TEST_RUNTIME_EVALUATE:
        runtime->evidence.evaluation_passed =
            icm42688_self_test_evaluate(
                &runtime->evidence.core, &runtime->evidence.otp_codes,
                &runtime->evidence.report);
        if (!runtime->evidence.evaluation_passed) {
            if (runtime->evidence.report.code ==
                ICM42688_SELF_TEST_RESULT_LIMIT_FAILURE) {
                runtime->evidence.result =
                    ICM42688_SELF_TEST_RUNTIME_RESULT_LIMIT_FAILURE;
                runtime->evidence.fault_flags |=
                    ICM42688_SELF_TEST_RUNTIME_FAULT_LIMIT;
            } else {
                runtime->evidence.result =
                    ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE;
                runtime->evidence.fault_flags |=
                    ICM42688_SELF_TEST_RUNTIME_FAULT_CORE;
            }
        }
        begin_restore(runtime);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_RESTORE:
        if (runtime->restore_index >
            ICM42688_SELF_TEST_SAVED_REGISTER_COUNT) {
            fail_and_restore(
                runtime, ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        while (runtime->restore_index <
               ICM42688_SELF_TEST_SAVED_REGISTER_COUNT) {
            const restore_register_t restore =
                restore_registers[runtime->restore_index];
            const uint16_t mask =
                (uint16_t)(UINT16_C(1) << restore.saved_index);

            ++runtime->restore_index;
            if ((runtime->saved_register_mask & mask) == 0u) {
                continue;
            }
            if (!write_register(
                    runtime, restore.reg,
                    runtime->saved_registers[restore.saved_index])) {
                runtime->evidence.restore_succeeded = false;
                runtime->evidence.fault_flags |=
                    ICM42688_SELF_TEST_RUNTIME_FAULT_IO |
                    ICM42688_SELF_TEST_RUNTIME_FAULT_RESTORE;
                if (runtime->evidence.result ==
                    ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING) {
                    runtime->evidence.result =
                        ICM42688_SELF_TEST_RUNTIME_RESULT_RESTORE_FAILURE;
                }
            }
            if (runtime->restore_index >=
                ICM42688_SELF_TEST_SAVED_REGISTER_COUNT) {
                start_wait(
                    runtime,
                    ICM42688_SELF_TEST_RUNTIME_WAIT_RESTORE, now);
            }
            return ICM42688_SELF_TEST_RUNTIME_STEP_IO;
        }
        start_wait(runtime, ICM42688_SELF_TEST_RUNTIME_WAIT_RESTORE, now);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_WAIT_RESTORE:
        if ((runtime->evidence.fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE) != 0u) {
            runtime->state = ICM42688_SELF_TEST_RUNTIME_FLUSH_FIFO;
            return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
        }
        if (!elapsed(now, runtime->wait_started_ms, RESTORE_WAIT_MS)) {
            return ICM42688_SELF_TEST_RUNTIME_STEP_WAITING;
        }
        runtime->state = ICM42688_SELF_TEST_RUNTIME_FLUSH_FIFO;
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;

    case ICM42688_SELF_TEST_RUNTIME_FLUSH_FIFO:
        runtime->evidence.fifo_flushed =
            runtime->io.fifo_flush(runtime->io.user);
        if (!runtime->evidence.fifo_flushed) {
            runtime->evidence.fault_flags |=
                ICM42688_SELF_TEST_RUNTIME_FAULT_IO |
                ICM42688_SELF_TEST_RUNTIME_FAULT_FIFO_FLUSH;
            if (runtime->evidence.result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING) {
                runtime->evidence.result =
                    ICM42688_SELF_TEST_RUNTIME_RESULT_FIFO_FLUSH_FAILURE;
            }
        }
        if (runtime->evidence.result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING &&
            runtime->evidence.evaluation_passed &&
            runtime->evidence.restore_succeeded &&
            runtime->evidence.fifo_flushed &&
            runtime->evidence.fault_flags == 0u) {
            runtime->evidence.result =
                ICM42688_SELF_TEST_RUNTIME_RESULT_PASS;
            runtime->state = ICM42688_SELF_TEST_RUNTIME_PASSED;
        } else {
            if (runtime->evidence.result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_RUNNING) {
                runtime->evidence.result =
                    ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE;
                runtime->evidence.fault_flags |=
                    ICM42688_SELF_TEST_RUNTIME_FAULT_CORE;
            }
            runtime->state = ICM42688_SELF_TEST_RUNTIME_FAILED;
        }
        return ICM42688_SELF_TEST_RUNTIME_STEP_TERMINAL;

    default:
        if (runtime->evidence.result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_NOT_STARTED ||
            runtime->evidence.result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_PASS) {
            runtime->evidence.result =
                ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE;
        }
        fail_and_restore(runtime,
                         ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE,
                         ICM42688_SELF_TEST_RUNTIME_FAULT_CORE);
        return ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED;
    }
}

bool icm42688_self_test_runtime_is_terminal(
    const icm42688_self_test_runtime_t *runtime)
{
    return runtime != NULL &&
           (runtime->state == ICM42688_SELF_TEST_RUNTIME_PASSED ||
            runtime->state == ICM42688_SELF_TEST_RUNTIME_FAILED);
}

const icm42688_self_test_runtime_evidence_t *
icm42688_self_test_runtime_evidence(
    const icm42688_self_test_runtime_t *runtime)
{
    return runtime != NULL ? &runtime->evidence : NULL;
}
