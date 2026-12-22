/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm42688_self_test_runtime.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_BANKS 3u
#define TEST_REGISTERS 128u
#define TEST_LOG_CAPACITY 128u

#define REG_INTF_CONFIG1       0x4du
#define REG_PWR_MGMT0          0x4eu
#define REG_GYRO_CONFIG0       0x4fu
#define REG_ACCEL_CONFIG0      0x50u
#define REG_GYRO_CONFIG1       0x51u
#define REG_GYRO_ACCEL_CONFIG0 0x52u
#define REG_ACCEL_CONFIG1      0x53u
#define REG_FIFO_CONFIG1       0x5fu
#define REG_SELF_TEST_CONFIG   0x70u

typedef struct {
    uint32_t time_ms;
    uint8_t bank;
    uint8_t reg;
    uint8_t value;
    bool succeeded;
} write_log_t;

typedef struct {
    uint8_t registers[TEST_BANKS][TEST_REGISTERS];
    uint8_t initial_bank0[TEST_REGISTERS];
    uint32_t now_ms;
    uint32_t operations_this_step;
    uint32_t maximum_operations_per_step;
    uint32_t total_operations;
    uint32_t flush_time_ms;
    uint32_t first_sample_ms[ICM42688_SELF_TEST_CAPTURE_COUNT];
    uint16_t sample_calls[ICM42688_SELF_TEST_CAPTURE_COUNT];
    int16_t sample_value[ICM42688_SELF_TEST_CAPTURE_COUNT];
    icm42688_self_test_sample_status_t forced_sample_status;
    bool force_invalid_minimum;
    bool force_not_ready;
    bool flush_result;
    bool flush_called;
    bool fail_read_once;
    uint8_t fail_read_bank;
    uint8_t fail_read_reg;
    bool fail_write_once;
    uint8_t fail_write_reg;
    bool fail_write_only_during_restore;
    bool in_restore;
    write_log_t writes[TEST_LOG_CAPACITY];
    size_t write_count;
} fake_t;

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static void operation(fake_t *fake)
{
    ++fake->operations_this_step;
    ++fake->total_operations;
    if (fake->operations_this_step > fake->maximum_operations_per_step) {
        fake->maximum_operations_per_step = fake->operations_this_step;
    }
}

static bool fake_read_register(
    void *user, uint8_t bank, uint8_t reg, uint8_t *value)
{
    fake_t *fake = user;

    operation(fake);
    if (value == NULL || bank >= TEST_BANKS || reg >= TEST_REGISTERS) {
        return false;
    }
    if (fake->fail_read_once && bank == fake->fail_read_bank &&
        reg == fake->fail_read_reg) {
        fake->fail_read_once = false;
        return false;
    }
    *value = fake->registers[bank][reg];
    return true;
}

static bool fake_write_register(
    void *user, uint8_t bank, uint8_t reg, uint8_t value)
{
    fake_t *fake = user;
    bool succeeded = true;

    operation(fake);
    if (bank >= TEST_BANKS || reg >= TEST_REGISTERS) {
        return false;
    }
    if (fake->fail_write_once && reg == fake->fail_write_reg &&
        (!fake->fail_write_only_during_restore || fake->in_restore)) {
        fake->fail_write_once = false;
        succeeded = false;
    }
    require_true(fake->write_count < TEST_LOG_CAPACITY,
                 "write log capacity");
    fake->writes[fake->write_count++] = (write_log_t){
        .time_ms = fake->now_ms,
        .bank = bank,
        .reg = reg,
        .value = value,
        .succeeded = succeeded,
    };
    if (succeeded) {
        fake->registers[bank][reg] = value;
    }
    return succeeded;
}

static icm42688_self_test_sample_status_t fake_read_ui_sample(
    void *user, icm42688_self_test_capture_id_t capture, int16_t sample[3])
{
    fake_t *fake = user;

    operation(fake);
    require_true(capture < ICM42688_SELF_TEST_CAPTURE_COUNT,
                 "valid capture requested");
    if (fake->sample_calls[capture] == 0u) {
        fake->first_sample_ms[capture] = fake->now_ms;
    }
    ++fake->sample_calls[capture];
    if (fake->force_not_ready) {
        return ICM42688_SELF_TEST_SAMPLE_NOT_READY;
    }
    if (fake->forced_sample_status != ICM42688_SELF_TEST_SAMPLE_VALID) {
        return fake->forced_sample_status;
    }
    for (uint8_t axis = 0u; axis < 3u; ++axis) {
        sample[axis] = fake->sample_value[capture];
    }
    if (fake->force_invalid_minimum) {
        sample[0] = INT16_MIN;
        fake->force_invalid_minimum = false;
    }
    return ICM42688_SELF_TEST_SAMPLE_VALID;
}

static bool fake_fifo_flush(void *user)
{
    fake_t *fake = user;

    operation(fake);
    fake->flush_called = true;
    fake->flush_time_ms = fake->now_ms;
    return fake->flush_result;
}

static uint32_t fake_now_ms(void *user)
{
    const fake_t *fake = user;

    return fake->now_ms;
}

static icm42688_self_test_runtime_io_t make_io(fake_t *fake)
{
    const icm42688_self_test_runtime_io_t io = {
        .read_register = fake_read_register,
        .write_register = fake_write_register,
        .read_ui_sample = fake_read_ui_sample,
        .fifo_flush = fake_fifo_flush,
        .now_ms = fake_now_ms,
        .user = fake,
    };

    return io;
}

static void fake_init(fake_t *fake)
{
    memset(fake, 0, sizeof(*fake));
    fake->registers[0][REG_INTF_CONFIG1] = 0x51u;
    fake->registers[0][REG_PWR_MGMT0] = 0x2au;
    fake->registers[0][REG_ACCEL_CONFIG0] = 0x12u;
    fake->registers[0][REG_ACCEL_CONFIG1] = 0x34u;
    fake->registers[0][REG_GYRO_CONFIG0] = 0x56u;
    fake->registers[0][REG_GYRO_CONFIG1] = 0x78u;
    fake->registers[0][REG_GYRO_ACCEL_CONFIG0] = 0x9au;
    fake->registers[0][REG_FIFO_CONFIG1] = 0xbcu;
    fake->registers[0][REG_SELF_TEST_CONFIG] = 0x00u;
    memcpy(fake->initial_bank0, fake->registers[0],
           sizeof(fake->initial_bank0));
    fake->registers[1][ICM42688_SELF_TEST_GYRO_OTP_REG_X] = 1u;
    fake->registers[1][ICM42688_SELF_TEST_GYRO_OTP_REG_Y] = 1u;
    fake->registers[1][ICM42688_SELF_TEST_GYRO_OTP_REG_Z] = 1u;
    fake->registers[2][ICM42688_SELF_TEST_ACCEL_OTP_REG_X] = 1u;
    fake->registers[2][ICM42688_SELF_TEST_ACCEL_OTP_REG_Y] = 1u;
    fake->registers[2][ICM42688_SELF_TEST_ACCEL_OTP_REG_Z] = 1u;
    fake->sample_value[ICM42688_SELF_TEST_GYRO_OFF] = 0;
    fake->sample_value[ICM42688_SELF_TEST_GYRO_ON] = 2620;
    fake->sample_value[ICM42688_SELF_TEST_ACCEL_OFF] = 0;
    fake->sample_value[ICM42688_SELF_TEST_ACCEL_ON] = 2620;
    fake->forced_sample_status = ICM42688_SELF_TEST_SAMPLE_VALID;
    fake->flush_result = true;
}

static icm42688_self_test_runtime_step_result_t
run_one_step_without_time_advance(
    icm42688_self_test_runtime_t *runtime, fake_t *fake)
{
    icm42688_self_test_runtime_step_result_t result;

    fake->operations_this_step = 0u;
    fake->in_restore =
        runtime->state == ICM42688_SELF_TEST_RUNTIME_RESTORE;
    result = icm42688_self_test_runtime_step(runtime);
    require_true(fake->operations_this_step <= 1u,
                 "at most one I/O callback per step");
    return result;
}

static void run_one_step(
    icm42688_self_test_runtime_t *runtime, fake_t *fake)
{
    (void)run_one_step_without_time_advance(runtime, fake);
    ++fake->now_ms;
}

static void run_to_terminal(
    icm42688_self_test_runtime_t *runtime, fake_t *fake)
{
    uint32_t steps = 0u;

    while (!icm42688_self_test_runtime_is_terminal(runtime) &&
           steps < 5000u) {
        run_one_step(runtime, fake);
        ++steps;
    }
    require_true(icm42688_self_test_runtime_is_terminal(runtime),
                 "runtime reaches bounded terminal state");
}

static void run_to_state(
    icm42688_self_test_runtime_t *runtime, fake_t *fake,
    icm42688_self_test_runtime_state_t state)
{
    uint32_t steps = 0u;

    while (runtime->state != state &&
           !icm42688_self_test_runtime_is_terminal(runtime) &&
           steps < 1000u) {
        run_one_step(runtime, fake);
        ++steps;
    }
    require_true(runtime->state == state, "runtime reaches requested state");
}

static void require_bank0_restored(const fake_t *fake)
{
    static const uint8_t registers[] = {
        REG_INTF_CONFIG1,
        REG_PWR_MGMT0,
        REG_ACCEL_CONFIG0,
        REG_ACCEL_CONFIG1,
        REG_GYRO_CONFIG0,
        REG_GYRO_CONFIG1,
        REG_GYRO_ACCEL_CONFIG0,
        REG_FIFO_CONFIG1,
        REG_SELF_TEST_CONFIG,
    };

    for (size_t index = 0u;
         index < sizeof(registers) / sizeof(registers[0]); ++index) {
        const uint8_t reg = registers[index];
        require_true(fake->registers[0][reg] == fake->initial_bank0[reg],
                     "saved bank0 register restored");
    }
}

static size_t find_write(
    const fake_t *fake, uint8_t reg, uint8_t value, size_t occurrence)
{
    for (size_t index = 0u; index < fake->write_count; ++index) {
        if (fake->writes[index].reg == reg &&
            fake->writes[index].value == value) {
            if (occurrence == 0u) {
                return index;
            }
            --occurrence;
        }
    }
    require_true(false, "expected write exists");
    return 0u;
}

static uint32_t run_to_gyro_ln_fence(
    icm42688_self_test_runtime_t *runtime, fake_t *fake)
{
    uint32_t pwr_write_time;

    run_to_state(
        runtime, fake, ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO);
    run_one_step(runtime, fake);
    require_true(
        runtime->state ==
                ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO &&
            runtime->operation_index == 1u &&
            fake->writes[fake->write_count - 1u].reg ==
                REG_FIFO_CONFIG1,
        "FIFO disable remains first in gyro configuration order");

    pwr_write_time = fake->now_ms;
    run_one_step(runtime, fake);
    require_true(
        runtime->state ==
                ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE &&
            runtime->operation_index == 2u &&
            fake->writes[fake->write_count - 1u].reg == REG_PWR_MGMT0 &&
            fake->writes[fake->write_count - 1u].value == 0x0fu &&
            fake->writes[fake->write_count - 1u].time_ms ==
                pwr_write_time,
        "gyro OFF-to-LN write enters explicit register fence");
    return pwr_write_time;
}

static void test_gyro_ln_register_write_fence(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    icm42688_self_test_runtime_step_result_t step_result;
    uint32_t pwr_write_time;
    size_t fenced_write_count;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 100u),
                 "gyro fence runtime starts");
    pwr_write_time = run_to_gyro_ln_fence(&runtime, &fake);
    fenced_write_count = fake.write_count;

    /*
     * The first observed tick can occur immediately after PWR_MGMT0 was
     * written. It therefore cannot prove one complete millisecond of quiet.
     */
    require_true(fake.now_ms == pwr_write_time + 1u,
                 "test begins at first tick boundary");
    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            runtime.state ==
                ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE &&
            fake.write_count == fenced_write_count,
        "one tick boundary performs no register write");
    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            fake.write_count == fenced_write_count,
        "repeated polling within first tick performs no register write");

    fake.now_ms = pwr_write_time + 2u;
    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            runtime.state ==
                ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO &&
            fake.write_count == fenced_write_count,
        "second tick ends fence without same-step register write");

    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_IO &&
            fake.write_count == fenced_write_count + 1u &&
            fake.writes[fenced_write_count].reg == REG_GYRO_CONFIG0 &&
            (uint32_t)(fake.writes[fenced_write_count].time_ms -
                       pwr_write_time) >= 2u,
        "gyro configuration resumes only after two ticks");
    run_to_terminal(&runtime, &fake);
    require_true(
        runtime.state == ICM42688_SELF_TEST_RUNTIME_PASSED,
        "normal fenced runtime still passes");
}

static void test_gyro_ln_register_write_fence_wrap(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    icm42688_self_test_runtime_step_result_t step_result;
    size_t fenced_write_count;

    fake_init(&fake);
    /*
     * Save+OTP uses 15 bounded steps. This places FIFO_CONFIG1 at MAX-1 and
     * the OFF-to-LN PWR_MGMT0 write exactly at UINT32_MAX.
     */
    fake.now_ms = UINT32_MAX - 16u;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 101u),
                 "wrap fence runtime starts");
    require_true(
        run_to_gyro_ln_fence(&runtime, &fake) == UINT32_MAX,
        "OFF-to-LN write is anchored at uint32 maximum");
    require_true(fake.now_ms == 0u,
                 "clock wrapped after OFF-to-LN write");
    fenced_write_count = fake.write_count;

    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            fake.write_count == fenced_write_count,
        "one wrapped tick remains inside register fence");
    fake.now_ms = 1u;
    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            fake.write_count == fenced_write_count,
        "unsigned two-tick wrap ends fence without a write");
    step_result =
        run_one_step_without_time_advance(&runtime, &fake);
    require_true(
        step_result == ICM42688_SELF_TEST_RUNTIME_STEP_IO &&
            fake.writes[fenced_write_count].reg == REG_GYRO_CONFIG0 &&
            fake.writes[fenced_write_count].time_ms == 1u,
        "configuration write after wrap preserves order and fence");
    run_to_terminal(&runtime, &fake);
    require_true(
        runtime.state == ICM42688_SELF_TEST_RUNTIME_PASSED,
        "wrapped fenced runtime still passes");
}

static void test_gyro_ln_fence_failures_stay_quiet(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;
    uint32_t pwr_write_time;
    size_t fenced_write_count;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 102u),
                 "faulted gyro fence runtime starts");
    pwr_write_time = run_to_gyro_ln_fence(&runtime, &fake);
    fenced_write_count = fake.write_count;

    /*
     * A non-wrap backwards jump is a timebase fault. Cleanup must still wait
     * for two trustworthy ticks from the newly observed clock value.
     */
    fake.now_ms = pwr_write_time - 1u;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            runtime.state ==
                ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE &&
            fake.write_count == fenced_write_count,
        "timebase fault inside fence performs no register write");
    fake.now_ms = pwr_write_time;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            fake.write_count == fenced_write_count,
        "fault cleanup remains quiet after one trustworthy tick");
    fake.now_ms = pwr_write_time + 1u;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            runtime.state == ICM42688_SELF_TEST_RUNTIME_RESTORE &&
            fake.write_count == fenced_write_count,
        "fault cleanup enters restore only after two trustworthy ticks");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEBASE_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "fence timebase fault fails closed after bounded cleanup");

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 103u),
                 "corrupted gyro fence runtime starts");
    pwr_write_time = run_to_gyro_ln_fence(&runtime, &fake);
    fenced_write_count = fake.write_count;
    runtime.operation_index = 0u;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            fake.write_count == fenced_write_count,
        "fence invariant fault performs no early register write");
    fake.now_ms = pwr_write_time + 2u;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            runtime.state == ICM42688_SELF_TEST_RUNTIME_RESTORE &&
            fake.write_count == fenced_write_count,
        "fence invariant fault enters bounded restore");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_CORE) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "fence invariant fault fails closed");

    fake_init(&fake);
    fake.fail_write_once = true;
    fake.fail_write_reg = REG_PWR_MGMT0;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 104u),
                 "uncertain OFF-to-LN write runtime starts");
    pwr_write_time = run_to_gyro_ln_fence(&runtime, &fake);
    require_true(!fake.writes[fake.write_count - 1u].succeeded,
                 "OFF-to-LN callback failure is retained");
    fenced_write_count = fake.write_count;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_WAITING &&
            fake.write_count == fenced_write_count,
        "uncertain OFF-to-LN write remains quiet at first tick");
    fake.now_ms = pwr_write_time + 2u;
    require_true(
        run_one_step_without_time_advance(&runtime, &fake) ==
                ICM42688_SELF_TEST_RUNTIME_STEP_PROGRESSED &&
            runtime.state == ICM42688_SELF_TEST_RUNTIME_RESTORE &&
            fake.write_count == fenced_write_count,
        "uncertain OFF-to-LN write enters restore after fence");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_IO) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "uncertain OFF-to-LN write fails closed after quiet interval");
}

static void test_passing_sequence_and_timing(void)
{
    static const uint8_t restore_order[] = {
        REG_SELF_TEST_CONFIG,
        REG_INTF_CONFIG1,
        REG_PWR_MGMT0,
        REG_ACCEL_CONFIG0,
        REG_ACCEL_CONFIG1,
        REG_GYRO_CONFIG0,
        REG_GYRO_CONFIG1,
        REG_FIFO_CONFIG1,
        REG_GYRO_ACCEL_CONFIG0,
    };
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;
    size_t gyro_filter_write;
    size_t gyro_st_second;
    size_t accel_filter_write;
    size_t accel_st_second;
    size_t final_restore_write;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io),
                 "runtime init");
    require_true(icm42688_self_test_runtime_start(&runtime, 17u),
                 "runtime starts");
    require_true(!icm42688_self_test_runtime_start(&runtime, 18u),
                 "active runtime cannot restart");
    run_to_terminal(&runtime, &fake);

    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(runtime.state == ICM42688_SELF_TEST_RUNTIME_PASSED,
                 "passing runtime state");
    require_true(evidence != NULL &&
                     evidence->result ==
                         ICM42688_SELF_TEST_RUNTIME_RESULT_PASS &&
                     evidence->reset_generation == 17u &&
                     evidence->fault_flags == 0u &&
                     evidence->evaluation_passed &&
                     evidence->restore_succeeded &&
                     evidence->fifo_flushed,
                 "passing evidence");
    for (uint8_t capture = 0u;
         capture < ICM42688_SELF_TEST_CAPTURE_COUNT; ++capture) {
        require_true(
            evidence->core.capture[capture].sample_count ==
                    ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE &&
                evidence->capture_attempts[capture] ==
                    ICM42688_SELF_TEST_SAMPLES_PER_CAPTURE,
            "exact capture sample and attempt counts");
    }
    require_true(evidence->report.passed &&
                     evidence->otp_codes.gyro[0] == 1u &&
                     evidence->otp_codes.accel[2] == 1u,
                 "OTP-backed core report retained");
    require_true(fake.maximum_operations_per_step == 1u,
                 "one-operation bound exercised");
    require_bank0_restored(&fake);

    require_true(fake.write_count >=
                     sizeof(restore_order) / sizeof(restore_order[0]),
                 "restore writes present");
    for (size_t index = 0u;
         index < sizeof(restore_order) / sizeof(restore_order[0]); ++index) {
        const write_log_t restore =
            fake.writes[fake.write_count -
                        sizeof(restore_order) /
                            sizeof(restore_order[0]) +
                        index];
        require_true(restore.reg == restore_order[index] &&
                         restore.succeeded,
                     "documented restore order");
    }

    gyro_filter_write = find_write(
        &fake, REG_GYRO_ACCEL_CONFIG0, 0x94u, 0u);
    gyro_st_second = find_write(
        &fake, REG_SELF_TEST_CONFIG, 0x07u, 1u);
    accel_filter_write = find_write(
        &fake, REG_GYRO_ACCEL_CONFIG0, 0x44u, 0u);
    accel_st_second = find_write(
        &fake, REG_SELF_TEST_CONFIG, 0x78u, 1u);
    final_restore_write = fake.write_count - 1u;
    require_true(
        fake.first_sample_ms[ICM42688_SELF_TEST_GYRO_OFF] -
                fake.writes[gyro_filter_write].time_ms >=
            60u,
        "gyro baseline settling time");
    require_true(
        fake.first_sample_ms[ICM42688_SELF_TEST_GYRO_ON] -
                fake.writes[gyro_st_second].time_ms >=
            200u,
        "gyro stimulus settling time");
    require_true(
        fake.first_sample_ms[ICM42688_SELF_TEST_ACCEL_OFF] -
                fake.writes[accel_filter_write].time_ms >=
            25u,
        "accel baseline settling time");
    require_true(
        fake.first_sample_ms[ICM42688_SELF_TEST_ACCEL_ON] -
                fake.writes[accel_st_second].time_ms >=
            25u,
        "accel stimulus settling time");
    require_true(
        fake.flush_time_ms -
                fake.writes[final_restore_write].time_ms >=
            200u,
        "post-restore settling time");
    require_true(fake.flush_called, "FIFO flush completed");

    require_true(icm42688_self_test_runtime_start(&runtime, 18u),
                 "terminal runtime can restart");
}

static void test_limit_failure_restores(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.sample_value[ICM42688_SELF_TEST_GYRO_ON] = 0;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 2u),
                 "limit failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        runtime.state == ICM42688_SELF_TEST_RUNTIME_FAILED &&
            evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_LIMIT_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_LIMIT) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "limit failure retained after cleanup");
    require_bank0_restored(&fake);
}

static void test_attempt_timeout_is_bounded(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.force_not_ready = true;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 3u),
                 "timeout runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result == ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEOUT &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEOUT) != 0u &&
            evidence->capture_attempts[ICM42688_SELF_TEST_GYRO_OFF] ==
                ICM42688_SELF_TEST_MAX_CAPTURE_ATTEMPTS,
        "exact bounded capture timeout");
    require_true(evidence->restore_succeeded && evidence->fifo_flushed,
                 "timeout still restores and flushes");
    require_bank0_restored(&fake);
}

static void test_invalid_sample_fails_closed(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.force_invalid_minimum = true;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 4u),
                 "invalid sample runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE) != 0u &&
            evidence->report.code ==
                ICM42688_SELF_TEST_RESULT_INCOMPLETE,
        "int16 invalid marker fails closed");
    require_bank0_restored(&fake);

    fake_init(&fake);
    fake.forced_sample_status =
        (icm42688_self_test_sample_status_t)UINT8_C(0xff);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 40u),
                 "unknown sample status runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_INVALID_SAMPLE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_INVALID_SAMPLE) != 0u,
        "unknown sample callback status fails closed");
    require_bank0_restored(&fake);
}

static void test_bus_failures_restore(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.fail_read_once = true;
    fake.fail_read_bank = 1u;
    fake.fail_read_reg = ICM42688_SELF_TEST_GYRO_OTP_REG_Y;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 5u),
                 "read failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_IO) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "OTP bus failure cleanup");
    require_bank0_restored(&fake);

    fake_init(&fake);
    fake.fail_read_once = true;
    fake.fail_read_bank = 0u;
    fake.fail_read_reg = REG_ACCEL_CONFIG0;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 50u),
                 "save failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "partial save failure cleanup");
    require_bank0_restored(&fake);

    fake_init(&fake);
    fake.fail_write_once = true;
    fake.fail_write_reg = REG_GYRO_CONFIG0;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 6u),
                 "write failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "configuration bus failure cleanup");
    require_bank0_restored(&fake);

    fake_init(&fake);
    fake.forced_sample_status = ICM42688_SELF_TEST_SAMPLE_IO_ERROR;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 60u),
                 "sample I/O failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_IO) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "sample I/O failure cleanup");
    require_bank0_restored(&fake);
}

static void test_restore_and_flush_failures(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.fail_write_once = true;
    fake.fail_write_reg = REG_PWR_MGMT0;
    fake.fail_write_only_during_restore = true;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 7u),
                 "restore failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_RESTORE_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_RESTORE) != 0u &&
            !evidence->restore_succeeded && evidence->fifo_flushed,
        "restore failure is terminal and visible");
    require_true(
        fake.registers[0][REG_ACCEL_CONFIG0] ==
                fake.initial_bank0[REG_ACCEL_CONFIG0] &&
            fake.registers[0][REG_GYRO_ACCEL_CONFIG0] ==
                fake.initial_bank0[REG_GYRO_ACCEL_CONFIG0],
        "restore continues after one failed write");

    fake_init(&fake);
    fake.flush_result = false;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 8u),
                 "flush failure runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_FIFO_FLUSH_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_FIFO_FLUSH) != 0u &&
            evidence->restore_succeeded && !evidence->fifo_flushed,
        "flush failure is terminal and visible");
    require_bank0_restored(&fake);
}

static void test_active_st_and_api_validation(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(!icm42688_self_test_runtime_init(NULL, &io),
                 "null runtime rejected");
    require_true(!icm42688_self_test_runtime_init(&runtime, NULL),
                 "null callbacks rejected");
    io.fifo_flush = NULL;
    require_true(!icm42688_self_test_runtime_init(&runtime, &io),
                 "incomplete callbacks rejected");

    fake_init(&fake);
    fake.registers[0][REG_SELF_TEST_CONFIG] = 0x01u;
    fake.initial_bank0[REG_SELF_TEST_CONFIG] = 0x01u;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 9u),
                 "active stimulus runtime starts to diagnose");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_ACTIVE_ST_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_ACTIVE_ST) != 0u &&
            fake.sample_calls[ICM42688_SELF_TEST_GYRO_OFF] == 0u,
        "preexisting stimulus fails before capture");
    require_bank0_restored(&fake);
}

static void test_backwards_timebase_fails_closed(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 10u),
                 "timebase failure runtime starts");
    run_to_state(
        &runtime, &fake,
        ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_BASELINE);
    require_true(
        fake.registers[0][REG_GYRO_CONFIG0] == 0x66u,
        "configuration changed before timebase fault");

    fake.now_ms -= 2u;
    run_one_step(&runtime, &fake);
    require_true(
        runtime.state == ICM42688_SELF_TEST_RUNTIME_RESTORE,
        "backwards time enters cleanup");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_TIMEBASE_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "backwards non-wrap time fails closed");
    require_bank0_restored(&fake);
}

static void test_corrupted_state_fails_closed(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 11u),
                 "corrupted-state runtime starts");
    run_to_state(
        &runtime, &fake,
        ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_BASELINE);
    runtime.state = (icm42688_self_test_runtime_state_t)UINT16_C(0x7fff);
    run_one_step(&runtime, &fake);
    require_true(
        runtime.state == ICM42688_SELF_TEST_RUNTIME_RESTORE,
        "invalid state enters cleanup");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result ==
                ICM42688_SELF_TEST_RUNTIME_RESULT_CORE_FAILURE &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_CORE) != 0u &&
            evidence->restore_succeeded && evidence->fifo_flushed,
        "invalid state reaches failed terminal state");
    require_bank0_restored(&fake);
}

static void test_uint32_time_wrap_is_valid(void)
{
    fake_t fake;
    icm42688_self_test_runtime_t runtime;
    icm42688_self_test_runtime_io_t io;
    const icm42688_self_test_runtime_evidence_t *evidence;

    fake_init(&fake);
    fake.now_ms = UINT32_MAX - 2u;
    io = make_io(&fake);
    require_true(icm42688_self_test_runtime_init(&runtime, &io) &&
                     icm42688_self_test_runtime_start(&runtime, 12u),
                 "wrap runtime starts");
    run_to_terminal(&runtime, &fake);
    evidence = icm42688_self_test_runtime_evidence(&runtime);
    require_true(
        evidence->result == ICM42688_SELF_TEST_RUNTIME_RESULT_PASS &&
            (evidence->fault_flags &
             ICM42688_SELF_TEST_RUNTIME_FAULT_TIMEBASE) == 0u,
        "normal uint32 time wrap is accepted");
    require_bank0_restored(&fake);
}

int main(void)
{
    test_gyro_ln_register_write_fence();
    test_gyro_ln_register_write_fence_wrap();
    test_gyro_ln_fence_failures_stay_quiet();
    test_passing_sequence_and_timing();
    test_limit_failure_restores();
    test_attempt_timeout_is_bounded();
    test_invalid_sample_fails_closed();
    test_bus_failures_restore();
    test_restore_and_flush_failures();
    test_active_st_and_api_validation();
    test_backwards_timebase_fails_closed();
    test_corrupted_state_fails_closed();
    test_uint32_time_wrap_is_valid();
    puts("PASS: icm42688 self-test runtime");
    return 0;
}
