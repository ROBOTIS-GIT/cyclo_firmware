/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * HAL-free scripted tests for the deployed ICM-42688 async FIFO state
 * machine. These tests compile the production driver, not a test double.
 */

#include "icm42670p.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_REG_DEVICE_CONFIG UINT8_C(0x11)
#define TEST_REG_INT_CONFIG   UINT8_C(0x14)
#define TEST_REG_INT_STATUS  UINT8_C(0x2d)
#define TEST_REG_FIFO_COUNTH UINT8_C(0x2e)
#define TEST_REG_FIFO_CONFIG UINT8_C(0x16)
#define TEST_REG_SIGNAL_PATH_RESET UINT8_C(0x4b)
#define TEST_REG_INTF_CONFIG1 UINT8_C(0x4d)
#define TEST_REG_PWR_MGMT0   UINT8_C(0x4e)
#define TEST_REG_TMST_CONFIG UINT8_C(0x54)
#define TEST_REG_FIFO_CONFIG1 UINT8_C(0x5f)
#define TEST_REG_INT_CONFIG1 UINT8_C(0x64)
#define TEST_REG_INT_SOURCE0 UINT8_C(0x65)
#define TEST_REG_INT_SOURCE3 UINT8_C(0x68)
#define TEST_REG_WHO_AM_I    UINT8_C(0x75)
#define TEST_REG_BANK_SEL    UINT8_C(0x76)
#define TEST_REG_BANK1_INTF_CONFIG5 UINT8_C(0x7b)
#define TEST_FIFO_BYTES      UINT16_C(20)
#define TEST_FIFO_CAPACITY   UINT16_C(2048)
#define TEST_HEADER_VALID    UINT8_C(0x78)
#define TEST_FIFO_CONFIG_SAVED UINT8_C(0xd5)
#define TEST_FIFO_CONFIG1_SAVED UINT8_C(0x35)
#define TEST_FIFO_CONFIG1_PRODUCTION UINT8_C(0x37)
#define TEST_FIFO_CONFIG1_SOURCE_MASK UINT8_C(0x1f)
#define TEST_FIFO_CONFIG_BYPASS UINT8_C(0x00)
#define TEST_FIFO_FLUSH      UINT8_C(0x02)
#define TEST_DEVICE_SOFT_RESET UINT8_C(0x01)
#define TEST_RESET_DONE      UINT8_C(0x10)
#define TEST_WHO_AM_I        UINT8_C(0x47)
#define TEST_SPI_NO_FAILURE  SIZE_MAX
/*
 * Two clean preflight reads plus the driver's bounded RX wait and terminal
 * check; RXNE becomes stuck only when recovery begins.
 */
#define TEST_SPI_TIMEOUT_FLAG_READS UINT32_C(1004)
#define TEST_RESET_RETRY_MS UINT32_C(100)
#define TEST_SENSOR_BANK_COUNT UINT8_C(3)
#define TEST_SENSOR_REGISTER_COUNT UINT8_C(128)
#define TEST_SPI_TRACE_CAPACITY UINT16_C(1024)
#define TEST_ASYNC_PHASE_IDLE UINT8_C(0)
#define TEST_ASYNC_PHASE_WAIT_COUNT UINT8_C(1)

#if ICM42688_ODR_HZ >= 4000u
#define TEST_INT_CONFIG1_TIMING UINT8_C(0x60)
#else
#define TEST_INT_CONFIG1_TIMING UINT8_C(0x00)
#endif
#define TEST_INT1_MODE UINT8_C(0x00)
#if ICM42688_ODR_HZ == 1000u
#define TEST_PRIMARY_INT1_ROUTE UINT8_C(0x08)
#else
#define TEST_PRIMARY_INT1_ROUTE UINT8_C(0x04)
#endif
#define TEST_PRIMARY_INT1_ROUTE_MASK UINT8_C(0x0c)

#ifndef ICM42688_ODR_HZ
#define ICM42688_ODR_HZ 1000u
#endif

#define TEST_SAMPLE_PERIOD_US \
    (UINT32_C(1000000) / ICM42688_ODR_HZ)
#if ICM42688_USE_CLKIN_32KHZ
#define TEST_FIFO_TIMESTAMP_RAW \
    (ICM42688_CLKIN_FREQUENCY_HZ / ICM42688_ODR_HZ)
#define TEST_TIMESTAMP_SCALE_NUMERATOR UINT32_C(125)
#define TEST_TIMESTAMP_SCALE_DENOMINATOR UINT32_C(4)
#else
#define TEST_FIFO_TIMESTAMP_RAW \
    ((TEST_SAMPLE_PERIOD_US * UINT32_C(30) + UINT32_C(16)) / \
     UINT32_C(32))
#define TEST_TIMESTAMP_SCALE_NUMERATOR UINT32_C(32)
#define TEST_TIMESTAMP_SCALE_DENOMINATOR UINT32_C(30)
#endif
#define TEST_FIFO_BYTES_PER_CONTROLLER_TICK \
    ((ICM42688_ODR_HZ / UINT32_C(1000)) * TEST_FIFO_BYTES)

typedef struct {
    uint8_t expected_reg;
    uint16_t expected_length;
    const uint8_t *response;
    uint16_t response_length;
    bool start_ok;
    bool completion_ok;
} async_step_t;

typedef struct {
    const async_step_t *steps;
    size_t step_count;
    size_t next_step;
    size_t active_step;
    bool active;
    bool protocol_error;
    uint32_t abort_count;
} async_script_t;

typedef struct {
    icm42670p_raw_batch_t batch;
    uint8_t raw[ICM42670P_ASYNC_RAW_LEN];
    uint32_t calls;
} raw_capture_t;

typedef struct {
    uint64_t completion_mcu_time_us;
    icm42688_self_test_runtime_evidence_t evidence;
    uint32_t calls;
} self_test_capture_t;

#define TEST_CONFIG_SNAPSHOT_COUNT UINT32_C(6)
#define TEST_CONFIG_SNAPSHOT_MAX_BYTES UINT16_C(42)

typedef struct {
    uint64_t mcu_time_us;
    uint32_t reset_generation;
    uint8_t bank;
    uint8_t start_address;
    uint8_t values[TEST_CONFIG_SNAPSHOT_MAX_BYTES];
    uint8_t masks[TEST_CONFIG_SNAPSHOT_MAX_BYTES];
    uint16_t length;
    icm42670p_config_snapshot_source_t source;
    icm42670p_config_snapshot_phase_t phase;
    bool complete_set;
    bool in_band_observation;
} config_snapshot_copy_t;

typedef struct {
    config_snapshot_copy_t snapshots[TEST_CONFIG_SNAPSHOT_COUNT];
    uint32_t calls;
    bool invalid;
} config_snapshot_capture_t;

#define TEST_STARTUP_EVENT_CAPACITY UINT32_C(8)
#define TEST_STARTUP_PHASE_COUNT UINT32_C(5)

typedef struct {
    icm42670p_acquisition_startup_event_t
        events[TEST_STARTUP_EVENT_CAPACITY];
    uint32_t calls;
    bool invalid;
} startup_event_capture_t;

typedef struct {
    bool read;
    bool complete;
    uint8_t bank;
    uint8_t reg;
    uint8_t value;
    uint16_t length;
    uint32_t tick_ms;
    uint32_t time_us;
} test_spi_trace_t;

typedef struct {
    uint8_t registers[TEST_SENSOR_BANK_COUNT]
                     [TEST_SENSOR_REGISTER_COUNT];
    test_spi_trace_t trace[TEST_SPI_TRACE_CAPACITY];
    uint16_t trace_count;
    uint16_t fifo_count_bytes;
    uint32_t fifo_count_read_count;
    uint32_t force_nonzero_fifo_count_read;
    uint8_t selected_bank;
    uint8_t command;
    uint8_t write_value;
    uint16_t transaction_length;
    uint32_t transaction_tick_ms;
    uint32_t transaction_time_us;
    uint8_t transaction_bank;
    bool transaction_active;
    bool command_seen;
    bool force_current_fifo_count;
} test_sensor_model_t;

#if ICM42688_USE_CLKIN_32KHZ
typedef struct {
    bool running;
    bool start_reports_success;
    bool start_produces_clock;
    bool stop_ok;
    uint32_t start_calls;
    uint32_t stop_calls;
    uint16_t trace_count_at_start;
    uint16_t trace_count_at_stop;
    uint8_t pin9_at_start;
    uint8_t rtc_mode_at_start;
    uint8_t rtc_mode_at_stop;
} test_external_clock_model_t;
#endif

static uint32_t test_tick_ms;
static uint32_t test_time_us;
static uint32_t test_cycles;
static uint32_t test_async_completion_timestamp_us;
static bool test_async_completion_timestamp_valid;
static uint8_t test_spi_rx[256];
static uint8_t test_spi_tx[256];
static size_t test_spi_rx_length;
static size_t test_spi_rx_index;
static size_t test_spi_transfer_count;
static size_t test_spi_fail_transfer_index;
static bool test_spi_rx_ready;
static uint32_t test_spi_rxne_call_count;
static uint32_t test_spi_rxne_stuck_after_calls;
static uint32_t test_spi_receive_count;
static bool test_sensor_model_enabled;
static uint8_t test_sensor_model_rx;
static test_sensor_model_t test_sensor_model;
#if ICM42688_USE_CLKIN_32KHZ
static test_external_clock_model_t test_external_clock_model;
#endif
static SPI_TypeDef test_spi;
static GPIO_TypeDef test_gpio;

static void require_true(bool condition, const char *message)
{
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

#if ICM42688_USE_CLKIN_32KHZ
static bool test_external_clock_start(void *user)
{
    test_external_clock_model_t *clock = user;

    if (clock == NULL) {
        return false;
    }
    clock->start_calls++;
    clock->trace_count_at_start =
        test_sensor_model.trace_count;
    clock->pin9_at_start =
        test_sensor_model.registers[1]
            [TEST_REG_BANK1_INTF_CONFIG5];
    clock->rtc_mode_at_start =
        test_sensor_model.registers[0]
            [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04);
    clock->running = clock->start_produces_clock;
    return clock->start_reports_success;
}

static bool test_external_clock_stop(void *user)
{
    test_external_clock_model_t *clock = user;

    if (clock == NULL) {
        return false;
    }
    clock->stop_calls++;
    clock->trace_count_at_stop =
        test_sensor_model.trace_count;
    clock->rtc_mode_at_stop =
        test_sensor_model.registers[0]
            [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04);
    if (clock->stop_ok) {
        clock->running = false;
    }
    return clock->stop_ok;
}

static bool test_external_clock_is_running(void *user)
{
    const test_external_clock_model_t *clock = user;

    return clock != NULL && clock->running;
}

static void reset_external_clock_model(bool running)
{
    memset(&test_external_clock_model, 0,
           sizeof(test_external_clock_model));
    test_external_clock_model.running = running;
    test_external_clock_model.start_reports_success = true;
    test_external_clock_model.start_produces_clock = true;
    test_external_clock_model.stop_ok = true;
}

static void install_external_clock_io(icm42670p_t *device)
{
    const icm42670p_external_clock_io_t io = {
        .start = test_external_clock_start,
        .stop = test_external_clock_stop,
        .is_running = test_external_clock_is_running,
        .user = &test_external_clock_model,
    };

    test_external_clock_model.running = false;
    require_true(
        icm42670p_set_external_clock_io(device, &io),
        "external-clock callbacks install only while OFF");
}
#else
static void reset_external_clock_model(bool running)
{
    (void)running;
}

static void install_external_clock_io(icm42670p_t *device)
{
    (void)device;
}
#endif

static void capture_startup_event(
    void *user,
    const icm42670p_acquisition_startup_event_t *event)
{
    startup_event_capture_t *capture = user;

    if (capture == NULL || event == NULL ||
        capture->calls >= TEST_STARTUP_EVENT_CAPACITY) {
        if (capture != NULL) {
            capture->invalid = true;
        }
        return;
    }
    capture->events[capture->calls++] = *event;
}

uint32_t HAL_GetTick(void)
{
    return test_tick_ms;
}

uint32_t cyclo_stm32_timebase_cycles_now(void)
{
    test_cycles += 10u;
    return test_cycles;
}

uint32_t cyclo_stm32_timebase_micros(void)
{
    test_time_us += 10u;
    return test_time_us;
}

void cyclo_stm32_timebase_delay_us(uint32_t us)
{
    test_time_us += us;
}

static uint8_t test_sensor_read_byte(uint8_t reg, uint16_t offset)
{
    uint8_t address = (uint8_t)(reg + (uint8_t)offset);

    if (test_sensor_model.selected_bank == 0u &&
        reg == TEST_REG_FIFO_COUNTH) {
        if (offset == 0u) {
            test_sensor_model.fifo_count_read_count++;
            test_sensor_model.force_current_fifo_count =
                test_sensor_model.force_nonzero_fifo_count_read != 0u &&
                test_sensor_model.fifo_count_read_count ==
                    test_sensor_model.force_nonzero_fifo_count_read;
            return (uint8_t)(test_sensor_model.fifo_count_bytes >> 8);
        }
        if (offset == 1u) {
            if (test_sensor_model.force_current_fifo_count) {
                return (uint8_t)TEST_FIFO_BYTES;
            }
            return (uint8_t)test_sensor_model.fifo_count_bytes;
        }
    }
    if (test_sensor_model.selected_bank == 0u &&
        reg == UINT8_C(0x30)) {
        if (test_sensor_model.fifo_count_bytes != 0u) {
            test_sensor_model.fifo_count_bytes--;
        }
        return 0u;
    }
    if (test_sensor_model.selected_bank >=
            TEST_SENSOR_BANK_COUNT ||
        address >= TEST_SENSOR_REGISTER_COUNT) {
        return 0u;
    }
    return test_sensor_model.registers[
        test_sensor_model.selected_bank][address];
}

static void test_sensor_write_byte(uint8_t reg, uint8_t value)
{
    if (reg == TEST_REG_BANK_SEL) {
        if (value < TEST_SENSOR_BANK_COUNT) {
            test_sensor_model.selected_bank = value;
        }
        return;
    }
    if (test_sensor_model.selected_bank >=
            TEST_SENSOR_BANK_COUNT ||
        reg >= TEST_SENSOR_REGISTER_COUNT) {
        return;
    }
    if (test_sensor_model.selected_bank == 0u &&
        reg == TEST_REG_SIGNAL_PATH_RESET &&
        (value & TEST_FIFO_FLUSH) != 0u) {
        test_sensor_model.fifo_count_bytes = 0u;
        /* The model completes the W/C command before its first poll. */
        test_sensor_model.registers[0][reg] = 0u;
        return;
    }
    if (test_sensor_model.selected_bank == 0u &&
        reg == TEST_REG_FIFO_CONFIG &&
        value == TEST_FIFO_CONFIG_BYPASS) {
        test_sensor_model.fifo_count_bytes = 0u;
    }
    test_sensor_model.registers[
        test_sensor_model.selected_bank][reg] = value;
}

void icm426xx_test_spi_cs_low(GPIO_TypeDef *port, uint32_t pin)
{
    (void)port;
    (void)pin;
    if (!test_sensor_model_enabled) {
        return;
    }
    require_true(!test_sensor_model.transaction_active,
                 "sensor model chip select cannot nest");
    test_sensor_model.transaction_active = true;
    test_sensor_model.command_seen = false;
    test_sensor_model.transaction_length = 0u;
    test_sensor_model.transaction_bank =
        test_sensor_model.selected_bank;
    test_sensor_model.transaction_tick_ms = test_tick_ms;
    test_sensor_model.transaction_time_us = test_time_us;
}

void icm426xx_test_spi_cs_high(GPIO_TypeDef *port, uint32_t pin)
{
    test_spi_trace_t *trace;

    (void)port;
    (void)pin;
    if (!test_sensor_model_enabled ||
        !test_sensor_model.transaction_active) {
        return;
    }
    if (test_sensor_model.command_seen) {
        require_true(
            test_sensor_model.trace_count <
                TEST_SPI_TRACE_CAPACITY,
            "sensor model trace capacity");
        trace = &test_sensor_model.trace[
            test_sensor_model.trace_count++];
        memset(trace, 0, sizeof(*trace));
        trace->read =
            (test_sensor_model.command & UINT8_C(0x80)) != 0u;
        trace->complete =
            test_sensor_model.transaction_length >= 2u;
        trace->bank = test_sensor_model.transaction_bank;
        trace->reg =
            test_sensor_model.command & UINT8_C(0x7f);
        trace->value = trace->read ?
            test_sensor_model_rx :
            test_sensor_model.write_value;
        trace->length = test_sensor_model.transaction_length;
        trace->tick_ms =
            test_sensor_model.transaction_tick_ms;
        trace->time_us =
            test_sensor_model.transaction_time_us;
    }
    test_sensor_model.transaction_active = false;
}

uint8_t icm426xx_test_spi_receive_data8(SPI_TypeDef *spi)
{
    uint8_t value = 0u;

    (void)spi;
    test_spi_receive_count++;
    if (test_sensor_model_enabled) {
        value = test_sensor_model_rx;
        if (test_spi_rxne_stuck_after_calls == 0u) {
            test_spi_rx_ready = false;
        }
        return value;
    }
    if (test_spi_rx_index < test_spi_rx_length) {
        value = test_spi_rx[test_spi_rx_index++];
    }
    if (test_spi_rxne_stuck_after_calls == 0u) {
        test_spi_rx_ready = false;
    }
    return value;
}

uint32_t icm426xx_test_spi_rxne(SPI_TypeDef *spi)
{
    (void)spi;
    test_spi_rxne_call_count++;
    if (test_spi_rxne_stuck_after_calls != 0u) {
        return test_spi_rxne_call_count >
               test_spi_rxne_stuck_after_calls;
    }
    return test_spi_rx_ready ? 1u : 0u;
}

void icm426xx_test_spi_transmit_data8(SPI_TypeDef *spi, uint8_t value)
{
    uint16_t data_offset;
    uint8_t reg;

    (void)spi;
    if (test_spi_transfer_count < sizeof(test_spi_tx)) {
        test_spi_tx[test_spi_transfer_count] = value;
    }
    test_spi_rx_ready =
        test_spi_transfer_count != test_spi_fail_transfer_index;
    test_spi_transfer_count++;
    if (!test_sensor_model_enabled ||
        !test_sensor_model.transaction_active) {
        return;
    }
    if (!test_sensor_model.command_seen) {
        test_sensor_model.command = value;
        test_sensor_model.command_seen = true;
        test_sensor_model.transaction_length = 1u;
        test_sensor_model_rx = 0u;
        return;
    }

    reg = test_sensor_model.command & UINT8_C(0x7f);
    data_offset =
        (uint16_t)(test_sensor_model.transaction_length - 1u);
    if ((test_sensor_model.command & UINT8_C(0x80)) != 0u) {
        test_sensor_model_rx =
            test_sensor_read_byte(reg, data_offset);
    } else {
        test_sensor_model.write_value = value;
        if (data_offset == 0u) {
            test_sensor_write_byte(reg, value);
        }
        test_sensor_model_rx = 0u;
    }
    test_sensor_model.transaction_length++;
}

static bool async_start_read(void *user,
                             SPI_TypeDef *spi,
                             GPIO_TypeDef *cs_port,
                             uint32_t cs_pin,
                             uint8_t reg,
                             uint8_t *data,
                             uint16_t length)
{
    async_script_t *script = user;
    const async_step_t *step;

    (void)spi;
    (void)cs_port;
    (void)cs_pin;
    if (script == NULL || script->active ||
        script->next_step >= script->step_count) {
        if (script != NULL) {
            script->protocol_error = true;
        }
        return false;
    }
    step = &script->steps[script->next_step];
    if (reg != step->expected_reg || length != step->expected_length ||
        step->response_length > length) {
        script->protocol_error = true;
        return false;
    }
    script->next_step++;
    if (!step->start_ok) {
        return false;
    }
    memset(data, 0xa5, length);
    if (step->response != NULL && step->response_length != 0u) {
        memcpy(data, step->response, step->response_length);
    }
    script->active_step = script->next_step - 1u;
    script->active = true;
    return true;
}

static bool async_ready(void *user)
{
    const async_script_t *script = user;

    return script != NULL && script->active;
}

static bool async_complete(
    void *user,
    icm42670p_async_completion_t *completion)
{
    async_script_t *script = user;

    if (script == NULL || !script->active || completion == NULL) {
        if (script != NULL) {
            script->protocol_error = true;
        }
        return false;
    }
    memset(completion, 0, sizeof(*completion));
    completion->transfer_ok =
        script->steps[script->active_step].completion_ok;
    completion->dma_complete_timestamp_us =
        test_async_completion_timestamp_us;
    completion->dma_complete_timestamp_valid =
        completion->transfer_ok &&
        test_async_completion_timestamp_valid;
    script->active = false;
    return true;
}

static void async_abort(void *user)
{
    async_script_t *script = user;

    if (script != NULL) {
        script->active = false;
        script->abort_count++;
    }
}

static bool capture_raw(void *user, const icm42670p_raw_batch_t *batch)
{
    raw_capture_t *capture = user;

    if (capture == NULL || batch == NULL ||
        batch->raw_length > sizeof(capture->raw)) {
        return false;
    }
    capture->batch = *batch;
    if (batch->raw_length != 0u) {
        memcpy(capture->raw, batch->raw_fifo, batch->raw_length);
    }
    capture->batch.raw_fifo = capture->raw;
    capture->calls++;
    return true;
}

static void capture_self_test(
    void *user,
    uint64_t completion_mcu_time_us,
    const icm42688_self_test_runtime_evidence_t *evidence)
{
    self_test_capture_t *capture = user;

    require_true(capture != NULL && evidence != NULL,
                 "self-test observer arguments");
    capture->completion_mcu_time_us = completion_mcu_time_us;
    capture->evidence = *evidence;
    capture->calls++;
}

static void capture_config_snapshot(
    void *user,
    const icm42670p_config_snapshot_t *snapshot)
{
    config_snapshot_capture_t *capture = user;
    config_snapshot_copy_t *copy;

    if (capture == NULL || snapshot == NULL ||
        snapshot->register_bytes == NULL ||
        snapshot->comparison_masks == NULL ||
        snapshot->register_length == 0u ||
        snapshot->register_length >
            TEST_CONFIG_SNAPSHOT_MAX_BYTES ||
        capture->calls >= TEST_CONFIG_SNAPSHOT_COUNT) {
        if (capture != NULL) {
            capture->invalid = true;
        }
        return;
    }

    copy = &capture->snapshots[capture->calls];
    memset(copy, 0, sizeof(*copy));
    copy->mcu_time_us = snapshot->mcu_time_us;
    copy->reset_generation = snapshot->reset_generation;
    copy->bank = snapshot->register_bank;
    copy->start_address = snapshot->start_address;
    copy->length = snapshot->register_length;
    copy->source = snapshot->source;
    copy->phase = snapshot->phase;
    copy->complete_set = snapshot->complete_set;
    copy->in_band_observation =
        snapshot->in_band_observation;
    memcpy(copy->values, snapshot->register_bytes,
           snapshot->register_length);
    memcpy(copy->masks, snapshot->comparison_masks,
           snapshot->register_length);
    capture->calls++;
}

static void encode_axis(uint8_t *msb,
                        uint8_t *lsb,
                        uint8_t *nibbles,
                        bool upper,
                        int32_t value)
{
    const uint32_t bits = (uint32_t)value & UINT32_C(0x000fffff);

    *msb = (uint8_t)(bits >> 12);
    *lsb = (uint8_t)(bits >> 4);
    if (upper) {
        *nibbles = (uint8_t)((*nibbles & UINT8_C(0x0f)) |
                             (((uint8_t)bits & UINT8_C(0x0f)) << 4));
    } else {
        *nibbles = (uint8_t)((*nibbles & UINT8_C(0xf0)) |
                             ((uint8_t)bits & UINT8_C(0x0f)));
    }
}

static void make_packet(uint8_t packet[TEST_FIFO_BYTES],
                        uint16_t timestamp_raw,
                        int32_t seed)
{
    size_t axis;

    memset(packet, 0, TEST_FIFO_BYTES);
    packet[0] = TEST_HEADER_VALID;
    for (axis = 0u; axis < 3u; axis++) {
        encode_axis(&packet[1u + axis * 2u],
                    &packet[2u + axis * 2u],
                    &packet[17u + axis],
                    true,
                    seed + (int32_t)axis);
        encode_axis(&packet[7u + axis * 2u],
                    &packet[8u + axis * 2u],
                    &packet[17u + axis],
                    false,
                    seed + 10 + (int32_t)axis);
    }
    packet[15] = (uint8_t)(timestamp_raw >> 8);
    packet[16] = (uint8_t)timestamp_raw;
}

static void init_driver(icm42670p_t *device,
                        async_script_t *script,
                        raw_capture_t *capture)
{
    const icm42670p_async_io_t io = {
        .start_read = async_start_read,
        .ready = async_ready,
        .complete = async_complete,
        .abort = async_abort,
        .user = script,
    };

    memset(device, 0, sizeof(*device));
    memset(capture, 0, sizeof(*capture));
    test_sensor_model_enabled = false;
    memset(&test_sensor_model, 0, sizeof(test_sensor_model));
    test_sensor_model_rx = 0u;
    test_tick_ms = 1u;
    test_time_us = 1000u;
    test_cycles = 100u;
    test_async_completion_timestamp_us = 1005u;
    test_async_completion_timestamp_valid = true;
    memset(test_spi_rx, 0, sizeof(test_spi_rx));
    memset(test_spi_tx, 0, sizeof(test_spi_tx));
    test_spi_rx_length = 0u;
    test_spi_rx_index = 0u;
    test_spi_transfer_count = 0u;
    test_spi_fail_transfer_index = TEST_SPI_NO_FAILURE;
    test_spi_rx_ready = false;
    test_spi_rxne_call_count = 0u;
    test_spi_rxne_stuck_after_calls = 0u;
    test_spi_receive_count = 0u;
    reset_external_clock_model(true);

    device->spi = &test_spi;
    device->cs_port = &test_gpio;
    device->state = ICM42670P_STATE_RUNNING;
    device->chip = ICM42670P_CHIP_42688P;
    device->reg_bank = 0u;
    device->status = ICM42670P_STATUS_ONLINE;
    device->sample_period_us = (uint16_t)TEST_SAMPLE_PERIOD_US;
    device->source_rate_hz = (uint16_t)ICM42688_ODR_HZ;
    device->fifo_timestamp_delta_us =
        (uint16_t)TEST_SAMPLE_PERIOD_US;
    device->fifo_timing_status =
        ICM42670P_TIMING_STATUS_FIFO_TS_ACTIVE |
        ICM42670P_TIMING_STATUS_HIGH_RES;
    device->temperature_cdeg = 2500;
    device->last_temp_tick = test_tick_ms;
    device->last_reg_check_tick = test_tick_ms;
#if ICM42688_USE_CLKIN_32KHZ
    {
        const icm42670p_external_clock_io_t clock_io = {
            .start = test_external_clock_start,
            .stop = test_external_clock_stop,
            .is_running = test_external_clock_is_running,
            .user = &test_external_clock_model,
        };

        device->external_clock_io = clock_io;
        device->external_clock_running = true;
        device->external_clock_rtc_mode_selected = true;
    }
#endif
    icm42670p_set_async_io(device, &io);
    icm42670p_set_raw_batch_observer(device, capture_raw, capture);
    icm42670p_set_irq_timestamp_us(device, 123456u, true, 0u);
}

static void run_async_transaction(icm42670p_t *device, bool expect_sample)
{
    require_true(!icm42670p_poll(device), "count DMA starts");
    require_true(icm42670p_service_pending(device), "count DMA pending");
    require_true(icm42670p_service_ready(device), "count DMA ready");
    require_true(!icm42670p_poll(device), "data DMA starts");
    require_true(icm42670p_service_pending(device), "data DMA pending");
    require_true(icm42670p_service_ready(device), "data DMA ready");
    require_true(icm42670p_poll(device) == expect_sample,
                 "data DMA completion result");
    require_true(!icm42670p_service_pending(device),
                 "transaction returns idle");
}

static void test_spi_recovery_drain_is_bounded(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t transfer_count_after_failure;

    init_driver(&device, &script, &capture);
    test_spi_rxne_stuck_after_calls =
        TEST_SPI_TIMEOUT_FLAG_READS;
    require_true(
        icm42670p_read_reg(&device, TEST_REG_WHO_AM_I) == UINT8_MAX,
        "stuck RXNE transfer is rejected");
    require_true(
        device.bad_transfer_count == 1u,
        "stuck RXNE records one transfer error");
    require_true(
        test_spi_receive_count ==
            ICM42670P_SPI_RECOVERY_MAX_RX_BYTES,
        "SPI recovery drain obeys its fixed upper bound");
    require_true(
        icm426xx_test_spi_rxne(&test_spi) != 0u,
        "persistent RXNE remains observable after bounded recovery");
    require_true(
        device.spi_recovery_failed &&
        device.state == ICM42670P_STATE_ERROR,
        "persistent RXNE fails recovery into the bounded error state");

    transfer_count_after_failure = test_spi_transfer_count;
    require_true(
        icm42670p_read_reg(&device, TEST_REG_WHO_AM_I) == UINT8_MAX &&
        test_spi_transfer_count == transfer_count_after_failure,
        "recovery fence forbids a later transfer from accepting stale RX");

    test_tick_ms += TEST_RESET_RETRY_MS;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count == 1u &&
        test_spi_transfer_count == transfer_count_after_failure,
        "bounded reset retry rechecks recovery without starting SPI");
}

static void test_initial_soft_reset_observes_full_quiet_interval(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t reset_transfer_count;
    uint32_t reset_tick;

    init_driver(&device, &script, &capture);
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    install_external_clock_io(&device);
    icm42670p_start(&device);
    device.fifo_sensor_time_unwrapped_us = UINT64_C(12345);
    device.fifo_timestamp_accumulator.remainder_numerator = 7u;
    device.fifo_timestamp_accumulator.scale_numerator = 32u;
    device.fifo_timestamp_accumulator.scale_denominator = 30u;
    device.fifo_sensor_timestamp_raw = UINT16_C(456);

    test_spi_rx_length = 12u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[7] = TEST_WHO_AM_I;
    test_spi_rx[9] = UINT8_C(0x00);
    test_spi_rx[11] = TEST_RESET_DONE;

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        test_spi_transfer_count == 0u &&
        device.power_on_register_fence_pending,
        "power-on fence blocks all immediate register access");
    test_tick_ms = device.state_tick + 1u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        test_spi_transfer_count == 0u &&
        device.power_on_register_fence_pending,
        "one tick edge cannot satisfy the power-on register fence");
    test_tick_ms = device.state_tick +
                   ICM42688_POWER_ON_REGISTER_FENCE_TICKS;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_WAIT_RESET &&
        !device.power_on_register_fence_pending &&
        device.fifo_sensor_time_unwrapped_us == 0u &&
        device.fifo_timestamp_accumulator.remainder_numerator == 0u &&
        device.fifo_timestamp_accumulator.scale_numerator == 0u &&
        device.fifo_timestamp_accumulator.scale_denominator == 0u &&
        device.fifo_sensor_timestamp_raw == 0u,
        "initial device reset reaches quiet wait");
    reset_transfer_count = test_spi_transfer_count;
    reset_tick = device.state_tick;
    require_true(
        reset_transfer_count == 6u &&
        test_spi_tx[4] == TEST_REG_DEVICE_CONFIG &&
        test_spi_tx[5] == TEST_DEVICE_SOFT_RESET,
        "initial path issued the documented device reset");

    require_true(
        !icm42670p_poll(&device) &&
        test_spi_transfer_count == reset_transfer_count,
        "initial reset performs no same-tick register access");
    test_tick_ms = reset_tick + 1u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_WAIT_RESET &&
        test_spi_transfer_count == reset_transfer_count,
        "one early tick boundary cannot end the reset quiet interval");

    test_tick_ms = reset_tick + 2u;
    require_true(
        !icm42670p_poll(&device) &&
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
        device.state == ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD &&
#else
        device.state == ICM42670P_STATE_SELF_TEST &&
#endif
        test_spi_transfer_count == 12u,
        "initial reset validation starts only after two tick boundaries");

#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
    test_tick_ms =
        reset_tick +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US / 1000u;
    test_time_us =
        device.gyro_reset_command_timestamp_us +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US - 11u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD &&
        test_spi_transfer_count == 12u,
        "ring-down guard rejects one microsecond below its deadline");
    test_time_us =
        device.gyro_reset_command_timestamp_us +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST &&
        test_spi_transfer_count == 12u,
        "ring-down guard releases at its monotonic deadline");
#endif

    for (uint32_t poll = 0u;
         poll < 32u &&
         device.gyro_ringdown_guard_count == 0u;
         ++poll) {
        test_tick_ms++;
        test_time_us += 1000u;
        (void)icm42670p_poll(&device);
    }
    require_true(
        device.gyro_ringdown_guard_count == 1u &&
        device.gyro_ringdown_guard_generation ==
            device.reset_count &&
        device.gyro_ringdown_guard_actual_us ==
            device.gyro_first_enable_command_timestamp_us -
                device.gyro_reset_command_timestamp_us &&
        device.gyro_ringdown_guard_actual_us > 0u,
        "first gyro enable latches exact reset-bound dwell evidence");
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
    require_true(
        device.gyro_ringdown_guard_requested_us ==
            ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US &&
        device.gyro_ringdown_guard_actual_us >=
            device.gyro_ringdown_guard_requested_us,
        "treatment enforces its requested ring-down dwell");
#else
    require_true(
        device.gyro_ringdown_guard_requested_us == 0u,
        "control records no requested ring-down dwell");
#endif
}

static void test_power_on_register_fence_handles_tick_wrap(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    install_external_clock_io(&device);
    test_tick_ms = UINT32_MAX;
    icm42670p_start(&device);

    test_spi_rx_length = 6u;
    test_spi_rx[3] = TEST_WHO_AM_I;

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        test_spi_transfer_count == 0u,
        "power-on fence is closed immediately before tick wrap");
    test_tick_ms = 0u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        test_spi_transfer_count == 0u,
        "power-on fence remains closed one wrapped tick later");
    test_tick_ms = 1u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_WAIT_RESET &&
        test_spi_transfer_count == 6u &&
        !device.power_on_register_fence_pending,
        "unsigned elapsed ticks release the first access after wrap");
}

static void test_power_on_fence_is_not_rearmed_by_recovery(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t error_tick;

    init_driver(&device, &script, &capture);
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    install_external_clock_io(&device);
    icm42670p_start(&device);

    /*
     * The first identity response is deliberately invalid. The response at
     * index 7 belongs to the recovery identity read and is valid.
     */
    test_spi_rx_length = 10u;
    test_spi_rx[3] = UINT8_C(0x00);
    test_spi_rx[7] = TEST_WHO_AM_I;
    test_tick_ms = device.state_tick +
                   ICM42688_POWER_ON_REGISTER_FENCE_TICKS;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        test_spi_transfer_count == 4u &&
        !device.power_on_register_fence_pending,
        "failed first identity consumes the one-shot power-on fence");

    error_tick = device.state_tick;
    test_tick_ms = error_tick + 100u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        device.recovery_attempt_count == 1u &&
        test_spi_transfer_count == 4u &&
        !device.power_on_register_fence_pending,
        "bounded recovery enters reset without rearming startup fence");
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_WAIT_RESET &&
        device.recovery_attempt_count == 1u &&
        test_spi_transfer_count == 10u,
        "recovery may probe immediately after its 100 ms backoff");
}

static void test_init_defaults_match_selected_42688_profile(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);

    require_true(
        device.chip == ICM42670P_CHIP_UNKNOWN &&
        device.sample_period_us ==
            (uint16_t)(UINT32_C(1000000) / ICM42688_ODR_HZ) &&
        device.source_rate_hz == ICM42688_ODR_HZ &&
        device.fifo_timestamp_delta_us ==
            (uint16_t)(UINT32_C(1000000) / ICM42688_ODR_HZ),
        "pre-identification timing defaults match the selected 42688 profile");
}

static void test_retired_42670_identity_is_rejected(void)
{
    const uint8_t retired_42670_who_am_i = UINT8_C(0x67);
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    install_external_clock_io(&device);
    icm42670p_start(&device);

    test_spi_rx_length = 6u;
    test_spi_rx[3] = retired_42670_who_am_i;
    test_tick_ms = device.state_tick +
                   ICM42688_POWER_ON_REGISTER_FENCE_TICKS;

    require_true(!icm42670p_poll(&device),
                 "retired identity probe does not publish data");
    require_true(
        device.state == ICM42670P_STATE_ERROR &&
        device.chip == ICM42670P_CHIP_UNKNOWN &&
        device.who_am_i == retired_42670_who_am_i &&
        test_spi_transfer_count == 4u,
        "42688 driver rejects 0x67 before any reset write");
}

static void test_42688_only_runtime_rejects_non_42688_chip(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    device.chip = ICM42670P_CHIP_42670P;

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        !icm42670p_service_pending(&device) &&
        script.next_step == 0u,
        "42688-only runtime rejects an impossible chip before FIFO I/O");
}

#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
static uint32_t enter_initial_ringdown_guard(icm42670p_t *device,
                                             async_script_t *script,
                                             raw_capture_t *capture,
                                             uint32_t reset_time_us)
{
    uint32_t reset_tick;

    init_driver(device, script, capture);
    icm42670p_init(device, &test_spi, &test_gpio, 0u);
    install_external_clock_io(device);
    icm42670p_start(device);
    test_time_us = reset_time_us;
    test_tick_ms = device->state_tick +
                   ICM42688_POWER_ON_REGISTER_FENCE_TICKS;
    test_spi_rx_length = 12u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[7] = TEST_WHO_AM_I;
    test_spi_rx[9] = UINT8_C(0x00);
    test_spi_rx[11] = TEST_RESET_DONE;

    require_true(
        !icm42670p_poll(device) &&
        device->state == ICM42670P_STATE_WAIT_RESET,
        "guard fixture issues the initial reset");
    reset_tick = device->state_tick;
    test_tick_ms = reset_tick + 2u;
    require_true(
        !icm42670p_poll(device) &&
        device->state == ICM42670P_STATE_WAIT_GYRO_RINGDOWN_GUARD,
        "guard fixture validates reset before ring-down wait");
    return reset_tick;
}

static void test_ringdown_guard_rejects_inconsistent_timebase(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t reset_tick = enter_initial_ringdown_guard(
        &device, &script, &capture, UINT32_C(1000000));

    test_tick_ms = reset_tick + 2u;
    test_time_us = device.gyro_reset_command_timestamp_us - 20u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        device.gyro_ringdown_guard_count == 0u,
        "retrograde microsecond time fails the guard closed");
}

static void test_ringdown_guard_timeout_is_bounded(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t reset_tick = enter_initial_ringdown_guard(
        &device, &script, &capture, UINT32_C(1000000));

    test_tick_ms = reset_tick + 1000u;
    test_time_us = device.gyro_reset_command_timestamp_us + 1000u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        device.gyro_ringdown_guard_count == 0u,
        "stalled microsecond time reaches a bounded terminal failure");
}

static void test_ringdown_guard_handles_u32_wrap(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t reset_tick = enter_initial_ringdown_guard(
        &device, &script, &capture, UINT32_MAX - UINT32_C(80000));

    test_tick_ms =
        reset_tick +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US / 1000u;
    test_time_us =
        device.gyro_reset_command_timestamp_us +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST,
        "unsigned elapsed time preserves a legitimate microsecond wrap");
}

static void test_ringdown_guard_cross_checks_first_enable_clocks(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t reset_tick = enter_initial_ringdown_guard(
        &device, &script, &capture, UINT32_C(1000000));
    size_t transfer_count;

    test_tick_ms =
        device.gyro_reset_command_tick_ms +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US / 1000u;
    test_time_us =
        device.gyro_reset_command_timestamp_us +
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST,
        "guard releases only after both clocks reach the deadline");

    /*
     * Isolate the first PWR_MGMT0 callback. A discontinuity after the wait
     * state but before that command must not turn into plausible evidence.
     */
    device.self_test_runtime.state =
        ICM42688_SELF_TEST_RUNTIME_CONFIGURE_GYRO;
    device.self_test_runtime.operation_index = 1u;
    transfer_count = test_spi_transfer_count;
    test_tick_ms = reset_tick + 161u;
    test_time_us =
        device.gyro_reset_command_timestamp_us + UINT32_C(500000);
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST &&
        device.self_test_runtime.state ==
            ICM42688_SELF_TEST_RUNTIME_WAIT_GYRO_LN_FENCE &&
        (device.self_test_runtime.evidence.fault_flags &
         ICM42688_SELF_TEST_RUNTIME_FAULT_IO) != 0u &&
        device.gyro_ringdown_guard_count == 0u &&
        test_spi_transfer_count == transfer_count,
        "first-enable clock disagreement fails before the PWR write");
}
#endif

static void test_second_count_shrink_is_authoritative(void)
{
    uint8_t first_count[2] = {0u, 4u * TEST_FIFO_BYTES};
    uint8_t data[3u + 4u * TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;

    memset(data, 0xcc, sizeof(data));
    data[0] = 0u;
    data[1] = 0u;
    data[2] = 2u * TEST_FIFO_BYTES;
    make_packet(
        &data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 100);
    make_packet(
        &data[3u + TEST_FIFO_BYTES],
        (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 200);
    init_driver(&device, &script, &capture);
    icm42670p_set_irq_timestamp_us(&device, 123456u, true, 4u);
    test_async_completion_timestamp_us = 4321u;
    test_time_us = 999999u;
    run_async_transaction(&device, true);

    require_true(!script.protocol_error && script.next_step == 2u,
                 "script consumed exactly");
    require_true(capture.calls == 1u, "one raw observer call");
    require_true(capture.batch.decode_status == ICM42670P_RAW_DECODE_OK,
                 "raw decode accepted");
    require_true(capture.batch.fifo_count_bytes == 2u * TEST_FIFO_BYTES,
                 "embedded FIFO count retained");
    require_true(capture.batch.sample_count == 2u,
                 "observer reports effective samples");
    require_true(capture.batch.raw_length == 2u * TEST_FIFO_BYTES,
                 "observer raw length matches effective samples");
    require_true(memcmp(capture.raw, &data[3],
                        2u * TEST_FIFO_BYTES) == 0,
                 "observer retains exact effective FIFO bytes");
    require_true(device.fifo_batch_count == 2u,
                 "device batch count follows embedded count");
    require_true(device.pending_count == 2u,
                 "only effective packets queued");
    require_true(capture.batch.interrupt_status == data[0] &&
                 capture.batch.dma_complete_timestamp_us ==
                     device.dma_complete_timestamp_us &&
                 capture.batch.dma_complete_timestamp_us == 4321u &&
                 capture.batch.dma_complete_timestamp_valid,
                 "raw metadata retains the DMA completion capture");

    require_true(icm42670p_pop_sample(&device, &sample),
                 "first sample available");
    require_true(sample.fifo_batch_index == 0u &&
                 sample.fifo_batch_count == 2u,
                 "first sample batch metadata");
    require_true(sample.irq_timestamp_us == 123456u,
                 "IRQ anchor retained");
    require_true(sample.irq_timestamp_valid &&
                 !sample.irq_timestamp_sensor_edge &&
                 sample.dma_complete_timestamp_valid &&
                 sample.dma_complete_timestamp_us == 4321u,
                 "shrunk batch cannot inherit a mismatched sensor edge");
    require_true(icm42670p_pop_sample(&device, &sample),
                 "second sample available");
    require_true(sample.fifo_batch_index == 1u &&
                 sample.fifo_batch_count == 2u,
                 "last sample closes effective batch");
    require_true(!icm42670p_pop_sample(&device, &sample),
                 "trailing DMA bytes not decoded");
}

static void test_sample_driver_evidence_is_immutable(void)
{
    const uint8_t count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(count),
            count, sizeof(count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;

    memset(data, 0, sizeof(data));
    data[2] = TEST_FIFO_BYTES;
    make_packet(
        &data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 100);
    init_driver(&device, &script, &capture);
    icm42670p_set_irq_timestamp_us(&device, 123456u, false, 1u);
    require_true(
        !device.next_irq_timestamp_valid &&
            device.next_irq_data_ready_event_count == 0u,
        "invalid IRQ timestamp cannot retain sensor-edge provenance");
    icm42670p_set_irq_timestamp_us(&device, 123456u, true, 1u);

    device.bad_transfer_count = UINT32_C(11);
    device.config_error_count = UINT32_C(12);
    device.fifo_overflow_count = UINT32_C(13);
    device.fifo_reset_count = UINT32_C(14);
    device.reset_count = UINT32_C(31);
    device.recovery_attempt_count = UINT8_C(2);
    device.spi_recovery_failed = false;
    device.self_test_runtime.state =
        ICM42688_SELF_TEST_RUNTIME_PASSED;
    device.self_test_runtime.evidence.reset_generation =
        device.reset_count;
    device.self_test_runtime.evidence.result =
        ICM42688_SELF_TEST_RUNTIME_RESULT_PASS;
    device.self_test_runtime.evidence.fault_flags = 0u;
    device.self_test_runtime.evidence.evaluation_passed = true;
    device.self_test_runtime.evidence.restore_succeeded = true;
    device.self_test_runtime.evidence.fifo_flushed = true;

    run_async_transaction(&device, true);
    require_true(device.pending_count == 1u,
                 "one sample queues its driver evidence");

    device.bad_transfer_count = UINT32_C(111);
    device.config_error_count = UINT32_C(112);
    device.fifo_overflow_count = UINT32_C(113);
    device.fifo_reset_count = UINT32_C(114);
    device.reset_count = UINT32_C(131);
    device.state = ICM42670P_STATE_ERROR;
    device.recovery_attempt_count = UINT8_C(3);
    device.spi_recovery_failed = true;
    device.self_test_runtime.state =
        ICM42688_SELF_TEST_RUNTIME_FAILED;
    device.self_test_runtime.evidence.reset_generation =
        device.reset_count;
    device.self_test_runtime.evidence.result =
        ICM42688_SELF_TEST_RUNTIME_RESULT_IO_FAILURE;
    device.self_test_runtime.evidence.fault_flags =
        ICM42688_SELF_TEST_RUNTIME_FAULT_IO;
    device.self_test_runtime.evidence.evaluation_passed = false;
    device.self_test_runtime.evidence.restore_succeeded = false;
    device.self_test_runtime.evidence.fifo_flushed = false;

    require_true(icm42670p_pop_sample(&device, &sample),
                 "sample remains available after live driver mutation");
    require_true(
        sample.bad_transfer_count == UINT32_C(11) &&
            sample.config_error_count == UINT32_C(12) &&
            sample.fifo_overflow_count == UINT32_C(13) &&
            sample.fifo_reset_count == UINT32_C(14),
        "sample retains decode-boundary driver counters");
    require_true(
        sample.reset_generation == UINT32_C(31) &&
            sample.driver_state == ICM42670P_STATE_RUNNING &&
            sample.recovery_attempt_count == UINT8_C(2) &&
            !sample.spi_recovery_failed,
        "sample retains decode-boundary state and recovery evidence");
    require_true(
        sample.self_test_reset_generation == UINT32_C(31) &&
            sample.self_test_started &&
            sample.self_test_complete &&
            sample.self_test_passed,
        "sample retains decode-boundary self-test evidence");
    require_true(
        sample.irq_timestamp_valid &&
            sample.irq_timestamp_sensor_edge,
        "exact UI_DRDY count authorizes the sensor-edge anchor");
    require_true(
        device.bad_transfer_count == UINT32_C(111) &&
            device.config_error_count == UINT32_C(112) &&
            device.fifo_overflow_count == UINT32_C(113) &&
            device.fifo_reset_count == UINT32_C(114) &&
            device.reset_count == UINT32_C(131) &&
            device.state == ICM42670P_STATE_ERROR &&
            device.recovery_attempt_count == UINT8_C(3) &&
            device.spi_recovery_failed,
        "test exercises distinct mutable live driver evidence");
}

static void test_second_count_zero_records_empty_batch(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    memset(data, 0xdd, sizeof(data));
    data[0] = 0u;
    data[1] = 0u;
    data[2] = 0u;
    init_driver(&device, &script, &capture);
    run_async_transaction(&device, false);

    require_true(capture.calls == 1u, "empty batch observed");
    require_true(capture.batch.decode_status ==
                     ICM42670P_RAW_DECODE_NO_PACKETS,
                 "empty batch status");
    require_true(capture.batch.fifo_count_bytes == 0u &&
                 capture.batch.sample_count == 0u &&
                 capture.batch.raw_length == 0u,
                 "empty batch metadata is self-consistent");
    require_true(device.fifo_batch_count == 0u &&
                 device.pending_count == 0u,
                 "empty batch cannot leak a sample");
}

static uint64_t expected_sensor_time_from_raw(uint64_t raw_count_sum)
{
    return (raw_count_sum *
                (uint64_t)TEST_TIMESTAMP_SCALE_NUMERATOR +
            (uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR / 2u) /
           (uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR;
}

static void test_timestamp_carry_crosses_dma_batches(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    const uint8_t second_count[2] = {
        0u, 3u * TEST_FIFO_BYTES
    };
    uint8_t first_data[3u + TEST_FIFO_BYTES];
    uint8_t second_data[3u + 3u * TEST_FIFO_BYTES];
    const async_step_t steps[4] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(first_data),
            first_data, sizeof(first_data), true, true
        },
        {
            TEST_REG_FIFO_COUNTH, sizeof(second_count),
            second_count, sizeof(second_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(second_data),
            second_data, sizeof(second_data), true, true
        },
    };
    async_script_t script = {steps, 4u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;
    uint64_t raw_count_sum = 0u;

    memset(first_data, 0, sizeof(first_data));
    first_data[2] = TEST_FIFO_BYTES;
    make_packet(
        &first_data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 1);
    memset(second_data, 0, sizeof(second_data));
    second_data[2] = 3u * TEST_FIFO_BYTES;
    for (uint8_t index = 0u; index < 3u; ++index) {
        make_packet(
            &second_data[3u + index * TEST_FIFO_BYTES],
            (uint16_t)TEST_FIFO_TIMESTAMP_RAW,
            (int32_t)index + 2);
    }

    init_driver(&device, &script, &capture);
    run_async_transaction(&device, true);
    run_async_transaction(&device, true);

    require_true(!script.protocol_error && script.next_step == 4u &&
                     capture.calls == 2u,
                 "two timestamp batches are consumed exactly");
    for (uint8_t index = 0u; index < 4u; ++index) {
        raw_count_sum += TEST_FIFO_TIMESTAMP_RAW;
        require_true(icm42670p_pop_sample(&device, &sample),
                     "cumulative timestamp sample available");
        require_true(
            sample.timestamp_us ==
                (uint32_t)expected_sensor_time_from_raw(
                    raw_count_sum),
            "sample timestamp is cumulative across DMA boundary");
        require_true(
            (sample.fifo_timing_status &
             (ICM42670P_TIMING_STATUS_FALLBACK_PERIOD |
              ICM42670P_TIMING_STATUS_INVALID_TS)) == 0u,
            "valid cumulative sample carries no fallback status");
    }
    require_true(!icm42670p_pop_sample(&device, &sample),
                 "exact cumulative sample count");
    require_true(
        device.fifo_sensor_time_unwrapped_us ==
            expected_sensor_time_from_raw(raw_count_sum) &&
            capture.batch.sensor_time_unwrapped_us ==
                device.fifo_sensor_time_unwrapped_us,
        "device and raw observer retain cumulative sensor time");
    require_true(
        device.fifo_timestamp_accumulator.remainder_numerator ==
            (uint16_t)(
                ((uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR / 2u +
                 raw_count_sum *
                    (uint64_t)TEST_TIMESTAMP_SCALE_NUMERATOR) %
                (uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR) &&
            device.fifo_timestamp_accumulator.scale_numerator ==
                TEST_TIMESTAMP_SCALE_NUMERATOR &&
            device.fifo_timestamp_accumulator.scale_denominator ==
                TEST_TIMESTAMP_SCALE_DENOMINATOR,
        "driver retains exact source-bound fractional carry");
#if !ICM42688_USE_CLKIN_32KHZ
    require_true(
        device.fifo_sensor_time_unwrapped_us !=
            (uint64_t)4u *
                (((uint64_t)TEST_FIFO_TIMESTAMP_RAW * UINT64_C(32) +
                 UINT64_C(15)) /
                 UINT64_C(30)),
        "driver does not sum independently rounded packet deltas");
#endif
}

static void test_invalid_timestamp_fallback_preserves_phase_and_recovers(void)
{
    const uint8_t one_count[2] = {0u, TEST_FIFO_BYTES};
    const uint8_t two_count[2] = {0u, 2u * TEST_FIFO_BYTES};
    uint8_t first_data[3u + TEST_FIFO_BYTES];
    uint8_t fallback_data[3u + 2u * TEST_FIFO_BYTES];
    uint8_t recovery_data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[6] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(one_count),
            one_count, sizeof(one_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(first_data),
            first_data, sizeof(first_data), true, true
        },
        {
            TEST_REG_FIFO_COUNTH, sizeof(two_count),
            two_count, sizeof(two_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(fallback_data),
            fallback_data, sizeof(fallback_data), true, true
        },
        {
            TEST_REG_FIFO_COUNTH, sizeof(one_count),
            one_count, sizeof(one_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(recovery_data),
            recovery_data, sizeof(recovery_data), true, true
        },
    };
    async_script_t script = {steps, 6u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;
    uint64_t expected_time;

    memset(first_data, 0, sizeof(first_data));
    first_data[2] = TEST_FIFO_BYTES;
    make_packet(
        &first_data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 1);
    memset(fallback_data, 0, sizeof(fallback_data));
    fallback_data[2] = 2u * TEST_FIFO_BYTES;
    make_packet(&fallback_data[3], 0u, 2);
    make_packet(
        &fallback_data[3u + TEST_FIFO_BYTES],
        (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 3);
    memset(recovery_data, 0, sizeof(recovery_data));
    recovery_data[2] = TEST_FIFO_BYTES;
    make_packet(
        &recovery_data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 4);

    init_driver(&device, &script, &capture);
    run_async_transaction(&device, true);
    require_true(icm42670p_pop_sample(&device, &sample) &&
                     (sample.fifo_timing_status &
                      ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) == 0u,
                 "valid batch begins without fallback");

    run_async_transaction(&device, true);
    expected_time =
        TEST_SAMPLE_PERIOD_US +
        expected_sensor_time_from_raw(
            UINT64_C(2) * TEST_FIFO_TIMESTAMP_RAW);
    require_true(
        capture.batch.decode_status ==
            ICM42670P_RAW_DECODE_BAD_TIMESTAMP &&
            device.fifo_invalid_timestamp_count == 1u &&
            device.fifo_sensor_time_unwrapped_us == expected_time,
        "invalid raw delta advances by nominal fallback");
    require_true(
        device.fifo_timestamp_accumulator.remainder_numerator ==
            (uint16_t)(
                ((uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR / 2u +
                 UINT64_C(2) *
                    TEST_FIFO_TIMESTAMP_RAW *
                    (uint64_t)TEST_TIMESTAMP_SCALE_NUMERATOR) %
                (uint64_t)TEST_TIMESTAMP_SCALE_DENOMINATOR),
        "fallback contributes no fabricated fractional count");
    require_true(
        icm42670p_pop_sample(&device, &sample) &&
            sample.timestamp_us ==
                (uint32_t)(TEST_SAMPLE_PERIOD_US +
                           expected_sensor_time_from_raw(
                               TEST_FIFO_TIMESTAMP_RAW)) &&
            (sample.fifo_timing_status &
             ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) != 0u,
        "invalid packet publishes explicit nominal fallback");
    require_true(
        icm42670p_pop_sample(&device, &sample) &&
            sample.timestamp_us == (uint32_t)expected_time &&
            (sample.fifo_timing_status &
             ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) != 0u &&
            (sample.fifo_timing_status &
             ICM42670P_TIMING_STATUS_INVALID_TS) != 0u,
        "fallback status covers every sample in its DMA batch");

    run_async_transaction(&device, true);
    expected_time =
        TEST_SAMPLE_PERIOD_US +
        expected_sensor_time_from_raw(
            UINT64_C(3) * TEST_FIFO_TIMESTAMP_RAW);
    require_true(
        icm42670p_pop_sample(&device, &sample) &&
            sample.timestamp_us == (uint32_t)expected_time &&
            (sample.fifo_timing_status &
             ICM42670P_TIMING_STATUS_FALLBACK_PERIOD) == 0u &&
            (sample.fifo_timing_status &
             ICM42670P_TIMING_STATUS_INVALID_TS) != 0u,
        "next valid batch clears transient fallback but keeps history");
    require_true(!script.protocol_error && script.next_step == 6u &&
                     capture.calls == 3u,
                 "fallback and recovery batches are consumed exactly");
}

static void test_rejected_batch_does_not_consume_timestamp_carry(void)
{
    const uint8_t one_count[2] = {0u, TEST_FIFO_BYTES};
    const uint8_t two_count[2] = {0u, 2u * TEST_FIFO_BYTES};
    uint8_t valid_data[3u + TEST_FIFO_BYTES];
    uint8_t malformed_data[3u + 2u * TEST_FIFO_BYTES];
    const async_step_t steps[4] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(one_count),
            one_count, sizeof(one_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(valid_data),
            valid_data, sizeof(valid_data), true, true
        },
        {
            TEST_REG_FIFO_COUNTH, sizeof(two_count),
            two_count, sizeof(two_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(malformed_data),
            malformed_data, sizeof(malformed_data), true, true
        },
    };
    async_script_t script = {steps, 4u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    icm42688_fifo_timestamp_accumulator_t accumulator_before;
    uint64_t sensor_time_before;
    uint32_t invalid_count_before;
    uint16_t delta_before;
    uint16_t minimum_before;
    uint16_t maximum_before;
    uint8_t timing_status_before;

    memset(valid_data, 0, sizeof(valid_data));
    valid_data[2] = TEST_FIFO_BYTES;
    make_packet(
        &valid_data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 1);
    memset(malformed_data, 0, sizeof(malformed_data));
    malformed_data[2] = 2u * TEST_FIFO_BYTES;
    make_packet(
        &malformed_data[3],
        (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 2);
    make_packet(
        &malformed_data[3u + TEST_FIFO_BYTES],
        (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 3);
    malformed_data[3u + TEST_FIFO_BYTES] = 0u;

    init_driver(&device, &script, &capture);
    run_async_transaction(&device, true);
    accumulator_before = device.fifo_timestamp_accumulator;
    sensor_time_before = device.fifo_sensor_time_unwrapped_us;
    invalid_count_before = device.fifo_invalid_timestamp_count;
    delta_before = device.fifo_timestamp_delta_us;
    minimum_before = device.fifo_timestamp_delta_min_us;
    maximum_before = device.fifo_timestamp_delta_max_us;
    timing_status_before = device.fifo_timing_status;

    run_async_transaction(&device, false);
    require_true(
        memcmp(&device.fifo_timestamp_accumulator,
               &accumulator_before,
               sizeof(accumulator_before)) == 0 &&
            device.fifo_sensor_time_unwrapped_us ==
                sensor_time_before &&
            device.fifo_invalid_timestamp_count ==
                invalid_count_before,
        "malformed batch cannot consume timeline or carry");
    require_true(
        device.fifo_timestamp_delta_us == delta_before &&
            device.fifo_timestamp_delta_min_us == minimum_before &&
            device.fifo_timestamp_delta_max_us == maximum_before &&
            device.fifo_timing_status == timing_status_before,
        "malformed batch cannot mutate timing diagnostics");
    require_true(
        capture.calls == 2u &&
            capture.batch.decode_status ==
                ICM42670P_RAW_DECODE_CODEC_BASE +
                    ICM42688_FIFO_CODEC_BAD_HEADER &&
            capture.batch.sensor_time_unwrapped_us ==
                sensor_time_before &&
            device.pending_count == 1u,
        "rejected batch is observed without publishing partial samples");
}

static void test_malformed_packet_is_observed_and_rejected(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    memset(data, 0u, sizeof(data));
    data[2] = TEST_FIFO_BYTES;
    init_driver(&device, &script, &capture);
    run_async_transaction(&device, false);

    require_true(capture.calls == 1u, "malformed batch observed");
    require_true(capture.batch.sample_count == 1u &&
                 capture.batch.raw_length == TEST_FIFO_BYTES,
                 "malformed bytes retained");
    require_true(capture.batch.decode_status ==
                     ICM42670P_RAW_DECODE_CODEC_BASE + 3u,
                 "bad-header status retained");
    require_true(device.bad_header_count == 1u &&
                 device.profile_fifo_decode_fail_count == 1u,
                 "malformed packet rejected and counted");
}

static void test_dma_completion_failure_is_latched(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, false
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    memset(data, 0u, sizeof(data));
    data[2] = TEST_FIFO_BYTES;
    make_packet(
        &data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 0);
    init_driver(&device, &script, &capture);
    run_async_transaction(&device, false);

    require_true(capture.calls == 0u, "failed DMA is not fabricated as raw");
    require_true(device.bad_transfer_count == 1u &&
                 device.profile_fifo_data_complete_fail_count == 1u,
                 "DMA failure counted");
    require_true((device.status & ICM42670P_STATUS_XFER_ERROR) != 0u,
                 "DMA failure remains visible");
    require_true(!device.dma_complete_timestamp_valid,
                 "failed DMA cannot leave a valid completion time");
}

static void test_dma_timestamp_zero_and_invalid_are_distinct(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {
        steps, 2u, 0u, 0u, false, false, 0u
    };
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;

    memset(data, 0u, sizeof(data));
    data[2] = TEST_FIFO_BYTES;
    make_packet(
        &data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 40);

    init_driver(&device, &script, &capture);
    test_async_completion_timestamp_us = 0u;
    test_async_completion_timestamp_valid = true;
    run_async_transaction(&device, true);
    require_true(icm42670p_pop_sample(&device, &sample),
                 "zero-cycle timestamp sample available");
    require_true(sample.dma_complete_timestamp_us == 0u &&
                 sample.dma_complete_timestamp_valid &&
                 capture.batch.dma_complete_timestamp_us == 0u &&
                 capture.batch.dma_complete_timestamp_valid &&
                 (sample.fifo_timing_status &
                  ICM42670P_TIMING_STATUS_MCU_TIME_INVALID) == 0u,
                 "timestamp zero remains valid after counter wrap");

    script = (async_script_t){
        steps, 2u, 0u, 0u, false, false, 0u
    };
    init_driver(&device, &script, &capture);
    test_async_completion_timestamp_us = 7654u;
    test_async_completion_timestamp_valid = false;
    run_async_transaction(&device, true);
    require_true(icm42670p_pop_sample(&device, &sample),
                 "invalid-time raw sample remains observable");
    require_true(sample.dma_complete_timestamp_us == 7654u &&
                 !sample.dma_complete_timestamp_valid &&
                 capture.batch.dma_complete_timestamp_us == 7654u &&
                 !capture.batch.dma_complete_timestamp_valid &&
                 (sample.fifo_timing_status &
                  ICM42670P_TIMING_STATUS_MCU_TIME_INVALID) != 0u,
                 "diagnostic fallback time is explicitly invalid");
}

static void test_count_overflow_forces_bounded_fifo_reset(void)
{
    const uint8_t first_count[2] = {
        (uint8_t)(TEST_FIFO_CAPACITY >> 8),
        (uint8_t)TEST_FIFO_CAPACITY,
    };
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    require_true(!icm42670p_poll(&device), "overflow count DMA starts");
    require_true(!icm42670p_poll(&device), "overflow count rejected");

    require_true(!icm42670p_service_pending(&device),
                 "overflow recovery is bounded and idle");
    require_true(device.fifo_overflow_count == 1u &&
                 device.fifo_backlog_reset_count == 1u &&
                 device.fifo_reset_count == 1u,
                 "overflow triggers one reset");
    require_true((device.status & ICM42670P_STATUS_FIFO_ERROR) != 0u,
                 "overflow fault remains visible");
}

static void prepare_fifo_reset_responses(uint8_t pwr_mgmt0,
                                         uint8_t fifo_config1,
                                         uint8_t fifo_config,
                                         bool bypass_sequence)
{
    memset(test_spi_rx, 0, sizeof(test_spi_rx));
    test_spi_rx[1] = pwr_mgmt0;
    test_spi_rx[3] = fifo_config1;
    if (bypass_sequence) {
        test_spi_rx_length = 19u;
        test_spi_rx[7] = fifo_config;
        test_spi_rx[13] = TEST_WHO_AM_I;
    } else {
        test_spi_rx_length = 15u;
        /* The first bounded W/C poll observes FIFO_FLUSH cleared. */
        test_spi_rx[9] = 0u;
    }
}

static void trigger_count_overflow(icm42670p_t *device)
{
    require_true(!icm42670p_poll(device), "overflow count DMA starts");
    require_true(!icm42670p_poll(device), "overflow count handled");
    require_true(!icm42670p_service_pending(device),
                 "overflow recovery returns idle");
}

static void run_fifo_reset_mode_case(uint8_t pwr_mgmt0,
                                     bool expect_bypass_sequence,
                                     uint8_t fifo_config,
                                     uint8_t fifo_config1)
{
    const uint8_t fifo_config1_stopped =
        (uint8_t)(fifo_config1 &
                  (uint8_t)~TEST_FIFO_CONFIG1_SOURCE_MASK);
    const uint8_t fifo_config1_restored =
        (uint8_t)((fifo_config1 & UINT8_C(0x80)) |
                  TEST_FIFO_CONFIG1_PRODUCTION);
    const uint8_t direct_sequence[] = {
        TEST_REG_PWR_MGMT0 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, fifo_config1_stopped,
        TEST_REG_SIGNAL_PATH_RESET, TEST_FIFO_FLUSH,
        TEST_REG_SIGNAL_PATH_RESET | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_COUNTH | UINT8_C(0x80), UINT8_C(0xff),
        UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, fifo_config1_restored,
    };
    const uint8_t bypass_sequence[] = {
        TEST_REG_PWR_MGMT0 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, fifo_config1_stopped,
        TEST_REG_FIFO_CONFIG | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG, TEST_FIFO_CONFIG_BYPASS,
        TEST_REG_FIFO_CONFIG, fifo_config,
        TEST_REG_WHO_AM_I | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_COUNTH | UINT8_C(0x80), UINT8_C(0xff),
        UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, fifo_config1_restored,
    };
    const uint8_t first_count[2] = {
        (uint8_t)(TEST_FIFO_CAPACITY >> 8),
        (uint8_t)TEST_FIFO_CAPACITY,
    };
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    const uint8_t *expected_sequence;
    size_t expected_length;
    uint32_t start_time_us;

    init_driver(&device, &script, &capture);
    device.fifo_sensor_time_unwrapped_us = UINT64_C(1234567);
    device.fifo_timestamp_accumulator.remainder_numerator = 7u;
    device.fifo_timestamp_accumulator.scale_numerator = 32u;
    device.fifo_timestamp_accumulator.scale_denominator = 30u;
    device.fifo_sensor_timestamp_raw = UINT16_C(321);
    prepare_fifo_reset_responses(
        pwr_mgmt0, fifo_config1, fifo_config,
        expect_bypass_sequence);
    start_time_us = test_time_us;
    trigger_count_overflow(&device);

    expected_sequence = expect_bypass_sequence ?
        bypass_sequence : direct_sequence;
    expected_length = expect_bypass_sequence ?
        sizeof(bypass_sequence) : sizeof(direct_sequence);

    require_true(!script.protocol_error && script.next_step == 1u,
                 "mode-dependent reset consumes the FIFO count");
    require_true(device.fifo_reset_count == 1u,
                 "mode-dependent reset performs one attempt");
    require_true(device.fifo_overflow_count == 1u,
                 "successful reset does not add a FIFO fault");
    require_true(device.bad_transfer_count == 0u,
                 "successful reset has no transport fault");
    require_true(test_spi_transfer_count == expected_length &&
                 test_spi_rx_index == expected_length &&
                 memcmp(test_spi_tx, expected_sequence,
                        expected_length) == 0,
                 "mode-dependent reset uses the exact register sequence");
    require_true(test_time_us == start_time_us,
                 "mode-dependent reset uses bounded polling without delay");
    require_true(
        device.fifo_sensor_time_unwrapped_us ==
            UINT64_C(1234567) &&
            device.fifo_timestamp_accumulator.remainder_numerator == 7u &&
            device.fifo_timestamp_accumulator.scale_numerator == 32u &&
            device.fifo_timestamp_accumulator.scale_denominator == 30u &&
            device.fifo_sensor_timestamp_raw == UINT16_C(321),
        "FIFO flush preserves sensor timeline fractional phase");
}

static void test_fifo_reset_uses_mode_dependent_sequence(void)
{
    static const struct {
        uint8_t pwr_mgmt0;
        bool expect_bypass_sequence;
    } cases[] = {
        { UINT8_C(0x00), true },
        { UINT8_C(0x30), true },
        { UINT8_C(0x02), true },
        { UINT8_C(0x06), true },
        { UINT8_C(0x0e), true },
        { UINT8_C(0x04), false },
        { UINT8_C(0x07), false },
        { UINT8_C(0x0c), false },
        { UINT8_C(0x03), false },
        { UINT8_C(0x0f), false },
    };

    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        run_fifo_reset_mode_case(
            cases[i].pwr_mgmt0, cases[i].expect_bypass_sequence,
            TEST_FIFO_CONFIG_SAVED, TEST_FIFO_CONFIG1_SAVED);
    }
}

static void test_fifo_reset_restores_every_fifo_configuration(void)
{
    static const uint8_t fifo_configs[] = {
        UINT8_C(0x15),
        UINT8_C(0x6a),
        UINT8_C(0x95),
        UINT8_C(0xff),
    };

    for (size_t i = 0u;
         i < sizeof(fifo_configs) / sizeof(fifo_configs[0]);
         ++i) {
        run_fifo_reset_mode_case(
            UINT8_C(0x00), true, fifo_configs[i],
            TEST_FIFO_CONFIG1_SAVED);
    }

    static const uint8_t fifo_config1_values[] = {
        UINT8_C(0x20),
        UINT8_C(0x35),
        UINT8_C(0x80),
        UINT8_C(0xff),
    };

    for (size_t i = 0u;
         i < sizeof(fifo_config1_values) /
                 sizeof(fifo_config1_values[0]);
         ++i) {
        run_fifo_reset_mode_case(
            UINT8_C(0x0f), false, TEST_FIFO_CONFIG_SAVED,
            fifo_config1_values[i]);
    }
}

static void run_fifo_reset_io_failure_case(bool bypass_sequence,
                                           size_t fail_transfer_index)
{
    static const uint8_t direct_sequence[] = {
        TEST_REG_PWR_MGMT0 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1,
        (uint8_t)(TEST_FIFO_CONFIG1_SAVED &
                  (uint8_t)~TEST_FIFO_CONFIG1_SOURCE_MASK),
        TEST_REG_SIGNAL_PATH_RESET, TEST_FIFO_FLUSH,
        TEST_REG_SIGNAL_PATH_RESET | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_COUNTH | UINT8_C(0x80), UINT8_C(0xff),
        UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, TEST_FIFO_CONFIG1_PRODUCTION,
    };
    static const uint8_t bypass_sequence_bytes[] = {
        TEST_REG_PWR_MGMT0 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1 | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1,
        (uint8_t)(TEST_FIFO_CONFIG1_SAVED &
                  (uint8_t)~TEST_FIFO_CONFIG1_SOURCE_MASK),
        TEST_REG_FIFO_CONFIG | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG, TEST_FIFO_CONFIG_BYPASS,
        TEST_REG_FIFO_CONFIG, TEST_FIFO_CONFIG_SAVED,
        TEST_REG_WHO_AM_I | UINT8_C(0x80), UINT8_C(0xff),
        TEST_REG_FIFO_COUNTH | UINT8_C(0x80), UINT8_C(0xff),
        UINT8_C(0xff),
        TEST_REG_FIFO_CONFIG1, TEST_FIFO_CONFIG1_PRODUCTION,
    };
    const uint8_t first_count[2] = {
        (uint8_t)(TEST_FIFO_CAPACITY >> 8),
        (uint8_t)TEST_FIFO_CAPACITY,
    };
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    const uint8_t *expected_sequence;
    uint32_t start_time_us;

    init_driver(&device, &script, &capture);
    prepare_fifo_reset_responses(
        bypass_sequence ? UINT8_C(0x00) : UINT8_C(0x0f),
        TEST_FIFO_CONFIG1_SAVED, TEST_FIFO_CONFIG_SAVED,
        bypass_sequence);
    test_spi_fail_transfer_index = fail_transfer_index;
    start_time_us = test_time_us;
    trigger_count_overflow(&device);

    expected_sequence = bypass_sequence ?
        bypass_sequence_bytes : direct_sequence;

    require_true(device.fifo_reset_count == 1u,
                 "I/O failure performs one reset attempt");
    require_true(device.fifo_overflow_count == 1u,
                 "I/O failure is not misclassified as a FIFO timeout");
    require_true(device.bad_transfer_count == 1u &&
                 device.error_count == 1u &&
                 (device.status & ICM42670P_STATUS_XFER_ERROR) != 0u,
                 "I/O failure remains classified as a transport fault");
    require_true(test_spi_transfer_count == fail_transfer_index + 1u &&
                 test_spi_rx_index == fail_transfer_index &&
                 memcmp(test_spi_tx, expected_sequence,
                        fail_transfer_index + 1u) == 0,
                 "reset stops at the first failed register operation");
    require_true(test_time_us == start_time_us,
                 "I/O failure does not introduce a reset delay");
}

static void test_fifo_reset_io_failures_are_fail_fast(void)
{
    static const size_t direct_failures[] = {
        0u, 2u, 4u, 6u, 8u, 10u, 13u, 14u
    };
    static const size_t bypass_failures[] = {
        0u, 2u, 4u, 6u, 8u, 10u, 12u, 14u, 17u, 18u
    };

    for (size_t i = 0u;
         i < sizeof(direct_failures) / sizeof(direct_failures[0]);
         ++i) {
        run_fifo_reset_io_failure_case(false, direct_failures[i]);
    }
    for (size_t i = 0u;
         i < sizeof(bypass_failures) / sizeof(bypass_failures[0]);
         ++i) {
        run_fifo_reset_io_failure_case(true, bypass_failures[i]);
    }
}

static size_t count_spi_byte_pair(uint8_t first, uint8_t second)
{
    size_t count = 0u;

    for (size_t index = 0u;
         index + 1u < test_spi_transfer_count &&
         index + 1u < sizeof(test_spi_tx);
         ++index) {
        if (test_spi_tx[index] == first &&
            test_spi_tx[index + 1u] == second) {
            count++;
        }
    }
    return count;
}

static void test_fifo_reset_flush_completion_timeout_is_bounded(void)
{
    const uint8_t first_count[2] = {
        (uint8_t)(TEST_FIFO_CAPACITY >> 8),
        (uint8_t)TEST_FIFO_CAPACITY,
    };
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    prepare_fifo_reset_responses(
        UINT8_C(0x0f), TEST_FIFO_CONFIG1_SAVED,
        TEST_FIFO_CONFIG_SAVED, false);
    test_spi_rx_length = 24u;
    for (size_t poll = 0u; poll < 8u; ++poll) {
        test_spi_rx[9u + poll * 2u] = TEST_FIFO_FLUSH;
    }

    trigger_count_overflow(&device);

    require_true(test_spi_transfer_count == 24u &&
                 test_spi_rx_index == 24u,
                 "flush completion polling stops at its fixed bound");
    for (size_t poll = 0u; poll < 8u; ++poll) {
        require_true(
            test_spi_tx[8u + poll * 2u] ==
                (uint8_t)(TEST_REG_SIGNAL_PATH_RESET |
                          UINT8_C(0x80)) &&
            test_spi_tx[9u + poll * 2u] == UINT8_C(0xff),
            "flush completion uses only bounded W/C reads");
    }
    require_true(
        count_spi_byte_pair(
            TEST_REG_FIFO_CONFIG1,
            TEST_FIFO_CONFIG1_PRODUCTION) == 0u &&
        device.fifo_overflow_count == 2u &&
        device.bad_transfer_count == 0u &&
        (device.status & ICM42670P_STATUS_FIFO_ERROR) != 0u,
        "flush timeout fails closed with FIFO producers stopped");
}

static void run_fifo_reset_nonzero_count_case(bool bypass_sequence)
{
    const uint8_t first_count[2] = {
        (uint8_t)(TEST_FIFO_CAPACITY >> 8),
        (uint8_t)TEST_FIFO_CAPACITY,
    };
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;
    const size_t count_high_index = bypass_sequence ? 15u : 11u;
    const size_t expected_length = bypass_sequence ? 17u : 13u;

    init_driver(&device, &script, &capture);
    prepare_fifo_reset_responses(
        bypass_sequence ? UINT8_C(0x00) : UINT8_C(0x0f),
        TEST_FIFO_CONFIG1_SAVED, TEST_FIFO_CONFIG_SAVED,
        bypass_sequence);
    test_spi_rx[count_high_index] = 0u;
    test_spi_rx[count_high_index + 1u] = TEST_FIFO_BYTES;

    trigger_count_overflow(&device);

    require_true(
        test_spi_transfer_count == expected_length &&
        test_spi_rx_index == expected_length &&
        count_spi_byte_pair(
            TEST_REG_FIFO_CONFIG1,
            TEST_FIFO_CONFIG1_PRODUCTION) == 0u,
        "nonzero empty proof stops before FIFO source restoration");
    require_true(
        device.fifo_reset_count == 1u &&
        device.fifo_overflow_count == 1u &&
        device.bad_transfer_count == 0u &&
        (device.status & ICM42670P_STATUS_FIFO_ERROR) != 0u,
        "nonzero empty proof remains a fail-closed FIFO fault");
}

static void test_fifo_reset_requires_zero_count_before_restoration(void)
{
    run_fifo_reset_nonzero_count_case(false);
    run_fifo_reset_nonzero_count_case(true);
}

static void test_second_phase_fifo_full_is_preserved(void)
{
    const uint8_t first_count[2] = {0u, TEST_FIFO_BYTES};
    uint8_t data[3u + TEST_FIFO_BYTES];
    const async_step_t steps[2] = {
        {
            TEST_REG_FIFO_COUNTH, sizeof(first_count),
            first_count, sizeof(first_count), true, true
        },
        {
            TEST_REG_INT_STATUS, sizeof(data),
            data, sizeof(data), true, true
        },
    };
    async_script_t script = {steps, 2u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    memset(data, 0u, sizeof(data));
    data[0] = UINT8_C(1) << 1;
    data[2] = TEST_FIFO_BYTES;
    make_packet(
        &data[3], (uint16_t)TEST_FIFO_TIMESTAMP_RAW, 0);
    init_driver(&device, &script, &capture);
    run_async_transaction(&device, false);

    require_true(capture.calls == 1u,
                 "second-phase FIFO full capture observed");
    require_true(capture.batch.decode_status ==
                     ICM42670P_RAW_DECODE_FIFO_FULL,
                 "FIFO full status preserved for log adapter");
    require_true(capture.batch.fifo_count_bytes == TEST_FIFO_BYTES &&
                 capture.batch.sample_count == 1u &&
                 capture.batch.raw_length == TEST_FIFO_BYTES,
                 "FIFO full capture preserves count and bytes");
    require_true(device.pending_count == 0u,
                 "FIFO full packets never enter production");
    require_true(device.fifo_overflow_count == 1u &&
                 device.fifo_backlog_reset_count == 1u &&
                 device.fifo_reset_count == 1u,
                 "second-phase FIFO full triggers one reset");
}

static void test_config_corruption_preempts_async_start(void)
{
    const async_step_t steps[1] = {
        {
            TEST_REG_FIFO_COUNTH, 2u,
            NULL, 0u, false, false
        },
    };
    async_script_t script = {steps, 1u, 0u, 0u, false, false, 0u};
    raw_capture_t capture;
    icm42670p_t device;

    init_driver(&device, &script, &capture);
    device.pending_count = 2u;
    device.pending_index = 0u;
    test_tick_ms = 51u;
    test_spi_rx[0] = 0u;
    test_spi_rx[1] = 0u;
    test_spi_rx_length = 2u;

    require_true(!icm42670p_poll(&device),
                 "corrupt config and failed DMA start rejected");
    require_true(device.bad_register_count == 1u,
                 "periodic register corruption counted");
    require_true((device.status & ICM42670P_STATUS_CFG_ERROR) != 0u,
                 "configuration fault remains visible");
    require_true(device.state == ICM42670P_STATE_ERROR &&
                 device.bad_transfer_count == 0u &&
                 device.profile_fifo_count_start_fail_count == 0u &&
                 script.next_step == 0u,
                 "configuration corruption preempts FIFO DMA");
    require_true(device.error_count == 1u &&
                 device.consecutive_errors == 1u,
                 "configuration corruption is counted once");
    require_true(!icm42670p_service_pending(&device) &&
                 device.pending_count == 0u &&
                 device.pending_index == 0u,
                 "fail-closed transition clears pending publication");
}

static void test_error_recovery_is_bounded_and_clears_pending(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    icm42670p_sample_t sample;
    size_t transfer_count;

    init_driver(&device, &script, &capture);
    device.pending_count = 2u;
    test_tick_ms = 51u;
    test_spi_rx_length = 2u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.pending_count == 0u &&
        !icm42670p_pop_sample(&device, &sample),
        "configuration failure clears stale queued samples");
#if ICM42688_USE_CLKIN_32KHZ
    /*
     * Model an error before RTC_MODE was selected so this generic recovery
     * budget test remains independent of the post-RTC clock-loss hard stop.
     */
    device.external_clock_rtc_mode_selected = false;
    test_external_clock_model.running = false;
#endif

    transfer_count = test_spi_transfer_count;
    test_tick_ms = device.state_tick + 99u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        test_spi_transfer_count == transfer_count,
        "recovery cannot run before its fixed backoff");

    for (uint8_t attempt = 1u;
         attempt <= ICM42688_MAX_RECOVERY_ATTEMPTS;
         ++attempt) {
        test_tick_ms = device.state_tick + 100u;
        require_true(
            !icm42670p_poll(&device) &&
            device.state == ICM42670P_STATE_RESET &&
            device.recovery_attempt_count == attempt &&
            device.pending_count == 0u,
            "one backoff boundary starts one recovery attempt");
        require_true(
            !icm42670p_poll(&device) &&
            device.state == ICM42670P_STATE_ERROR &&
            device.recovery_attempt_count == attempt &&
            device.pending_count == 0u,
            "failed identity check returns to silent error state");
    }

    transfer_count = test_spi_transfer_count;
    test_tick_ms = device.state_tick + UINT32_C(10000);
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count ==
            ICM42688_MAX_RECOVERY_ATTEMPTS &&
        test_spi_transfer_count == transfer_count &&
        !icm42670p_pop_sample(&device, &sample),
        "recovery budget exhaustion is terminal and publication-free");
}

static void test_recovery_respects_minimum_gyro_on_time(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t transfer_count;

    init_driver(&device, &script, &capture);
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = 0u;
    device.chip = ICM42670P_CHIP_42688P;
    device.startup_power_command_attempted = true;
    device.startup_power_command_tick_ms = 1u;
    device.startup_power_command_timestamp_us = UINT32_C(1000);
    test_tick_ms = 101u;
    test_time_us =
        device.startup_power_command_timestamp_us +
        ICM42688_MIN_GYRO_ON_US - 11u;
    transfer_count = test_spi_transfer_count;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        test_spi_transfer_count == transfer_count,
        "fine clock blocks recovery one microsecond before gyro minimum");
    test_time_us =
        device.startup_power_command_timestamp_us +
        ICM42688_MIN_GYRO_ON_US - 10u;
#if ICM42688_USE_CLKIN_32KHZ
    device.external_clock_rtc_mode_selected = false;
    test_external_clock_model.running = false;
#endif
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        device.recovery_attempt_count == 1u,
        "fine gyro-on deadline releases a backed-off recovery");

    init_driver(&device, &script, &capture);
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = 0u;
    device.chip = ICM42670P_CHIP_42688P;
    device.startup_power_command_attempted = true;
    device.startup_power_command_tick_ms = 100u;
    device.startup_power_command_timestamp_us = UINT32_C(1000);
    test_tick_ms =
        device.startup_power_command_tick_ms +
        ICM42688_MIN_GYRO_ON_TICKS - 1u;
    test_time_us =
        device.startup_power_command_timestamp_us +
        ICM42688_MIN_GYRO_ON_US + UINT32_C(5000) - 10u;
    transfer_count = test_spi_transfer_count;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        test_spi_transfer_count == transfer_count,
        "coarse clock independently blocks early gyro recovery");
    test_tick_ms++;
#if ICM42688_USE_CLKIN_32KHZ
    device.external_clock_rtc_mode_selected = false;
    test_external_clock_model.running = false;
#endif
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        device.recovery_attempt_count == 1u,
        "coarse gyro-on deadline releases a backed-off recovery");
}

static void test_capture_end_register_snapshot_is_side_effect_safe(void)
{
    static const uint8_t expected_banks[
        TEST_CONFIG_SNAPSHOT_COUNT] = {0u, 0u, 1u, 1u, 2u, 0u};
    static const uint8_t expected_starts[
        TEST_CONFIG_SNAPSHOT_COUNT] = {
            0x11u, 0x4cu, 0x0bu, 0x7bu, 0x03u, 0x2du
        };
    static const uint16_t expected_lengths[
        TEST_CONFIG_SNAPSHOT_COUNT] = {6u, 42u, 4u, 1u, 3u, 1u};
    async_script_t script = {NULL, 0u, 0u, 0u, false, false, 0u};
    raw_capture_t raw_capture;
    config_snapshot_capture_t snapshot_capture;
    icm42670p_t device;
    icm42670p_int_status_observation_t int_status = {
        .mcu_time_us = 0u,
        .reset_generation = 7u,
        .value = 0x0eu,
        .valid = true,
    };
    uint32_t read_transaction_count;

    init_driver(&device, &script, &raw_capture);
    memset(&snapshot_capture, 0, sizeof(snapshot_capture));
    icm42670p_set_config_snapshot_observer(
        &device, capture_config_snapshot, &snapshot_capture);
    device.reset_count = 7u;

    device.async_phase = 1u;
    require_true(
        icm42670p_capture_end_register_snapshot(
            &device, &int_status) ==
            ICM42670P_CAPTURE_SNAPSHOT_BUSY,
        "active FIFO DMA makes end snapshot retryable");
    require_true(snapshot_capture.calls == 0u &&
                 test_spi_transfer_count == 0u,
                 "busy snapshot performs no blocking I/O");
    device.async_phase = 0u;

    memset(test_spi_rx, 0, sizeof(test_spi_rx));
    memset(test_spi_tx, 0, sizeof(test_spi_tx));
    test_spi_rx_length = 118u;
    test_spi_rx_index = 0u;
    test_spi_transfer_count = 0u;
    test_spi_fail_transfer_index = TEST_SPI_NO_FAILURE;
    test_spi_rx_ready = false;
    for (size_t transaction = 0u;
         transaction < test_spi_rx_length / 2u;
         ++transaction) {
        test_spi_rx[transaction * 2u + 1u] =
            (uint8_t)(transaction + 1u);
    }

    require_true(
        icm42670p_capture_end_register_snapshot(
            &device, &int_status) ==
            ICM42670P_CAPTURE_SNAPSHOT_COMPLETE,
        "end snapshot completes");
    require_true(!snapshot_capture.invalid &&
                 snapshot_capture.calls ==
                     TEST_CONFIG_SNAPSHOT_COUNT,
                 "all end snapshot ranges emitted");
    for (uint32_t index = 0u;
         index < TEST_CONFIG_SNAPSHOT_COUNT;
         ++index) {
        const config_snapshot_copy_t *snapshot =
            &snapshot_capture.snapshots[index];

        require_true(
            snapshot->bank == expected_banks[index] &&
            snapshot->start_address == expected_starts[index] &&
            snapshot->length == expected_lengths[index] &&
            snapshot->source ==
                ICM42670P_CONFIG_SNAPSHOT_PHYSICAL &&
            snapshot->phase ==
                ICM42670P_CONFIG_SNAPSHOT_AFTER_CAPTURE &&
            snapshot->complete_set &&
            snapshot->reset_generation == device.reset_count,
            "end snapshot metadata contract");
        require_true(
            snapshot->in_band_observation ==
                (index == TEST_CONFIG_SNAPSHOT_COUNT - 1u),
            "only INT_STATUS is an in-band observation");
    }
    require_true(
        snapshot_capture.snapshots[0].masks[0] == 0x01u &&
        snapshot_capture.snapshots[0].masks[3] == 0x3fu &&
        snapshot_capture.snapshots[1].masks[41] == 0xffu,
        "capture-end masks match startup qualification contract");
    require_true(
        snapshot_capture.snapshots[5].values[0] ==
            int_status.value &&
        snapshot_capture.snapshots[5].masks[0] == 0u &&
        snapshot_capture.snapshots[5].mcu_time_us ==
            int_status.mcu_time_us,
        "INT_STATUS evidence accepts cycle-zero time with explicit validity");

    read_transaction_count = 0u;
    for (size_t transfer = 0u;
         transfer < test_spi_transfer_count;
         transfer += 2u) {
        if ((test_spi_tx[transfer] & 0x80u) != 0u) {
            read_transaction_count++;
        }
        require_true(
            test_spi_tx[transfer] !=
                (uint8_t)(TEST_REG_INT_STATUS | 0x80u),
            "qualification never re-reads read-to-clear INT_STATUS");
    }
    require_true(read_transaction_count == 56u &&
                 test_spi_transfer_count == 118u &&
                 test_spi_rx_index == 118u &&
                 device.reg_bank == 0u,
                 "safe ranges are complete and bank zero is restored");

    memset(&snapshot_capture, 0, sizeof(snapshot_capture));
    int_status.valid = false;
    require_true(
        icm42670p_capture_end_register_snapshot(
            &device, &int_status) ==
            ICM42670P_CAPTURE_SNAPSHOT_INVALID &&
        snapshot_capture.calls == 0u,
        "missing in-band status fails qualification closed");

    int_status.valid = true;
    memset(test_spi_rx, 0, sizeof(test_spi_rx));
    memset(test_spi_tx, 0, sizeof(test_spi_tx));
    test_spi_rx_length = 2u;
    test_spi_rx_index = 0u;
    test_spi_transfer_count = 0u;
    test_spi_fail_transfer_index = 0u;
    test_spi_rx_ready = false;
    require_true(
        icm42670p_capture_end_register_snapshot(
            &device, &int_status) ==
            ICM42670P_CAPTURE_SNAPSHOT_IO_ERROR &&
        snapshot_capture.calls == 0u,
        "physical read failure emits no partial snapshot");
}

static void init_sensor_startup_fixture(icm42670p_t *device,
                                        async_script_t *script,
                                        raw_capture_t *capture)
{
    init_driver(device, script, capture);
    memset(&test_sensor_model, 0, sizeof(test_sensor_model));
    test_sensor_model.selected_bank = 0u;
    test_sensor_model.registers[0][TEST_REG_WHO_AM_I] =
        TEST_WHO_AM_I;
    /*
     * Bit 5 is outside both mode fields. It proves that OFF verification is
     * masked while the literal production power command clears non-mode bits.
     */
    test_sensor_model.registers[0][TEST_REG_PWR_MGMT0] =
        UINT8_C(0x20);
    test_sensor_model_enabled = true;
    test_sensor_model_rx = 0u;
    reset_external_clock_model(false);

    device->chip = ICM42670P_CHIP_42688P;
    device->state = ICM42670P_STATE_START_SENSORS;
    device->status = 0u;
    device->who_am_i = TEST_WHO_AM_I;
    device->reg_bank = 0u;
    device->reset_count = 7u;
    device->startup_sequence_generation = device->reset_count;
    device->sample_period_us = (uint16_t)TEST_SAMPLE_PERIOD_US;
    device->source_rate_hz = (uint16_t)ICM42688_ODR_HZ;
#if ICM42688_USE_CLKIN_32KHZ
    device->external_clock_running = false;
    device->external_clock_rtc_mode_selected = false;
#endif
}

static size_t model_count_operations(bool read,
                                     uint8_t bank,
                                     uint8_t reg)
{
    size_t count = 0u;

    for (uint16_t index = 0u;
         index < test_sensor_model.trace_count;
         ++index) {
        const test_spi_trace_t *trace =
            &test_sensor_model.trace[index];

        if (trace->read == read &&
            trace->bank == bank &&
            trace->reg == reg) {
            count++;
        }
    }
    return count;
}

static size_t model_find_operation(bool read,
                                   uint8_t bank,
                                   uint8_t reg,
                                   size_t start)
{
    for (size_t index = start;
         index < test_sensor_model.trace_count;
         ++index) {
        const test_spi_trace_t *trace =
            &test_sensor_model.trace[index];

        if (trace->read == read &&
            trace->bank == bank &&
            trace->reg == reg) {
            return index;
        }
    }
    return SIZE_MAX;
}

static void start_sensor_to_power_fence(icm42670p_t *device,
                                        async_script_t *script,
                                        raw_capture_t *capture)
{
    init_sensor_startup_fixture(device, script, capture);
    require_true(
        !icm42670p_poll(device) &&
        device->state ==
            ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE &&
        device->startup_power_command_attempted &&
        device->startup_power_command_succeeded,
        "startup configures while OFF and reaches the power fence");
    require_true(
        (test_sensor_model.registers[0][TEST_REG_INT_CONFIG1] &
             UINT8_C(0x70)) == TEST_INT_CONFIG1_TIMING,
        "INT_CONFIG1 follows the datasheet pulse/deassert rate profile and "
        "clears INT_ASYNC_RESET");
    require_true(
        (test_sensor_model.registers[0][TEST_REG_INT_CONFIG] &
             UINT8_C(0x04)) == TEST_INT1_MODE,
        "INT1 remains pulsed so clearing status cannot strand FIFO data");
}

#if ICM42688_ENABLE_INT2_FIFO_FULL && !ICM42688_USE_CLKIN_32KHZ
static void test_internal_clock_int2_configuration(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    start_sensor_to_power_fence(&device, &script, &capture);

    require_true(
        (test_sensor_model.registers[0][TEST_REG_INT_CONFIG] &
             UINT8_C(0x38)) == UINT8_C(0x38),
        "internal-clock INT2 is latched active-high push-pull before FIFO "
        "sources are safely unmasked");
    require_true(
        (test_sensor_model.registers[1][TEST_REG_BANK1_INTF_CONFIG5] &
             UINT8_C(0x06)) == 0u &&
        (test_sensor_model.registers[0][TEST_REG_INTF_CONFIG1] &
             UINT8_C(0x04)) == 0u &&
        (test_sensor_model.registers[0][TEST_REG_TMST_CONFIG] &
             UINT8_C(0x08)) == 0u,
        "internal-clock INT2 keeps pin 9 in INT2 mode and RTC timing off");
    require_true(
        device.external_clock_io.start == NULL &&
        device.external_clock_io.stop == NULL &&
        device.external_clock_io.is_running == NULL &&
        device.external_clock_start_count == 0u &&
        device.external_clock_stop_count == 0u &&
        device.external_clock_fault_count == 0u &&
        !device.external_clock_running &&
        !device.external_clock_rtc_mode_selected,
        "internal-clock INT2 never installs or invokes CLKIN callbacks");
}
#endif

#if ICM42688_USE_CLKIN_32KHZ
static void test_external_clock_startup_order_and_registers(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t pin9_write;
    size_t pin9_readback;
    size_t rtc_write;

    start_sensor_to_power_fence(&device, &script, &capture);
    pin9_write = model_find_operation(
        false, 1u, TEST_REG_BANK1_INTF_CONFIG5, 0u);
    pin9_readback = model_find_operation(
        true, 1u, TEST_REG_BANK1_INTF_CONFIG5,
        pin9_write + 1u);
    rtc_write = model_find_operation(
        false, 0u, TEST_REG_INTF_CONFIG1, 0u);

    require_true(
        pin9_write != SIZE_MAX &&
        pin9_readback != SIZE_MAX &&
        pin9_write < pin9_readback &&
        pin9_readback <
            test_external_clock_model.trace_count_at_start &&
        rtc_write >=
            test_external_clock_model.trace_count_at_start,
        "pin-9 write/readback precedes CLKIN and RTC_MODE follows it");
    require_true(
        test_external_clock_model.start_calls == 1u &&
        test_external_clock_model.running &&
        test_external_clock_model.pin9_at_start ==
            UINT8_C(0x04) &&
        test_external_clock_model.rtc_mode_at_start == 0u &&
        device.external_clock_running &&
        device.external_clock_rtc_mode_selected &&
        device.external_clock_start_count == 1u &&
        device.external_clock_fault_count == 0u,
        "CLKIN starts once only after the sensor input mux is verified");
    require_true(
        (test_sensor_model.registers[0]
             [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04)) != 0u &&
        (test_sensor_model.registers[0]
             [TEST_REG_TMST_CONFIG] & UINT8_C(0x08)) != 0u,
        "RTC_MODE and official RTC-tick timestamp resolution are active");
}

static void test_external_clock_recovery_is_contention_safe(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t first_reset_write;

    start_sensor_to_power_fence(&device, &script, &capture);
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = test_tick_ms;
    device.startup_power_command_attempted = false;
    test_tick_ms += UINT32_C(100);

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RESET &&
        !device.external_clock_running &&
        !device.external_clock_rtc_mode_selected &&
        !test_external_clock_model.running &&
        test_external_clock_model.stop_calls == 1u &&
        test_external_clock_model.rtc_mode_at_stop == 0u &&
        device.external_clock_stop_count == 1u,
        "recovery clears RTC_MODE before making CLKIN high-Z");
    first_reset_write = model_find_operation(
        false, 0u, TEST_REG_DEVICE_CONFIG, 0u);
    require_true(
        first_reset_write == SIZE_MAX &&
        test_external_clock_model.trace_count_at_stop ==
            test_sensor_model.trace_count,
        "sensor reset cannot occur in the same step as CLKIN disconnect");

    require_true(
        !icm42670p_poll(&device) &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) != SIZE_MAX &&
        !test_external_clock_model.running,
        "soft reset is attempted only after pin 9 is high-Z");
}

static void test_external_clock_commanded_mcu_reset_is_safe(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    start_sensor_to_power_fence(&device, &script, &capture);
    device.async_phase = TEST_ASYNC_PHASE_WAIT_COUNT;
    script.active = true;
    require_true(
        icm42670p_prepare_mcu_reset(&device) &&
        device.state == ICM42670P_STATE_OFF &&
        device.async_phase == TEST_ASYNC_PHASE_IDLE &&
        script.abort_count == 1u &&
        !device.external_clock_running &&
        !test_external_clock_model.running &&
        test_external_clock_model.stop_calls == 1u &&
        test_external_clock_model.rtc_mode_at_stop == 0u &&
        device.external_clock_stop_count == 1u,
        "commanded MCU reset aborts DMA, clears RTC mode, and proves high-Z");

    start_sensor_to_power_fence(&device, &script, &capture);
    test_spi_fail_transfer_index = test_spi_transfer_count;
    require_true(
        !icm42670p_prepare_mcu_reset(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.external_clock_running &&
        test_external_clock_model.running &&
        test_external_clock_model.stop_calls == 0u,
        "unverified RTC clear forbids a commanded MCU reset");
}

static void test_external_clock_loss_after_rtc_requires_power_cycle(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    start_sensor_to_power_fence(&device, &script, &capture);
    require_true(
        device.external_clock_rtc_mode_selected &&
        (test_sensor_model.registers[0]
             [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04)) != 0u,
        "fixture enters externally clocked RTC mode");

    test_external_clock_model.running = false;
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = test_tick_ms;
    device.startup_power_command_attempted = false;
    test_tick_ms += UINT32_C(100);

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count == 1u &&
        device.external_clock_rtc_mode_selected &&
        !device.external_clock_running &&
        test_external_clock_model.stop_calls == 1u &&
        test_external_clock_model.rtc_mode_at_stop != 0u &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) == SIZE_MAX,
        "clock loss after RTC selection is fail-closed and never resets");
    require_true(
        !icm42670p_prepare_mcu_reset(&device) &&
        device.external_clock_rtc_mode_selected &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) == SIZE_MAX,
        "commanded MCU reset cannot strand a retained RTC-mode sensor");
}

static void test_external_clock_clear_failure_blocks_reset(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    start_sensor_to_power_fence(&device, &script, &capture);
    device.state = ICM42670P_STATE_ERROR;
    device.state_tick = test_tick_ms;
    device.startup_power_command_attempted = false;
    test_spi_fail_transfer_index = test_spi_transfer_count;
    test_tick_ms += UINT32_C(100);

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count == 1u &&
        device.external_clock_running &&
        test_external_clock_model.running &&
        test_external_clock_model.stop_calls == 0u &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) == SIZE_MAX,
        "unverified RTC clear leaves CLKIN running and blocks reset");
}

static void test_external_clock_start_health_is_fail_closed(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_sensor_startup_fixture(&device, &script, &capture);
    test_external_clock_model.start_reports_success = false;
    test_external_clock_model.start_produces_clock = true;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        !device.startup_power_command_attempted &&
        !device.external_clock_running &&
        test_external_clock_model.start_calls == 1u &&
        test_external_clock_model.stop_calls == 1u &&
        device.external_clock_stop_count == 1u &&
        (test_sensor_model.registers[0]
             [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04)) == 0u,
        "failed partial clock start requires a proved high-Z rollback");

    init_sensor_startup_fixture(&device, &script, &capture);
    test_external_clock_model.start_reports_success = false;
    test_external_clock_model.start_produces_clock = true;
    test_external_clock_model.stop_ok = false;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.external_clock_running &&
        !device.startup_power_command_attempted &&
        test_external_clock_model.start_calls == 1u &&
        test_external_clock_model.stop_calls == 2u,
        "unproved rollback after failed start remains electrically unknown");
    test_tick_ms = device.state_tick + UINT32_C(100);
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count == 1u &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) == SIZE_MAX,
        "failed-start electrical uncertainty blocks the recovery reset");

    init_sensor_startup_fixture(&device, &script, &capture);
    test_external_clock_model.start_produces_clock = false;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        !device.startup_power_command_attempted &&
        !device.external_clock_running &&
        test_external_clock_model.start_calls == 1u &&
        test_external_clock_model.stop_calls == 1u &&
        device.external_clock_stop_count == 1u &&
        (test_sensor_model.registers[0]
             [TEST_REG_INTF_CONFIG1] & UINT8_C(0x04)) == 0u,
        "reported start without timer progress is stopped before RTC mode");

    init_sensor_startup_fixture(&device, &script, &capture);
    test_external_clock_model.start_produces_clock = false;
    test_external_clock_model.stop_ok = false;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.external_clock_running &&
        !device.startup_power_command_attempted,
        "failed cleanup after inconsistent start remains electrically unknown");
    test_tick_ms = device.state_tick + UINT32_C(100);
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        device.recovery_attempt_count == 1u &&
        model_find_operation(
            false, 0u, TEST_REG_DEVICE_CONFIG, 0u) == SIZE_MAX,
        "electrically unknown pin state blocks the recovery reset");
}

static void test_external_clock_callbacks_are_mandatory(void)
{
    icm42670p_t device;

    memset(&device, 0, sizeof(device));
    icm42670p_init(&device, &test_spi, &test_gpio, 0u);
    icm42670p_start(&device);
    require_true(
        device.state == ICM42670P_STATE_ERROR &&
        device.external_clock_fault_count == 1u &&
        device.config_error_count == 1u &&
        !device.power_on_register_fence_pending,
        "CLKIN build fails closed before reset when callbacks are absent");
}
#endif

static void test_startup_power_is_last_and_fence_has_no_io(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    size_t power_read;
    size_t power_write;
    size_t first_config_write = SIZE_MAX;
    uint16_t trace_at_power;
    uint32_t power_tick;
    uint32_t power_time;

    start_sensor_to_power_fence(&device, &script, &capture);
    power_read = model_find_operation(
        true, 0u, TEST_REG_PWR_MGMT0, 0u);
    power_write = model_find_operation(
        false, 0u, TEST_REG_PWR_MGMT0, 0u);
    for (size_t index = 0u;
         index < test_sensor_model.trace_count;
         ++index) {
        const test_spi_trace_t *trace =
            &test_sensor_model.trace[index];

        if (!trace->read && trace->reg != TEST_REG_BANK_SEL) {
            first_config_write = index;
            break;
        }
    }

    require_true(
        power_read != SIZE_MAX &&
        power_write != SIZE_MAX &&
        power_read < first_config_write &&
        model_count_operations(
            false, 0u, TEST_REG_PWR_MGMT0) == 1u,
        "physical OFF verification precedes every config write");
    require_true(
        power_write ==
            (size_t)test_sensor_model.trace_count - 1u &&
        test_sensor_model.trace[power_write].value ==
            UINT8_C(0x0f),
        "PWR_MGMT0 is the sole and last configuration write");
    require_true(
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE0] &
             TEST_PRIMARY_INT1_ROUTE_MASK) == 0u &&
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE3] & UINT8_C(0x02)) == 0u,
        "both FIFO interrupt routes are gated before power-on");

    trace_at_power = test_sensor_model.trace_count;
    power_tick = device.startup_power_command_tick_ms;
    power_time = device.startup_power_command_timestamp_us;
    require_true(!icm42670p_poll(&device) &&
                 test_sensor_model.trace_count == trace_at_power,
                 "same-tick fence poll performs no sensor I/O");

    test_tick_ms = power_tick + 1u;
    test_time_us = power_time + UINT32_C(500) - 10u;
    require_true(!icm42670p_poll(&device) &&
                 device.state ==
                     ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE &&
                 test_sensor_model.trace_count == trace_at_power,
                 "fine deadline alone cannot release the coarse fence");

    test_tick_ms = power_tick + 2u;
    test_time_us = power_time + UINT32_C(500) - 10u;
    require_true(!icm42670p_poll(&device) &&
                 device.state ==
                     ICM42670P_STATE_DISCARD_STARTUP_SAMPLES &&
                 test_sensor_model.trace_count == trace_at_power,
                 "dual-clock fence releases without same-poll I/O");
    require_true(capture.calls == 0u &&
                 device.pending_count == 0u &&
                 device.sample_count == 0u &&
                 device.native_update_count == 0u,
                 "startup fence cannot publish a sample");
}

static void test_startup_fence_requires_200us_fine_deadline(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint16_t trace_at_power;
    uint32_t power_tick;
    uint32_t power_time;

    start_sensor_to_power_fence(&device, &script, &capture);
    trace_at_power = test_sensor_model.trace_count;
    power_tick = device.startup_power_command_tick_ms;
    power_time = device.startup_power_command_timestamp_us;

    test_tick_ms = power_tick + 2u;
    test_time_us = power_time +
                   ICM42688_STARTUP_REGISTER_FENCE_US - 11u;
    require_true(!icm42670p_poll(&device) &&
                 device.state ==
                     ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE &&
                 test_sensor_model.trace_count == trace_at_power,
                 "one microsecond below the fine fence remains silent");

    test_time_us = power_time +
                   ICM42688_STARTUP_REGISTER_FENCE_US - 10u;
    require_true(!icm42670p_poll(&device) &&
                 device.state ==
                     ICM42670P_STATE_DISCARD_STARTUP_SAMPLES &&
                 test_sensor_model.trace_count == trace_at_power,
                 "fine fence releases exactly at its deadline");
}

static void test_startup_discards_for_full_window_then_proves_empty(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    startup_event_capture_t startup_capture;
    uint32_t power_tick;
    uint32_t power_time;
    size_t flush_write;
    size_t first_empty_read;
    size_t second_empty_read;

    memset(&startup_capture, 0, sizeof(startup_capture));
    init_sensor_startup_fixture(&device, &script, &capture);
    icm42670p_set_acquisition_startup_observer(
        &device, capture_startup_event, &startup_capture);
    require_true(
        !icm42670p_poll(&device) &&
        device.state ==
            ICM42670P_STATE_WAIT_STARTUP_REGISTER_FENCE &&
        device.startup_power_command_attempted &&
        device.startup_power_command_succeeded,
        "startup fixture reaches the power fence");
    power_tick = device.startup_power_command_tick_ms;
    power_time = device.startup_power_command_timestamp_us;
    test_tick_ms =
        power_tick + ICM42688_STARTUP_REGISTER_FENCE_TICKS;
    test_time_us =
        power_time + ICM42688_STARTUP_REGISTER_FENCE_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state ==
            ICM42670P_STATE_DISCARD_STARTUP_SAMPLES,
        "settling fixture clears the access fence");

    for (uint32_t elapsed_ticks =
             ICM42688_STARTUP_REGISTER_FENCE_TICKS;
         elapsed_ticks < ICM42688_STARTUP_DISCARD_TICKS;
         ++elapsed_ticks) {
        test_tick_ms = power_tick + elapsed_ticks;
        test_time_us = power_time +
                       elapsed_ticks * UINT32_C(1000) - 10u;
        test_sensor_model.fifo_count_bytes =
            (uint16_t)TEST_FIFO_BYTES_PER_CONTROLLER_TICK;
        require_true(!icm42670p_poll(&device) &&
                     device.state ==
                         ICM42670P_STATE_DISCARD_STARTUP_SAMPLES &&
                     test_sensor_model.fifo_count_bytes == 0u &&
                     capture.calls == 0u &&
                     device.pending_count == 0u &&
                     device.sample_count == 0u,
                     "startup FIFO is drained without publication");
        require_true(
            (test_sensor_model.registers[0]
                 [TEST_REG_INT_SOURCE0] &
                 TEST_PRIMARY_INT1_ROUTE_MASK) == 0u &&
            (test_sensor_model.registers[0]
                 [TEST_REG_INT_SOURCE3] & UINT8_C(0x02)) == 0u,
            "discard interval keeps both FIFO interrupt routes quiet");
    }

    require_true(
        device.startup_drain_count != 0u &&
        device.startup_discarded_bytes ==
            device.startup_drain_count *
                TEST_FIFO_BYTES_PER_CONTROLLER_TICK,
        "discard interval drains every 1 kHz controller window");
    test_tick_ms =
        power_tick + ICM42688_STARTUP_DISCARD_TICKS;
    test_time_us =
        power_time + ICM42688_STARTUP_DISCARD_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_FINALIZE_STARTUP &&
        capture.calls == 0u &&
        device.pending_count == 0u,
        "both settling clocks gate finalization");

    test_sensor_model.fifo_count_bytes = 2u * TEST_FIFO_BYTES;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_RUNNING &&
        (device.status & ICM42670P_STATUS_ONLINE) != 0u,
        "final flush and physical readback gate RUNNING");

    flush_write = model_find_operation(
        false, 0u, TEST_REG_SIGNAL_PATH_RESET, 0u);
    first_empty_read = model_find_operation(
        true, 0u, TEST_REG_FIFO_COUNTH, flush_write + 1u);
    second_empty_read = model_find_operation(
        true, 0u, TEST_REG_FIFO_COUNTH,
        first_empty_read + 1u);
    require_true(
        flush_write != SIZE_MAX &&
        first_empty_read != SIZE_MAX &&
        second_empty_read != SIZE_MAX &&
        first_empty_read < second_empty_read &&
        test_sensor_model.trace[second_empty_read].time_us -
            test_sensor_model.trace[first_empty_read].time_us >=
                device.sample_period_us,
        "final proof observes two empty counts one ODR apart");
    require_true(
        model_find_operation(
            true, 1u, UINT8_C(0x0b),
            second_empty_read + 1u) != SIZE_MAX &&
        model_find_operation(
            true, 2u, UINT8_C(0x03),
            second_empty_read + 1u) != SIZE_MAX &&
        device.reg_bank == 0u &&
        model_count_operations(
            false, 0u, TEST_REG_PWR_MGMT0) == 1u,
        "banked physical readback completes without another power write");
    require_true(
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE0] &
             TEST_PRIMARY_INT1_ROUTE_MASK) ==
                TEST_PRIMARY_INT1_ROUTE &&
#if ICM42688_USE_CLKIN_32KHZ
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE0] & UINT8_C(0x02)) != 0u &&
#endif
#if ICM42688_ENABLE_INT2_FIFO_FULL
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE0] & UINT8_C(0x02)) == 0u &&
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE3] & UINT8_C(0x02)) != 0u &&
#else
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE3] & UINT8_C(0x02)) == 0u &&
#endif
        true,
        "qualified routes are restored only after stable-empty proof");
    require_true(
        device.startup_sequence_count == 1u &&
        device.startup_sequence_generation == device.reset_count &&
        capture.calls == 0u &&
        device.pending_count == 0u &&
        device.sample_count == 0u &&
        device.native_update_count == 0u,
        "qualified startup remains publication-free through RUNNING entry");
    require_true(
        !startup_capture.invalid &&
        startup_capture.calls ==
            TEST_STARTUP_PHASE_COUNT,
        "startup emits exactly one complete five-phase chronology");
    for (uint32_t index = 0u;
         index < startup_capture.calls;
         ++index) {
        const icm42670p_acquisition_startup_event_t *event =
            &startup_capture.events[index];

        require_true(
            event->phase ==
                (icm42670p_acquisition_startup_phase_t)(index + 1u) &&
            event->reset_generation == device.reset_count &&
            event->success,
            "startup chronology is ordered, reset-bound, and successful");
        if (index != 0u) {
            require_true(
                (uint32_t)(event->mcu_time_us -
                    startup_capture.events[index - 1u].mcu_time_us) <
                    UINT32_MAX / 2u,
                "startup chronology timestamps move forward modulo u32");
        }
    }
    require_true(
        startup_capture.events[0].detail == UINT32_C(0x0f) &&
        startup_capture.events[1].detail >=
            ICM42688_STARTUP_REGISTER_FENCE_US &&
        startup_capture.events[2].mcu_time_us -
            startup_capture.events[0].mcu_time_us >=
                ICM42688_STARTUP_DISCARD_US &&
        startup_capture.events[3].detail == 0u &&
        startup_capture.events[4].detail == UINT32_C(0x0f),
        "startup chronology carries exact power, timing, and empty proof");
}

static void test_startup_second_empty_proof_fails_closed(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;
    uint32_t power_tick;
    uint32_t power_time;
    uint32_t count_reads_before_finalize;
    size_t first_empty_read;
    size_t second_empty_read;

    start_sensor_to_power_fence(&device, &script, &capture);
    power_tick = device.startup_power_command_tick_ms;
    power_time = device.startup_power_command_timestamp_us;
    test_tick_ms =
        power_tick + ICM42688_STARTUP_REGISTER_FENCE_TICKS;
    test_time_us =
        power_time + ICM42688_STARTUP_REGISTER_FENCE_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state ==
            ICM42670P_STATE_DISCARD_STARTUP_SAMPLES,
        "second-empty failure fixture clears the access fence");

    test_tick_ms =
        power_tick + ICM42688_STARTUP_DISCARD_TICKS;
    test_time_us =
        power_time + ICM42688_STARTUP_DISCARD_US - 10u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_FINALIZE_STARTUP,
        "second-empty failure fixture reaches final proof");

    count_reads_before_finalize =
        test_sensor_model.fifo_count_read_count;
    test_sensor_model.force_nonzero_fifo_count_read =
        count_reads_before_finalize + 2u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        (device.status & ICM42670P_STATUS_ONLINE) == 0u &&
        (device.status & ICM42670P_STATUS_CFG_ERROR) != 0u,
        "in-flight FIFO byte on the second proof fails startup closed");

    first_empty_read = model_find_operation(
        true, 0u, TEST_REG_FIFO_COUNTH, 0u);
    second_empty_read = model_find_operation(
        true, 0u, TEST_REG_FIFO_COUNTH,
        first_empty_read + 1u);
    require_true(
        first_empty_read != SIZE_MAX &&
        second_empty_read != SIZE_MAX &&
        test_sensor_model.trace[second_empty_read].time_us -
            test_sensor_model.trace[first_empty_read].time_us >=
                device.sample_period_us,
        "failed second proof still observes the complete ODR interval");
    require_true(
        test_sensor_model.registers[0][TEST_REG_FIFO_CONFIG1] ==
            UINT8_C(0x20) &&
        (test_sensor_model.registers[0]
             [TEST_REG_INT_SOURCE0] &
             TEST_PRIMARY_INT1_ROUTE_MASK) == 0u &&
        model_find_operation(
            true, 1u, UINT8_C(0x0b),
            second_empty_read + 1u) == SIZE_MAX &&
        model_count_operations(
            false, 0u, TEST_REG_PWR_MGMT0) == 1u &&
        capture.calls == 0u &&
        device.pending_count == 0u,
        "failed stable-empty proof leaves producers and routes gated");
}

static void test_startup_rejects_non_off_sensor_modes(void)
{
    async_script_t script = {0};
    raw_capture_t capture;
    icm42670p_t device;

    init_sensor_startup_fixture(&device, &script, &capture);
    test_sensor_model.registers[0][TEST_REG_PWR_MGMT0] =
        UINT8_C(0x24);
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_ERROR &&
        !device.startup_power_command_attempted &&
        model_count_operations(
            false, 0u, TEST_REG_PWR_MGMT0) == 0u,
        "non-OFF gyro state fails before the power command");
    require_true(
        (device.status & ICM42670P_STATUS_ONLINE) == 0u &&
        (device.status & ICM42670P_STATUS_CFG_ERROR) != 0u &&
        capture.calls == 0u &&
        device.pending_count == 0u,
        "failed OFF verification is externally visible and silent");
}

static void make_terminal_self_test(
    icm42670p_t *device,
    icm42688_self_test_runtime_state_t runtime_state,
    icm42688_self_test_runtime_result_t result,
    uint32_t fault_flags)
{
    test_tick_ms = 1u;
    test_time_us = 1000u;
    test_cycles = 100u;
    memset(test_spi_rx, 0, sizeof(test_spi_rx));
    memset(test_spi_tx, 0, sizeof(test_spi_tx));
    test_spi_rx_length = 0u;
    test_spi_rx_index = 0u;
    test_spi_transfer_count = 0u;
    test_spi_fail_transfer_index = TEST_SPI_NO_FAILURE;
    test_spi_rx_ready = false;
    test_sensor_model_enabled = false;
    memset(&test_sensor_model, 0, sizeof(test_sensor_model));
    test_sensor_model_rx = 0u;
    icm42670p_init(
        device, &test_spi, &test_gpio, UINT32_C(1));
    install_external_clock_io(device);
    device->chip = ICM42670P_CHIP_42688P;
    device->reset_count = 7u;
    device->state = ICM42670P_STATE_SELF_TEST;
    device->self_test_runtime.state = runtime_state;
    device->self_test_runtime.evidence.reset_generation =
        device->reset_count;
    device->self_test_runtime.evidence.result = result;
    device->self_test_runtime.evidence.fault_flags = fault_flags;
    device->self_test_runtime.evidence.evaluation_passed =
        result == ICM42688_SELF_TEST_RUNTIME_RESULT_PASS;
    device->self_test_runtime.evidence.restore_succeeded = true;
    device->self_test_runtime.evidence.fifo_flushed = true;
}

static void test_self_test_pass_gates_sensor_start_and_emits_once(void)
{
    icm42670p_t device;
    icm42670p_self_test_status_t status;
    self_test_capture_t capture;

    memset(&capture, 0, sizeof(capture));
    make_terminal_self_test(
        &device,
        ICM42688_SELF_TEST_RUNTIME_PASSED,
        ICM42688_SELF_TEST_RUNTIME_RESULT_PASS,
        0u);
    icm42670p_set_self_test_observer(
        &device, capture_self_test, &capture);

    require_true(!icm42670p_poll(&device),
                 "terminal pass handled without sample");
#if ICM42688_POST_SELF_TEST_SOFT_RESET
    require_true(
        device.state ==
            ICM42670P_STATE_POST_SELF_TEST_SOFT_RESET,
        "pass advances to characterization reset gate");
#else
    require_true(device.state == ICM42670P_STATE_START_SENSORS,
                 "pass advances to sensor start gate");
#endif
    require_true(capture.calls == 1u &&
                 capture.evidence.reset_generation == 7u &&
                 capture.completion_mcu_time_us != 0u,
                 "pass evidence emitted once");
    icm42670p_get_self_test_status(&device, &status);
    require_true(status.started && status.complete && status.passed &&
                 status.result ==
                     ICM42688_SELF_TEST_RUNTIME_RESULT_PASS &&
                 status.reset_generation == 7u,
                 "pass status is reset-bound");
#if !ICM42688_POST_SELF_TEST_SOFT_RESET
    require_true(
        device.post_self_test_soft_reset_count == 0u &&
        device.post_self_test_soft_reset_generation == 0u,
        "disabled variant leaves reset evidence zero");
#endif

    require_true(capture.calls == 1u,
                 "pass observer is not duplicated");
}

#if ICM42688_POST_SELF_TEST_SOFT_RESET
static size_t count_blocking_write(uint8_t reg, uint8_t value)
{
    size_t count = 0u;

    for (size_t transfer = 0u;
         transfer + 1u < test_spi_transfer_count;
         transfer += 2u) {
        if (test_spi_tx[transfer] == reg &&
            test_spi_tx[transfer + 1u] == value) {
            count++;
        }
    }
    return count;
}

static void enter_post_self_test_reset(icm42670p_t *device,
                                       self_test_capture_t *capture)
{
    memset(capture, 0, sizeof(*capture));
    make_terminal_self_test(
        device,
        ICM42688_SELF_TEST_RUNTIME_PASSED,
        ICM42688_SELF_TEST_RUNTIME_RESULT_PASS,
        0u);
    icm42670p_set_self_test_observer(
        device, capture_self_test, capture);
    require_true(
        !icm42670p_poll(device) &&
        device->state ==
            ICM42670P_STATE_POST_SELF_TEST_SOFT_RESET &&
        capture->calls == 1u,
        "terminal pass reaches one-shot reset state");
}

static void issue_post_self_test_reset(icm42670p_t *device)
{
    require_true(!icm42670p_poll(device),
                 "one-shot reset command emits no sample");
    require_true(
        device->state ==
            ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET,
        "successful reset command reaches bounded wait");
    require_true(
        test_spi_transfer_count == 2u &&
        test_spi_tx[0] == TEST_REG_DEVICE_CONFIG &&
        test_spi_tx[1] == TEST_DEVICE_SOFT_RESET &&
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u,
        "exactly one documented device soft reset is issued");
}

static void advance_post_reset_past_quiet_interval(
    icm42670p_t *device)
{
    const size_t reset_transfer_count = test_spi_transfer_count;
    const uint32_t reset_tick = device->state_tick;

    require_true(
        !icm42670p_poll(device) &&
        test_spi_transfer_count == reset_transfer_count,
        "post-self-test reset performs no same-tick register access");
    test_tick_ms = reset_tick + 1u;
    require_true(
        !icm42670p_poll(device) &&
        device->state ==
            ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET &&
        test_spi_transfer_count == reset_transfer_count,
        "one early tick boundary cannot end post-reset quiet interval");
    test_tick_ms = reset_tick + 2u;
}

static void test_post_self_test_soft_reset_success(void)
{
    icm42670p_t device;
    icm42670p_self_test_status_t status;
    self_test_capture_t capture;
    uint32_t reset_generation;

    enter_post_self_test_reset(&device, &capture);
    reset_generation = device.reset_count;
    device.gyro_ringdown_guard_count = 1u;
    device.gyro_ringdown_guard_generation = reset_generation;
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
    device.gyro_ringdown_guard_requested_us =
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US;
    device.gyro_ringdown_guard_actual_us =
        ICM42688_GYRO_RINGDOWN_GUARD_REQUESTED_DWELL_US + 37u;
#else
    device.gyro_ringdown_guard_requested_us = 0u;
    device.gyro_ringdown_guard_actual_us = UINT32_C(20000);
#endif
    device.gyro_first_enable_command_timestamp_us =
        UINT32_C(123456);
    device.gyro_reset_command_timestamp_us = UINT32_C(1000);
    device.gyro_reset_command_tick_ms = UINT32_C(1);
    device.gyro_reset_command_timestamp_valid = true;
    device.fifo_sensor_time_unwrapped_us = UINT64_C(98765);
    device.fifo_timestamp_accumulator.remainder_numerator = 11u;
    device.fifo_timestamp_accumulator.scale_numerator = 32u;
    device.fifo_timestamp_accumulator.scale_denominator = 30u;
    device.fifo_sensor_timestamp_raw = UINT16_C(789);
    issue_post_self_test_reset(&device);
    require_true(
        device.fifo_sensor_time_unwrapped_us == 0u &&
            device.fifo_timestamp_accumulator.remainder_numerator == 0u &&
            device.fifo_timestamp_accumulator.scale_numerator == 0u &&
            device.fifo_timestamp_accumulator.scale_denominator == 0u &&
            device.fifo_sensor_timestamp_raw == 0u,
        "post-self-test device reset starts a new timestamp domain");

    advance_post_reset_past_quiet_interval(&device);
    test_spi_rx_length = 8u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[5] = UINT8_C(0x00);
    test_spi_rx[7] = TEST_RESET_DONE;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_START_SENSORS,
        "identity and reset-done gate sensor start");
    require_true(
        test_spi_transfer_count == 10u &&
        test_spi_tx[2] == UINT8_C(0x76) &&
        test_spi_tx[3] == UINT8_C(0x00) &&
        test_spi_tx[4] ==
            (uint8_t)(TEST_REG_WHO_AM_I | UINT8_C(0x80)) &&
        test_spi_tx[6] ==
            (uint8_t)(TEST_REG_DEVICE_CONFIG |
                      UINT8_C(0x80)) &&
        test_spi_tx[8] ==
            (uint8_t)(TEST_REG_INT_STATUS | UINT8_C(0x80)),
        "completion validates identity and cleared reset before status");

    require_true(
        device.state == ICM42670P_STATE_START_SENSORS &&
        test_spi_transfer_count == 10u &&
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u,
        "validated reset gates the separate production startup sequence");
    require_true(device.reset_count == reset_generation &&
                 reset_generation == 7u,
                 "pre-publication cleanup reset preserves logical generation");
    require_true(
        device.post_self_test_soft_reset_count == 1u &&
        device.post_self_test_soft_reset_generation ==
            reset_generation,
        "successful validation latches one same-generation reset");
    require_true(
        device.gyro_ringdown_guard_count == 1u &&
        device.gyro_ringdown_guard_generation == reset_generation &&
        device.gyro_first_enable_command_timestamp_us ==
            UINT32_C(123456) &&
        device.gyro_reset_command_timestamp_us == UINT32_C(1000) &&
        device.gyro_reset_command_tick_ms == UINT32_C(1) &&
        device.gyro_reset_command_timestamp_valid,
        "post-self-test reset preserves initial command-boundary evidence");
    icm42670p_get_self_test_status(&device, &status);
    require_true(
        status.complete && status.passed &&
        status.reset_generation == reset_generation &&
        capture.calls == 1u,
        "self-test evidence remains bound and is not rerun");
}

static void test_post_self_test_soft_reset_write_failure_is_latched(void)
{
    icm42670p_t device;
    self_test_capture_t capture;

    enter_post_self_test_reset(&device, &capture);
    test_spi_fail_transfer_index = 0u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED,
        "reset command SPI failure is fail-closed");
    require_true(
        test_spi_transfer_count == 1u &&
        device.bad_transfer_count == 1u &&
        device.post_self_test_soft_reset_count == 0u &&
        device.post_self_test_soft_reset_generation == 0u &&
        (device.status & ICM42670P_STATUS_XFER_ERROR) != 0u &&
        (device.status & ICM42670P_STATUS_CFG_ERROR) != 0u,
        "reset write failure remains externally visible");

    test_tick_ms += 10000u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        test_spi_transfer_count == 1u &&
        capture.calls == 1u,
        "failed reset cannot retry or rerun self-test");
}

static void test_post_self_test_soft_reset_count_saturates(void)
{
    icm42670p_t device;
    self_test_capture_t capture;

    enter_post_self_test_reset(&device, &capture);
    issue_post_self_test_reset(&device);
    device.post_self_test_soft_reset_count = UINT32_MAX;
    advance_post_reset_past_quiet_interval(&device);
    test_spi_rx_length = 8u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[5] = UINT8_C(0x00);
    test_spi_rx[7] = TEST_RESET_DONE;

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_START_SENSORS &&
        device.post_self_test_soft_reset_count == UINT32_MAX &&
        device.post_self_test_soft_reset_generation ==
            device.reset_count,
        "reset evidence count saturates and retains generation");
    require_true(
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u &&
        capture.calls == 1u,
        "saturated evidence does not repeat reset or self-test");
}

static void test_post_self_test_soft_reset_identity_failure_is_latched(void)
{
    icm42670p_t device;
    self_test_capture_t capture;

    enter_post_self_test_reset(&device, &capture);
    issue_post_self_test_reset(&device);
    advance_post_reset_past_quiet_interval(&device);
    test_spi_rx_length = 4u;
    test_spi_rx[3] = UINT8_C(0x00);

    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        test_spi_transfer_count == 6u &&
        device.post_self_test_soft_reset_count == 0u &&
        device.post_self_test_soft_reset_generation == 0u,
        "wrong post-reset identity fails before status access");
    require_true(
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u,
        "identity failure cannot repeat the reset command");
}

static void test_post_self_test_soft_reset_timeout_is_latched(void)
{
    icm42670p_t device;
    self_test_capture_t capture;

    enter_post_self_test_reset(&device, &capture);
    issue_post_self_test_reset(&device);
    advance_post_reset_past_quiet_interval(&device);
    test_spi_rx_length = 8u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[5] = UINT8_C(0x00);
    test_spi_rx[7] = UINT8_C(0x00);
    require_true(
        !icm42670p_poll(&device) &&
        device.state ==
            ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET,
        "missing reset-done remains bounded pending");

    test_spi_rx_length = 14u;
    test_spi_rx[9] = TEST_WHO_AM_I;
    test_spi_rx[11] = UINT8_C(0x00);
    test_spi_rx[13] = UINT8_C(0x00);
    test_tick_ms = device.state_tick + 1000u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        device.post_self_test_soft_reset_count == 0u &&
        device.post_self_test_soft_reset_generation == 0u,
        "missing reset-done fails at the fixed timeout");
    require_true(
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u &&
        capture.calls == 1u,
        "timeout cannot retry reset or self-test");
}

static void test_post_self_test_soft_reset_waits_for_config_clear(void)
{
    icm42670p_t device;
    self_test_capture_t capture;

    enter_post_self_test_reset(&device, &capture);
    issue_post_self_test_reset(&device);
    advance_post_reset_past_quiet_interval(&device);
    test_spi_rx_length = 6u;
    test_spi_rx[3] = TEST_WHO_AM_I;
    test_spi_rx[5] = TEST_DEVICE_SOFT_RESET;
    require_true(
        !icm42670p_poll(&device) &&
        device.state ==
            ICM42670P_STATE_WAIT_POST_SELF_TEST_SOFT_RESET &&
        test_spi_transfer_count == 8u,
        "uncleared device config is checked before RESET_DONE");

    test_spi_rx_length = 10u;
    test_spi_rx[7] = TEST_WHO_AM_I;
    test_spi_rx[9] = TEST_DEVICE_SOFT_RESET;
    test_tick_ms = device.state_tick + 1000u;
    require_true(
        !icm42670p_poll(&device) &&
        device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
        test_spi_transfer_count == 12u &&
        device.post_self_test_soft_reset_count == 0u &&
        device.post_self_test_soft_reset_generation == 0u,
        "device reset bit must self-clear before timeout");
    require_true(
        count_blocking_write(
            TEST_REG_DEVICE_CONFIG,
            TEST_DEVICE_SOFT_RESET) == 1u &&
        capture.calls == 1u,
        "uncleared reset state cannot retry reset or self-test");
}
#endif

static void test_self_test_failure_is_latched_fail_closed(void)
{
    icm42670p_t device;
    icm42670p_self_test_status_t status;
    self_test_capture_t capture;

    memset(&capture, 0, sizeof(capture));
    make_terminal_self_test(
        &device,
        ICM42688_SELF_TEST_RUNTIME_FAILED,
        ICM42688_SELF_TEST_RUNTIME_RESULT_LIMIT_FAILURE,
        ICM42688_SELF_TEST_RUNTIME_FAULT_LIMIT);
    icm42670p_set_self_test_observer(
        &device, capture_self_test, &capture);

    require_true(!icm42670p_poll(&device),
                 "terminal failure handled without sample");
    require_true(device.state == ICM42670P_STATE_SELF_TEST_FAILED,
                 "failure enters latched terminal state");
    require_true((device.status & ICM42670P_STATUS_CFG_ERROR) != 0u &&
                 (device.status & ICM42670P_STATUS_ONLINE) == 0u,
                 "failure remains externally visible");
    require_true(capture.calls == 1u,
                 "failure evidence emitted once");
    icm42670p_get_self_test_status(&device, &status);
    require_true(status.started && status.complete && !status.passed &&
                 status.fault_flags ==
                     ICM42688_SELF_TEST_RUNTIME_FAULT_LIMIT,
                 "failed status remains reset-bound");

    test_tick_ms += 10000u;
    require_true(!icm42670p_poll(&device) &&
                 device.state == ICM42670P_STATE_SELF_TEST_FAILED &&
                 capture.calls == 1u,
                 "failure cannot auto-retry or disappear");

    device.reset_count++;
    icm42670p_get_self_test_status(&device, &status);
    require_true(!status.started && !status.complete && !status.passed,
                 "stale evidence is rejected after reset generation change");
}

int main(void)
{
    test_init_defaults_match_selected_42688_profile();
    test_retired_42670_identity_is_rejected();
    test_spi_recovery_drain_is_bounded();
    test_42688_only_runtime_rejects_non_42688_chip();
    test_initial_soft_reset_observes_full_quiet_interval();
    test_power_on_register_fence_handles_tick_wrap();
    test_power_on_fence_is_not_rearmed_by_recovery();
#if ICM42688_CHARACTERIZE_GYRO_RINGDOWN_GUARD
    test_ringdown_guard_rejects_inconsistent_timebase();
    test_ringdown_guard_timeout_is_bounded();
    test_ringdown_guard_handles_u32_wrap();
    test_ringdown_guard_cross_checks_first_enable_clocks();
#endif
    test_second_count_shrink_is_authoritative();
    test_sample_driver_evidence_is_immutable();
    test_second_count_zero_records_empty_batch();
    test_timestamp_carry_crosses_dma_batches();
    test_invalid_timestamp_fallback_preserves_phase_and_recovers();
    test_rejected_batch_does_not_consume_timestamp_carry();
    test_malformed_packet_is_observed_and_rejected();
    test_dma_completion_failure_is_latched();
    test_dma_timestamp_zero_and_invalid_are_distinct();
    test_count_overflow_forces_bounded_fifo_reset();
    test_fifo_reset_uses_mode_dependent_sequence();
    test_fifo_reset_restores_every_fifo_configuration();
    test_fifo_reset_io_failures_are_fail_fast();
    test_fifo_reset_flush_completion_timeout_is_bounded();
    test_fifo_reset_requires_zero_count_before_restoration();
    test_second_phase_fifo_full_is_preserved();
    test_config_corruption_preempts_async_start();
    test_error_recovery_is_bounded_and_clears_pending();
    test_recovery_respects_minimum_gyro_on_time();
    test_capture_end_register_snapshot_is_side_effect_safe();
#if ICM42688_USE_CLKIN_32KHZ
    test_external_clock_startup_order_and_registers();
    test_external_clock_recovery_is_contention_safe();
    test_external_clock_commanded_mcu_reset_is_safe();
    test_external_clock_loss_after_rtc_requires_power_cycle();
    test_external_clock_clear_failure_blocks_reset();
    test_external_clock_start_health_is_fail_closed();
    test_external_clock_callbacks_are_mandatory();
#endif
#if ICM42688_ENABLE_INT2_FIFO_FULL && !ICM42688_USE_CLKIN_32KHZ
    test_internal_clock_int2_configuration();
#endif
    test_startup_power_is_last_and_fence_has_no_io();
    test_startup_fence_requires_200us_fine_deadline();
    test_startup_discards_for_full_window_then_proves_empty();
    test_startup_second_empty_proof_fails_closed();
    test_startup_rejects_non_off_sensor_modes();
    test_self_test_pass_gates_sensor_start_and_emits_once();
#if ICM42688_POST_SELF_TEST_SOFT_RESET
    test_post_self_test_soft_reset_success();
    test_post_self_test_soft_reset_write_failure_is_latched();
    test_post_self_test_soft_reset_count_saturates();
    test_post_self_test_soft_reset_identity_failure_is_latched();
    test_post_self_test_soft_reset_timeout_is_latched();
    test_post_self_test_soft_reset_waits_for_config_clear();
#endif
    test_self_test_failure_is_latched_fail_closed();
    puts("PASS: icm42670p async driver");
    return 0;
}
