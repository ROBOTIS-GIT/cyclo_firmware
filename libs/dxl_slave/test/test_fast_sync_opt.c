#include "unity.h"
#include "dxl_slave.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"

#include <string.h>

#if !DXL_ENABLE_FAST_SYNC_OPT || DXL_ENABLE_TIMED_SLOT
#error "Match IMU release flags: optimized protocol on, timed slots off"
#endif

#define IMU_ID 202u
#define IMU_MODEL_NUMBER 6040u
#define IMU_FIRMWARE_VERSION 1u
#define READ_ADDRESS 84u
#define READ_LENGTH 44u
#define WRITE_ADDRESS 64u

static dxl_slave_t slave;
static dxl_control_table_t ct;
static dxl_hal_t *hal;
static uint8_t ct_data[DXL_TX_BUFFER_SIZE];
static uint8_t ct_access[sizeof(ct_data)];
static uint8_t response[DXL_TX_BUFFER_SIZE];
static uint16_t response_length;
static bool capture_held;
static bool capture_copy_fails;
static bool capture_missing_copy;
static bool capture_mutate_on_release;
static unsigned capture_release_count;
static uint8_t *capture_destination;

static void release_capture(void *unused)
{
    (void)unused;
    TEST_ASSERT_TRUE(capture_held);
    capture_held = false;
    capture_release_count++;
    if (capture_mutate_on_release) {
        ct_data[READ_ADDRESS + 3u]++;
    }
}

static bool copy_capture(uint16_t offset, uint8_t *data,
                         uint16_t length, void *unused)
{
    (void)unused;
    if (!capture_held || offset > READ_LENGTH ||
        length > READ_LENGTH - offset) {
        return false;
    }
    capture_destination = data;
    if (capture_copy_fails) {
        /* The provider may have already emitted a partial payload. */
        memset(data, 0xa5, length / 2u);
        return false;
    }
    memcpy(data, &ct_data[READ_ADDRESS + offset], length);
    return true;
}

static bool prepare_capture(dxl_slave_t *unused, uint16_t address,
                            uint16_t length, uint8_t error,
                            dxl_fast_read_view_t *view, void *context)
{
    (void)unused;
    (void)error;
    (void)context;
    if (address != READ_ADDRESS || length != READ_LENGTH || capture_held) {
        return false;
    }
    capture_held = true;
    view->data = NULL;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING | DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
    view->copy_cb = capture_missing_copy ? NULL : copy_capture;
    view->copy_user_data = NULL;
    view->release_cb = release_capture;
    view->release_user_data = NULL;
    return true;
}

static uint16_t capture_write(dxl_hal_t *unused, const uint8_t *data,
                              uint16_t length)
{
    (void)unused;
    if (length > sizeof(response)) {
        return 0u;
    }
    memcpy(response, data, length);
    response_length = length;
    return length;
}

static void process_packet(uint8_t *packet, uint16_t length)
{
    response_length = 0u;
    TEST_ASSERT_EQUAL_UINT16(length, dxl_hal_mock_inject(hal, packet, length));
    (void)dxl_slave_process(&slave);
}

static void send_opt(const uint8_t *params, uint16_t length)
{
    uint8_t packet[128];
    uint16_t packet_length = test_build_instruction_packet(
        packet, DXL_BROADCAST_ID, DXL_INST_FAST_SYNC_OPT, params, length);
    process_packet(packet, packet_length);
}

static void assert_fast_response(uint8_t expected_error,
                                 const uint8_t *expected_data,
                                 uint16_t expected_length)
{
    uint16_t length = 0u;
    uint8_t error = 0xffu;
    uint8_t id = 0u;
    const uint8_t *data = test_get_fast_status_data(
        response, response_length, &length, &error, &id);
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, id);
    TEST_ASSERT_EQUAL_UINT8(expected_error, error);
    TEST_ASSERT_EQUAL_UINT16(expected_length, length);
    TEST_ASSERT_EQUAL_UINT16(
        DXL_MAKEWORD(response[response_length - 2u], response[response_length - 1u]),
        dxl_crc16_calc(0u, response, response_length - 2u));
    if (expected_length > 0u) {
        TEST_ASSERT_EQUAL_MEMORY(expected_data, data, expected_length);
    }
}

static void configure_read(void)
{
    const uint8_t params[] = {
        DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0u,
        READ_LENGTH, 0u, IMU_ID
    };
    send_opt(params, sizeof(params));
    assert_fast_response(DXL_ERR_NONE, NULL, 0u);
}

static void configure_write(void)
{
    const uint8_t params[] = {
        DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0u, 1u, 0u, IMU_ID
    };
    send_opt(params, sizeof(params));
    assert_fast_response(DXL_ERR_NONE, NULL, 0u);
}

void setUp(void)
{
    memset(&slave, 0, sizeof(slave));
    memset(&ct, 0, sizeof(ct));
    memset(ct_data, 0, sizeof(ct_data));
    memset(ct_access, DXL_ACCESS_RW, sizeof(ct_access));
    memset(response, 0, sizeof(response));
    response_length = 0u;
    hal = dxl_hal_mock_create(512u);
    capture_held = capture_copy_fails = capture_missing_copy = false;
    capture_mutate_on_release = false;
    capture_release_count = 0u;
    capture_destination = NULL;
    TEST_ASSERT_NOT_NULL(hal);
    hal->write = capture_write;
    TEST_ASSERT_TRUE(dxl_slave_init(&slave, IMU_ID, IMU_MODEL_NUMBER, IMU_FIRMWARE_VERSION));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, hal));
    TEST_ASSERT_TRUE(dxl_ct_init(&ct, ct_data, sizeof(ct_data)));
    dxl_ct_set_access_map(&ct, ct_access);
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &ct));
    for (uint16_t i = 0u; i < READ_LENGTH; ++i) {
        ct_data[READ_ADDRESS + i] = (uint8_t)i;
    }
    /* Fast status is unstuffed even when the sensor data contains a header. */
    ct_data[READ_ADDRESS] = 0xffu;
    ct_data[READ_ADDRESS + 1u] = 0xffu;
    ct_data[READ_ADDRESS + 2u] = 0xfdu;
}

void tearDown(void)
{
    dxl_slave_deinit(&slave);
    dxl_hal_linux_destroy(hal);
    hal = NULL;
}

void test_configure_then_read_imu_window(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    configure_read();
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

void test_write_and_combined_read_write(void)
{
    const uint8_t write[] = {DXL_FAST_SYNC_OPT_WRITE, 0x12u};
    const uint8_t read_write[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0x34u, 0u, 0u};
    configure_read();
    configure_write();
    send_opt(write, sizeof(write));
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    TEST_ASSERT_EQUAL_HEX8(0x12u, ct_data[WRITE_ADDRESS]);
    send_opt(read_write, sizeof(read_write));
    TEST_ASSERT_EQUAL_HEX8(0x34u, ct_data[WRITE_ADDRESS]);
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

static uint32_t now_us;

static uint32_t test_clock_us(dxl_hal_t *unused)
{
    (void)unused;
    return now_us;
}

void test_optimized_reads_ignore_control_table_return_delay(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    const uint8_t write_read[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0x34u, 0u, 0u};

    configure_read();
    configure_write();
    now_us = 1000u;
    hal->get_time_us = test_clock_us;
    dxl_slave_set_return_delay(&slave, 500u);

    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_FALSE(slave.return_delay_due_active);
    send_opt(write_read, sizeof(write_read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT8(0x34u, ct_data[WRITE_ADDRESS]);
    TEST_ASSERT_EQUAL_UINT16(500u, slave.return_delay_us);
}

void test_optimized_config_ack_still_uses_control_table_delay(void)
{
    const uint8_t config[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0u,
                              READ_LENGTH, 0u, IMU_ID};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};

    now_us = 1000u;
    hal->get_time_us = test_clock_us;
    dxl_slave_set_return_delay(&slave, 100u);
    send_opt(config, sizeof(config));
    now_us += 99u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    now_us++;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    assert_fast_response(DXL_ERR_NONE, NULL, 0u);
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

void test_optimized_read_after_write_uses_only_packet_delay(void)
{
    const uint8_t write_read[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0x34u, 0x2cu, 1u};
    const uint16_t ct_delays[] = {0u, 100u, 500u};

    configure_read();
    configure_write();
    hal->get_time_us = test_clock_us;
    for (unsigned i = 0; i < sizeof(ct_delays) / sizeof(ct_delays[0]); ++i) {
        now_us = 1000u * (i + 1u);
        dxl_slave_set_return_delay(&slave, ct_delays[i]);
        send_opt(write_read, sizeof(write_read));
        TEST_ASSERT_EQUAL_UINT16(0u, response_length);
        now_us += 299u;
        (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
        TEST_ASSERT_EQUAL_UINT16(0u, response_length);
        now_us++;
        (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
        assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
        TEST_ASSERT_EQUAL_UINT16(ct_delays[i], slave.return_delay_us);
    }
}

static uint32_t reserved_due;
static unsigned finished_captures, cancelled_captures;

static bool frame_end(dxl_hal_t *unused, uint32_t *timestamp)
{
    (void)unused;
    *timestamp = UINT32_MAX - 100u;
    return true;
}

static bool arm_capture(dxl_slave_t *device, uint32_t due)
{
    if (ct_data[WRITE_ADDRESS] != 0x34 || device != &slave) return false;
    reserved_due = due;
    return true;
}

static void finish_capture(bool cancel)
{
    if (cancel) ++cancelled_captures;
    else ++finished_captures;
}

void test_alarm_uses_rx_epoch_and_hands_off_frozen_data_once(void)
{
    const uint8_t request[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0x34, 0x2c, 1};
    configure_read();
    configure_write();
    slave.opt_arm_capture = arm_capture;
    slave.opt_finish_capture = finish_capture;
    hal->get_time_us = test_clock_us;
    hal->rx_end_time_us = frame_end;
    finished_captures = cancelled_captures = 0;
    now_us = 20;
    send_opt(request, sizeof(request));
    TEST_ASSERT_EQUAL_UINT32(199u, reserved_due);
    TEST_ASSERT_TRUE(slave.opt_capture_reserved);
    now_us = 198u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    uint8_t at_deadline[READ_LENGTH];
    memcpy(at_deadline, ct_data + READ_ADDRESS, sizeof(at_deadline));
    memcpy(slave.fast_response_snapshot, at_deadline, sizeof(at_deadline));
    ct_data[READ_ADDRESS + 4]++;
    now_us = 380u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    assert_fast_response(0u, at_deadline, READ_LENGTH);
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT(1u, finished_captures);
    now_us = 20u;
    send_opt(request, sizeof(request));
    dxl_slave_cancel_deferred(&slave);
    now_us = 400u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    TEST_ASSERT_EQUAL_UINT(1u, cancelled_captures);
    TEST_ASSERT_FALSE(slave.opt_capture_reserved);
}

static void send_fast_read(const uint8_t *params, uint16_t length)
{
    uint8_t packet[64];
    uint16_t n = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                DXL_INST_FAST_SYNC_READ, params, length);
    process_packet(packet, n);
}

/* A complete first segment for two equally sized slots. */
static void inject_predecessor_id(uint8_t id, uint16_t length)
{
    uint8_t packet[12u + READ_LENGTH] = {
        0xff, 0xff, 0xfd, 0, DXL_BROADCAST_ID, 0, 0, DXL_INST_STATUS, 0, id
    };
    packet[5] = (uint8_t)(2u * length + 9u);
    uint16_t n = (uint16_t)(10u + length);
    uint16_t crc = dxl_crc16_calc(0u, packet, n);
    packet[n++] = DXL_LOBYTE(crc);
    packet[n++] = DXL_HIBYTE(crc);
    TEST_ASSERT_EQUAL_UINT16(n, dxl_hal_mock_inject(hal, packet, n));
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
}

static void inject_predecessor(uint16_t length)
{
    inject_predecessor_id(201, length);
}

static void check_follower(uint8_t id, uint16_t length, uint8_t sample)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    ct_data[READ_ADDRESS] = sample;
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    inject_predecessor_id(id, length);
    TEST_ASSERT_EQUAL_UINT16(length + 4u, response_length);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    TEST_ASSERT_EQUAL_MEMORY(ct_data + READ_ADDRESS, response + 2, length);
}

void test_follower_reuses_order_but_captures_fresh_data(void)
{
    const uint8_t cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0, 8, 0, 201, IMU_ID};
    const uint8_t fast[] = {READ_ADDRESS, 0, 4, 0, 33, IMU_ID};
    const uint8_t writers[] = {DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0, 1, 0, 201, IMU_ID};
    const uint8_t bulk[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_READ,
                            17, 70, 0, 5, 0, IMU_ID, READ_ADDRESS, 0, 5, 0};
    send_opt(cfg, sizeof(cfg));
    inject_predecessor(0);
    check_follower(201, 8, 1);
    check_follower(201, 8, 2);

    /* An unrelated Fast chain replaces both the previous ID and length. */
    send_fast_read(fast, sizeof(fast));
    inject_predecessor_id(33, 4);
    TEST_ASSERT_EQUAL_UINT16(8, response_length);
    check_follower(201, 8, 3);

    /* Write setup uses zero-length ACKs but preserves the read group. */
    send_opt(writers, sizeof(writers));
    inject_predecessor(0);
    TEST_ASSERT_EQUAL_UINT16(4, response_length);
    check_follower(201, 8, 4);
    send_opt(bulk, sizeof(bulk));
    inject_predecessor_id(17, 0);
    check_follower(17, 5, 5);
    check_follower(17, 5, 6);
}

void test_follower_captures_at_group_deadline_and_uses_fast_wire_format(void)
{
    const uint8_t read_cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0, READ_LENGTH, 0, 201, IMU_ID};
    const uint8_t write_cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0, 1, 0, 201, IMU_ID};
    const uint8_t write_read[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0, 1, 0xbc, 2}; /* 700 us */
    const uint8_t fast[] = {READ_ADDRESS, 0, READ_LENGTH, 0, 201, IMU_ID};
    uint8_t expected[READ_LENGTH + 4u];

    now_us = 1000u;
    hal->get_time_us = test_clock_us;
    send_opt(read_cfg, sizeof(read_cfg));
    inject_predecessor(0u);
    send_opt(write_cfg, sizeof(write_cfg));
    inject_predecessor(0u);
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    send_opt(write_read, sizeof(write_read));
    now_us += 699u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT(0u, capture_release_count);
    ct_data[READ_ADDRESS + 3u] = 42;
    now_us++;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_TRUE(capture_destination == slave.deferred_response + 2u);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    ct_data[READ_ADDRESS + 3u] = 99;
    now_us += 50u;
    inject_predecessor(READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), response_length);
    TEST_ASSERT_EQUAL_UINT8(42, response[2u + 3u]);
    memcpy(expected, response, sizeof(expected));
    ct_data[READ_ADDRESS + 3u] = 42;
    send_fast_read(fast, sizeof(fast));
    inject_predecessor(READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), response_length);
    TEST_ASSERT_EQUAL_MEMORY(expected, response, sizeof(expected));
}

static void advance_write_clock(dxl_slave_t *unused, uint16_t address, uint16_t length,
                                void *context)
{
    (void)unused;
    (void)address;
    (void)length;
    now_us += *(const uint32_t *)context;
}

void test_first_captures_at_deadline_including_write_time_and_clock_wrap(void)
{
    const uint8_t write_read[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 1, 0x2c, 1}; /* 300 us */
    const uint8_t fast[] = {READ_ADDRESS, 0, READ_LENGTH, 0, IMU_ID};
    uint8_t expected[READ_LENGTH + 12u];
    uint32_t write_us = 80u;
    configure_read();
    configure_write();
    hal->get_time_us = test_clock_us;
    dxl_slave_set_fast_callbacks(&slave, NULL, advance_write_clock, &write_us);
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    now_us = UINT32_MAX - 150u;
    send_opt(write_read, sizeof(write_read));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - 70u, now_us);
    now_us += 219u;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    TEST_ASSERT_EQUAL_UINT(0u, capture_release_count);
    ct_data[READ_ADDRESS + 3u] = 42;
    now_us++;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    memcpy(expected, response, sizeof(expected));
    send_fast_read(fast, sizeof(fast));
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), response_length);
    TEST_ASSERT_EQUAL_MEMORY(expected, response, sizeof(expected));
}

void test_optimized_write_preserves_read_only_access(void)
{
    const uint8_t write[] = {DXL_FAST_SYNC_OPT_WRITE, 0xabu};
    configure_read();
    configure_write();
    ct_access[WRITE_ADDRESS] = DXL_ACCESS_R;
    dxl_ct_set_access_map(&ct, ct_access);
    send_opt(write, sizeof(write));
    TEST_ASSERT_EQUAL_HEX8(0u, ct_data[WRITE_ADDRESS]);
}

void test_malformed_write_does_not_mutate_or_break_next_read(void)
{
    const uint8_t write[] = {DXL_FAST_SYNC_OPT_WRITE, 0xabu, 0xcdu};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    configure_read();
    configure_write();
    send_opt(write, sizeof(write));
    TEST_ASSERT_EQUAL_HEX8(0u, ct_data[WRITE_ADDRESS]);
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

void test_configuration_is_required_and_cleared_on_reinit(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
    configure_read();
    configure_write();
    dxl_slave_deinit(&slave);
    TEST_ASSERT_TRUE(dxl_slave_init(&slave, IMU_ID, IMU_MODEL_NUMBER, IMU_FIRMWARE_VERSION));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, hal));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &ct));
    TEST_ASSERT_FALSE(slave.opt_read_configured);
    TEST_ASSERT_FALSE(slave.opt_write_configured);
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);
}

void test_write_configuration_rejects_different_id_list(void)
{
    const uint8_t config[] = {
        DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0u, 1u, 0u, IMU_ID, 1u
    };
    configure_read();
    send_opt(config, sizeof(config));
    assert_fast_response(DXL_ERR_ACCESS, NULL, 0u);
    TEST_ASSERT_FALSE(slave.opt_write_configured);
}

void test_invalid_crc_does_not_mutate_and_next_request_recovers(void)
{
    const uint8_t write[] = {DXL_FAST_SYNC_OPT_WRITE, 0xabu};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    uint8_t packet[32];
    configure_read();
    configure_write();
    uint16_t length = test_build_instruction_packet(
        packet, DXL_BROADCAST_ID, DXL_INST_FAST_SYNC_OPT, write, sizeof(write));
    packet[length - 1u] ^= 1u;
    process_packet(packet, length);
    TEST_ASSERT_EQUAL_HEX8(0u, ct_data[WRITE_ADDRESS]);
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

void test_chunked_capture_releases_after_optimized_read(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    configure_read();
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_TRUE(capture_destination == slave.tx_buffer + 10u);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    ct_data[READ_ADDRESS + 3u]++;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT(2u, capture_release_count);
}

static bool always_busy(dxl_hal_t *unused)
{
    (void)unused;
    return true;
}

void test_direct_capture_preserves_in_flight_tx(void)
{
    dxl_packet_t read = {0};
    read.param_length = 1;
    read.data[DXL_PKT_PARAMETER0] = DXL_FAST_SYNC_OPT_READ;
    configure_read();
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    /* Exercise the public handler without the transport's admission check. */
    uint8_t saved[READ_LENGTH + 12u];
    memset(saved, 0x7a, sizeof(saved));
    memcpy(slave.tx_buffer, saved, sizeof(saved));
    hal->tx_start_async = true;
    hal->tx_busy = always_busy;
    TEST_ASSERT_EQUAL(DXL_ERR_RESULT_FAIL, dxl_handle_fast_sync_opt(&slave, &read));
    TEST_ASSERT_EQUAL_MEMORY(saved, slave.tx_buffer, sizeof(saved));
    TEST_ASSERT_FALSE(capture_held);
}

void test_failed_chunked_capture_releases_and_next_read_recovers(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    const uint8_t zeros[READ_LENGTH] = {0};
    configure_read();
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    capture_copy_fails = true;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_ACCESS, zeros, READ_LENGTH);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    capture_copy_fails = false;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(2u, capture_release_count);
}

void test_partial_follower_capture_keeps_slot_without_leaking_prefix(void)
{
    const uint8_t cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0, READ_LENGTH, 0, 201, IMU_ID};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    const uint8_t zeros[READ_LENGTH] = {0};
    send_opt(cfg, sizeof(cfg));
    inject_predecessor(0);
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    capture_copy_fails = true;
    send_opt(read, sizeof(read));
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    inject_predecessor(READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT16(4u + READ_LENGTH, response_length);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_ACCESS, response[0]);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    TEST_ASSERT_EQUAL_MEMORY(zeros, response + 2, READ_LENGTH);
    capture_copy_fails = false;
    check_follower(201, READ_LENGTH, 0x57);
    TEST_ASSERT_EQUAL_UINT(2u, capture_release_count);
}

void test_missing_copy_source_releases_capture(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    const uint8_t zeros[READ_LENGTH] = {0};
    configure_read();
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    capture_missing_copy = true;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_ACCESS, zeros, READ_LENGTH);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
    capture_missing_copy = false;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(2u, capture_release_count);
}

void test_captured_data_is_immutable_after_release(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    uint8_t expected[READ_LENGTH];
    memcpy(expected, &ct_data[READ_ADDRESS], sizeof(expected));
    configure_read();
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave, prepare_capture, NULL);
    capture_mutate_on_release = true;
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, expected, READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT8(expected[3] + 1u, ct_data[READ_ADDRESS + 3u]);
    TEST_ASSERT_FALSE(capture_held);
    TEST_ASSERT_EQUAL_UINT(1u, capture_release_count);
}

/* First device's empty configuration ACK with the full chain length. */
static void inject_first_config_ack(unsigned count, uint16_t *chain_crc)
{
    uint8_t prefix[] = {0xff, 0xff, 0xfd, 0, DXL_BROADCAST_ID, 1 + 4 * count,
                        0, DXL_INST_STATUS, 0, 1, 0, 0};
    uint16_t crc = dxl_crc16_calc(0, prefix, 10);
    prefix[10] = DXL_LOBYTE(crc);
    prefix[11] = DXL_HIBYTE(crc);
    process_packet(prefix, sizeof(prefix));
    TEST_ASSERT_EQUAL_UINT16(4, response_length);
    if (chain_crc != NULL) {
        crc = dxl_crc16_calc(0, prefix, sizeof(prefix));
        *chain_crc = dxl_crc16_calc(crc, response, response_length);
    }
}

void test_bulk_write_uses_prefix_sum_and_preserves_read_group(void)
{
    const uint8_t setup[] = {
        DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE,
        1, 90, 0, 3, 0, IMU_ID, WRITE_ADDRESS, 0, 2, 0
    };
    const uint8_t combined[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 1, 2, 3, 4, 5, 0, 0};
    configure_read();
    send_opt(setup, sizeof(setup));
    TEST_ASSERT_EQUAL_UINT8(0u, response_length);  /* Second ACK waits for ID 1. */
    inject_first_config_ack(2, NULL);
    send_opt(combined, sizeof(combined));
    TEST_ASSERT_EQUAL_UINT8(4, ct_data[WRITE_ADDRESS]);
    TEST_ASSERT_EQUAL_UINT8(5, ct_data[WRITE_ADDRESS + 1]);
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], READ_LENGTH);
}

void test_bulk_read_chain_lengths_and_reconfiguration(void)
{
    uint8_t setup[] = {
        DXL_FAST_SYNC_OPT_CONFIG_BULK_READ,
        1, 10, 0, 3, 0, IMU_ID, READ_ADDRESS, 0, 5, 0
    };
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    send_opt(setup, sizeof(setup));
    inject_first_config_ack(2, NULL);
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(3, slave.fast_chain_lengths[0]);
    TEST_ASSERT_EQUAL_UINT16(15, slave.deferred_fast_bytes_before);
    TEST_ASSERT_EQUAL_UINT16(0, slave.deferred_fast_bytes_after);

    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    /* 1 status opcode + 2 entry headers/CRCs + 3 and 5 data bytes. */
    uint8_t first[] = {0xff, 0xff, 0xfd, 0, DXL_BROADCAST_ID, 17, 0,
                       DXL_INST_STATUS, 0, 1, 8, 9, 10, 0, 0};
    uint16_t crc = dxl_crc16_calc(0, first, sizeof(first) - 2);
    first[13] = DXL_LOBYTE(crc);
    first[14] = DXL_HIBYTE(crc);
    process_packet(first, sizeof(first));
    TEST_ASSERT_EQUAL_UINT16(9, response_length);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    TEST_ASSERT_EQUAL_MEMORY(ct_data + READ_ADDRESS, response + 2, 5);
    crc = dxl_crc16_calc(0, first, sizeof(first));
    TEST_ASSERT_EQUAL_UINT16(dxl_crc16_calc(crc, response, 7),
                             DXL_MAKEWORD(response[7], response[8]));
    setup[1] = IMU_ID;
    send_opt(setup, sizeof(setup));
    TEST_ASSERT_FALSE(slave.opt_read_configured);
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
}

void test_bulk_read_only_member_handles_combined_command(void)
{
    const uint8_t reader[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_READ, IMU_ID, READ_ADDRESS, 0, 4, 0};
    const uint8_t writer[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE, 1, WRITE_ADDRESS, 0, 2, 0};
    const uint8_t combined[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 1, 2, 0, 0};
    send_opt(reader, sizeof(reader));
    assert_fast_response(DXL_ERR_NONE, NULL, 0);
    send_opt(writer, sizeof(writer));
    send_opt(combined, sizeof(combined) - 1);
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    send_opt(combined, sizeof(combined));
    assert_fast_response(DXL_ERR_NONE, &ct_data[READ_ADDRESS], 4);
    TEST_ASSERT_EQUAL_UINT8(0, ct_data[WRITE_ADDRESS]);
}

void test_first_reader_rejects_untransmittable_slot_at_setup(void)
{
    uint8_t sync[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, 0, 0, 0, 0, IMU_ID};
    uint8_t bulk[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_READ, IMU_ID, 0, 0, 0, 0};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    uint16_t limit = DXL_TX_BUFFER_SIZE - 12u;
    for (unsigned kind = 0; kind < 2; ++kind) {
        uint8_t *cfg = kind ? bulk : sync;
        unsigned index = kind ? 4u : 3u;
        cfg[index] = DXL_LOBYTE(limit);
        cfg[index + 1u] = DXL_HIBYTE(limit);
        send_opt(cfg, sizeof(sync));
        assert_fast_response(DXL_ERR_NONE, NULL, 0);
        send_opt(read, sizeof(read));
        assert_fast_response(DXL_ERR_NONE, ct_data, limit);
        cfg[index] = DXL_LOBYTE(limit + 1u);
        cfg[index + 1u] = DXL_HIBYTE(limit + 1u);
        send_opt(cfg, sizeof(sync));
        assert_fast_response(DXL_ERR_DATA_LENGTH, NULL, 0);
        send_opt(read, sizeof(read));
        TEST_ASSERT_EQUAL_UINT16(0, response_length);
    }
}

void test_combined_write_denied_preserves_slot_and_next_read(void)
{
    uint8_t combined[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 7, 0, 0};
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    configure_read();
    configure_write();
    hal->get_time_us = test_clock_us;
    now_us = 1000;
    ct_access[WRITE_ADDRESS] = DXL_ACCESS_R;
    dxl_ct_set_access_map(&ct, ct_access);
    send_opt(combined, sizeof(combined));
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);
    combined[2] = 100;
    send_opt(combined, sizeof(combined));
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    now_us += 100;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0);
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT8(0, ct_data[WRITE_ADDRESS]);
    send_opt(read, sizeof(read));
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);
}

void test_second_reader_keeps_its_wire_slot_on_write_error(void)
{
    const uint8_t readers[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0, READ_LENGTH, 0, 201, IMU_ID};
    const uint8_t writers[] = {DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0, 1, 0, 201, IMU_ID};
    const uint8_t combined[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 5, 7, 0, 0};
    send_opt(readers, sizeof(readers));
    inject_predecessor(0);
    send_opt(writers, sizeof(writers));
    inject_predecessor(0);
    ct_access[WRITE_ADDRESS] = DXL_ACCESS_R;
    dxl_ct_set_access_map(&ct, ct_access);
    send_opt(combined, sizeof(combined));
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    inject_predecessor(READ_LENGTH);
    TEST_ASSERT_EQUAL_UINT16(4u + READ_LENGTH, response_length);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, response[0]);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    TEST_ASSERT_EQUAL_MEMORY(ct_data + READ_ADDRESS, response + 2, READ_LENGTH);
}

void test_sync_writer_layout_survives_reader_group_replacement(void)
{
    const uint8_t old_readers[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, READ_ADDRESS, 0, 4, 0, 1};
    const uint8_t writers[] = {DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0, 2, 0, 1};
    const uint8_t new_readers[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_READ, IMU_ID, READ_ADDRESS, 0, 4, 0};
    const uint8_t combined[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 7, 8, 12, 0};
    send_opt(old_readers, sizeof(old_readers));
    send_opt(writers, sizeof(writers));
    send_opt(new_readers, sizeof(new_readers));
    assert_fast_response(DXL_ERR_NONE, NULL, 0);
    hal->get_time_us = test_clock_us;
    now_us = 100;
    send_opt(combined, sizeof(combined) - 1u);
    TEST_ASSERT_FALSE(slave.delayed_tx_active);
    send_opt(combined, sizeof(combined));
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    now_us += 12;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0);
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, 4);
    TEST_ASSERT_EQUAL_UINT8(0, ct_data[WRITE_ADDRESS]);
}

void test_middle_bulk_reader_waits_only_for_predecessor(void)
{
    const uint8_t readers[] = {
        DXL_FAST_SYNC_OPT_CONFIG_BULK_READ,
        1, 70, 0, 3, 0, IMU_ID, READ_ADDRESS, 0, 5, 0, 7, 80, 0, 9, 0
    };
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    send_opt(readers, sizeof(readers));
    TEST_ASSERT_EQUAL_UINT16(12, slave.deferred_fast_bytes_before);
    TEST_ASSERT_EQUAL_UINT16(4, slave.deferred_fast_bytes_after);
    uint16_t ack_crc = 0;
    inject_first_config_ack(3, &ack_crc);
    /* Consume the last headerless ACK before the next master instruction. */
    uint8_t last_ack[] = {0, 7, 0, 0};
    ack_crc = dxl_crc16_calc(ack_crc, last_ack, 2);
    last_ack[2] = DXL_LOBYTE(ack_crc);
    last_ack[3] = DXL_HIBYTE(ack_crc);
    process_packet(last_ack, sizeof(last_ack));
    send_opt(read, sizeof(read));
    TEST_ASSERT_EQUAL_UINT16(15, slave.deferred_fast_bytes_before);
    TEST_ASSERT_EQUAL_UINT16(13, slave.deferred_fast_bytes_after);
    TEST_ASSERT_EQUAL_UINT16(0, response_length);
    uint8_t first[] = {0xff, 0xff, 0xfd, 0, DXL_BROADCAST_ID, 30, 0,
                       DXL_INST_STATUS, 0, 1, 8, 9, 10, 0, 0};
    uint16_t crc = dxl_crc16_calc(0, first, sizeof(first) - 2);
    first[13] = DXL_LOBYTE(crc);
    first[14] = DXL_HIBYTE(crc);
    process_packet(first, sizeof(first));
    TEST_ASSERT_EQUAL_UINT16(9, response_length);
    TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    TEST_ASSERT_EQUAL_MEMORY(ct_data + READ_ADDRESS, response + 2, 5);
    crc = dxl_crc16_calc(0, first, sizeof(first));
    TEST_ASSERT_EQUAL_UINT16(dxl_crc16_calc(crc, response, 7),
                             DXL_MAKEWORD(response[7], response[8]));
}

void test_combined_write_skips_protected_bytes_and_unmapped_indirect(void)
{
    const uint8_t mixed[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 10, 21, 32, 43, 54, 0, 0};
    uint8_t cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_WRITE, WRITE_ADDRESS, 0, 5, 0, IMU_ID};
    ct_access[WRITE_ADDRESS + 1] = DXL_ACCESS_R;
    ct_access[WRITE_ADDRESS + 3] = DXL_ACCESS_R;
    dxl_ct_set_access_map(&ct, ct_access);
    configure_read();
    send_opt(cfg, sizeof(cfg));
    /* With exactly the same setup, a write-only request must affect none
     * of this range if even one byte is protected. */
    const uint8_t plain[] = {DXL_FAST_SYNC_OPT_WRITE, 10, 21, 32, 43, 54};
    const uint8_t unchanged[5] = {0};
    send_opt(plain, sizeof(plain));
    TEST_ASSERT_EQUAL_MEMORY(unchanged, ct_data + WRITE_ADDRESS, sizeof(unchanged));
    TEST_ASSERT_EQUAL_UINT16(0u, response_length);

    send_opt(mixed, sizeof(mixed));
    const uint8_t expected[] = {10, 0, 32, 0, 54};
    TEST_ASSERT_EQUAL_MEMORY(expected, ct_data + WRITE_ADDRESS, 5);
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);

    dxl_ct_configure_indirect(&ct, 180, 5, 210, 5);
    const uint8_t map[] = {60,0, 65,0, 0,0, 67,0, 62,0};
    TEST_ASSERT_EQUAL_INT(10, dxl_ct_write(&ct, 180, map, sizeof(map)));
    cfg[1] = 210;
    send_opt(cfg, sizeof(cfg));
    send_opt(mixed, sizeof(mixed));
    TEST_ASSERT_EQUAL_UINT8(10, ct_data[60]);
    TEST_ASSERT_EQUAL_UINT8(54, ct_data[62]);
    TEST_ASSERT_EQUAL_UINT8(0, ct_data[65]);
    TEST_ASSERT_EQUAL_UINT8(0, ct_data[67]);
    assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);
}

void test_setup_checks_local_ct_bounds_for_sync_and_bulk(void)
{
    const uint8_t read[] = {DXL_FAST_SYNC_OPT_READ};
    const uint8_t write[] = {DXL_FAST_SYNC_OPT_WRITE, 0xab, 0xcd};
    const uint16_t last = ct.size - 1u;
    const uint8_t ops[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, DXL_FAST_SYNC_OPT_CONFIG_WRITE,
                           DXL_FAST_SYNC_OPT_CONFIG_BULK_READ, DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE};
    for (unsigned i = 0; i < sizeof(ops); ++i) {
        bool writing = i % 2 != 0;
        if (writing) configure_read();
        uint8_t cfg[6] = {ops[i]};
        uint8_t *range = cfg + (i >= 2 ? 2 : 1);
        cfg[i >= 2 ? 1 : 5] = IMU_ID;
        range[0] = DXL_LOBYTE(last);
        range[1] = DXL_HIBYTE(last);
        range[2] = 1;
        send_opt(cfg, sizeof(cfg));
        assert_fast_response(DXL_ERR_NONE, NULL, 0);
        range[2] = 2;
        send_opt(cfg, sizeof(cfg));
        assert_fast_response(DXL_ERR_ACCESS, NULL, 0);
        range[0] = range[1] = 0xff;
        send_opt(cfg, sizeof(cfg));
        assert_fast_response(DXL_ERR_ACCESS, NULL, 0);
        if (writing) {
            send_opt(write, sizeof(write));
            TEST_ASSERT_EQUAL_UINT8(0, ct_data[last]);
            TEST_ASSERT_FALSE(slave.opt_write_configured);
            send_opt(read, sizeof(read));
            assert_fast_response(DXL_ERR_NONE, ct_data + READ_ADDRESS, READ_LENGTH);
        } else {
            send_opt(read, sizeof(read));
            TEST_ASSERT_EQUAL_UINT16(0, response_length);
            TEST_ASSERT_FALSE(slave.opt_read_configured);
        }
    }
}

void test_bulk_setup_ack_checks_only_this_followers_range(void)
{
    uint8_t cfg[] = {DXL_FAST_SYNC_OPT_CONFIG_BULK_READ,
                     1, 0xff, 0xff, 2, 0, IMU_ID, READ_ADDRESS, 0, 2, 0};
    for (unsigned write = 0; write <= 1; ++write) {
        cfg[0] = write ? DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE : DXL_FAST_SYNC_OPT_CONFIG_BULK_READ;
        cfg[7] = READ_ADDRESS;
        cfg[8] = 0;
        send_opt(cfg, sizeof(cfg));
        inject_first_config_ack(2, NULL);
        TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, response[0]);
        cfg[7] = cfg[8] = 0xff;
        send_opt(cfg, sizeof(cfg));
        inject_first_config_ack(2, NULL);
        TEST_ASSERT_EQUAL_UINT8(DXL_ERR_ACCESS, response[0]);
        TEST_ASSERT_EQUAL_UINT8(IMU_ID, response[1]);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_setup_checks_local_ct_bounds_for_sync_and_bulk);
    RUN_TEST(test_bulk_setup_ack_checks_only_this_followers_range);
    RUN_TEST(test_combined_write_skips_protected_bytes_and_unmapped_indirect);
    RUN_TEST(test_follower_reuses_order_but_captures_fresh_data);
    RUN_TEST(test_middle_bulk_reader_waits_only_for_predecessor);
    RUN_TEST(test_first_reader_rejects_untransmittable_slot_at_setup);
    RUN_TEST(test_combined_write_denied_preserves_slot_and_next_read);
    RUN_TEST(test_second_reader_keeps_its_wire_slot_on_write_error);
    RUN_TEST(test_sync_writer_layout_survives_reader_group_replacement);
    RUN_TEST(test_bulk_write_uses_prefix_sum_and_preserves_read_group);
    RUN_TEST(test_bulk_read_chain_lengths_and_reconfiguration);
    RUN_TEST(test_bulk_read_only_member_handles_combined_command);
    RUN_TEST(test_configure_then_read_imu_window);
    RUN_TEST(test_write_and_combined_read_write);
    RUN_TEST(test_optimized_reads_ignore_control_table_return_delay);
    RUN_TEST(test_optimized_config_ack_still_uses_control_table_delay);
    RUN_TEST(test_alarm_uses_rx_epoch_and_hands_off_frozen_data_once);
    RUN_TEST(test_optimized_read_after_write_uses_only_packet_delay);
    RUN_TEST(test_first_captures_at_deadline_including_write_time_and_clock_wrap);
    RUN_TEST(test_follower_captures_at_group_deadline_and_uses_fast_wire_format);
    RUN_TEST(test_optimized_write_preserves_read_only_access);
    RUN_TEST(test_malformed_write_does_not_mutate_or_break_next_read);
    RUN_TEST(test_configuration_is_required_and_cleared_on_reinit);
    RUN_TEST(test_write_configuration_rejects_different_id_list);
    RUN_TEST(test_invalid_crc_does_not_mutate_and_next_request_recovers);
    RUN_TEST(test_chunked_capture_releases_after_optimized_read);
    RUN_TEST(test_direct_capture_preserves_in_flight_tx);
    RUN_TEST(test_failed_chunked_capture_releases_and_next_read_recovers);
    RUN_TEST(test_partial_follower_capture_keeps_slot_without_leaking_prefix);
    RUN_TEST(test_missing_copy_source_releases_capture);
    RUN_TEST(test_captured_data_is_immutable_after_release);
    return UNITY_END();
}
