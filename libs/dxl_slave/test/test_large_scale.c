/**
 * @file test_large_scale.c
 * @brief Large-scale tests for many devices and large data payloads
 * 
 * Tests real-world scenarios:
 * - 10-30 servos in a chain
 * - 20-64 bytes of data per servo
 * - Sync/Bulk operations with many participants
 * 
 * Note: Default DXL_MAX_PACKET_SIZE is now 1024 bytes, which handles
 * most large-scale scenarios without needing overrides.
 */

#include "unity.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "dxl_control_table.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"
#include <string.h>

/*============================================================================*/
/* Test Configuration                                                         */
/*============================================================================*/

#define MAX_TEST_SLAVES     30
#define LARGE_CT_SIZE       256     /* Control table size per device */

/*============================================================================*/
/* Test Fixtures                                                              */
/*============================================================================*/

static dxl_slave_t slaves[MAX_TEST_SLAVES];
static uint8_t control_table_data[MAX_TEST_SLAVES][LARGE_CT_SIZE];
static dxl_control_table_t control_tables[MAX_TEST_SLAVES];
static dxl_hal_t *mock_hal;

/* TX capture */
static uint8_t tx_captures[MAX_TEST_SLAVES][512];
static uint16_t tx_capture_lens[MAX_TEST_SLAVES];
static int current_slave_tx;

/*
 * Large-scale ordering tests emulate every device sequentially in one host
 * process. Keep their clock fixed so the production snoop timeout cannot
 * expire merely because an instrumented CI runner is slow. Dedicated timeout
 * tests advance their own clock and cover the expiry behavior separately.
 */
static uint32_t fixed_time_us(dxl_hal_t *hal)
{
    (void)hal;
    return 1u;
}

static uint16_t capture_write(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    if (current_slave_tx >= 0 && current_slave_tx < MAX_TEST_SLAVES) {
        if (length <= sizeof(tx_captures[0])) {
            memcpy(tx_captures[current_slave_tx], buffer, length);
            tx_capture_lens[current_slave_tx] = length;
        }
    }
    return length;
}

static void init_slaves(int count)
{
    for (int i = 0; i < count && i < MAX_TEST_SLAVES; i++) {
        memset(&slaves[i], 0, sizeof(dxl_slave_t));
        dxl_slave_init(&slaves[i], i + 1, 0x0160, 1);
        dxl_slave_attach_hal(&slaves[i], mock_hal);
        
        memset(control_table_data[i], 0, LARGE_CT_SIZE);
        dxl_ct_init(&control_tables[i], control_table_data[i], LARGE_CT_SIZE);
        dxl_slave_attach_control_table(&slaves[i], &control_tables[i]);
        
        tx_capture_lens[i] = 0;
    }
}

static void feed_fast_response_to_pending(int sender_idx, const uint8_t *response,
                                          uint16_t len, int count)
{
    int actual_count = (count < MAX_TEST_SLAVES) ? count : MAX_TEST_SLAVES;

    for (uint16_t offset = 0; offset < len; offset++) {
        bool ready_to_send[MAX_TEST_SLAVES] = {false};

        for (int i = 0; i < actual_count; i++) {
            if (i == sender_idx ||
                !dxl_slave_has_deferred_response(&slaves[i]) ||
                !dxl_slave_is_deferred_fast(&slaves[i]) ||
                slaves[i].deferred_fast_bytes_seen >= slaves[i].deferred_fast_bytes_before) {
                continue;
            }

            dxl_slave_snoop_byte(&slaves[i], response[offset]);
            slaves[i].deferred_fast_bytes_seen++;

            if (slaves[i].deferred_fast_bytes_seen >= slaves[i].deferred_fast_bytes_before) {
                ready_to_send[i] = true;
            }
        }

        for (int i = 0; i < actual_count; i++) {
            if (ready_to_send[i]) {
                uint8_t sent_copy[sizeof(tx_captures[0])];
                uint16_t sent_len;

                current_slave_tx = i;
                TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slaves[i]));
                sent_len = tx_capture_lens[i];
                TEST_ASSERT_TRUE(sent_len <= sizeof(sent_copy));
                memcpy(sent_copy, tx_captures[i], sent_len);
                feed_fast_response_to_pending(i, sent_copy, sent_len, actual_count);
            }
        }
    }
}

static void process_packet_slaves(uint8_t *packet, uint16_t len, int count)
{
    int actual_count = (count < MAX_TEST_SLAVES) ? count : MAX_TEST_SLAVES;
    
    /* First, process packet for all slaves */
    for (int i = 0; i < actual_count; i++) {
        current_slave_tx = i;
        tx_capture_lens[i] = 0;
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slaves[i]);
    }

    for (int i = 0; i < actual_count; i++) {
        if (tx_capture_lens[i] > 0) {
            feed_fast_response_to_pending(i, tx_captures[i], tx_capture_lens[i], actual_count);
        }
    }
    
    /* Notify all deferred slaves about immediate responses */
    for (int i = 0; i < actual_count; i++) {
        if (tx_capture_lens[i] > 0) {
            for (int j = 0; j < actual_count; j++) {
                if (j != i &&
                    dxl_slave_has_deferred_response(&slaves[j]) &&
                    !dxl_slave_is_deferred_fast(&slaves[j])) {
                    dxl_slave_notify_bus_response(&slaves[j]);
                }
            }
        }
    }
    
    /* Handle deferred responses for Sync/Bulk Read ordering */
    bool any_pending = true;
    int max_iterations = actual_count * 2;
    
    while (any_pending && max_iterations-- > 0) {
        any_pending = false;
        
        for (int i = 0; i < actual_count; i++) {
            if (dxl_slave_has_deferred_response(&slaves[i])) {
                any_pending = true;
                
                if (dxl_slave_should_send_deferred(&slaves[i])) {
                    current_slave_tx = i;
                    dxl_slave_send_deferred_response(&slaves[i]);
                    
                    for (int j = 0; j < actual_count; j++) {
                        if (j != i &&
                            dxl_slave_has_deferred_response(&slaves[j]) &&
                            !dxl_slave_is_deferred_fast(&slaves[j])) {
                            dxl_slave_notify_bus_response(&slaves[j]);
                        }
                    }
                }
            }
        }
    }
}

void setUp(void)
{
    mock_hal = dxl_hal_mock_create(2048);
    TEST_ASSERT_NOT_NULL(mock_hal);
    mock_hal->write = capture_write;
    mock_hal->get_time_us = fixed_time_us;
    
    /* Initialize all potential slaves */
    init_slaves(MAX_TEST_SLAVES);
}

void tearDown(void)
{
    if (mock_hal) {
        dxl_hal_linux_destroy(mock_hal);
        mock_hal = NULL;
    }
}

/*============================================================================*/
/* Helper: Build large packets (with larger buffers than test_utils)          */
/*============================================================================*/

/* Large params buffer size for big operations */
#define LARGE_PARAMS_SIZE   2048

static uint16_t build_large_read_packet(uint8_t *buffer, uint8_t id, 
                                         uint16_t addr, uint16_t length)
{
    return test_build_read_packet(buffer, id, addr, length);
}

static uint16_t build_large_write_packet(uint8_t *buffer, uint8_t id,
                                          uint16_t addr, const uint8_t *data, 
                                          uint16_t length)
{
    return test_build_write_packet(buffer, id, addr, data, length);
}

/* Build sync read packet for many devices - uses larger buffer */
static uint16_t build_sync_read_many(uint8_t *buffer, uint16_t addr, 
                                      uint16_t data_len, int device_count)
{
    /* Sync read packet: addr(2) + len(2) + IDs(N) */
    uint8_t params[256];  /* Only need space for IDs, which is small */
    params[0] = DXL_LOBYTE(addr);
    params[1] = DXL_HIBYTE(addr);
    params[2] = DXL_LOBYTE(data_len);
    params[3] = DXL_HIBYTE(data_len);
    
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[4 + i] = i + 1;  /* ID */
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_SYNC_READ, params, 4 + device_count);
}

/* Build sync write packet for many devices - uses LARGE buffer */
static uint16_t build_sync_write_many(uint8_t *buffer, uint16_t addr,
                                       uint16_t data_len, int device_count,
                                       uint8_t base_value)
{
    /* Sync write: addr(2) + len(2) + N*(ID + data) */
    uint8_t params[LARGE_PARAMS_SIZE];
    params[0] = DXL_LOBYTE(addr);
    params[1] = DXL_HIBYTE(addr);
    params[2] = DXL_LOBYTE(data_len);
    params[3] = DXL_HIBYTE(data_len);
    
    uint16_t offset = 4;
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[offset++] = i + 1;  /* ID */
        for (uint16_t j = 0; j < data_len; j++) {
            params[offset++] = (uint8_t)(base_value + (i * 0x10) + j);
        }
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_SYNC_WRITE, params, offset);
}

/* Build bulk read packet for many devices */
static uint16_t build_bulk_read_many(uint8_t *buffer, uint16_t addr,
                                      uint16_t data_len, int device_count)
{
    /* Bulk read: N*(ID + addr(2) + len(2)) = 5 bytes per device */
    uint8_t params[LARGE_PARAMS_SIZE];
    uint16_t offset = 0;
    
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[offset++] = i + 1;  /* ID */
        params[offset++] = DXL_LOBYTE(addr);
        params[offset++] = DXL_HIBYTE(addr);
        params[offset++] = DXL_LOBYTE(data_len);
        params[offset++] = DXL_HIBYTE(data_len);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_BULK_READ, params, offset);
}

/* Build bulk write packet for many devices */
static uint16_t build_bulk_write_many(uint8_t *buffer, uint16_t addr,
                                       uint16_t data_len, int device_count,
                                       uint8_t base_value)
{
    /* Bulk write: N*(ID + addr(2) + len(2) + data) */
    uint8_t params[LARGE_PARAMS_SIZE];
    uint16_t offset = 0;
    
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[offset++] = i + 1;  /* ID */
        params[offset++] = DXL_LOBYTE(addr);
        params[offset++] = DXL_HIBYTE(addr);
        params[offset++] = DXL_LOBYTE(data_len);
        params[offset++] = DXL_HIBYTE(data_len);
        for (uint16_t j = 0; j < data_len; j++) {
            params[offset++] = (uint8_t)(base_value + (i * 0x10) + j);
        }
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_BULK_WRITE, params, offset);
}

/* Build fast sync read packet for many devices */
static uint16_t build_fast_sync_read_many(uint8_t *buffer, uint16_t addr,
                                           uint16_t data_len, int device_count)
{
    /* Same as sync read: addr(2) + len(2) + IDs(N) */
    uint8_t params[256];
    params[0] = DXL_LOBYTE(addr);
    params[1] = DXL_HIBYTE(addr);
    params[2] = DXL_LOBYTE(data_len);
    params[3] = DXL_HIBYTE(data_len);
    
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[4 + i] = i + 1;
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_FAST_SYNC_READ, params, 4 + device_count);
}

/* Build fast bulk read packet for many devices */
static uint16_t build_fast_bulk_read_many(uint8_t *buffer, uint16_t addr,
                                           uint16_t data_len, int device_count)
{
    /* Same as bulk read: N*(ID + addr(2) + len(2)) */
    uint8_t params[LARGE_PARAMS_SIZE];
    uint16_t offset = 0;
    
    for (int i = 0; i < device_count && i < MAX_TEST_SLAVES; i++) {
        params[offset++] = i + 1;
        params[offset++] = DXL_LOBYTE(addr);
        params[offset++] = DXL_HIBYTE(addr);
        params[offset++] = DXL_LOBYTE(data_len);
        params[offset++] = DXL_HIBYTE(data_len);
    }
    
    return test_build_instruction_packet(buffer, DXL_BROADCAST_ID,
                                         DXL_INST_FAST_BULK_READ, params, offset);
}

/*============================================================================*/
/* Large Data Single Device Tests                                             */
/*============================================================================*/

void test_read_20_bytes(void)
{
    /* Realistic: reading position(4) + velocity(4) + current(2) + temp(1) + 
       voltage(2) + pwm(2) + input_voltage(2) + load(2) + status(1) = 20 */
    for (int i = 0; i < 20; i++) {
        dxl_ct_write8(&control_tables[0], 0x20 + i, 0xA0 + i);
    }
    
    uint8_t packet[64];
    uint16_t len = build_large_read_packet(packet, 1, 0x20, 20);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_captures[0], &param_len);
    TEST_ASSERT_EQUAL_UINT16(20, param_len);
    
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xA0 + i, params[i]);
    }
}

void test_read_32_bytes(void)
{
    for (int i = 0; i < 32; i++) {
        dxl_ct_write8(&control_tables[0], 0x40 + i, 0xB0 + i);
    }
    
    uint8_t packet[64];
    uint16_t len = build_large_read_packet(packet, 1, 0x40, 32);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_captures[0], &param_len);
    TEST_ASSERT_EQUAL_UINT16(32, param_len);
    
    for (int i = 0; i < 32; i++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0xB0 + i), params[i]);
    }
}

void test_read_64_bytes(void)
{
    for (int i = 0; i < 64; i++) {
        dxl_ct_write8(&control_tables[0], 0x80 + i, 0xC0 + i);
    }
    
    uint8_t packet[64];
    uint16_t len = build_large_read_packet(packet, 1, 0x80, 64);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_captures[0], &param_len);
    TEST_ASSERT_EQUAL_UINT16(64, param_len);
    
    for (int i = 0; i < 64; i++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0xC0 + i), params[i]);
    }
}

void test_write_20_bytes(void)
{
    uint8_t data[20];
    for (int i = 0; i < 20; i++) {
        data[i] = 0x50 + i;
    }
    
    uint8_t packet[64];
    uint16_t len = build_large_write_packet(packet, 1, 0x20, data, 20);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x50 + i, dxl_ct_read8(&control_tables[0], 0x20 + i));
    }
}

void test_write_32_bytes(void)
{
    uint8_t data[32];
    for (int i = 0; i < 32; i++) {
        data[i] = 0x60 + i;
    }
    
    uint8_t packet[64];
    uint16_t len = build_large_write_packet(packet, 1, 0x40, data, 32);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    for (int i = 0; i < 32; i++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0x60 + i), dxl_ct_read8(&control_tables[0], 0x40 + i));
    }
}

void test_write_64_bytes(void)
{
    uint8_t data[64];
    for (int i = 0; i < 64; i++) {
        data[i] = 0x70 + i;
    }
    
    uint8_t packet[96];
    uint16_t len = build_large_write_packet(packet, 1, 0x80, data, 64);
    
    current_slave_tx = 0;
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slaves[0]);
    
    for (int i = 0; i < 64; i++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(0x70 + i), dxl_ct_read8(&control_tables[0], 0x80 + i));
    }
}

/*============================================================================*/
/* Sync Read with Many Devices                                                */
/*============================================================================*/

void test_sync_read_10_devices_4_bytes(void)
{
    int device_count = 10;
    
    /* Write test data to each device */
    for (int i = 0; i < device_count; i++) {
        dxl_ct_write32(&control_tables[i], 0x20, 0x1000 * (i + 1));
    }
    
    uint8_t packet[128];
    uint16_t len = build_sync_read_many(packet, 0x20, 4, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    /* Verify each device responded correctly */
    for (int i = 0; i < device_count; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);
        
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(4, param_len);
        
        uint32_t value = DXL_MAKEDWORD(
            DXL_MAKEWORD(params[0], params[1]),
            DXL_MAKEWORD(params[2], params[3])
        );
        TEST_ASSERT_EQUAL_HEX32((uint32_t)(0x1000 * (i + 1)), value);
    }
}

void test_sync_read_10_devices_20_bytes(void)
{
    int device_count = 10;
    
    /* Write 20 bytes to each device */
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 20; j++) {
            dxl_ct_write8(&control_tables[i], 0x30 + j, (i + 1) * 0x10 + j);
        }
    }
    
    uint8_t packet[128];
    uint16_t len = build_sync_read_many(packet, 0x30, 20, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(20, param_len);
        
        for (int j = 0; j < 20; j++) {
            TEST_ASSERT_EQUAL_HEX8((i + 1) * 0x10 + j, params[j]);
        }
    }
}

void test_sync_read_30_devices_4_bytes(void)
{
    int device_count = 30;
    
    for (int i = 0; i < device_count; i++) {
        dxl_ct_write32(&control_tables[i], 0x50, 0x100 * (i + 1));
    }
    
    uint8_t packet[256];
    uint16_t len = build_sync_read_many(packet, 0x50, 4, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(4, param_len);
        
        uint32_t value = DXL_MAKEDWORD(
            DXL_MAKEWORD(params[0], params[1]),
            DXL_MAKEWORD(params[2], params[3])
        );
        TEST_ASSERT_EQUAL_HEX32((uint32_t)(0x100 * (i + 1)), value);
    }
}

void test_sync_read_30_devices_20_bytes(void)
{
    /* 30 devices x 20 bytes = large scale humanoid robot scenario */
    int device_count = 30;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 20; j++) {
            /* Use modular values to stay within uint8_t range */
            uint8_t val = (uint8_t)((i * 7 + j) & 0xFF);  /* Unique pattern per device */
            dxl_ct_write8(&control_tables[i], 0x60 + j, val);
        }
    }
    
    uint8_t packet[256];
    uint16_t len = build_sync_read_many(packet, 0x60, 20, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(20, param_len);
        
        for (int j = 0; j < 20; j++) {
            uint8_t expected = (uint8_t)((i * 7 + j) & 0xFF);
            TEST_ASSERT_EQUAL_HEX8(expected, params[j]);
        }
    }
}

/*============================================================================*/
/* Sync Write with Many Devices                                               */
/*============================================================================*/

void test_sync_write_requires_complete_blocks(void)
{
    dxl_packet_t packet = {0};
    uint8_t *params = packet.data + DXL_PKT_PARAMETER0;
    params[0] = 0x20;
    params[4] = slaves[0].id;
    const uint8_t initial = dxl_ct_read8(&control_tables[0], 0x20);
    params[5] = initial ^ 1u;
    packet.param_length = 7;
    const uint16_t invalid[] = {0, 1, 3, UINT16_MAX};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        params[2] = DXL_LOBYTE(invalid[i]);
        params[3] = DXL_HIBYTE(invalid[i]);
        TEST_ASSERT_EQUAL(DXL_ERR_DATA_LENGTH, dxl_handle_sync_write(&slaves[0], &packet));
        TEST_ASSERT_EQUAL(initial, dxl_ct_read8(&control_tables[0], 0x20));
    }
}

void test_sync_write_10_devices_4_bytes(void)
{
    int device_count = 10;
    
    uint8_t packet[256];
    uint16_t len = build_sync_write_many(packet, 0x20, 4, device_count, 0x10);
    
    process_packet_slaves(packet, len, device_count);
    
    /* Verify data written to each device */
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 4; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x10 + (i * 0x10) + j,
                                   dxl_ct_read8(&control_tables[i], 0x20 + j));
        }
    }
}

void test_sync_write_10_devices_20_bytes(void)
{
    int device_count = 10;
    
    uint8_t packet[512];
    uint16_t len = build_sync_write_many(packet, 0x30, 20, device_count, 0x20);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 20; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x20 + (i * 0x10) + j,
                                   dxl_ct_read8(&control_tables[i], 0x30 + j));
        }
    }
}

void test_sync_write_30_devices_12_bytes(void)
{
    int device_count = 30;
    
    uint8_t packet[768];
    uint16_t len = build_sync_write_many(packet, 0x40, 12, device_count, 0x30);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            TEST_ASSERT_EQUAL_HEX8((uint8_t)(0x30 + (i * 0x10) + j),
                                   dxl_ct_read8(&control_tables[i], 0x40 + j));
        }
    }
}

/*============================================================================*/
/* Bulk Read with Many Devices                                                */
/*============================================================================*/

void test_bulk_read_10_devices_12_bytes(void)
{
    int device_count = 10;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            dxl_ct_write8(&control_tables[i], 0x50 + j, (i + 1) * 0x10 + j);
        }
    }
    
    uint8_t packet[256];
    uint16_t len = build_bulk_read_many(packet, 0x50, 12, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(12, param_len);
        
        for (int j = 0; j < 12; j++) {
            TEST_ASSERT_EQUAL_HEX8((i + 1) * 0x10 + j, params[j]);
        }
    }
}

void test_bulk_read_30_devices_12_bytes(void)
{
    int device_count = 30;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            dxl_ct_write8(&control_tables[i], 0x60 + j, ((i + 1) & 0x0F) * 0x10 + j);
        }
    }
    
    uint8_t packet[512];
    uint16_t len = build_bulk_read_many(packet, 0x60, 12, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(12, param_len);
        
        for (int j = 0; j < 12; j++) {
            TEST_ASSERT_EQUAL_HEX8(((i + 1) & 0x0F) * 0x10 + j, params[j]);
        }
    }
}

void test_bulk_read_10_devices_variable_lengths(void)
{
    int device_count = 10;
    uint16_t lengths[] = {4, 8, 12, 16, 20, 24, 8, 12, 4, 16};  /* Variable */
    
    /* Write data */
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < (int)lengths[i]; j++) {
            dxl_ct_write8(&control_tables[i], 0x70 + j, (i + 1) * 0x10 + j);
        }
    }
    
    /* Build packet with variable lengths */
    uint8_t ids[10];
    uint16_t addresses[10];
    for (int i = 0; i < device_count; i++) {
        ids[i] = i + 1;
        addresses[i] = 0x70;
    }
    
    uint8_t packet[512];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(lengths[i], param_len);
        
        for (int j = 0; j < (int)lengths[i]; j++) {
            TEST_ASSERT_EQUAL_HEX8((i + 1) * 0x10 + j, params[j]);
        }
    }
}

/*============================================================================*/
/* Bulk Write with Many Devices                                               */
/*============================================================================*/

void test_bulk_write_10_devices_12_bytes(void)
{
    int device_count = 10;
    
    uint8_t packet[512];
    uint16_t len = build_bulk_write_many(packet, 0x50, 12, device_count, 0x40);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x40 + (i * 0x10) + j,
                                   dxl_ct_read8(&control_tables[i], 0x50 + j));
        }
    }
}

void test_bulk_write_30_devices_12_bytes(void)
{
    int device_count = 30;
    
    uint8_t packet[1024];
    uint16_t len = build_bulk_write_many(packet, 0x60, 12, device_count, 0x50);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            TEST_ASSERT_EQUAL_HEX8((uint8_t)(0x50 + (i * 0x10) + j),
                                   dxl_ct_read8(&control_tables[i], 0x60 + j));
        }
    }
}

/*============================================================================*/
/* Fast Sync Read with Many Devices                                           */
/*============================================================================*/

void test_fast_sync_read_10_devices_20_bytes(void)
{
    int device_count = 10;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 20; j++) {
            dxl_ct_write8(&control_tables[i], 0x80 + j, (i + 1) * 0x10 + j);
        }
    }
    
    uint8_t packet[128];
    uint16_t len = build_fast_sync_read_many(packet, 0x80, 20, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(20, data_len);
        
        /* Verify position tracking */
        TEST_ASSERT_EQUAL_UINT8(i, slaves[i].sync_position);
        TEST_ASSERT_EQUAL_UINT8(device_count, slaves[i].sync_total);
        
        for (int j = 0; j < 20; j++) {
            TEST_ASSERT_EQUAL_HEX8((i + 1) * 0x10 + j, data[j]);
        }
    }
}

void test_fast_sync_read_30_devices_12_bytes(void)
{
    int device_count = 30;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            dxl_ct_write8(&control_tables[i], 0x90 + j, ((i + 1) & 0x0F) * 0x10 + j);
        }
    }
    
    uint8_t packet[256];
    uint16_t len = build_fast_sync_read_many(packet, 0x90, 12, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t data_len;
        if (i == 0) {
            (void)test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            (void)test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(12, data_len);
        
        TEST_ASSERT_EQUAL_UINT8(i, slaves[i].sync_position);
        TEST_ASSERT_EQUAL_UINT8(device_count, slaves[i].sync_total);
    }
}

/*============================================================================*/
/* Fast Bulk Read with Many Devices                                           */
/*============================================================================*/

void test_fast_bulk_read_10_devices_20_bytes(void)
{
    int device_count = 10;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 20; j++) {
            dxl_ct_write8(&control_tables[i], 0xA0 + j, (i + 1) * 0x10 + j);
        }
    }
    
    uint8_t packet[256];
    uint16_t len = build_fast_bulk_read_many(packet, 0xA0, 20, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(20, data_len);
        
        TEST_ASSERT_EQUAL_UINT8(i, slaves[i].sync_position);
        TEST_ASSERT_EQUAL_UINT8(device_count, slaves[i].sync_total);
        
        for (int j = 0; j < 20; j++) {
            TEST_ASSERT_EQUAL_HEX8((i + 1) * 0x10 + j, data[j]);
        }
    }
}

void test_fast_bulk_read_30_devices_12_bytes(void)
{
    int device_count = 30;
    
    for (int i = 0; i < device_count; i++) {
        for (int j = 0; j < 12; j++) {
            dxl_ct_write8(&control_tables[i], 0xB0 + j, ((i + 1) & 0x0F) * 0x10 + j);
        }
    }
    
    uint8_t packet[512];
    uint16_t len = build_fast_bulk_read_many(packet, 0xB0, 12, device_count);
    
    process_packet_slaves(packet, len, device_count);
    
    for (int i = 0; i < device_count; i++) {
        uint16_t data_len;
        if (i == 0) {
            (void)test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            (void)test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(12, data_len);
        
        TEST_ASSERT_EQUAL_UINT8(i, slaves[i].sync_position);
        TEST_ASSERT_EQUAL_UINT8(device_count, slaves[i].sync_total);
    }
}

/*============================================================================*/
/* Realistic Scenario Tests                                                   */
/*============================================================================*/

void test_humanoid_position_update_cycle(void)
{
    /* Simulate humanoid robot with 20 servos
       Each servo: write goal position (4 bytes), read present position (4 bytes) */
    int device_count = 20;
    
    /* Step 1: Sync write goal positions to all servos */
    uint8_t packet[512];
    uint16_t len = build_sync_write_many(packet, 0x74, 4, device_count, 0x10);
    process_packet_slaves(packet, len, device_count);
    
    /* Verify goal positions set */
    for (int i = 0; i < device_count; i++) {
        uint32_t expected = DXL_MAKEDWORD(
            DXL_MAKEWORD(0x10 + (i * 0x10), 0x10 + (i * 0x10) + 1),
            DXL_MAKEWORD(0x10 + (i * 0x10) + 2, 0x10 + (i * 0x10) + 3)
        );
        TEST_ASSERT_EQUAL_HEX32(expected, dxl_ct_read32(&control_tables[i], 0x74));
    }
    
    /* Step 2: Simulate present position update (each servo has different position) */
    for (int i = 0; i < device_count; i++) {
        dxl_ct_write32(&control_tables[i], 0x84, 500 + i * 100);  /* Present position */
    }
    
    /* Step 3: Sync read present positions */
    len = build_sync_read_many(packet, 0x84, 4, device_count);
    process_packet_slaves(packet, len, device_count);
    
    /* Verify responses */
    for (int i = 0; i < device_count; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(4, param_len);
        
        uint32_t pos = DXL_MAKEDWORD(
            DXL_MAKEWORD(params[0], params[1]),
            DXL_MAKEWORD(params[2], params[3])
        );
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(500 + i * 100), pos);
    }
}

void test_full_status_read_10_servos(void)
{
    /* Read full status: position(4) + velocity(4) + current(2) + temp(1) + 
       input_voltage(2) + hardware_error(1) + moving(1) + load(2) + pwm(2) = 19 bytes */
    int device_count = 10;
    int status_size = 19;
    
    /* Initialize status data for each servo */
    for (int i = 0; i < device_count; i++) {
        dxl_ct_write32(&control_tables[i], 0x84, 1000 * (i + 1));   /* Position */
        dxl_ct_write32(&control_tables[i], 0x88, 100 * (i + 1));    /* Velocity */
        dxl_ct_write16(&control_tables[i], 0x8C, 50 * (i + 1));     /* Current */
        dxl_ct_write8(&control_tables[i], 0x8E, 30 + i);            /* Temp */
        dxl_ct_write16(&control_tables[i], 0x8F, 120 + i);          /* Input voltage */
        dxl_ct_write8(&control_tables[i], 0x91, 0);                  /* HW error */
        dxl_ct_write8(&control_tables[i], 0x92, i & 1);              /* Moving */
        dxl_ct_write16(&control_tables[i], 0x93, 200 + i * 10);      /* Load */
        dxl_ct_write16(&control_tables[i], 0x95, i * 50);            /* PWM */
    }
    
    /* Fast sync read for efficiency */
    uint8_t packet[256];
    uint16_t len = build_fast_sync_read_many(packet, 0x84, status_size, device_count);
    process_packet_slaves(packet, len, device_count);
    
    /* Verify all servos responded with correct status */
    for (int i = 0; i < device_count; i++) {
        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(status_size, data_len);
        
        /* Check position */
        uint32_t pos = DXL_MAKEDWORD(
            DXL_MAKEWORD(data[0], data[1]),
            DXL_MAKEWORD(data[2], data[3])
        );
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(1000 * (i + 1)), pos);
    }
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();
    
    /* Large data single device */
    RUN_TEST(test_read_20_bytes);
    RUN_TEST(test_read_32_bytes);
    RUN_TEST(test_read_64_bytes);
    RUN_TEST(test_write_20_bytes);
    RUN_TEST(test_write_32_bytes);
    RUN_TEST(test_write_64_bytes);
    
    /* Sync read many devices */
    RUN_TEST(test_sync_read_10_devices_4_bytes);
    RUN_TEST(test_sync_read_10_devices_20_bytes);
    RUN_TEST(test_sync_read_30_devices_4_bytes);
    RUN_TEST(test_sync_read_30_devices_20_bytes);
    
    /* Sync write many devices */
    RUN_TEST(test_sync_write_requires_complete_blocks);
    RUN_TEST(test_sync_write_10_devices_4_bytes);
    RUN_TEST(test_sync_write_10_devices_20_bytes);
    RUN_TEST(test_sync_write_30_devices_12_bytes);
    
    /* Bulk read many devices */
    RUN_TEST(test_bulk_read_10_devices_12_bytes);
    RUN_TEST(test_bulk_read_30_devices_12_bytes);
    RUN_TEST(test_bulk_read_10_devices_variable_lengths);
    
    /* Bulk write many devices */
    RUN_TEST(test_bulk_write_10_devices_12_bytes);
    RUN_TEST(test_bulk_write_30_devices_12_bytes);
    
    /* Fast sync read many devices */
    RUN_TEST(test_fast_sync_read_10_devices_20_bytes);
    RUN_TEST(test_fast_sync_read_30_devices_12_bytes);
    
    /* Fast bulk read many devices */
    RUN_TEST(test_fast_bulk_read_10_devices_20_bytes);
    RUN_TEST(test_fast_bulk_read_30_devices_12_bytes);
    
    /* Realistic scenarios */
    RUN_TEST(test_humanoid_position_update_cycle);
    RUN_TEST(test_full_status_read_10_servos);
    
    return UNITY_END();
}
