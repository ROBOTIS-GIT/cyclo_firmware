/**
 * @file test_integration.c
 * @brief Integration tests for multi-device chain scenarios
 */

#include "unity.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "dxl_control_table.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"
#include <string.h>

/*============================================================================*/
/* Test Fixtures - Multiple Slave Devices                                     */
/*============================================================================*/

#define NUM_SLAVES 3

static dxl_slave_t slaves[NUM_SLAVES];
static uint8_t control_table_data[NUM_SLAVES][256];
static dxl_control_table_t control_tables[NUM_SLAVES];
static dxl_hal_t *mock_hal;

/* TX capture for each slave */
static uint8_t tx_captures[NUM_SLAVES][256];
static uint16_t tx_capture_lens[NUM_SLAVES];
static int current_slave_tx;

/* Custom write function that routes to correct capture buffer */
static uint16_t capture_write_multi(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    if (current_slave_tx >= 0 && current_slave_tx < NUM_SLAVES) {
        if (length <= sizeof(tx_captures[0])) {
            memcpy(tx_captures[current_slave_tx], buffer, length);
            tx_capture_lens[current_slave_tx] = length;
        }
    }
    return length;
}

void setUp(void)
{
    /* Create single mock HAL (shared bus simulation) */
    mock_hal = dxl_hal_mock_create(1024);
    TEST_ASSERT_NOT_NULL(mock_hal);
    mock_hal->write = capture_write_multi;

    /* Initialize all slaves */
    for (int i = 0; i < NUM_SLAVES; i++) {
        memset(&slaves[i], 0, sizeof(dxl_slave_t));
        dxl_slave_init(&slaves[i], i + 1, 0x0160, 1);  /* IDs: 1, 2, 3 */
        dxl_slave_attach_hal(&slaves[i], mock_hal);

        /* Initialize control tables */
        memset(control_table_data[i], 0, sizeof(control_table_data[i]));
        dxl_ct_init(&control_tables[i], control_table_data[i], sizeof(control_table_data[i]));

        /* Set unique values for testing */
        dxl_ct_write16(&control_tables[i], DXL_ADDR_MODEL_NUMBER, 0x0160);
        dxl_ct_write8(&control_tables[i], DXL_ADDR_FIRMWARE_VERSION, 1);
        dxl_ct_write8(&control_tables[i], DXL_ADDR_ID, i + 1);

        /* Write unique position values */
        dxl_ct_write32(&control_tables[i], 0x74, (i + 1) * 100);  /* Goal Position area */

        dxl_slave_attach_control_table(&slaves[i], &control_tables[i]);

        /* Reset captures */
        memset(tx_captures[i], 0, sizeof(tx_captures[i]));
        tx_capture_lens[i] = 0;
    }

    current_slave_tx = -1;
}

void tearDown(void)
{
    if (mock_hal != NULL) {
        dxl_hal_linux_destroy(mock_hal);
        mock_hal = NULL;
    }
}

/* Helper to process packet through specific slave */
static void process_packet_for_slave(int slave_idx, const uint8_t *packet, uint16_t len)
{
    current_slave_tx = slave_idx;
    slaves[slave_idx].fast_discard_bytes = 0;

    /* Feed bytes to parser */
    for (uint16_t i = 0; i < len; i++) {
        dxl_parse_state_t state = dxl_slave_process_byte(&slaves[slave_idx], packet[i]);

        if (state == DXL_PARSE_COMPLETE) {
            /* Validate CRC */
            extern bool dxl_validate_packet_crc(const uint8_t *packet, uint16_t length);
            if (dxl_validate_packet_crc(slaves[slave_idx].rx_packet.data, slaves[slave_idx].rx_expected_length)) {
                dxl_remove_stuffing(slaves[slave_idx].rx_packet.data, slaves[slave_idx].rx_expected_length);
                dxl_slave_handle_packet(&slaves[slave_idx]);
            }
            dxl_slave_reset_parser(&slaves[slave_idx]);
        }
    }
}

static void feed_fast_response_to_pending(int sender_idx, const uint8_t *response, uint16_t len)
{
    for (uint16_t offset = 0; offset < len; offset++) {
        bool ready_to_send[NUM_SLAVES] = {false};

        for (int i = 0; i < NUM_SLAVES; i++) {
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

        for (int i = 0; i < NUM_SLAVES; i++) {
            if (ready_to_send[i]) {
                uint8_t sent_copy[sizeof(tx_captures[0])];
                uint16_t sent_len;

                current_slave_tx = i;
                TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slaves[i]));
                sent_len = tx_capture_lens[i];
                TEST_ASSERT_TRUE(sent_len <= sizeof(sent_copy));
                memcpy(sent_copy, tx_captures[i], sent_len);
                feed_fast_response_to_pending(i, sent_copy, sent_len);
            }
        }
    }
}

static void assert_fast_combined_chain(const uint8_t *ids,
                                       const uint16_t *lengths,
                                       uint8_t count)
{
    uint8_t combined[sizeof(tx_captures)];
    uint16_t offset = 0;
    uint16_t all_data_total = 0;
    uint16_t expected_length;
    uint16_t running_crc;

    for (uint8_t i = 0; i < count; i++) {
        int slave_idx = (int)ids[i] - 1;
        TEST_ASSERT_TRUE(slave_idx >= 0);
        TEST_ASSERT_TRUE(slave_idx < NUM_SLAVES);
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[slave_idx]);
        TEST_ASSERT_TRUE(tx_capture_lens[slave_idx] <= (sizeof(combined) - offset));
        memcpy(&combined[offset], tx_captures[slave_idx], tx_capture_lens[slave_idx]);
        offset = (uint16_t)(offset + tx_capture_lens[slave_idx]);
        all_data_total = (uint16_t)(all_data_total + lengths[i]);
    }

    expected_length = (count == 1u)
        ? (uint16_t)(all_data_total + 5u)
        : (uint16_t)(all_data_total + 4u * count + 1u);

    TEST_ASSERT_TRUE(offset >= 11u);
    TEST_ASSERT_EQUAL_HEX8(DXL_HEADER_0, combined[0]);
    TEST_ASSERT_EQUAL_HEX8(DXL_HEADER_1, combined[1]);
    TEST_ASSERT_EQUAL_HEX8(DXL_HEADER_2, combined[2]);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESERVED, combined[3]);
    TEST_ASSERT_EQUAL_HEX8(DXL_BROADCAST_ID, combined[4]);
    TEST_ASSERT_EQUAL_UINT16(expected_length, DXL_MAKEWORD(combined[5], combined[6]));
    TEST_ASSERT_EQUAL_HEX8(DXL_INST_STATUS, combined[7]);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(7u + expected_length), offset);

    running_crc = dxl_crc16_calc(0, combined, 9u);
    offset = 9u;
    for (uint8_t i = 0; i < count; i++) {
        uint16_t entry_len = (i == 0u)
            ? (uint16_t)(1u + lengths[i])
            : (uint16_t)(2u + lengths[i]);
        uint16_t entry_crc;

        if (i == 0u) {
            TEST_ASSERT_EQUAL_UINT8(ids[i], combined[offset]);
        } else {
            TEST_ASSERT_EQUAL_UINT8(0, combined[offset]);
            TEST_ASSERT_EQUAL_UINT8(ids[i], combined[offset + 1u]);
        }

        running_crc = dxl_crc16_calc(running_crc, &combined[offset], entry_len);
        offset = (uint16_t)(offset + entry_len);
        entry_crc = DXL_MAKEWORD(combined[offset], combined[offset + 1u]);
        TEST_ASSERT_EQUAL_HEX16(running_crc, entry_crc);
        running_crc = dxl_crc16_calc(running_crc, &combined[offset], 2u);
        offset = (uint16_t)(offset + 2u);
    }
}

/* Helper to process packet through all slaves (simulating bus) */
static void process_packet_all_slaves(const uint8_t *packet, uint16_t len)
{
    /* First, process the packet for all slaves */
    for (int i = 0; i < NUM_SLAVES; i++) {
        process_packet_for_slave(i, packet, len);
    }

    for (int i = 0; i < NUM_SLAVES; i++) {
        if (tx_capture_lens[i] > 0) {
            feed_fast_response_to_pending(i, tx_captures[i], tx_capture_lens[i]);
        }
    }

    /* Count how many slaves sent an immediate response (position 0).
     * Notify all deferred slaves about these responses. */
    for (int i = 0; i < NUM_SLAVES; i++) {
        if (tx_capture_lens[i] > 0) {
            /* This slave sent a response immediately */
            for (int j = 0; j < NUM_SLAVES; j++) {
                if (j != i &&
                    dxl_slave_has_deferred_response(&slaves[j]) &&
                    !dxl_slave_is_deferred_fast(&slaves[j])) {
                    dxl_slave_notify_bus_response(&slaves[j]);
                }
            }
        }
    }

    /* Handle deferred responses for Sync/Bulk Read ordering.
     * Simulate bus responses being seen by all slaves with deferred responses.
     * Keep iterating until all deferred responses are sent. */
    bool any_pending = true;
    int max_iterations = NUM_SLAVES * 2;  /* Safety limit */

    while (any_pending && max_iterations-- > 0) {
        any_pending = false;

        for (int i = 0; i < NUM_SLAVES; i++) {
            if (dxl_slave_has_deferred_response(&slaves[i])) {
                any_pending = true;

                /* If this slave should send now, do it */
                if (dxl_slave_should_send_deferred(&slaves[i])) {
                    current_slave_tx = i;
                    dxl_slave_send_deferred_response(&slaves[i]);

                    /* Notify other slaves with pending responses that a response was sent */
                    for (int j = 0; j < NUM_SLAVES; j++) {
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

/*============================================================================*/
/* Chain Communication Tests                                                  */
/*============================================================================*/

void test_ping_all_devices(void)
{
    /* Ping broadcast - all devices should respond */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, DXL_BROADCAST_ID);

    process_packet_all_slaves(packet, len);

    /* All should have responded */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);
        TEST_ASSERT_TRUE(test_validate_status_packet(tx_captures[i], tx_capture_lens[i],
                                                     i + 1, DXL_ERR_NONE));
    }
}

void test_read_specific_device(void)
{
    /* Read from device 2 only */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 2, DXL_ADDR_ID, 1);

    process_packet_all_slaves(packet, len);

    /* Only device 2 (index 1) should respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[0]);  /* Device 1 - no response */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[1]);  /* Device 2 - responds */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[2]);  /* Device 3 - no response */

    /* Verify response is correct */
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_captures[1], &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);
    TEST_ASSERT_EQUAL_UINT8(2, params[0]);  /* ID = 2 */
}

void test_write_specific_device(void)
{
    /* Write to device 3 only */
    uint8_t data[] = {0x77};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 3, 0xE0, data, 1);

    process_packet_all_slaves(packet, len);

    /* Only device 3 data should be changed */
    TEST_ASSERT_EQUAL_UINT8(0x00, dxl_ct_read8(&control_tables[0], 0xE0));  /* Device 1 */
    TEST_ASSERT_EQUAL_UINT8(0x00, dxl_ct_read8(&control_tables[1], 0xE0));  /* Device 2 */
    TEST_ASSERT_EQUAL_UINT8(0x77, dxl_ct_read8(&control_tables[2], 0xE0));  /* Device 3 */

    /* Only device 3 should respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[0]);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[1]);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[2]);
}

void test_sync_write_all_devices(void)
{
    /* Sync write to all devices */
    uint8_t ids[] = {1, 2, 3};
    uint8_t data[] = {
        0xA1, 0xB1,  /* Data for device 1 */
        0xA2, 0xB2,  /* Data for device 2 */
        0xA3, 0xB3   /* Data for device 3 */
    };

    uint8_t packet[48];
    uint16_t len = test_build_sync_write_packet(packet, 0xF0, 2, ids, data, 3);

    process_packet_all_slaves(packet, len);

    /* All devices should have their data written */
    TEST_ASSERT_EQUAL_HEX8(0xA1, dxl_ct_read8(&control_tables[0], 0xF0));
    TEST_ASSERT_EQUAL_HEX8(0xB1, dxl_ct_read8(&control_tables[0], 0xF1));

    TEST_ASSERT_EQUAL_HEX8(0xA2, dxl_ct_read8(&control_tables[1], 0xF0));
    TEST_ASSERT_EQUAL_HEX8(0xB2, dxl_ct_read8(&control_tables[1], 0xF1));

    TEST_ASSERT_EQUAL_HEX8(0xA3, dxl_ct_read8(&control_tables[2], 0xF0));
    TEST_ASSERT_EQUAL_HEX8(0xB3, dxl_ct_read8(&control_tables[2], 0xF1));

    /* No responses for sync write */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[i]);
    }
}

void test_sync_write_subset_of_devices(void)
{
    /* Sync write to devices 1 and 3 only */
    uint8_t ids[] = {1, 3};
    uint8_t data[] = {
        0xC1, 0xD1,  /* Data for device 1 */
        0xC3, 0xD3   /* Data for device 3 */
    };

    /* Pre-set device 2 data */
    dxl_ct_write8(&control_tables[1], 0xF8, 0x00);
    dxl_ct_write8(&control_tables[1], 0xF9, 0x00);

    uint8_t packet[48];
    uint16_t len = test_build_sync_write_packet(packet, 0xF8, 2, ids, data, 2);

    process_packet_all_slaves(packet, len);

    /* Devices 1 and 3 should have data */
    TEST_ASSERT_EQUAL_HEX8(0xC1, dxl_ct_read8(&control_tables[0], 0xF8));
    TEST_ASSERT_EQUAL_HEX8(0xD1, dxl_ct_read8(&control_tables[0], 0xF9));

    /* Device 2 should NOT have changed */
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_tables[1], 0xF8));
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_tables[1], 0xF9));

    TEST_ASSERT_EQUAL_HEX8(0xC3, dxl_ct_read8(&control_tables[2], 0xF8));
    TEST_ASSERT_EQUAL_HEX8(0xD3, dxl_ct_read8(&control_tables[2], 0xF9));
}

void test_sync_read_all_devices(void)
{
    /* Pre-write unique data to each device */
    dxl_ct_write8(&control_tables[0], 0x74, 0x11);
    dxl_ct_write8(&control_tables[1], 0x74, 0x22);
    dxl_ct_write8(&control_tables[2], 0x74, 0x33);

    /* Sync read from all devices */
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0x74, 1, ids, 3);

    process_packet_all_slaves(packet, len);

    /* All devices should respond */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(1, param_len);

        /* Each device returns its unique value */
        uint8_t expected = 0x11 + (i * 0x11);
        TEST_ASSERT_EQUAL_HEX8(expected, params[0]);
    }
}

void test_broadcast_write_all_devices(void)
{
    /* Broadcast write to all devices */
    uint8_t data[] = {0xEE};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, DXL_BROADCAST_ID, 0xA0, data, 1);

    process_packet_all_slaves(packet, len);

    /* All devices should have the data */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xEE, dxl_ct_read8(&control_tables[i], 0xA0));

        /* But no response */
        TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[i]);
    }
}

void test_action_multiple_devices(void)
{
    /* Send Reg Write to all devices with different data */
    for (int i = 0; i < NUM_SLAVES; i++) {
        uint8_t params[4];
        params[0] = 0xB0;  /* Address L */
        params[1] = 0x00;  /* Address H */
        params[2] = 0xAA + i;
        params[3] = 0xBB + i;

        uint8_t packet[24];
        uint16_t len = test_build_instruction_packet(packet, i + 1, DXL_INST_REG_WRITE, params, 4);
        process_packet_for_slave(i, packet, len);

        /* Clear TX capture for next iteration */
        tx_capture_lens[i] = 0;
    }

    /* Verify data not written yet */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_NOT_EQUAL(0xAA + i, dxl_ct_read8(&control_tables[i], 0xB0));
        TEST_ASSERT_TRUE(slaves[i].reg_pending);
    }

    /* Broadcast Action */
    uint8_t action_pkt[16];
    uint16_t action_len = test_build_instruction_packet(action_pkt, DXL_BROADCAST_ID,
                                                        DXL_INST_ACTION, NULL, 0);
    process_packet_all_slaves(action_pkt, action_len);

    /* Now verify all data is written */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA + i, dxl_ct_read8(&control_tables[i], 0xB0));
        TEST_ASSERT_EQUAL_HEX8(0xBB + i, dxl_ct_read8(&control_tables[i], 0xB1));
        TEST_ASSERT_FALSE(slaves[i].reg_pending);
    }
}

void test_consecutive_packets(void)
{
    /* Send multiple packets rapidly to test parser recovery */
    uint8_t packet[16];

    /* Ping device 1 */
    uint16_t len = test_build_ping_packet(packet, 1);
    process_packet_all_slaves(packet, len);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[0]);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Ping device 2 */
    len = test_build_ping_packet(packet, 2);
    process_packet_all_slaves(packet, len);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[0]);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[1]);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[2]);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Ping device 3 */
    len = test_build_ping_packet(packet, 3);
    process_packet_all_slaves(packet, len);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[0]);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[1]);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[2]);
}

void test_interleaved_commands(void)
{
    /* Test interleaved read/write operations */
    uint8_t packet[24];

    /* Write to device 1 */
    uint8_t data1[] = {0x01};
    uint16_t len = test_build_write_packet(packet, 1, 0xC0, data1, 1);
    process_packet_all_slaves(packet, len);

    /* Read from device 2 */
    len = test_build_read_packet(packet, 2, DXL_ADDR_ID, 1);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    process_packet_all_slaves(packet, len);

    /* Write to device 3 */
    uint8_t data3[] = {0x03};
    len = test_build_write_packet(packet, 3, 0xC0, data3, 1);
    process_packet_all_slaves(packet, len);

    /* Verify final state */
    TEST_ASSERT_EQUAL_HEX8(0x01, dxl_ct_read8(&control_tables[0], 0xC0));
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_tables[1], 0xC0));
    TEST_ASSERT_EQUAL_HEX8(0x03, dxl_ct_read8(&control_tables[2], 0xC0));
}

/*============================================================================*/
/* Bulk Read/Write Chain Tests                                                */
/*============================================================================*/

void test_bulk_read_all_devices(void)
{
    /* Write unique data to each device */
    dxl_ct_write16(&control_tables[0], 0x80, 0x1111);
    dxl_ct_write16(&control_tables[1], 0x82, 0x2222);
    dxl_ct_write16(&control_tables[2], 0x84, 0x3333);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Bulk read from all devices with different addresses */
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0x80, 0x82, 0x84};
    uint16_t lengths[] = {2, 2, 2};
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);

    process_packet_all_slaves(packet, len);

    /* All devices should respond with their unique data */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(2, param_len);

        uint16_t expected = 0x1111 * (i + 1);
        uint16_t actual = DXL_MAKEWORD(params[0], params[1]);
        TEST_ASSERT_EQUAL_HEX16(expected, actual);
    }
}

void test_bulk_write_all_devices(void)
{
    /* Build bulk write for all devices */
    uint8_t params[32];
    uint16_t offset = 0;

    for (int i = 0; i < NUM_SLAVES; i++) {
        params[offset++] = i + 1;          /* ID */
        params[offset++] = 0x90;           /* Address L */
        params[offset++] = 0x00;           /* Address H */
        params[offset++] = 0x02;           /* Length L */
        params[offset++] = 0x00;           /* Length H */
        params[offset++] = 0xA0 + i;       /* Data 1 */
        params[offset++] = 0xB0 + i;       /* Data 2 */
    }

    uint8_t packet[64];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);

    process_packet_all_slaves(packet, len);

    /* Verify each device got its data */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xA0 + i, dxl_ct_read8(&control_tables[i], 0x90));
        TEST_ASSERT_EQUAL_HEX8(0xB0 + i, dxl_ct_read8(&control_tables[i], 0x91));

        /* No response for bulk write */
        TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[i]);
    }
}

void test_bulk_read_different_lengths_chain(void)
{
    /* Each device has different amount of data to read:
       - Device 1: 1 byte from 0xA0
       - Device 2: 2 bytes from 0xA4
       - Device 3: 4 bytes from 0xA8
     */
    dxl_ct_write8(&control_tables[0], 0xA0, 0x11);
    dxl_ct_write16(&control_tables[1], 0xA4, 0x2222);
    dxl_ct_write32(&control_tables[2], 0xA8, 0x33333333);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Bulk read with different lengths per device */
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0xA0, 0xA4, 0xA8};
    uint16_t lengths[] = {1, 2, 4};  /* Different lengths! */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);

    process_packet_all_slaves(packet, len);

    /* Device 1: should respond with 1 byte */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[0]);
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_captures[0], &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);

    /* Device 2: should respond with 2 bytes */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[1]);
    params = test_get_status_params(tx_captures[1], &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    uint16_t val16 = DXL_MAKEWORD(params[0], params[1]);
    TEST_ASSERT_EQUAL_HEX16(0x2222, val16);

    /* Device 3: should respond with 4 bytes */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[2]);
    params = test_get_status_params(tx_captures[2], &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    uint32_t val32 = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0x33333333, val32);
}

void test_bulk_write_different_lengths_chain(void)
{
    /* Bulk write with different lengths per device:
       - Device 1: 4 bytes at 0xB0
       - Device 2: 1 byte at 0xB4
       - Device 3: 2 bytes at 0xB8
     */
    uint8_t params[48];
    uint16_t offset = 0;

    /* Device 1: 4 bytes */
    params[offset++] = 1;       /* ID */
    params[offset++] = 0xB0;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x04;    /* Length L = 4 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0xEF;    /* 0xDEADBEEF little-endian */
    params[offset++] = 0xBE;
    params[offset++] = 0xAD;
    params[offset++] = 0xDE;

    /* Device 2: 1 byte */
    params[offset++] = 2;       /* ID */
    params[offset++] = 0xB4;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x01;    /* Length L = 1 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x22;

    /* Device 3: 2 bytes */
    params[offset++] = 3;       /* ID */
    params[offset++] = 0xB8;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x02;    /* Length L = 2 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x33;
    params[offset++] = 0x44;

    uint8_t packet[64];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);

    process_packet_all_slaves(packet, len);

    /* Verify each device got the correct amount of data */
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, dxl_ct_read32(&control_tables[0], 0xB0));
    TEST_ASSERT_EQUAL_HEX8(0x22, dxl_ct_read8(&control_tables[1], 0xB4));
    TEST_ASSERT_EQUAL_HEX16(0x4433, dxl_ct_read16(&control_tables[2], 0xB8));
}

/*============================================================================*/
/* Fast Sync/Bulk Read Chain Tests                                            */
/*============================================================================*/

void test_fast_sync_read_all_devices(void)
{
    /* Write unique data */
    dxl_ct_write8(&control_tables[0], 0xA0, 0x11);
    dxl_ct_write8(&control_tables[1], 0xA0, 0x22);
    dxl_ct_write8(&control_tables[2], 0xA0, 0x33);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Fast sync read from all devices */
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xA0, 1, ids, 3);

    process_packet_all_slaves(packet, len);

    uint16_t fast_lengths[] = {1, 1, 1};
    assert_fast_combined_chain(ids, fast_lengths, 3);

    /* All devices should respond */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(1, data_len);

        uint8_t expected = 0x11 * (i + 1);
        TEST_ASSERT_EQUAL_HEX8(expected, data[0]);
    }
}

void test_fast_bulk_read_all_devices(void)
{
    /* Write unique data to different addresses */
    dxl_ct_write8(&control_tables[0], 0xB0, 0xAA);
    dxl_ct_write8(&control_tables[1], 0xB1, 0xBB);
    dxl_ct_write8(&control_tables[2], 0xB2, 0xCC);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Fast bulk read with different addresses per device */
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0xB0, 0xB1, 0xB2};
    uint16_t lengths[] = {1, 1, 1};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);

    process_packet_all_slaves(packet, len);

    assert_fast_combined_chain(ids, lengths, 3);

    /* Verify each device responds */
    uint8_t expected_values[] = {0xAA, 0xBB, 0xCC};
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(1, data_len);
        TEST_ASSERT_EQUAL_HEX8(expected_values[i], data[0]);
    }
}

void test_fast_sync_read_reverse_order_crc_chain(void)
{
    for (int i = 0; i < NUM_SLAVES; i++) {
        dxl_ct_write8(&control_tables[i], 0xC4, (uint8_t)(0x40 + i));
        dxl_ct_write8(&control_tables[i], 0xC5, (uint8_t)(0x50 + i));
    }

    uint8_t ids[] = {3, 2, 1};
    uint16_t lengths[] = {2, 2, 2};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xC4, 2, ids, 3);

    process_packet_all_slaves(packet, len);
    assert_fast_combined_chain(ids, lengths, 3);
}

void test_fast_bulk_read_mixed_order_crc_chain(void)
{
    for (int i = 0; i < 3; i++) {
        dxl_ct_write8(&control_tables[2], 0xC8 + i, (uint8_t)(0x30 + i));
    }
    for (int i = 0; i < 5; i++) {
        dxl_ct_write8(&control_tables[0], 0xD0 + i, (uint8_t)(0x50 + i));
    }
    for (int i = 0; i < 7; i++) {
        dxl_ct_write8(&control_tables[1], 0xD8 + i, (uint8_t)(0x70 + i));
    }

    uint8_t ids[] = {3, 1, 2};
    uint16_t addresses[] = {0xC8, 0xD0, 0xD8};
    uint16_t lengths[] = {3, 5, 7};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);

    process_packet_all_slaves(packet, len);
    assert_fast_combined_chain(ids, lengths, 3);
}

/*============================================================================*/
/* Mixed Operations Tests                                                     */
/*============================================================================*/

void test_sync_write_then_sync_read(void)
{
    /* Sync write position to all devices */
    uint8_t ids[] = {1, 2, 3};
    uint8_t write_data[] = {
        0x00, 0x10,  /* Device 1: position = 0x1000 */
        0x00, 0x20,  /* Device 2: position = 0x2000 */
        0x00, 0x30   /* Device 3: position = 0x3000 */
    };

    uint8_t packet[64];
    uint16_t len = test_build_sync_write_packet(packet, 0xD0, 2, ids, write_data, 3);
    process_packet_all_slaves(packet, len);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Now sync read back from all devices */
    len = test_build_sync_read_packet(packet, 0xD0, 2, ids, 3);
    process_packet_all_slaves(packet, len);

    /* Verify each device returns what was written */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(2, param_len);

        uint16_t expected = 0x1000 * (i + 1);
        uint16_t actual = DXL_MAKEWORD(params[0], params[1]);
        TEST_ASSERT_EQUAL_HEX16(expected, actual);
    }
}

void test_mixed_read_write_operations(void)
{
    /* Complex sequence: write, read, sync write, bulk read */
    uint8_t packet[64];

    /* Step 1: Write to device 1 */
    uint8_t data1[] = {0x11, 0x22};
    uint16_t len = test_build_write_packet(packet, 1, 0xE0, data1, 2);
    process_packet_all_slaves(packet, len);

    /* Step 2: Sync write to devices 2 and 3 */
    uint8_t ids23[] = {2, 3};
    uint8_t data23[] = {0x33, 0x44, 0x55, 0x66};
    len = test_build_sync_write_packet(packet, 0xE0, 2, ids23, data23, 2);
    process_packet_all_slaves(packet, len);

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Step 3: Bulk read from all devices */
    uint8_t all_ids[] = {1, 2, 3};
    uint16_t addresses[] = {0xE0, 0xE0, 0xE0};
    uint16_t lengths[] = {2, 2, 2};
    len = test_build_bulk_read_packet(packet, all_ids, addresses, lengths, 3);
    process_packet_all_slaves(packet, len);

    /* Verify each device returns correct data */
    struct { uint8_t d1; uint8_t d2; } expected[] = {
        {0x11, 0x22},
        {0x33, 0x44},
        {0x55, 0x66}
    };

    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(2, param_len);
        TEST_ASSERT_EQUAL_HEX8(expected[i].d1, params[0]);
        TEST_ASSERT_EQUAL_HEX8(expected[i].d2, params[1]);
    }
}

/*============================================================================*/
/* Stress and Recovery Tests                                                  */
/*============================================================================*/

void test_rapid_ping_sequence(void)
{
    /* Send 10 rapid pings to broadcast */
    for (int round = 0; round < 10; round++) {
        /* Clear captures */
        for (int i = 0; i < NUM_SLAVES; i++) {
            tx_capture_lens[i] = 0;
        }

        uint8_t packet[16];
        uint16_t len = test_build_ping_packet(packet, DXL_BROADCAST_ID);
        process_packet_all_slaves(packet, len);

        /* All devices should respond every time */
        for (int i = 0; i < NUM_SLAVES; i++) {
            TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);
        }
    }
}

void test_alternating_sync_operations(void)
{
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[64];

    for (int round = 0; round < 5; round++) {
        /* Sync write */
        uint8_t write_data[] = {
            (uint8_t)(round + 0x10), (uint8_t)(round + 0x20),
            (uint8_t)(round + 0x30), (uint8_t)(round + 0x40),
            (uint8_t)(round + 0x50), (uint8_t)(round + 0x60)
        };
        uint16_t len = test_build_sync_write_packet(packet, 0xF0, 2, ids, write_data, 3);
        process_packet_all_slaves(packet, len);

        /* Clear captures */
        for (int i = 0; i < NUM_SLAVES; i++) {
            tx_capture_lens[i] = 0;
        }

        /* Sync read */
        len = test_build_sync_read_packet(packet, 0xF0, 2, ids, 3);
        process_packet_all_slaves(packet, len);

        /* Verify */
        for (int i = 0; i < NUM_SLAVES; i++) {
            TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

            uint16_t param_len;
            const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
            TEST_ASSERT_EQUAL_UINT16(2, param_len);
            TEST_ASSERT_EQUAL_HEX8(round + 0x10 + (i * 0x20), params[0]);
        }
    }
}

void test_factory_reset_all_devices(void)
{
    /* Send factory reset to all devices */
    uint8_t params[] = {0x02};  /* Reset except ID and baud rate */
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_FACTORY_RESET, params, 1);

    process_packet_all_slaves(packet, len);

    /* All devices should process but not respond (broadcast) */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[i]);
    }
}

void test_reboot_all_devices(void)
{
    /* Send reboot to all devices */
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_REBOOT, NULL, 0);

    process_packet_all_slaves(packet, len);

    /* All devices should process but not respond (broadcast) */
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_EQUAL_UINT16(0, tx_capture_lens[i]);
    }
}

void test_chain_with_position_tracking(void)
{
    /* Simulates typical servo position update cycle */
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[64];

    /* Step 1: Write goal positions to all servos */
    uint8_t positions[] = {
        0x00, 0x04, 0x00, 0x00,  /* Device 1: 1024 (0x400) */
        0x00, 0x08, 0x00, 0x00,  /* Device 2: 2048 (0x800) */
        0x00, 0x0C, 0x00, 0x00   /* Device 3: 3072 (0xC00) */
    };
    uint16_t len = test_build_sync_write_packet(packet, 0x74, 4, ids, positions, 3);
    process_packet_all_slaves(packet, len);

    /* Verify positions were set */
    TEST_ASSERT_EQUAL_HEX32(0x400, dxl_ct_read32(&control_tables[0], 0x74));
    TEST_ASSERT_EQUAL_HEX32(0x800, dxl_ct_read32(&control_tables[1], 0x74));
    TEST_ASSERT_EQUAL_HEX32(0xC00, dxl_ct_read32(&control_tables[2], 0x74));

    /* Clear captures */
    for (int i = 0; i < NUM_SLAVES; i++) {
        tx_capture_lens[i] = 0;
    }

    /* Step 2: Read positions back (typical feedback loop) */
    len = test_build_sync_read_packet(packet, 0x74, 4, ids, 3);
    process_packet_all_slaves(packet, len);

    /* Verify responses */
    uint32_t expected_pos[] = {0x400, 0x800, 0xC00};
    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_GREATER_THAN(0, tx_capture_lens[i]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(4, param_len);

        uint32_t actual = DXL_MAKEDWORD(
            DXL_MAKEWORD(params[0], params[1]),
            DXL_MAKEWORD(params[2], params[3])
        );
        TEST_ASSERT_EQUAL_HEX32(expected_pos[i], actual);
    }
}

/*============================================================================*/
/* Various data length tests                                                  */
/*============================================================================*/

void test_sync_read_3_bytes_all_devices(void)
{
    /* Write 3 bytes of data to each device */
    for (int i = 0; i < NUM_SLAVES; i++) {
        dxl_ct_write8(&control_tables[i], 0x60, 0x10 + i);
        dxl_ct_write8(&control_tables[i], 0x61, 0x20 + i);
        dxl_ct_write8(&control_tables[i], 0x62, 0x30 + i);
    }

    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[32];
    uint16_t len = test_build_sync_read_packet(packet, 0x60, 3, ids, 3);
    process_packet_all_slaves(packet, len);

    for (int i = 0; i < NUM_SLAVES; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        TEST_ASSERT_EQUAL_UINT16(3, param_len);
        TEST_ASSERT_EQUAL_HEX8(0x10 + i, params[0]);
        TEST_ASSERT_EQUAL_HEX8(0x20 + i, params[1]);
        TEST_ASSERT_EQUAL_HEX8(0x30 + i, params[2]);
    }
}

void test_sync_write_5_bytes_all_devices(void)
{
    uint8_t ids[] = {1, 2, 3};
    uint8_t data[15];  /* 5 bytes per device */
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 5; j++) {
            data[i * 5 + j] = 0x10 * (i + 1) + j;
        }
    }

    uint8_t packet[64];
    uint16_t len = test_build_sync_write_packet(packet, 0x64, 5, ids, data, 3);
    process_packet_all_slaves(packet, len);

    for (int i = 0; i < NUM_SLAVES; i++) {
        /* Verify 5 bytes written */
        for (int j = 0; j < 5; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x10 * (i + 1) + j,
                                   dxl_ct_read8(&control_tables[i], 0x64 + j));
        }
    }
}

void test_bulk_read_3_5_7_bytes_chain(void)
{
    /* Device 1: 3 bytes, Device 2: 5 bytes, Device 3: 7 bytes */
    for (int i = 0; i < NUM_SLAVES; i++) {
        int data_len = 3 + i * 2;  /* 3, 5, 7 */
        for (int j = 0; j < data_len; j++) {
            dxl_ct_write8(&control_tables[i], 0xA0 + j, 0x40 * (i + 1) + j);
        }
    }

    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0xA0, 0xA0, 0xA0};
    uint16_t lengths[] = {3, 5, 7};  /* All odd lengths */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    process_packet_all_slaves(packet, len);

    for (int i = 0; i < NUM_SLAVES; i++) {
        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[i], &param_len);
        int expected_len = 3 + i * 2;  /* 3, 5, 7 */
        TEST_ASSERT_EQUAL_UINT16(expected_len, param_len);

        for (int j = 0; j < expected_len; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x40 * (i + 1) + j, params[j]);
        }
    }
}

void test_bulk_write_6_8_10_bytes_chain(void)
{
    /* Device 1: 6 bytes, Device 2: 8 bytes, Device 3: 10 bytes */
    uint8_t packet[128];
    uint8_t params[96];
    uint16_t offset = 0;

    /* Device 1: 6 bytes */
    params[offset++] = 1;
    params[offset++] = 0xB0;  /* Address */
    params[offset++] = 0x00;
    params[offset++] = 0x06;  /* Length */
    params[offset++] = 0x00;
    for (int j = 0; j < 6; j++) {
        params[offset++] = 0x11 + j;
    }

    /* Device 2: 8 bytes */
    params[offset++] = 2;
    params[offset++] = 0xB0;
    params[offset++] = 0x00;
    params[offset++] = 0x08;
    params[offset++] = 0x00;
    for (int j = 0; j < 8; j++) {
        params[offset++] = 0x21 + j;
    }

    /* Device 3: 10 bytes */
    params[offset++] = 3;
    params[offset++] = 0xB0;
    params[offset++] = 0x00;
    params[offset++] = 0x0A;
    params[offset++] = 0x00;
    for (int j = 0; j < 10; j++) {
        params[offset++] = 0x31 + j;
    }

    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    process_packet_all_slaves(packet, len);

    int expected_lengths[] = {6, 8, 10};
    uint8_t expected_base[] = {0x11, 0x21, 0x31};

    for (int i = 0; i < NUM_SLAVES; i++) {
        /* Verify data written */
        for (int j = 0; j < expected_lengths[i]; j++) {
            TEST_ASSERT_EQUAL_HEX8(expected_base[i] + j,
                                   dxl_ct_read8(&control_tables[i], 0xB0 + j));
        }
    }
}

void test_fast_sync_read_7_bytes_all_devices(void)
{
    /* Write 7 bytes (odd > 4) to each device */
    for (int i = 0; i < NUM_SLAVES; i++) {
        for (int j = 0; j < 7; j++) {
            dxl_ct_write8(&control_tables[i], 0x90 + j, 0x50 * (i + 1) + j);
        }
    }

    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[32];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0x90, 7, ids, 3);
    process_packet_all_slaves(packet, len);

    uint16_t fast_lengths[] = {7, 7, 7};
    assert_fast_combined_chain(ids, fast_lengths, 3);

    for (int i = 0; i < NUM_SLAVES; i++) {
        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(7, data_len);

        for (int j = 0; j < 7; j++) {
            TEST_ASSERT_EQUAL_HEX8(0x50 * (i + 1) + j, data[j]);
        }
    }
}

void test_fast_bulk_read_4_6_8_bytes_chain(void)
{
    /* Devices: 4, 6, 8 bytes */
    int lengths[] = {4, 6, 8};
    uint8_t base_values[] = {0x10, 0x30, 0x50};  /* Distinct bases per device */

    for (int i = 0; i < NUM_SLAVES; i++) {
        for (int j = 0; j < lengths[i]; j++) {
            dxl_ct_write8(&control_tables[i], 0x98 + j, base_values[i] + j);
        }
    }

    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0x98, 0x98, 0x98};
    uint16_t lens[] = {4, 6, 8};
    uint8_t packet[48];
    uint16_t pkt_len = test_build_fast_bulk_read_packet(packet, ids, addresses, lens, 3);
    process_packet_all_slaves(packet, pkt_len);

    assert_fast_combined_chain(ids, lens, 3);

    for (int i = 0; i < NUM_SLAVES; i++) {
        uint16_t data_len;
        const uint8_t *data;
        if (i == 0) {
            data = test_get_fast_status_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        } else {
            data = test_get_deferred_fast_data(tx_captures[i], tx_capture_lens[i], &data_len, NULL, NULL);
        }
        TEST_ASSERT_EQUAL_UINT16(lengths[i], data_len);

        for (int j = 0; j < lengths[i]; j++) {
            TEST_ASSERT_EQUAL_HEX8(base_values[i] + j, data[j]);
        }
    }
}

void test_reg_write_action_5_bytes_all_devices(void)
{
    /* Reg write 5 bytes to each device, then trigger action */
    uint8_t packet[48];
    uint8_t base_values[] = {0x10, 0x30, 0x50};  /* Distinct bases per device */

    for (int i = 0; i < NUM_SLAVES; i++) {
        uint8_t params[8];
        params[0] = 0xC0;  /* Address L */
        params[1] = 0x00;  /* Address H */
        for (int j = 0; j < 5; j++) {
            params[2 + j] = base_values[i] + j;
        }

        uint16_t len = test_build_instruction_packet(packet, i + 1,
                                                      DXL_INST_REG_WRITE, params, 7);
        current_slave_tx = i;
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slaves[i]);

        TEST_ASSERT_TRUE(slaves[i].reg_pending);
    }

    /* Action broadcast */
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_ACTION, NULL, 0);
    process_packet_all_slaves(packet, len);

    for (int i = 0; i < NUM_SLAVES; i++) {
        TEST_ASSERT_FALSE(slaves[i].reg_pending);

        /* Verify 5 bytes written */
        for (int j = 0; j < 5; j++) {
            TEST_ASSERT_EQUAL_HEX8(base_values[i] + j,
                                   dxl_ct_read8(&control_tables[i], 0xC0 + j));
        }
    }
}

void test_sequential_length_reads_single_device(void)
{
    /* Test reading different lengths: 1, 2, 3, 4, 5, 6, 7, 8 bytes */
    int lengths[] = {1, 2, 3, 4, 5, 6, 7, 8};

    /* Set up test data */
    for (int j = 0; j < 8; j++) {
        dxl_ct_write8(&control_tables[0], 0xD0 + j, 0xA0 + j);
    }

    uint8_t packet[24];

    for (int i = 0; i < 8; i++) {
        for (int k = 0; k < NUM_SLAVES; k++) tx_capture_lens[k] = 0;

        uint16_t len = test_build_read_packet(packet, 1, 0xD0, lengths[i]);
        current_slave_tx = 0;
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slaves[0]);

        uint16_t param_len;
        const uint8_t *params = test_get_status_params(tx_captures[0], &param_len);
        TEST_ASSERT_EQUAL_UINT16(lengths[i], param_len);

        for (int j = 0; j < lengths[i]; j++) {
            TEST_ASSERT_EQUAL_HEX8(0xA0 + j, params[j]);
        }
    }
}

void test_sequential_length_writes_single_device(void)
{
    /* Test writing different lengths: 1, 2, 3, 4, 5, 6, 7, 8 bytes */
    int lengths[] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint8_t packet[32];

    for (int i = 0; i < 8; i++) {
        /* Prepare data */
        uint8_t data[8];
        for (int j = 0; j < lengths[i]; j++) {
            data[j] = 0x10 * (i + 1) + j;  /* Distinct values within uint8_t range */
        }

        /* Use addresses within control table range: 0x40, 0x48, 0x50, etc. */
        uint16_t addr = 0x40 + i * 8;
        uint16_t len = test_build_write_packet(packet, 1, addr, data, lengths[i]);
        current_slave_tx = 0;
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slaves[0]);

        /* Verify */
        for (int j = 0; j < lengths[i]; j++) {
            TEST_ASSERT_EQUAL_HEX8(data[j],
                                   dxl_ct_read8(&control_tables[0], addr + j));
        }
    }
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();

    /* Basic chain communication */
    RUN_TEST(test_ping_all_devices);
    RUN_TEST(test_read_specific_device);
    RUN_TEST(test_write_specific_device);
    RUN_TEST(test_sync_write_all_devices);
    RUN_TEST(test_sync_write_subset_of_devices);
    RUN_TEST(test_sync_read_all_devices);
    RUN_TEST(test_broadcast_write_all_devices);
    RUN_TEST(test_action_multiple_devices);
    RUN_TEST(test_consecutive_packets);
    RUN_TEST(test_interleaved_commands);

    /* Bulk read/write chain tests */
    RUN_TEST(test_bulk_read_all_devices);
    RUN_TEST(test_bulk_write_all_devices);
    RUN_TEST(test_bulk_read_different_lengths_chain);
    RUN_TEST(test_bulk_write_different_lengths_chain);

    /* Fast sync/bulk read chain tests */
    RUN_TEST(test_fast_sync_read_all_devices);
    RUN_TEST(test_fast_bulk_read_all_devices);
    RUN_TEST(test_fast_sync_read_reverse_order_crc_chain);
    RUN_TEST(test_fast_bulk_read_mixed_order_crc_chain);

    /* Mixed operations */
    RUN_TEST(test_sync_write_then_sync_read);
    RUN_TEST(test_mixed_read_write_operations);

    /* Stress and recovery tests */
    RUN_TEST(test_rapid_ping_sequence);
    RUN_TEST(test_alternating_sync_operations);
    RUN_TEST(test_factory_reset_all_devices);
    RUN_TEST(test_reboot_all_devices);
    RUN_TEST(test_chain_with_position_tracking);

    /* Various data length tests */
    RUN_TEST(test_sync_read_3_bytes_all_devices);
    RUN_TEST(test_sync_write_5_bytes_all_devices);
    RUN_TEST(test_bulk_read_3_5_7_bytes_chain);
    RUN_TEST(test_bulk_write_6_8_10_bytes_chain);
    RUN_TEST(test_fast_sync_read_7_bytes_all_devices);
    RUN_TEST(test_fast_bulk_read_4_6_8_bytes_chain);
    RUN_TEST(test_reg_write_action_5_bytes_all_devices);
    RUN_TEST(test_sequential_length_reads_single_device);
    RUN_TEST(test_sequential_length_writes_single_device);

    return UNITY_END();
}
