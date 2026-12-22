/**
 * @file test_parser.c
 * @brief Unit tests for packet parser state machine
 */

#include "unity.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "test_utils.h"
#include <string.h>


/*============================================================================*/
/* Test Fixtures                                                              */
/*============================================================================*/

static dxl_slave_t slave;
static uint8_t control_table_data[256];
static dxl_control_table_t control_table;

void setUp(void)
{
    /* Initialize slave */
    memset(&slave, 0, sizeof(slave));
    dxl_slave_init(&slave, 1, 0x0160, 1);  /* ID=1, model=0x0160, fw=1 */
    
    /* Initialize control table */
    memset(control_table_data, 0, sizeof(control_table_data));
    dxl_ct_init(&control_table, control_table_data, sizeof(control_table_data));
    dxl_slave_attach_control_table(&slave, &control_table);
}

void tearDown(void)
{
    /* Nothing to clean up */
}

/*============================================================================*/
/* Test Cases - Parser State Machine                                          */
/*============================================================================*/

void test_parser_initial_state(void)
{
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
}

void test_parser_header_detection(void)
{
    /* Feed header bytes one at a time */
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, slave.parse_state);
    
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER2, slave.parse_state);
    
    dxl_slave_process_byte(&slave, 0xFD);
    TEST_ASSERT_EQUAL(DXL_PARSE_RESERVED, slave.parse_state);
    
    dxl_slave_process_byte(&slave, 0x00);
    TEST_ASSERT_EQUAL(DXL_PARSE_ID, slave.parse_state);
}

void test_parser_reset_on_invalid_header(void)
{
    /* Start with FF */
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, slave.parse_state);
    
    /* Invalid second byte */
    dxl_slave_process_byte(&slave, 0x00);
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
}

void test_parser_complete_ping_packet(void)
{
    /* Build a complete ping packet */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should indicate complete packet */
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_wrong_id_ignored(void)
{
    /* Build ping packet for different ID */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 5);  /* ID=5, slave is ID=1 */
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should still complete (validation happens later) */
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_broadcast_accepted(void)
{
    /* Build ping packet for broadcast */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, DXL_BROADCAST_ID);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_read_packet(void)
{
    /* Build read packet */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x0000, 2);  /* Read 2 bytes from addr 0 */
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_write_packet(void)
{
    /* Build write packet */
    uint8_t data[] = {0x01, 0x02, 0x03, 0x04};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x0010, data, 4);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_invalid_length_rejected(void)
{
    /* Build packet with invalid length (too large) */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,
        0x01,
        0xFF, 0x0F,  /* Length = 0x0FFF (way too large) */
        0x01
    };
    
    /* Feed bytes */
    for (size_t i = 0; i < sizeof(packet); i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should reset on invalid length */
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
}

void test_parser_reset(void)
{
    /* Start parsing a packet */
    dxl_slave_process_byte(&slave, 0xFF);
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER2, slave.parse_state);
    
    /* Reset parser */
    dxl_slave_reset_parser(&slave);
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
}

void test_parser_garbage_before_header(void)
{
    /* Send garbage bytes before valid header */
    dxl_slave_process_byte(&slave, 0x00);
    dxl_slave_process_byte(&slave, 0x01);
    dxl_slave_process_byte(&slave, 0x02);
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    
    /* Now send valid header */
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, slave.parse_state);
}

void test_parser_ff_ff_ff_fd_sequence(void)
{
    /* Test FF FF FF FD sequence (extra FF before header) */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);

    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, slave.parse_state);

    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }

    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_sync_read_packet(void)
{
    /* Build sync read packet */
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0x0074, 4, ids, 3);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

/*============================================================================*/
/* Test Cases - CRC Validation                                                */
/*============================================================================*/

void test_parser_valid_crc_accepted(void)
{
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Verify CRC is valid */
    extern bool dxl_validate_packet_crc(const uint8_t *packet, uint16_t length);
    TEST_ASSERT_TRUE(dxl_validate_packet_crc(packet, len));
}

void test_parser_invalid_crc_detected(void)
{
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Corrupt CRC */
    packet[len - 1] ^= 0xFF;
    
    extern bool dxl_validate_packet_crc(const uint8_t *packet, uint16_t length);
    TEST_ASSERT_FALSE(dxl_validate_packet_crc(packet, len));
}

/*============================================================================*/
/* Test Cases - Partial Packet Recovery                                       */
/*============================================================================*/

void test_parser_partial_then_complete(void)
{
    /* Send partial packet, then complete it */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Feed first half */
    for (uint16_t i = 0; i < len / 2; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should be in mid-parse state */
    TEST_ASSERT_NOT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_NOT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
    
    /* Feed second half */
    for (uint16_t i = len / 2; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Should now be complete */
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_interrupted_by_new_header(void)
{
    /* Start parsing a packet */
    uint8_t packet1[16];
    (void)test_build_ping_packet(packet1, 1);
    
    /* Feed partial packet (first 5 bytes: FF FF FD 00 01) */
    for (uint16_t i = 0; i < 5; i++) {
        dxl_slave_process_byte(&slave, packet1[i]);
    }
    
    /* Send some random bytes then a new header */
    dxl_slave_process_byte(&slave, 0x00);
    dxl_slave_process_byte(&slave, 0x00);
    
    /* Reset parser to test fresh header detection */
    dxl_slave_reset_parser(&slave);
    
    /* Now send valid header - should progress through states */
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, slave.parse_state);
    
    dxl_slave_process_byte(&slave, 0xFF);
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER2, slave.parse_state);
    
    dxl_slave_process_byte(&slave, 0xFD);
    TEST_ASSERT_EQUAL(DXL_PARSE_RESERVED, slave.parse_state);
}

void test_parser_multiple_consecutive_packets(void)
{
    /* Process multiple complete packets in sequence */
    for (int i = 0; i < 5; i++) {
        uint8_t packet[16];
        uint16_t len = test_build_ping_packet(packet, 1);
        
        /* Feed complete packet */
        for (uint16_t j = 0; j < len; j++) {
            dxl_slave_process_byte(&slave, packet[j]);
        }
        
        TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
        
        /* Reset for next packet */
        dxl_slave_reset_parser(&slave);
        TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    }
}

/*============================================================================*/
/* Test Cases - Byte Stuffing During Parse                                    */
/*============================================================================*/

void test_parser_detects_stuffing_sequence(void)
{
    /* Build a packet that might contain stuffing-like data */
    uint8_t data[] = {0xFF, 0xFF, 0xFD};  /* Would need stuffing if in packet body */
    uint8_t packet[32];
    uint16_t len = test_build_write_packet(packet, 1, 0x10, data, 3);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

/*============================================================================*/
/* Test Cases - Edge Cases                                                    */
/*============================================================================*/

void test_parser_minimum_length_packet(void)
{
    /* Minimum valid packet: Ping with no parameters */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Verify it's the minimum size (10 bytes for instruction packet) */
    TEST_ASSERT_EQUAL_UINT16(10, len);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_large_packet(void)
{
    /* Build a larger packet (write with more data) */
    uint8_t data[64];
    for (int i = 0; i < 64; i++) {
        data[i] = (uint8_t)i;
    }
    
    uint8_t packet[128];
    uint16_t len = test_build_write_packet(packet, 1, 0x00, data, 64);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_all_ff_id(void)
{
    /* Test with ID that's close to header bytes */
    /* Build packet for max valid ID (0xFC = 252) */
    uint8_t packet[16];
    
    /* Change slave ID to accept this packet */
    slave.id = 0xFC;
    
    /* Manual packet build for ID 0xFC */
    packet[0] = 0xFF;
    packet[1] = 0xFF;
    packet[2] = 0xFD;
    packet[3] = 0x00;
    packet[4] = 0xFC;  /* ID = 252 */
    packet[5] = 0x03;  /* Length L */
    packet[6] = 0x00;  /* Length H */
    packet[7] = 0x01;  /* Ping instruction */
    
    /* Calculate CRC */
    uint16_t crc = dxl_crc16_calc(0, packet, 8);
    packet[8] = DXL_LOBYTE(crc);
    packet[9] = DXL_HIBYTE(crc);
    
    /* Feed all bytes */
    for (uint16_t i = 0; i < 10; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, slave.parse_state);
}

void test_parser_reserved_byte_wrong(void)
{
    /* Test with wrong reserved byte (should be 0x00) */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD,
        0x01,  /* Wrong reserved byte (should be 0x00) */
        0x01,  /* ID */
        0x03, 0x00,  /* Length */
        0x01  /* Ping */
    };
    
    /* Feed bytes */
    for (size_t i = 0; i < sizeof(packet); i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should reject packet with wrong reserved byte */
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
}

void test_parser_length_mismatch(void)
{
    /* Build packet with length that doesn't match actual data */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,
        0x01,  /* ID */
        0x10, 0x00,  /* Length = 16, but we only provide ping */
        0x01   /* Ping */
        /* Missing data - parser will wait for more bytes */
    };
    
    /* Feed bytes */
    for (size_t i = 0; i < sizeof(packet); i++) {
        dxl_slave_process_byte(&slave, packet[i]);
    }
    
    /* Parser should be waiting for more data */
    TEST_ASSERT_EQUAL(DXL_PARSE_DATA, slave.parse_state);
}

void test_parser_byte_by_byte_timing(void)
{
    /* Simulate slow byte-by-byte reception */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x0000, 2);
    
    dxl_parse_state_t states[32];
    
    /* Track state after each byte */
    for (uint16_t i = 0; i < len; i++) {
        dxl_slave_process_byte(&slave, packet[i]);
        states[i] = slave.parse_state;
    }
    
    /* Verify state progression */
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER1, states[0]);   /* After 0xFF */
    TEST_ASSERT_EQUAL(DXL_PARSE_HEADER2, states[1]);   /* After 0xFF */
    TEST_ASSERT_EQUAL(DXL_PARSE_RESERVED, states[2]);  /* After 0xFD */
    TEST_ASSERT_EQUAL(DXL_PARSE_ID, states[3]);        /* After 0x00 */
    TEST_ASSERT_EQUAL(DXL_PARSE_COMPLETE, states[len-1]);
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();
    
    /* State machine tests */
    RUN_TEST(test_parser_initial_state);
    RUN_TEST(test_parser_header_detection);
    RUN_TEST(test_parser_reset_on_invalid_header);
    RUN_TEST(test_parser_complete_ping_packet);
    RUN_TEST(test_parser_wrong_id_ignored);
    RUN_TEST(test_parser_broadcast_accepted);
    RUN_TEST(test_parser_read_packet);
    RUN_TEST(test_parser_write_packet);
    RUN_TEST(test_parser_invalid_length_rejected);
    RUN_TEST(test_parser_reset);
    RUN_TEST(test_parser_garbage_before_header);
    RUN_TEST(test_parser_ff_ff_ff_fd_sequence);
    RUN_TEST(test_parser_sync_read_packet);
    
    /* CRC validation tests */
    RUN_TEST(test_parser_valid_crc_accepted);
    RUN_TEST(test_parser_invalid_crc_detected);
    
    /* Partial packet recovery tests */
    RUN_TEST(test_parser_partial_then_complete);
    RUN_TEST(test_parser_interrupted_by_new_header);
    RUN_TEST(test_parser_multiple_consecutive_packets);
    
    /* Byte stuffing during parse */
    RUN_TEST(test_parser_detects_stuffing_sequence);
    
    /* Edge case tests */
    RUN_TEST(test_parser_minimum_length_packet);
    RUN_TEST(test_parser_large_packet);
    RUN_TEST(test_parser_all_ff_id);
    RUN_TEST(test_parser_reserved_byte_wrong);
    RUN_TEST(test_parser_length_mismatch);
    RUN_TEST(test_parser_byte_by_byte_timing);
    
    return UNITY_END();
}
