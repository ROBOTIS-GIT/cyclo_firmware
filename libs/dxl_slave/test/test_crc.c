/**
 * @file test_crc.c
 * @brief Unit tests for CRC-16 calculation
 */

#include "unity.h"
#include "dxl_protocol.h"
#include <string.h>

/*============================================================================*/
/* Test Setup/Teardown                                                        */
/*============================================================================*/

void setUp(void) { }
void tearDown(void) { }

/*============================================================================*/
/* Test Cases                                                                 */
/*============================================================================*/

void test_crc_empty_data(void)
{
    /* CRC of empty data should be 0 */
    uint16_t crc = dxl_crc16_calc(0, NULL, 0);
    TEST_ASSERT_EQUAL_HEX16(0x0000, crc);
}

void test_crc_single_byte(void)
{
    /* Test single byte CRC */
    uint8_t data = 0xFF;
    uint16_t crc = dxl_crc16_calc(0, &data, 1);
    /* Expected value from lookup table: crc_table[0xFF] = 0x0202 */
    TEST_ASSERT_EQUAL_HEX16(0x0202, crc);
}

void test_crc_known_packet(void)
{
    /*
     * Test with a known Dynamixel packet:
     * Ping packet to ID 1:
     * FF FF FD 00 01 03 00 01 [CRC_L CRC_H]
     * 
     * CRC should be calculated over: FF FF FD 00 01 03 00 01
     * Note: CRC value is 0x4E19 which when stored in packet is:
     *       CRC_L = 0x19, CRC_H = 0x4E
     */
    uint8_t packet[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01};
    uint16_t crc = dxl_crc16_calc(0, packet, sizeof(packet));
    
    /* Expected CRC for this packet: 0x4E19 */
    TEST_ASSERT_EQUAL_HEX16(0x4E19, crc);
}

void test_crc_incremental(void)
{
    /* Test that incremental CRC calculation matches bulk calculation */
    uint8_t data[] = {0x01, 0x02, 0x03, 0x04, 0x05};
    
    /* Bulk calculation */
    uint16_t crc_bulk = dxl_crc16_calc(0, data, sizeof(data));
    
    /* Incremental calculation */
    uint16_t crc_incr = 0;
    for (size_t i = 0; i < sizeof(data); i++) {
        crc_incr = dxl_crc16_update(crc_incr, data[i]);
    }
    
    TEST_ASSERT_EQUAL_HEX16(crc_bulk, crc_incr);
}

void test_crc_read_packet(void)
{
    /*
     * Read instruction packet to ID 1, address 0x0074, length 4:
     * Header: FF FF FD 00
     * ID: 01
     * Length: 07 00
     * Instruction: 02 (Read)
     * Params: 74 00 04 00
     * CRC: XX XX
     */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header + Reserved */
        0x01,                        /* ID */
        0x07, 0x00,                  /* Length */
        0x02,                        /* Instruction (Read) */
        0x74, 0x00, 0x04, 0x00       /* Parameters */
    };
    
    uint16_t crc = dxl_crc16_calc(0, packet, sizeof(packet));
    
    TEST_ASSERT_NOT_EQUAL(0, crc);
    
    uint16_t crc2 = dxl_crc16_calc(0, packet, sizeof(packet));
    TEST_ASSERT_EQUAL_HEX16(crc, crc2);
}

void test_crc_write_packet(void)
{
    /*
     * Write instruction packet to ID 1, address 116 (Goal Position), data 512:
     * Header: FF FF FD 00
     * ID: 01
     * Length: 09 00 (Inst + Addr + Data + CRC = 1 + 2 + 4 + 2 = 9)
     * Instruction: 03 (Write)
     * Params: 74 00 00 02 00 00 (address=116, data=512 little endian)
     */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header + Reserved */
        0x01,                        /* ID */
        0x09, 0x00,                  /* Length */
        0x03,                        /* Instruction (Write) */
        0x74, 0x00,                  /* Address (116) */
        0x00, 0x02, 0x00, 0x00       /* Data (512 as 32-bit LE) */
    };
    
    uint16_t crc = dxl_crc16_calc(0, packet, sizeof(packet));
    TEST_ASSERT_NOT_EQUAL(0, crc);
}

void test_crc_broadcast_packet(void)
{
    /* Ping to broadcast ID (0xFE) */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header + Reserved */
        0xFE,                        /* Broadcast ID */
        0x03, 0x00,                  /* Length */
        0x01                         /* Instruction (Ping) */
    };
    
    uint16_t crc = dxl_crc16_calc(0, packet, sizeof(packet));
    TEST_ASSERT_NOT_EQUAL(0, crc);
}

void test_crc_status_packet(void)
{
    /*
     * Status packet from ID 1 with error=0 and 3 bytes parameter (ping response):
     * Header: FF FF FD 00
     * ID: 01
     * Length: 07 00 (Inst + Error + Params + CRC = 1 + 1 + 3 + 2 = 7)
     * Instruction: 55 (Status)
     * Error: 00
     * Params: 0C 01 00 (model number=0x010C, firmware=0)
     */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header + Reserved */
        0x01,                        /* ID */
        0x07, 0x00,                  /* Length */
        0x55,                        /* Instruction (Status) */
        0x00,                        /* Error */
        0x0C, 0x01, 0x00             /* Parameters (model, firmware) */
    };
    
    uint16_t crc = dxl_crc16_calc(0, packet, sizeof(packet));
    TEST_ASSERT_NOT_EQUAL(0, crc);
}

void test_crc_large_packet(void)
{
    /* Test with larger data to ensure algorithm handles it */
    uint8_t data[256];
    for (int i = 0; i < 256; i++) {
        data[i] = (uint8_t)i;
    }
    
    uint16_t crc = dxl_crc16_calc(0, data, 256);
    TEST_ASSERT_NOT_EQUAL(0, crc);
    
    /* Verify consistency */
    uint16_t crc2 = dxl_crc16_calc(0, data, 256);
    TEST_ASSERT_EQUAL_HEX16(crc, crc2);
}

void test_crc_partial_then_complete(void)
{
    /* Test calculating CRC in parts */
    uint8_t data1[] = {0xFF, 0xFF, 0xFD, 0x00};
    uint8_t data2[] = {0x01, 0x03, 0x00, 0x01};
    
    /* Calculate in parts */
    uint16_t crc_partial = dxl_crc16_calc(0, data1, sizeof(data1));
    crc_partial = dxl_crc16_calc(crc_partial, data2, sizeof(data2));
    
    /* Calculate all at once */
    uint8_t data_full[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01};
    uint16_t crc_full = dxl_crc16_calc(0, data_full, sizeof(data_full));
    
    TEST_ASSERT_EQUAL_HEX16(crc_full, crc_partial);
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();
    
    RUN_TEST(test_crc_empty_data);
    RUN_TEST(test_crc_single_byte);
    RUN_TEST(test_crc_known_packet);
    RUN_TEST(test_crc_incremental);
    RUN_TEST(test_crc_read_packet);
    RUN_TEST(test_crc_write_packet);
    RUN_TEST(test_crc_broadcast_packet);
    RUN_TEST(test_crc_status_packet);
    RUN_TEST(test_crc_large_packet);
    RUN_TEST(test_crc_partial_then_complete);
    
    return UNITY_END();
}
