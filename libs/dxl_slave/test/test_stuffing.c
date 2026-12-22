/**
 * @file test_stuffing.c
 * @brief Unit tests for byte stuffing/unstuffing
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

void test_stuffing_not_needed(void)
{
    /* Packet without any FF FF FD sequence in data */
    uint8_t packet[] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x05, 0x00,                  /* Length */
        0x03,                        /* Instruction */
        0x10, 0x00,                  /* Parameters (no problematic sequence) */
        0x00, 0x00                   /* CRC placeholder */
    };
    
    TEST_ASSERT_FALSE(dxl_needs_stuffing(&packet[DXL_PKT_INSTRUCTION], 2));
}

void test_stuffing_detected(void)
{
    /* Data containing FF FF FD sequence */
    uint8_t data[] = {0x01, 0xFF, 0xFF, 0xFD, 0x02};
    
    TEST_ASSERT_TRUE(dxl_needs_stuffing(data, sizeof(data)));
}

void test_stuffing_at_start(void)
{
    /* FF FF FD at the start of data */
    uint8_t data[] = {0xFF, 0xFF, 0xFD, 0x01, 0x02};
    
    TEST_ASSERT_TRUE(dxl_needs_stuffing(data, sizeof(data)));
}

void test_stuffing_at_end(void)
{
    /* FF FF FD at the end of data */
    uint8_t data[] = {0x01, 0x02, 0xFF, 0xFF, 0xFD};
    
    TEST_ASSERT_TRUE(dxl_needs_stuffing(data, sizeof(data)));
}

void test_stuffing_partial_sequence(void)
{
    /* FF FF without FD - should not need stuffing */
    uint8_t data[] = {0x01, 0xFF, 0xFF, 0x02};
    
    TEST_ASSERT_FALSE(dxl_needs_stuffing(data, sizeof(data)));
}

void test_stuffing_ff_fd_no_stuffing(void)
{
    /* FF FD without preceding FF - should not need stuffing */
    uint8_t data[] = {0x01, 0xFF, 0xFD, 0x02};
    
    TEST_ASSERT_FALSE(dxl_needs_stuffing(data, sizeof(data)));
}

void test_add_stuffing_simple(void)
{
    /* 
     * Packet with FF FF FD in parameters
     * This would expand FF FF FD to FF FF FD FD
     */
    uint8_t packet[32] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header (never stuffed) */
        0x01,                        /* ID */
        0x08, 0x00,                  /* Length (before stuffing) */
        0x03,                        /* Instruction */
        0x10, 0x00,                  /* Address */
        0xFF, 0xFF, 0xFD,            /* Data containing pattern */
        0x00, 0x00                   /* CRC placeholder */
    };
    
    /* Original length: 15 bytes */
    uint16_t original_len = 15;
    
    /* After stuffing, should be 16 bytes (one FD added) */
    uint16_t new_len = dxl_add_stuffing(packet, original_len);
    
    /* Check the stuffed sequence exists: FF FF FD FD */
    bool found_stuffed = false;
    for (int i = DXL_PKT_INSTRUCTION; i < new_len - 4; i++) {
        if (packet[i] == 0xFF && packet[i+1] == 0xFF && 
            packet[i+2] == 0xFD && packet[i+3] == 0xFD) {
            found_stuffed = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(found_stuffed);
    
    /* The length should have increased */
    TEST_ASSERT_GREATER_THAN(original_len, new_len);
}

void test_remove_stuffing_simple(void)
{
    /*
     * Packet with stuffed data: FF FF FD FD should become FF FF FD
     */
    uint8_t packet[32] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x09, 0x00,                  /* Length (stuffed) */
        0x03,                        /* Instruction */
        0x10, 0x00,                  /* Address */
        0xFF, 0xFF, 0xFD, 0xFD,      /* Stuffed data */
        0x00, 0x00                   /* CRC */
    };
    
    uint16_t original_len = 16;
    uint16_t new_len = dxl_remove_stuffing(packet, original_len);
    
    /* Should be one byte shorter */
    TEST_ASSERT_LESS_THAN(original_len, new_len);
    
    /* Verify the unstuffed sequence: FF FF FD (without extra FD) */
    /* The data portion should now contain FF FF FD followed by something else */
}

void test_stuffing_roundtrip(void)
{
    /*
     * Create a packet, add stuffing, then remove it.
     * The result should match the original (except for length field).
     */
    uint8_t original[32] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x08, 0x00,                  /* Length */
        0x03,                        /* Instruction */
        0x10, 0x00,                  /* Address */
        0xFF, 0xFF, 0xFD,            /* Data with pattern */
        0xAA, 0xBB                   /* CRC placeholder */
    };
    
    uint8_t working[48];
    memcpy(working, original, 15);
    
    /* Add stuffing */
    uint16_t stuffed_len = dxl_add_stuffing(working, 15);
    
    /* Remove stuffing */
    uint16_t unstuffed_len = dxl_remove_stuffing(working, stuffed_len);
    
    /* Verify length was restored */
    TEST_ASSERT_EQUAL_UINT16(15, unstuffed_len);
    
    /* Verify the instruction and critical data are intact */
    TEST_ASSERT_EQUAL_HEX8(0x03, working[DXL_PKT_INSTRUCTION]);
    TEST_ASSERT_EQUAL_HEX8(0x10, working[DXL_PKT_PARAMETER0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, working[DXL_PKT_PARAMETER0 + 1]);
}

void test_no_stuffing_needed(void)
{
    /* Packet without problematic sequence */
    uint8_t packet[20] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x05, 0x00,                  /* Length */
        0x03,                        /* Instruction */
        0x10, 0x00,                  /* Address */
        0xAA, 0xBB                   /* CRC */
    };
    
    uint16_t len = dxl_add_stuffing(packet, 12);
    
    /* Length should not change */
    TEST_ASSERT_EQUAL_UINT16(12, len);
}

void test_multiple_stuffing_sequences(void)
{
    /* Packet with multiple FF FF FD sequences */
    uint8_t packet[48] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x0B, 0x00,                  /* Length */
        0x03,                        /* Instruction */
        0xFF, 0xFF, 0xFD,            /* First pattern */
        0x01, 0x02,                  /* Some data */
        0xFF, 0xFF, 0xFD,            /* Second pattern */
        0x00, 0x00                   /* CRC */
    };
    
    uint16_t original_len = 18;
    uint16_t new_len = dxl_add_stuffing(packet, original_len);
    
    /* Should add 2 bytes (one for each pattern) */
    TEST_ASSERT_EQUAL_UINT16(original_len + 2, new_len);
}

void test_stuffing_edge_case_short_packet(void)
{
    /* Very short packet - minimum valid instruction packet */
    uint8_t packet[12] = {
        0xFF, 0xFF, 0xFD, 0x00,     /* Header */
        0x01,                        /* ID */
        0x03, 0x00,                  /* Length */
        0x01,                        /* Instruction (Ping) */
        0x00, 0x00                   /* CRC */
    };
    
    uint16_t len = dxl_add_stuffing(packet, 10);
    
    /* Should not change (no data to stuff) */
    TEST_ASSERT_EQUAL_UINT16(10, len);
}

/* Independent scalar encoder. Include short payloads, all marker prefixes,
 * adjacent markers, near misses and CRC bytes that look like a marker. */
static void test_stuffing_matches_scalar_encoder(void)
{
    static const uint8_t symbols[] = {0x00u, 0xffu, 0xfdu, 0xfcu};
    for (unsigned n = 0; n <= 8; ++n) {
        for (unsigned bits = 0; bits < (1u << (2u * n)); ++bits) {
            uint8_t raw[18] = {0xff, 0xff, 0xfd, 0, 1, n + 3u, 0, DXL_INST_WRITE};
            uint8_t reference[20], storage[23];
            uint8_t *packet = storage + (bits & 3u);
            unsigned out = DXL_PKT_PARAMETER0;
            memcpy(reference, raw, out);
            for (unsigned i = 0; i < n; ++i) {
                unsigned j = DXL_PKT_PARAMETER0 + i;
                raw[j] = symbols[(bits >> (2u * i)) & 3u];
                reference[out++] = raw[j];
                if (raw[j - 2] == 0xffu && raw[j - 1] == 0xffu && raw[j] == 0xfdu) {
                    reference[out++] = 0xfdu;
                }
            }
            const uint16_t len = n + DXL_MIN_INST_PACKET_SIZE;
            reference[out++] = raw[len - 2] = 0xfdu;
            reference[out++] = raw[len - 1] = 0xfdu;
            reference[DXL_PKT_LENGTH_L] = out - DXL_PKT_INSTRUCTION;
            memcpy(packet, raw, len);
            TEST_ASSERT_EQUAL(out != len, dxl_needs_stuffing(raw + DXL_PKT_PARAMETER0, n));
            TEST_ASSERT_EQUAL_UINT16(out, dxl_add_stuffing(packet, len));
            TEST_ASSERT_EQUAL_MEMORY(reference, packet, out);
            TEST_ASSERT_EQUAL_UINT16(len, dxl_remove_stuffing(packet, out));
            TEST_ASSERT_EQUAL_MEMORY(raw, packet, len);
        }
    }
}

static void test_truncated_length_does_not_expand_buffer(void)
{
    uint8_t packet[] = {0xff, 0xff, 0xfd, 0, 1, 0xff, 0xff, 3, 0xff, 0xff, 0xfd, 0, 0};
    uint8_t before[sizeof(packet)];
    memcpy(before, packet, sizeof(packet));
    TEST_ASSERT_EQUAL_UINT16(sizeof(packet), dxl_add_stuffing(packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_UINT16(sizeof(packet), dxl_remove_stuffing(packet, sizeof(packet)));
    TEST_ASSERT_EQUAL_MEMORY(before, packet, sizeof(packet));
}

/* Put a marker at every offset around several four- and sixteen-byte
 * boundaries. A stray FD earlier in the input must never hide a match. */
static void test_marker_windows_and_unaligned_tails(void)
{
    uint8_t storage[128];
    for (unsigned offset = 0; offset < 4u; ++offset) {
        uint8_t *p = storage + offset;
        for (uint16_t at = 0; at < 96u; ++at) {
            memset(p, 0xfe, 100u);
            if (at > 3u && (at & 1u)) p[2] = 0xfdu;
            p[at] = p[at + 1u] = 0xffu;
            p[at + 2u] = 0xfdu;
            TEST_ASSERT_FALSE(dxl_needs_stuffing(p, at + 2u));
            TEST_ASSERT_TRUE(dxl_needs_stuffing(p, at + 3u));
            TEST_ASSERT_TRUE(dxl_needs_stuffing(p, 100u));
            p[at + 1u] = 0xfdu;
            TEST_ASSERT_FALSE(dxl_needs_stuffing(p, 100u));
        }
    }
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_marker_windows_and_unaligned_tails);
    
    RUN_TEST(test_stuffing_not_needed);
    RUN_TEST(test_stuffing_detected);
    RUN_TEST(test_stuffing_at_start);
    RUN_TEST(test_stuffing_at_end);
    RUN_TEST(test_stuffing_partial_sequence);
    RUN_TEST(test_stuffing_ff_fd_no_stuffing);
    RUN_TEST(test_add_stuffing_simple);
    RUN_TEST(test_remove_stuffing_simple);
    RUN_TEST(test_stuffing_roundtrip);
    RUN_TEST(test_no_stuffing_needed);
    RUN_TEST(test_multiple_stuffing_sequences);
    RUN_TEST(test_stuffing_edge_case_short_packet);
    RUN_TEST(test_stuffing_matches_scalar_encoder);
    RUN_TEST(test_truncated_length_does_not_expand_buffer);
    
    return UNITY_END();
}
