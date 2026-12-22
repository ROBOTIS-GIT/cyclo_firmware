#include "unity.h"

#include "dxl_protocol.h"
#include "mx_crc.h"

dxl_fake_crc_t dxl_fake_crc;
bool dxl_fake_crc_corrupt_output;
uint32_t dxl_fake_crc_set_initial_count;
uint32_t dxl_fake_crc_reset_count;
uint32_t dxl_fake_crc_feed_count;
uint32_t dxl_fake_crc_read_count;

void setUp(void)
{
    dxl_fake_crc.initial = 0u;
    dxl_fake_crc.value = 0u;
    dxl_fake_crc_corrupt_output = false;
    dxl_fake_crc_set_initial_count = 0u;
    dxl_fake_crc_reset_count = 0u;
    dxl_fake_crc_feed_count = 0u;
    dxl_fake_crc_read_count = 0u;
}

void tearDown(void)
{
}

static void test_strict_backend_passes_self_test(void)
{
    dxl_crc16_init();
    TEST_ASSERT_EQUAL(DXL_CRC_ACCEL_MODE_HW, dxl_crc16_accel_mode());
}

static void test_strict_backend_matches_protocol_vector(void)
{
    static const uint8_t ping_packet[] = {
        0xffu, 0xffu, 0xfdu, 0x00u, 0x01u, 0x03u, 0x00u, 0x01u,
    };

    TEST_ASSERT_EQUAL_HEX16(
        0x4e19u,
        dxl_crc16_calc(0u, ping_packet, (uint16_t)sizeof(ping_packet)));
}

static void test_strict_backend_preserves_accumulated_crc(void)
{
    static const uint8_t first[] = {0xffu, 0xffu, 0xfdu, 0x00u};
    static const uint8_t second[] = {0x01u, 0x03u, 0x00u, 0x01u};
    uint16_t crc = dxl_crc16_calc(0u, first, (uint16_t)sizeof(first));

    crc = dxl_crc16_calc(crc, second, (uint16_t)sizeof(second));
    TEST_ASSERT_EQUAL_HEX16(0x4e19u, crc);
}

static void test_strict_backend_incremental_matches_buffered(void)
{
    static const uint8_t data[] = {
        0x00u, 0x01u, 0x02u, 0x7fu, 0x80u, 0xfdu, 0xffu,
        0x12u, 0x34u, 0x56u, 0x78u, 0x9au, 0xbcu, 0xdeu,
    };
    uint16_t incremental = 0u;

    for (uint16_t i = 0u; i < (uint16_t)sizeof(data); i++) {
        incremental = dxl_crc16_update(incremental, data[i]);
    }

    TEST_ASSERT_EQUAL_HEX16(
        dxl_crc16_calc(0u, data, (uint16_t)sizeof(data)), incremental);
    TEST_ASSERT_EQUAL_HEX16(0x4f53u, incremental);
}

static void test_incremental_byte_uses_four_bounded_peripheral_operations(void)
{
    dxl_crc16_init();
    dxl_fake_crc_set_initial_count = 0u;
    dxl_fake_crc_reset_count = 0u;
    dxl_fake_crc_feed_count = 0u;
    dxl_fake_crc_read_count = 0u;

    TEST_ASSERT_EQUAL_HEX16(0x0202u, dxl_crc16_update(0u, 0xffu));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_set_initial_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_reset_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_feed_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_read_count);
}

static void test_strict_backend_empty_input_preserves_accumulator(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x1234u, dxl_crc16_calc(0x1234u, NULL, 0u));
}

static void test_buffered_crc_all_lengths_and_alignments(void)
{
    static uint8_t input[1280u + 3u];
    uint32_t state = 0x89abcdefu;
    for (size_t i = 0; i < sizeof(input); ++i) {
        state = state * 1664525u + 1013904223u;
        input[i] = (uint8_t)(state >> 24);
    }
    dxl_crc16_init();
    for (unsigned offset = 0; offset < 4u; ++offset) {
        const uint8_t *data = input + offset;
        const uint16_t seed = (uint16_t)(0xbeefu + offset);
        uint16_t expected = seed;
        for (uint16_t size = 0; size <= 1280u; ++size) {
            if (size != 0u) {
                expected = dxl_fake_crc_update(expected, data[size - 1u]);
            }
            dxl_fake_crc_feed_count = 0u;
            dxl_fake_crc_set_initial_count = 0u;
            dxl_fake_crc_reset_count = 0u;
            dxl_fake_crc_read_count = 0u;
            TEST_ASSERT_EQUAL_HEX16(expected, dxl_crc16_calc(seed, data, size));
            TEST_ASSERT_EQUAL_UINT32(size / 4u + (size % 4u) / 2u + size % 2u,
                                     dxl_fake_crc_feed_count);
            TEST_ASSERT_EQUAL_UINT32(size != 0u, dxl_fake_crc_set_initial_count);
            TEST_ASSERT_EQUAL_UINT32(size != 0u, dxl_fake_crc_reset_count);
            TEST_ASSERT_EQUAL_UINT32(size != 0u, dxl_fake_crc_read_count);
        }
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_strict_backend_passes_self_test);
    RUN_TEST(test_strict_backend_matches_protocol_vector);
    RUN_TEST(test_strict_backend_preserves_accumulated_crc);
    RUN_TEST(test_strict_backend_incremental_matches_buffered);
    RUN_TEST(test_incremental_byte_uses_four_bounded_peripheral_operations);
    RUN_TEST(test_buffered_crc_all_lengths_and_alignments);
    RUN_TEST(test_strict_backend_empty_input_preserves_accumulator);
    return UNITY_END();
}
