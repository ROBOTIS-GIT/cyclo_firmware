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

static void test_nonstrict_incremental_backend_remains_software(void)
{
    dxl_crc16_init();
    TEST_ASSERT_EQUAL(DXL_CRC_ACCEL_MODE_HW, dxl_crc16_accel_mode());

    dxl_fake_crc_set_initial_count = 0u;
    dxl_fake_crc_reset_count = 0u;
    dxl_fake_crc_feed_count = 0u;
    dxl_fake_crc_read_count = 0u;

    TEST_ASSERT_EQUAL_HEX16(0x0202u, dxl_crc16_update(0u, 0xffu));
    TEST_ASSERT_EQUAL_UINT32(0u, dxl_fake_crc_set_initial_count);
    TEST_ASSERT_EQUAL_UINT32(0u, dxl_fake_crc_reset_count);
    TEST_ASSERT_EQUAL_UINT32(0u, dxl_fake_crc_feed_count);
    TEST_ASSERT_EQUAL_UINT32(0u, dxl_fake_crc_read_count);
}

static void test_nonstrict_buffered_backend_still_uses_hardware(void)
{
    static const uint8_t data[] = {0xffu};

    dxl_crc16_init();
    dxl_fake_crc_set_initial_count = 0u;
    dxl_fake_crc_reset_count = 0u;
    dxl_fake_crc_feed_count = 0u;
    dxl_fake_crc_read_count = 0u;

    TEST_ASSERT_EQUAL_HEX16(
        0x0202u, dxl_crc16_calc(0u, data, (uint16_t)sizeof(data)));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_set_initial_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_reset_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_feed_count);
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_fake_crc_read_count);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_nonstrict_incremental_backend_remains_software);
    RUN_TEST(test_nonstrict_buffered_backend_still_uses_hardware);
    return UNITY_END();
}
