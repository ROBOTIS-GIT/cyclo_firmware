#include "unity.h"
#include "dxl_slave.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"

#include <string.h>

#if DXL_ENABLE_FAST_SYNC_OPT
#error "This test must be compiled with DXL_ENABLE_FAST_SYNC_OPT=0"
#endif

static dxl_slave_t slave;
static dxl_control_table_t control_table;
static dxl_hal_t *mock_hal;
static uint8_t control_table_data[256];
static uint8_t tx_capture[256];
static uint16_t tx_capture_len;

static uint16_t capture_write(dxl_hal_t *hal,
                              const uint8_t *buffer,
                              uint16_t length)
{
    (void)hal;
    if (length > sizeof(tx_capture)) {
        return 0u;
    }
    memcpy(tx_capture, buffer, length);
    tx_capture_len = length;
    return length;
}

static void clear_tx(void)
{
    memset(tx_capture, 0, sizeof(tx_capture));
    tx_capture_len = 0u;
}

static void inject_and_process(const uint8_t *packet, uint16_t length)
{
    TEST_ASSERT_EQUAL_UINT16(length,
                             dxl_hal_mock_inject(mock_hal, packet, length));
    (void)dxl_slave_process(&slave);
}

void setUp(void)
{
    memset(&slave, 0, sizeof(slave));
    memset(&control_table, 0, sizeof(control_table));
    memset(control_table_data, 0, sizeof(control_table_data));
    clear_tx();

    mock_hal = dxl_hal_mock_create(512u);
    TEST_ASSERT_NOT_NULL(mock_hal);
    mock_hal->write = capture_write;

    TEST_ASSERT_TRUE(dxl_slave_init(&slave, 1u, 0x1234u, 7u));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, mock_hal));
    TEST_ASSERT_TRUE(dxl_ct_init(&control_table,
                                 control_table_data,
                                 sizeof(control_table_data)));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &control_table));
    dxl_ct_write8(&control_table, 0x20u, 0x5au);
}

void tearDown(void)
{
    dxl_hal_linux_destroy(mock_hal);
    mock_hal = NULL;
}

void test_private_fast_sync_opt_is_rejected_without_mutation(void)
{
    const uint8_t params[] = {
        DXL_FAST_SYNC_OPT_CONFIG_READ,
        0x20u, 0x00u,
        0x01u, 0x00u,
        0x01u
    };
    uint8_t packet[32];
    uint16_t length = test_build_instruction_packet(packet,
                                                    1u,
                                                    DXL_INST_FAST_SYNC_OPT,
                                                    params,
                                                    sizeof(params));

    inject_and_process(packet, length);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                tx_capture_len,
                                                1u,
                                                DXL_ERR_INSTRUCTION));
    TEST_ASSERT_EQUAL_HEX8(0x5au, dxl_ct_read8(&control_table, 0x20u));
}

void test_ping_remains_available_when_private_extension_is_disabled(void)
{
    uint8_t packet[16];
    uint16_t length = test_build_ping_packet(packet, 1u);

    inject_and_process(packet, length);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                tx_capture_len,
                                                1u,
                                                DXL_ERR_NONE));
}

void test_fast_sync_read_remains_available_when_private_extension_is_disabled(void)
{
    const uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_length = 0u;
    uint8_t error = 0xffu;
    uint8_t device_id = 0xffu;
    const uint8_t *data;
    uint16_t length = test_build_fast_sync_read_packet(packet,
                                                       0x20u,
                                                       1u,
                                                       ids,
                                                       1u);

    inject_and_process(packet, length);
    data = test_get_fast_status_data(tx_capture,
                                     tx_capture_len,
                                     &data_length,
                                     &error,
                                     &device_id);

    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT16(1u, data_length);
    TEST_ASSERT_EQUAL_HEX8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_HEX8(0x5au, data[0]);
}

void test_fast_bulk_read_remains_available_when_private_extension_is_disabled(void)
{
    const uint8_t ids[] = {1u};
    const uint16_t addresses[] = {0x20u};
    const uint16_t lengths[] = {1u};
    uint8_t packet[32];
    uint16_t data_length = 0u;
    uint8_t error = 0xffu;
    uint8_t device_id = 0xffu;
    const uint8_t *data;
    uint16_t length = test_build_fast_bulk_read_packet(packet,
                                                       ids,
                                                       addresses,
                                                       lengths,
                                                       1u);

    inject_and_process(packet, length);
    data = test_get_fast_status_data(tx_capture,
                                     tx_capture_len,
                                     &data_length,
                                     &error,
                                     &device_id);

    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT16(1u, data_length);
    TEST_ASSERT_EQUAL_HEX8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_HEX8(0x5au, data[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_private_fast_sync_opt_is_rejected_without_mutation);
    RUN_TEST(test_ping_remains_available_when_private_extension_is_disabled);
    RUN_TEST(test_fast_sync_read_remains_available_when_private_extension_is_disabled);
    RUN_TEST(test_fast_bulk_read_remains_available_when_private_extension_is_disabled);
    return UNITY_END();
}
