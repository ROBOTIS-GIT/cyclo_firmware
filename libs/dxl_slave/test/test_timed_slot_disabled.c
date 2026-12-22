#include "unity.h"
#include "dxl_slave.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"

#include <string.h>

#if DXL_ENABLE_TIMED_SLOT
#error "This test must be compiled with DXL_ENABLE_TIMED_SLOT=0"
#endif

static dxl_slave_t slave;
static dxl_control_table_t control_table;
static dxl_hal_t *mock_hal;
static uint8_t control_table_data[256];
static uint8_t tx_capture[256];
static uint16_t tx_capture_len;
static uint32_t fake_time_us;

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

static uint32_t capture_time_us(dxl_hal_t *hal)
{
    (void)hal;
    return fake_time_us;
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
    memset(tx_capture, 0, sizeof(tx_capture));
    tx_capture_len = 0u;
    fake_time_us = 1000u;

    mock_hal = dxl_hal_mock_create(512u);
    TEST_ASSERT_NOT_NULL(mock_hal);
    mock_hal->write = capture_write;
    mock_hal->get_time_us = capture_time_us;

    TEST_ASSERT_TRUE(dxl_slave_init(&slave, 1u, 0x1234u, 7u));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, mock_hal));
    TEST_ASSERT_TRUE(dxl_ct_init(&control_table,
                                 control_table_data,
                                 sizeof(control_table_data)));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &control_table));
    dxl_ct_write8(&control_table, 0x20u, 0x5au);
    dxl_slave_set_deferred_snoop_timeout_us(&slave, 0u);
}

void tearDown(void)
{
    dxl_hal_linux_destroy(mock_hal);
    mock_hal = NULL;
}

void test_disabled_timed_mode_is_explicitly_rejected(void)
{
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_response_mode(
        &slave,
        DXL_DEFERRED_MODE_TIMED_SLOT));
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_slot_us(&slave, 100u));
    TEST_ASSERT_TRUE(dxl_slave_set_deferred_response_mode(
        &slave,
        DXL_DEFERRED_MODE_SNOOP));
    TEST_ASSERT_TRUE(dxl_slave_set_deferred_slot_us(&slave, 0u));
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_response_mode(
        &slave,
        (dxl_deferred_response_mode_t)0x7fu));
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_response_mode(
        NULL,
        DXL_DEFERRED_MODE_SNOOP));
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_slot_us(NULL, 0u));
}

void test_rejected_timed_mode_preserves_snoop_ordering(void)
{
    const uint8_t ids[] = {2u, 1u};
    const uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t request[32];
    uint8_t predecessor[16];
    uint16_t request_length;
    uint16_t predecessor_length;
    uint16_t response_param_length = 0u;
    const uint8_t *response_params;

    TEST_ASSERT_FALSE(dxl_slave_set_deferred_response_mode(
        &slave,
        DXL_DEFERRED_MODE_TIMED_SLOT));
    TEST_ASSERT_FALSE(dxl_slave_set_deferred_slot_us(&slave, 100u));

    request_length = test_build_sync_read_packet(request,
                                                 0x20u,
                                                 1u,
                                                 ids,
                                                 2u);
    inject_and_process(request, request_length);

    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);

    fake_time_us += 1000u;
    (void)dxl_slave_process(&slave);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);

    predecessor_length =
        test_build_instruction_packet(predecessor,
                                      2u,
                                      DXL_INST_STATUS,
                                      status_params,
                                      sizeof(status_params));
    inject_and_process(predecessor, predecessor_length);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                tx_capture_len,
                                                1u,
                                                DXL_ERR_NONE));
    response_params =
        test_get_status_params(tx_capture, &response_param_length);
    TEST_ASSERT_NOT_NULL(response_params);
    TEST_ASSERT_EQUAL_UINT16(1u, response_param_length);
    TEST_ASSERT_EQUAL_HEX8(0x5au, response_params[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_disabled_timed_mode_is_explicitly_rejected);
    RUN_TEST(test_rejected_timed_mode_preserves_snoop_ordering);
    return UNITY_END();
}
