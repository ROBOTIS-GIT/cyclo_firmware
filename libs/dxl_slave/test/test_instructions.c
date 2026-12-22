/**
 * @file test_instructions.c
 * @brief Unit tests for instruction handlers
 */

#include "unity.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "dxl_control_table.h"
#include "test_utils.h"
#include "../hal/dxl_hal_linux.h"
#include <string.h>

/*============================================================================*/
/* Test Fixtures                                                              */
/*============================================================================*/

static dxl_slave_t slave;
static uint8_t control_table_data[256];
static uint8_t oversized_control_table_data[DXL_MAX_PARAM_SIZE + 1u];
static dxl_control_table_t control_table;
static dxl_hal_t *mock_hal;
static uint8_t tx_capture[256];
static uint16_t tx_capture_len;
static uint16_t tx_capture_write_count;
static uint16_t tx_flush_count;
static uint16_t direction_tx_count;
static uint16_t direction_rx_count;
static uint32_t fake_time_us;
static uint32_t delay_us_call_count;
static uint32_t delay_us_last;
static uint16_t read_cb_count;
static uint16_t read_view_cb_count;
static bool controlled_tx_busy_state;

static uint32_t fake_get_time_us(dxl_hal_t *hal)
{
    (void)hal;
    return fake_time_us;
}

static void advance_fake_time_us(uint32_t us)
{
    fake_time_us += us;
}

static uint16_t build_fast_first_response(uint8_t *buffer,
                                          uint8_t device_id,
                                          const uint8_t *data,
                                          uint16_t data_len,
                                          uint8_t device_count,
                                          uint16_t all_data_total)
{
    uint16_t idx = 0;
    uint16_t length = (uint16_t)(all_data_total + 4u * device_count + 1u);
    uint16_t crc;

    buffer[idx++] = DXL_HEADER_0;
    buffer[idx++] = DXL_HEADER_1;
    buffer[idx++] = DXL_HEADER_2;
    buffer[idx++] = DXL_RESERVED;
    buffer[idx++] = DXL_BROADCAST_ID;
    buffer[idx++] = DXL_LOBYTE(length);
    buffer[idx++] = DXL_HIBYTE(length);
    buffer[idx++] = DXL_INST_STATUS;
    buffer[idx++] = DXL_ERR_NONE;
    buffer[idx++] = device_id;
    if (data != NULL && data_len > 0u) {
        memcpy(&buffer[idx], data, data_len);
        idx = (uint16_t)(idx + data_len);
    }

    crc = dxl_crc16_calc(0, buffer, idx);
    buffer[idx++] = DXL_LOBYTE(crc);
    buffer[idx++] = DXL_HIBYTE(crc);
    return idx;
}

/* Custom HAL write to capture transmitted data */
static uint16_t capture_write(dxl_hal_t *hal, const uint8_t *buffer, uint16_t length)
{
    (void)hal;
    tx_capture_write_count++;
    if (hal->tx_start_async) controlled_tx_busy_state = true;
    if (length <= sizeof(tx_capture)) {
        memcpy(tx_capture, buffer, length);
        tx_capture_len = length;
    }
    return length;
}

static void capture_flush_tx(dxl_hal_t *hal)
{
    (void)hal;
    tx_flush_count++;
}

static void capture_set_direction(dxl_hal_t *hal, dxl_dir_t dir)
{
    (void)hal;
    if (dir == DXL_DIR_TX) {
        direction_tx_count++;
    } else {
        direction_rx_count++;
    }
}

static bool capture_tx_busy(dxl_hal_t *hal)
{
    (void)hal;
    return true;
}

static bool controlled_tx_busy(dxl_hal_t *hal)
{
    (void)hal;
    return controlled_tx_busy_state;
}

static void capture_delay_us(dxl_hal_t *hal, uint32_t us)
{
    (void)hal;
    delay_us_call_count++;
    delay_us_last = us;
}

/* Event tracking */
static dxl_event_t last_event;
static int event_count;

static void event_callback(dxl_slave_t *s, dxl_event_t event, const dxl_packet_t *pkt)
{
    (void)s;
    (void)pkt;
    last_event = event;
    event_count++;
}

static int16_t counting_read_cb(uint16_t address,
                                uint8_t *data,
                                uint16_t length,
                                void *user_data)
{
    (void)address;
    (void)user_data;
    read_cb_count++;
    if (data == NULL) {
        return -1;
    }
    memset(data, 0xee, length);
    return (int16_t)length;
}

static bool counting_read_view_cb(dxl_slave_t *s,
                                  uint16_t address,
                                  uint16_t length,
                                  uint8_t status_error,
                                  dxl_fast_read_view_t *view,
                                  void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    read_view_cb_count++;
    if (view == NULL ||
        address >= sizeof(control_table_data) ||
        length > (uint16_t)(sizeof(control_table_data) - address)) {
        return false;
    }
    view->data = &control_table_data[address];
    view->length = length;
    view->flags = 0u;
    return true;
}

static bool short_read_view_cb(dxl_slave_t *s,
                               uint16_t address,
                               uint16_t length,
                               uint8_t status_error,
                               dxl_fast_read_view_t *view,
                               void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    read_view_cb_count++;
    if (view == NULL ||
        address >= sizeof(control_table_data) ||
        length == 0u ||
        length > (uint16_t)(sizeof(control_table_data) - address)) {
        return false;
    }
    view->data = &control_table_data[address];
    view->length = (uint16_t)(length - 1u);
    view->flags = 0u;
    return true;
}

void setUp(void)
{
    /* Create mock HAL */
    mock_hal = dxl_hal_mock_create(512);
    TEST_ASSERT_NOT_NULL(mock_hal);
    
    /* Override write function to capture output */
    mock_hal->write = capture_write;
    mock_hal->get_time_us = fake_get_time_us;
    fake_time_us = 1000u;
    
    /* Initialize slave */
    memset(&slave, 0, sizeof(slave));
    dxl_slave_init(&slave, 1, 0x0160, 1);  /* ID=1, model=0x0160, fw=1 */
    dxl_slave_attach_hal(&slave, mock_hal);
    
    /* Initialize control table */
    memset(control_table_data, 0, sizeof(control_table_data));
    dxl_ct_init(&control_table, control_table_data, sizeof(control_table_data));
    
    /* Set some initial values */
    dxl_ct_write16(&control_table, DXL_ADDR_MODEL_NUMBER, 0x0160);
    dxl_ct_write8(&control_table, DXL_ADDR_FIRMWARE_VERSION, 1);
    dxl_ct_write8(&control_table, DXL_ADDR_ID, 1);
    
    dxl_slave_attach_control_table(&slave, &control_table);
    
    /* Set event callback */
    dxl_slave_set_event_callback(&slave, event_callback, NULL);
    
    /* Reset capture */
    memset(tx_capture, 0, sizeof(tx_capture));
    tx_capture_len = 0;
    tx_capture_write_count = 0;
    tx_flush_count = 0;
    direction_tx_count = 0;
    direction_rx_count = 0;
    delay_us_call_count = 0u;
    delay_us_last = 0u;
    last_event = DXL_EVENT_NONE;
    event_count = 0;
    read_cb_count = 0u;
    read_view_cb_count = 0u;
    controlled_tx_busy_state = false;
}

void tearDown(void)
{
    if (mock_hal != NULL) {
        dxl_hal_linux_destroy(mock_hal);
        mock_hal = NULL;
    }
}

/*============================================================================*/
/* Ping Tests                                                                 */
/*============================================================================*/

void test_ping_response(void)
{
    /* Build and inject ping packet */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);
    
    /* Inject into mock HAL */
    dxl_hal_mock_inject(mock_hal, packet, len);
    
    /* Process */
    dxl_slave_process(&slave);
    
    /* Check response was sent */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    /* Validate response */
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    
    /* Check response contains model number and firmware */
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3, param_len);  /* Model(2) + FW(1) */
    
    uint16_t model = DXL_MAKEWORD(params[0], params[1]);
    TEST_ASSERT_EQUAL_HEX16(0x0160, model);
    TEST_ASSERT_EQUAL_UINT8(1, params[2]);  /* Firmware version */
    
    /* Check event was fired */
    TEST_ASSERT_EQUAL(DXL_EVENT_PING_REQUEST, last_event);
}

void test_ping_broadcast_response(void)
{
    /* Ping to broadcast should also get response */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, DXL_BROADCAST_ID);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should still respond (ping always responds) */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
}

void test_ping_wrong_id_no_response(void)
{
    /* Ping to different ID */
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 5);  /* Different ID */
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should not respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* Hardware Error Alert Bit Tests                                             */
/*============================================================================*/

void test_status_no_alert_when_hardware_error_clear(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x00);

    TEST_ASSERT_TRUE(dxl_slave_send_status_error(&slave, DXL_ERR_NONE));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_status_sets_alert_when_hardware_error_present(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x01);

    TEST_ASSERT_TRUE(dxl_slave_send_status_error(&slave, DXL_ERR_NONE));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_ALERT_BIT));
}

void test_status_preserves_error_number_with_alert(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x02);

    TEST_ASSERT_TRUE(dxl_slave_send_status_error(&slave, DXL_ERR_ACCESS));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1,
                                                 DXL_ERR_ACCESS | DXL_ERR_ALERT_BIT));
}

void test_status_no_alert_without_control_table(void)
{
    slave.control_table = NULL;

    TEST_ASSERT_TRUE(dxl_slave_send_status_error(&slave, DXL_ERR_NONE));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_status_uses_single_write_even_with_write_stream(void)
{
    const uint8_t params[] = { 0x11u, 0x22u, 0x33u, 0x44u };
    uint16_t param_len = 0u;
    const uint8_t *status_params;

    mock_hal->write_stream = capture_write;
    TEST_ASSERT_TRUE(dxl_slave_send_status(&slave, DXL_ERR_NONE, params, sizeof(params)));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    status_params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(params), param_len);
    TEST_ASSERT_EQUAL_MEMORY(params, status_params, sizeof(params));
}

void test_status_single_write_with_byte_stuffing(void)
{
    const uint8_t params[] = { 0xffu, 0xffu, 0xfdu };
    uint8_t unstuffed[sizeof(tx_capture)];
    uint16_t unstuffed_len;
    uint16_t param_len = 0u;
    const uint8_t *status_params;

    mock_hal->write_stream = capture_write;
    TEST_ASSERT_TRUE(dxl_slave_send_status(&slave, DXL_ERR_NONE, params, sizeof(params)));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));

    memcpy(unstuffed, tx_capture, tx_capture_len);
    unstuffed_len = dxl_remove_stuffing(unstuffed, tx_capture_len);
    TEST_ASSERT_LESS_THAN(tx_capture_len, unstuffed_len);
    status_params = test_get_status_params(unstuffed, &param_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(params), param_len);
    TEST_ASSERT_EQUAL_MEMORY(params, status_params, sizeof(params));
}

void test_status_blocking_transport_flushes_and_returns_rx(void)
{
    const uint8_t params[] = { 0x11u, 0x22u, 0x33u, 0x44u };

    mock_hal->flush_tx = capture_flush_tx;
    mock_hal->set_direction = capture_set_direction;

    TEST_ASSERT_TRUE(dxl_slave_send_status(&slave, DXL_ERR_NONE, params, sizeof(params)));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT16(1u, tx_flush_count);
    TEST_ASSERT_EQUAL_UINT16(1u, direction_tx_count);
    TEST_ASSERT_EQUAL_UINT16(1u, direction_rx_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_status_async_transport_does_not_flush_or_force_rx(void)
{
    const uint8_t params[] = { 0x11u, 0x22u, 0x33u, 0x44u };

    mock_hal->flush_tx = capture_flush_tx;
    mock_hal->set_direction = capture_set_direction;
    mock_hal->tx_busy = controlled_tx_busy;
    mock_hal->tx_start_async = true;
    mock_hal->tx_start_controls_direction = true;

    TEST_ASSERT_TRUE(dxl_slave_send_status(&slave, DXL_ERR_NONE, params, sizeof(params)));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT16(0u, tx_flush_count);
    TEST_ASSERT_EQUAL_UINT16(0u, direction_tx_count);
    TEST_ASSERT_EQUAL_UINT16(0u, direction_rx_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_return_delay_schedules_status_without_busy_wait(void)
{
    uint8_t packet[16];
    uint16_t len = test_build_ping_packet(packet, 1);

    mock_hal->delay_us = capture_delay_us;
    dxl_slave_set_return_delay(&slave, 20u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));

    advance_fake_time_us(19u);
    TEST_ASSERT_FALSE(dxl_slave_process_pending_status(&slave, 128u));
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);

    advance_fake_time_us(1u);
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
}

/*============================================================================*/
/* Read Tests                                                                 */
/*============================================================================*/

void test_read_single_byte(void)
{
    /* Write test data to control table */
    dxl_ct_write8(&control_table, 0x20, 0xAB);
    
    /* Build read packet */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x0020, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check response */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    
    /* Check data */
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xAB, params[0]);
    
    TEST_ASSERT_EQUAL(DXL_EVENT_READ_REQUEST, last_event);
}

void test_read_multiple_bytes(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0x30, 0x11);
    dxl_ct_write8(&control_table, 0x31, 0x22);
    dxl_ct_write8(&control_table, 0x32, 0x33);
    dxl_ct_write8(&control_table, 0x33, 0x44);
    
    /* Read 4 bytes */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x0030, 4);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check response */
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x22, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0x33, params[2]);
    TEST_ASSERT_EQUAL_HEX8(0x44, params[3]);
}

void test_read_indirect_data_refreshes_shadow(void)
{
    dxl_ct_indirect_map_entry_t indirect_map[4];
    uint8_t map_data[2] = {0x40u, 0x00u};
    uint8_t packet[16];
    uint16_t len;
    uint16_t param_len;
    const uint8_t *params;

    memset(indirect_map, 0, sizeof(indirect_map));
    dxl_ct_configure_indirect(&control_table, 0x80u, 4u, 0x90u, 4u);
    dxl_ct_configure_indirect_map_cache(&control_table,
                                        indirect_map,
                                        4u);
    dxl_ct_write8(&control_table, 0x40u, 0x5au);
    TEST_ASSERT_EQUAL_INT16(2, dxl_ct_write(&control_table,
                                            0x80u,
                                            map_data,
                                            sizeof(map_data)));
    TEST_ASSERT_EQUAL_HEX8(0x00u, control_table_data[0x90u]);

    len = test_build_read_packet(packet, 1, 0x90u, 1u);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1u, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x5au, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x5au, control_table_data[0x90u]);
}

void test_read_uses_registered_view_before_read_callback(void)
{
    uint8_t packet[16];
    uint16_t len;
    uint16_t param_len;
    const uint8_t *params;

    control_table_data[0x50u] = 0x12u;
    control_table_data[0x51u] = 0x34u;
    dxl_ct_set_read_callback(&control_table, counting_read_cb, NULL);
    dxl_slave_set_fast_read_view_callback(&slave, counting_read_view_cb, NULL);

    len = test_build_read_packet(packet, 1, 0x50u, 2u);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x12u, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x34u, params[1]);
    TEST_ASSERT_EQUAL_UINT16(1u, read_view_cb_count);
    TEST_ASSERT_EQUAL_UINT16(0u, read_cb_count);
}

void test_read_falls_back_when_registered_view_length_mismatches(void)
{
    uint8_t packet[16];
    uint16_t len;
    uint16_t param_len;
    const uint8_t *params;

    control_table_data[0x52u] = 0x12u;
    control_table_data[0x53u] = 0x34u;
    dxl_ct_set_read_callback(&control_table, counting_read_cb, NULL);
    dxl_slave_set_fast_read_view_callback(&slave, short_read_view_cb, NULL);

    len = test_build_read_packet(packet, 1, 0x52u, 2u);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xeeu, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0xeeu, params[1]);
    TEST_ASSERT_EQUAL_UINT16(1u, read_view_cb_count);
    TEST_ASSERT_EQUAL_UINT16(1u, read_cb_count);
}

void test_read_broadcast_no_response(void)
{
    /* Read to broadcast should not respond */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, DXL_BROADCAST_ID, 0x0000, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* No response for broadcast read */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_read_3_bytes(void)
{
    /* Write 3 bytes of test data */
    dxl_ct_write8(&control_table, 0x20, 0xAA);
    dxl_ct_write8(&control_table, 0x21, 0xBB);
    dxl_ct_write8(&control_table, 0x22, 0xCC);
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x20, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xAA, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0xBB, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0xCC, params[2]);
}

void test_read_5_bytes(void)
{
    /* Write 5 bytes of test data */
    for (int i = 0; i < 5; i++) {
        dxl_ct_write8(&control_table, 0x24 + i, 0x10 + i);
    }
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x24, 5);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(5, param_len);
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x10 + i, params[i]);
    }
}

void test_read_6_bytes(void)
{
    /* Write 6 bytes of test data */
    for (int i = 0; i < 6; i++) {
        dxl_ct_write8(&control_table, 0x2A + i, 0x20 + i);
    }
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x2A, 6);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(6, param_len);
    for (int i = 0; i < 6; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x20 + i, params[i]);
    }
}

void test_read_8_bytes(void)
{
    /* Write 8 bytes (double word) */
    for (int i = 0; i < 8; i++) {
        dxl_ct_write8(&control_table, 0x30 + i, 0x30 + i);
    }
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x30, 8);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(8, param_len);
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x30 + i, params[i]);
    }
}

void test_read_16_bytes(void)
{
    /* Write 16 bytes (large read) */
    for (int i = 0; i < 16; i++) {
        dxl_ct_write8(&control_table, 0x38 + i, 0x40 + i);
    }
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x38, 16);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(16, param_len);
    for (int i = 0; i < 16; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x40 + i, params[i]);
    }
}

/*============================================================================*/
/* Write Tests                                                                */
/*============================================================================*/

void test_write_single_byte(void)
{
    /* Build write packet */
    uint8_t data[] = {0xCD};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x40, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check data was written */
    TEST_ASSERT_EQUAL_HEX8(0xCD, dxl_ct_read8(&control_table, 0x40));
    
    /* Check response */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    
    TEST_ASSERT_EQUAL(DXL_EVENT_WRITE_REQUEST, last_event);
}

void test_write_multiple_bytes(void)
{
    /* Write 4 bytes */
    uint8_t data[] = {0xAA, 0xBB, 0xCC, 0xDD};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x50, data, 4);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check data was written */
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0x50));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0x51));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0x52));
    TEST_ASSERT_EQUAL_HEX8(0xDD, dxl_ct_read8(&control_table, 0x53));
}

void test_write_broadcast_no_response(void)
{
    /* Write to broadcast */
    uint8_t data[] = {0x12};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, DXL_BROADCAST_ID, 0x60, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Data should be written */
    TEST_ASSERT_EQUAL_HEX8(0x12, dxl_ct_read8(&control_table, 0x60));
    
    /* But no response */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_write_3_bytes(void)
{
    uint8_t data[] = {0xAA, 0xBB, 0xCC};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x58, data, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0x58));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0x59));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0x5A));
}

void test_write_5_bytes(void)
{
    uint8_t data[] = {0x11, 0x22, 0x33, 0x44, 0x55};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x5C, data, 5);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(data[i], dxl_ct_read8(&control_table, 0x5C + i));
    }
}

void test_write_6_bytes(void)
{
    uint8_t data[] = {0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x62, data, 6);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 6; i++) {
        TEST_ASSERT_EQUAL_HEX8(data[i], dxl_ct_read8(&control_table, 0x62 + i));
    }
}

void test_write_8_bytes(void)
{
    uint8_t data[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    uint8_t packet[32];
    uint16_t len = test_build_write_packet(packet, 1, 0x68, data, 8);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(data[i], dxl_ct_read8(&control_table, 0x68 + i));
    }
}

void test_write_16_bytes(void)
{
    uint8_t data[16];
    for (int i = 0; i < 16; i++) {
        data[i] = 0x70 + i;
    }
    
    uint8_t packet[48];
    uint16_t len = test_build_write_packet(packet, 1, 0x70, data, 16);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 16; i++) {
        TEST_ASSERT_EQUAL_HEX8(data[i], dxl_ct_read8(&control_table, 0x70 + i));
    }
}

/*============================================================================*/
/* Reg Write / Action Tests                                                   */
/*============================================================================*/

void test_reg_write_then_action(void)
{
    /* First, send Reg Write */
    uint8_t params[8];
    params[0] = 0x70;  /* Address L */
    params[1] = 0x00;  /* Address H */
    params[2] = 0xEE;  /* Data byte 1 */
    params[3] = 0xFF;  /* Data byte 2 */
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 4);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Data should NOT be written yet */
    TEST_ASSERT_NOT_EQUAL(0xEE, dxl_ct_read8(&control_table, 0x70));
    
    /* Check reg_pending flag */
    TEST_ASSERT_TRUE(slave.reg_pending);
    
    /* Reset TX capture */
    tx_capture_len = 0;
    
    /* Now send Action */
    len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Data should now be written */
    TEST_ASSERT_EQUAL_HEX8(0xEE, dxl_ct_read8(&control_table, 0x70));
    TEST_ASSERT_EQUAL_HEX8(0xFF, dxl_ct_read8(&control_table, 0x71));
    
    /* reg_pending should be cleared */
    TEST_ASSERT_FALSE(slave.reg_pending);
}

void test_reg_write_1_byte(void)
{
    uint8_t params[4];
    params[0] = 0xA0;  /* Address L */
    params[1] = 0x00;  /* Address H */
    params[2] = 0x99;  /* Data (1 byte) */
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    TEST_ASSERT_TRUE(slave.reg_pending);
    
    /* Action */
    tx_capture_len = 0;
    len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0x99, dxl_ct_read8(&control_table, 0xA0));
}

void test_reg_write_3_bytes(void)
{
    uint8_t params[8];
    params[0] = 0xA4;  /* Address L */
    params[1] = 0x00;  /* Address H */
    params[2] = 0xAA;  /* Data 1 */
    params[3] = 0xBB;  /* Data 2 */
    params[4] = 0xCC;  /* Data 3 */
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 5);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Action */
    tx_capture_len = 0;
    len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0xA4));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0xA5));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0xA6));
}

void test_reg_write_4_bytes(void)
{
    uint8_t params[8];
    params[0] = 0xA8;  /* Address L */
    params[1] = 0x00;  /* Address H */
    params[2] = 0xEF;  /* Data (0xDEADBEEF little-endian) */
    params[3] = 0xBE;
    params[4] = 0xAD;
    params[5] = 0xDE;
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 6);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Action */
    tx_capture_len = 0;
    len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, dxl_ct_read32(&control_table, 0xA8));
}

void test_reg_write_8_bytes(void)
{
    uint8_t params[12];
    params[0] = 0xAC;  /* Address L */
    params[1] = 0x00;  /* Address H */
    for (int i = 0; i < 8; i++) {
        params[2 + i] = 0x10 + i;
    }
    
    uint8_t packet[32];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 10);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Action */
    tx_capture_len = 0;
    len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x10 + i, dxl_ct_read8(&control_table, 0xAC + i));
    }
}

/*============================================================================*/
/* Sync Write Tests                                                           */
/*============================================================================*/

void test_sync_write_single_device(void)
{
    /* Sync write to device 1 */
    uint8_t ids[] = {1};
    uint8_t data[] = {0x99, 0x88};  /* 2 bytes for device 1 */
    uint8_t packet[32];
    uint16_t len = test_build_sync_write_packet(packet, 0x80, 2, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check data was written */
    TEST_ASSERT_EQUAL_HEX8(0x99, dxl_ct_read8(&control_table, 0x80));
    TEST_ASSERT_EQUAL_HEX8(0x88, dxl_ct_read8(&control_table, 0x81));
    
    /* No response for sync write */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_sync_write_multiple_devices(void)
{
    /* Sync write to devices 1, 2, 3 - we are device 1 */
    uint8_t ids[] = {2, 1, 3};  /* Device 1 is in the middle */
    uint8_t data[] = {
        0x11, 0x22,  /* Data for ID 2 */
        0xAA, 0xBB,  /* Data for ID 1 (us) */
        0x33, 0x44   /* Data for ID 3 */
    };
    uint8_t packet[48];
    uint16_t len = test_build_sync_write_packet(packet, 0x90, 2, ids, data, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check our data was written */
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0x90));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0x91));
}

void test_sync_write_not_in_list(void)
{
    /* Sync write to devices 2, 3 - we are device 1 (not in list) */
    uint8_t ids[] = {2, 3};
    uint8_t data[] = {
        0x11, 0x22,
        0x33, 0x44
    };
    
    /* Pre-write different value */
    dxl_ct_write8(&control_table, 0xA0, 0x00);
    
    uint8_t packet[48];
    uint16_t len = test_build_sync_write_packet(packet, 0xA0, 2, ids, data, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Our data should NOT be changed */
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_table, 0xA0));
}

void test_sync_write_1_byte(void)
{
    uint8_t ids[] = {1};
    uint8_t data[] = {0x77};  /* 1 byte */
    uint8_t packet[32];
    uint16_t len = test_build_sync_write_packet(packet, 0xB0, 1, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0x77, dxl_ct_read8(&control_table, 0xB0));
}

void test_sync_write_3_bytes(void)
{
    uint8_t ids[] = {1};
    uint8_t data[] = {0xAA, 0xBB, 0xCC};  /* 3 bytes */
    uint8_t packet[32];
    uint16_t len = test_build_sync_write_packet(packet, 0xB4, 3, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0xB4));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0xB5));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0xB6));
}

void test_sync_write_4_bytes(void)
{
    uint8_t ids[] = {1};
    uint8_t data[] = {0xEF, 0xBE, 0xAD, 0xDE};  /* 4 bytes = 0xDEADBEEF */
    uint8_t packet[32];
    uint16_t len = test_build_sync_write_packet(packet, 0xB8, 4, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, dxl_ct_read32(&control_table, 0xB8));
}

void test_sync_write_8_bytes(void)
{
    uint8_t ids[] = {1};
    uint8_t data[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};  /* 8 bytes */
    uint8_t packet[48];
    uint16_t len = test_build_sync_write_packet(packet, 0xBC, 8, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(data[i], dxl_ct_read8(&control_table, 0xBC + i));
    }
}

/*============================================================================*/
/* Sync Read Tests                                                            */
/*============================================================================*/

void test_sync_read_single_device(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0xB0, 0x12);
    dxl_ct_write8(&control_table, 0xB1, 0x34);
    
    /* Build sync read packet */
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x12, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x34, params[1]);
}

void test_sync_read_deferred_sets_alert_when_hardware_error_present(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x10);
    dxl_ct_write8(&control_table, 0xB0, 0x12);
    dxl_ct_write8(&control_table, 0xB1, 0x34);

    uint8_t ids[] = {2, 1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);
    TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slave));

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1,
                                                 DXL_ERR_ALERT_BIT));
}

void test_sync_read_deferred_snoops_status_response(void)
{
    dxl_ct_write8(&control_table, 0xB0, 0x12);
    dxl_ct_write8(&control_table, 0xB1, 0x34);

    uint8_t ids[] = {2, 1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));

    uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t status[16];
    uint16_t status_len = test_build_instruction_packet(status, 2, DXL_INST_STATUS,
                                                        status_params, sizeof(status_params));
    dxl_hal_mock_inject(mock_hal, status, status_len);
    dxl_slave_process(&slave);

    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x12, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x34, params[1]);
}

void test_sync_read_nonfirst_applies_own_return_delay(void)
{
    uint8_t ids[] = {2, 1};
    uint8_t packet[24];
    uint16_t len;

    dxl_ct_write8(&control_table, 0xB0, 0x12);
    dxl_ct_write8(&control_table, 0xB1, 0x34);
    mock_hal->delay_us = capture_delay_us;
    dxl_slave_set_return_delay(&slave, 20u);

    len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 2);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);

    advance_fake_time_us(200u);
    dxl_slave_notify_bus_response(&slave);
    TEST_ASSERT_TRUE(dxl_slave_should_send_deferred(&slave));
    TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slave));

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));

    advance_fake_time_us(19u);
    TEST_ASSERT_FALSE(dxl_slave_process_pending_status(&slave, 128u));
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);

    advance_fake_time_us(1u);
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1,
                                                 DXL_ERR_NONE));
}

void test_sync_read_timed_slot_deferred_response(void)
{
    dxl_slave_set_deferred_response_mode(&slave, DXL_DEFERRED_MODE_TIMED_SLOT);
    dxl_slave_set_deferred_slot_us(&slave, 20000u);
    dxl_ct_write8(&control_table, 0xB0, 0x12);
    dxl_ct_write8(&control_table, 0xB1, 0x34);

    uint8_t ids[] = {2, 1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(dxl_slave_should_send_deferred(&slave));

    advance_fake_time_us(19999u);
    dxl_slave_process(&slave);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));

    advance_fake_time_us(1u);
    dxl_slave_process(&slave);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x12, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x34, params[1]);
}

void test_sync_read_not_in_list(void)
{
    /* Sync read for devices 2, 3 - we are 1 */
    uint8_t ids[] = {2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xB0, 2, ids, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should NOT respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_sync_read_3_bytes(void)
{
    /* Write 3 bytes of test data */
    dxl_ct_write8(&control_table, 0xC0, 0x11);
    dxl_ct_write8(&control_table, 0xC1, 0x22);
    dxl_ct_write8(&control_table, 0xC2, 0x33);
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xC0, 3, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x22, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0x33, params[2]);
}

void test_sync_read_5_bytes(void)
{
    /* Write 5 bytes of test data */
    for (int i = 0; i < 5; i++) {
        dxl_ct_write8(&control_table, 0xC4 + i, 0x40 + i);
    }
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xC4, 5, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(5, param_len);
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x40 + i, params[i]);
    }
}

void test_sync_read_8_bytes(void)
{
    /* Write 8 bytes of test data */
    for (int i = 0; i < 8; i++) {
        dxl_ct_write8(&control_table, 0xCA + i, 0x50 + i);
    }
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_sync_read_packet(packet, 0xCA, 8, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(8, param_len);
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x50 + i, params[i]);
    }
}

/*============================================================================*/
/* Factory Reset Tests                                                        */
/*============================================================================*/

static int factory_reset_called;
static uint8_t factory_reset_option;
static uint8_t factory_reset_prepare_result;
static uint16_t factory_reset_prepare_count;
static uint16_t factory_reset_post_count;
static uint8_t factory_reset_prepare_option;
static uint8_t factory_reset_post_option;
static uint16_t factory_reset_prepare_tx_count;
static uint16_t factory_reset_post_tx_count;

static void factory_reset_callback(dxl_slave_t *s, dxl_event_t event, const dxl_packet_t *pkt)
{
    (void)s;
    if (event == DXL_EVENT_RESET_REQUEST) {
        factory_reset_called = 1;
        if (pkt && pkt->param_length > 0) {
            factory_reset_option = pkt->data[DXL_PKT_PARAMETER0];
        }
    }
}

static uint8_t factory_reset_prepare_callback(dxl_slave_t *s, uint8_t option)
{
    (void)s;
    factory_reset_prepare_count++;
    factory_reset_prepare_option = option;
    factory_reset_prepare_tx_count = tx_capture_write_count;
    return factory_reset_prepare_result;
}

static void factory_reset_post_callback(dxl_slave_t *s, uint8_t option)
{
    (void)s;
    factory_reset_post_count++;
    factory_reset_post_option = option;
    factory_reset_post_tx_count = tx_capture_write_count;
}

static void reset_factory_reset_hook_state(void)
{
    factory_reset_prepare_result = DXL_ERR_NONE;
    factory_reset_prepare_count = 0u;
    factory_reset_post_count = 0u;
    factory_reset_prepare_option = 0u;
    factory_reset_post_option = 0u;
    factory_reset_prepare_tx_count = 0u;
    factory_reset_post_tx_count = 0u;
}

void test_factory_reset_prepare_success_precedes_status_and_post(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    dxl_slave_set_reset_prepare_callback(&slave, factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID, factory_reset_prepare_option);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_prepare_tx_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID, factory_reset_post_option);
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_tx_count);
}

void test_factory_reset_addressed_waits_for_async_status_tx(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    controlled_tx_busy_state = false; /* Becomes busy when status TX starts. */
    mock_hal->tx_busy = controlled_tx_busy;
    mock_hal->tx_start_async = true;
    dxl_slave_set_reset_prepare_callback(&slave,
                                         factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_prepare_tx_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_post_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_execute_count);

    controlled_tx_busy_state = false;
    dxl_slave_process_deferred_side_effects(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID,
                           factory_reset_post_option);
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_tx_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_execute_count);
}

void test_factory_reset_broadcast_waits_for_active_async_tx(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID_BAUD};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    controlled_tx_busy_state = true;
    mock_hal->tx_busy = controlled_tx_busy;
    dxl_slave_set_reset_prepare_callback(&slave,
                                         factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        DXL_BROADCAST_ID,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID_BAUD,
                           factory_reset_prepare_option);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_post_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));

    controlled_tx_busy_state = false;
    dxl_slave_process_deferred_side_effects(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID_BAUD,
                           factory_reset_post_option);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
}

void test_factory_reset_prepare_failure_reports_error_without_post(void)
{
    uint8_t params[] = {DXL_RESET_ALL};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    factory_reset_prepare_result = DXL_ERR_RESULT_FAIL;
    dxl_slave_set_reset_prepare_callback(&slave, factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_prepare_tx_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_post_count);
}

void test_factory_reset_rejects_pending_side_effect_before_prepare(void)
{
    uint8_t params[] = {DXL_RESET_ALL};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_BOOTLOADER_ENTRY;
    slave.pending_reset_option = 0xa5u;
    mock_hal->tx_busy = capture_tx_busy;
    dxl_slave_set_reset_prepare_callback(&slave,
                                         factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_BOOTLOADER_ENTRY,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(0xa5u, slave.pending_reset_option);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_factory_reset_without_prepare_preserves_legacy_post(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID_BAUD};
    uint8_t packet[24];
    uint16_t len;

    reset_factory_reset_hook_state();
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_FACTORY_RESET,
                                        params,
                                        1u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, factory_reset_prepare_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID_BAUD, factory_reset_post_option);
}

void test_factory_reset_all(void)
{
    factory_reset_called = 0;
    factory_reset_option = 0;
    dxl_slave_set_event_callback(&slave, factory_reset_callback, NULL);
    
    /* Factory reset with option 0xFF (reset all) */
    uint8_t params[] = {0xFF};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_FACTORY_RESET, params, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    
    /* Callback should have been called */
    TEST_ASSERT_EQUAL(1, factory_reset_called);
    TEST_ASSERT_EQUAL_HEX8(0xFF, factory_reset_option);
}

void test_factory_reset_except_id(void)
{
    factory_reset_called = 0;
    factory_reset_option = 0;
    dxl_slave_set_event_callback(&slave, factory_reset_callback, NULL);
    
    /* Factory reset with option 0x01 (except ID) */
    uint8_t params[] = {0x01};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_FACTORY_RESET, params, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL(1, factory_reset_called);
    TEST_ASSERT_EQUAL_HEX8(0x01, factory_reset_option);
}

void test_factory_reset_broadcast_no_response(void)
{
    factory_reset_called = 0;
    reset_factory_reset_hook_state();
    dxl_slave_set_event_callback(&slave, factory_reset_callback, NULL);
    dxl_slave_set_reset_prepare_callback(&slave, factory_reset_prepare_callback);
    dxl_slave_set_reset_callback(&slave, factory_reset_post_callback);
    
    uint8_t params[] = {0x02};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID, 
                                                  DXL_INST_FACTORY_RESET, params, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Factory reset should be called but no response */
    TEST_ASSERT_EQUAL(1, factory_reset_called);
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_prepare_count);
    TEST_ASSERT_EQUAL_HEX8(0x02u, factory_reset_prepare_option);
    TEST_ASSERT_EQUAL_UINT16(1u, factory_reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(0x02u, factory_reset_post_option);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* Reboot Tests                                                               */
/*============================================================================*/

static int reboot_called;
static uint16_t reboot_post_count;

static void reboot_callback(dxl_slave_t *s, dxl_event_t event, const dxl_packet_t *pkt)
{
    (void)s;
    (void)pkt;
    if (event == DXL_EVENT_REBOOT_REQUEST) {
        reboot_called = 1;
    }
}

static void reboot_post_callback(dxl_slave_t *s)
{
    (void)s;
    reboot_post_count++;
}

static uint8_t lifecycle_error;
static uint8_t lifecycle_ready(const dxl_slave_t *s, uint8_t instruction)
{
    (void)s;
    if (instruction != DXL_INST_REBOOT && instruction != DXL_INST_BOOTLOADER_ENTRY)
        return DXL_ERR_INSTRUCTION;
    return lifecycle_error;
}

void test_lifecycle_rejects_before_ack_and_preserves_accepted_intent(void)
{
    uint8_t bytes[32];
    dxl_packet_t packet = {0};
    const uint8_t instructions[] = {DXL_INST_REBOOT, DXL_INST_BOOTLOADER_ENTRY};
    slave.lifecycle_ready_cb = lifecycle_ready;
    dxl_slave_set_reboot_callback(&slave, reboot_post_callback);
    dxl_slave_set_bootloader_entry_callback(&slave, reboot_post_callback);
    reboot_post_count = 0;
    for (unsigned i = 0; i < sizeof(instructions); ++i) {
        const uint8_t inst = instructions[i];
        uint16_t length = test_build_instruction_packet(bytes, 1, inst, NULL, 0);
        memcpy(packet.data, bytes, length);
        packet.param_length = 0;
        lifecycle_error = DXL_ERR_RESULT_FAIL;
        uint8_t result = inst == DXL_INST_REBOOT ? dxl_handle_reboot(&slave, &packet) :
            dxl_handle_bootloader_entry(&slave, &packet);
        TEST_ASSERT_EQUAL_HEX8(DXL_ERR_RESULT_FAIL, result);
        TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_RESULT_FAIL));
        TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
        lifecycle_error = DXL_ERR_NONE;
        result = inst == DXL_INST_REBOOT ? dxl_handle_reboot(&slave, &packet) :
            dxl_handle_bootloader_entry(&slave, &packet);
        TEST_ASSERT_EQUAL_HEX8(DXL_ERR_NONE, result);
        TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
        lifecycle_error = DXL_ERR_RESULT_FAIL;
        dxl_slave_process_deferred_side_effects(&slave);
        TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
        TEST_ASSERT_EQUAL_UINT16(i, reboot_post_count);
        lifecycle_error = DXL_ERR_NONE;
        mock_hal->tx_busy = controlled_tx_busy;
        controlled_tx_busy_state = true;
        dxl_slave_process_deferred_side_effects(&slave);
        TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
        controlled_tx_busy_state = false;
        dxl_slave_process_deferred_side_effects(&slave);
        dxl_slave_process_deferred_side_effects(&slave);
        TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
        TEST_ASSERT_EQUAL_UINT16(i + 1, reboot_post_count);
    }
}

void test_reboot_instruction(void)
{
    reboot_called = 0;
    dxl_slave_set_event_callback(&slave, reboot_callback, NULL);
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REBOOT, NULL, 0);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    
    /* Callback should have been called */
    TEST_ASSERT_EQUAL(1, reboot_called);
}

void test_reboot_addressed_waits_for_async_status_tx(void)
{
    uint8_t packet[24];
    uint16_t len;

    reboot_post_count = 0u;
    controlled_tx_busy_state = false; /* Becomes busy when status TX starts. */
    mock_hal->tx_busy = controlled_tx_busy;
    mock_hal->tx_start_async = true;
    dxl_slave_set_reboot_callback(&slave, reboot_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_REBOOT,
                                        NULL,
                                        0u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_post_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_execute_count);

    controlled_tx_busy_state = false;
    dxl_slave_process_deferred_side_effects(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, reboot_post_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_execute_count);
}

void test_reboot_broadcast_waits_for_active_async_tx(void)
{
    uint8_t packet[24];
    uint16_t len;

    reboot_post_count = 0u;
    controlled_tx_busy_state = true;
    mock_hal->tx_busy = controlled_tx_busy;
    dxl_slave_set_reboot_callback(&slave, reboot_post_callback);
    len = test_build_instruction_packet(packet,
                                        DXL_BROADCAST_ID,
                                        DXL_INST_REBOOT,
                                        NULL,
                                        0u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_post_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));

    controlled_tx_busy_state = false;
    dxl_slave_process_deferred_side_effects(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, reboot_post_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
}

void test_reboot_rejects_pending_side_effect_conflict(void)
{
    uint8_t packet[24];
    uint16_t len;

    reboot_post_count = 0u;
    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_FACTORY_RESET;
    slave.pending_reset_option = DXL_RESET_EXCEPT_ID;
    mock_hal->tx_busy = capture_tx_busy;
    dxl_slave_set_reboot_callback(&slave, reboot_post_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_REBOOT,
                                        NULL,
                                        0u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_FACTORY_RESET,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID,
                           slave.pending_reset_option);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_post_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_reboot_broadcast_no_response(void)
{
    reboot_called = 0;
    dxl_slave_set_event_callback(&slave, reboot_callback, NULL);
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID, 
                                                  DXL_INST_REBOOT, NULL, 0);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Reboot should be called but no response */
    TEST_ASSERT_EQUAL(1, reboot_called);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* Bootloader Entry Tests                                                     */
/*============================================================================*/

static int bootloader_entry_called;

static void bootloader_entry_callback(dxl_slave_t *s)
{
    (void)s;
    bootloader_entry_called++;
}

void test_bootloader_entry_instruction(void)
{
    bootloader_entry_called = 0;
    dxl_slave_set_bootloader_entry_callback(&slave, bootloader_entry_callback);

    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_BOOTLOADER_ENTRY, NULL, 0);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    TEST_ASSERT_EQUAL(1, bootloader_entry_called);
    TEST_ASSERT_EQUAL(DXL_EVENT_BOOTLOADER_ENTRY_REQUEST, last_event);
}

void test_bootloader_entry_missing_callback_fails(void)
{
    bootloader_entry_called = 0;

    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_BOOTLOADER_ENTRY, NULL, 0);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL(0, bootloader_entry_called);
}

void test_bootloader_entry_rejects_pending_side_effect_conflict(void)
{
    uint8_t packet[24];
    uint16_t len;

    bootloader_entry_called = 0;
    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_REBOOT;
    slave.pending_reset_option = 0x5au;
    mock_hal->tx_busy = capture_tx_busy;
    dxl_slave_set_bootloader_entry_callback(&slave,
                                            bootloader_entry_callback);
    len = test_build_instruction_packet(packet,
                                        1u,
                                        DXL_INST_BOOTLOADER_ENTRY,
                                        NULL,
                                        0u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture,
                                                 tx_capture_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_REBOOT,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(0x5au, slave.pending_reset_option);
    TEST_ASSERT_EQUAL(0, bootloader_entry_called);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_bootloader_entry_params_rejected(void)
{
    bootloader_entry_called = 0;
    dxl_slave_set_bootloader_entry_callback(&slave, bootloader_entry_callback);

    uint8_t params[] = {0x01};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_BOOTLOADER_ENTRY, params, 1);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_DATA_LENGTH));
    TEST_ASSERT_EQUAL(0, bootloader_entry_called);
}

void test_bootloader_entry_broadcast_ignored(void)
{
    bootloader_entry_called = 0;
    dxl_slave_set_bootloader_entry_callback(&slave, bootloader_entry_callback);

    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BOOTLOADER_ENTRY, NULL, 0);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL(0, bootloader_entry_called);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* Error Response Tests                                                       */
/*============================================================================*/

void test_invalid_instruction_returns_error(void)
{
    /* Send unknown instruction opcode */
    uint8_t params[] = {0x00};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, 0x99, params, 1);  /* 0x99 is invalid */
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Directed unknown instructions obey status return level. */
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1u, DXL_ERR_INSTRUCTION));
}

void test_action_without_pending_reg_write(void)
{
    /* Action without any pending Reg Write */
    TEST_ASSERT_FALSE(slave.reg_pending);
    
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_ACTION, NULL, 0);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Action doesn't return status packet (even if no pending) */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* 16-bit and 32-bit Read/Write Tests                                         */
/*============================================================================*/

void test_read_16bit_value(void)
{
    /* Write 16-bit value */
    dxl_ct_write16(&control_table, 0x40, 0xBEEF);
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x40, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    
    uint16_t value = DXL_MAKEWORD(params[0], params[1]);
    TEST_ASSERT_EQUAL_HEX16(0xBEEF, value);
}

void test_write_16bit_value(void)
{
    uint8_t data[] = {0xAD, 0xDE};  /* 0xDEAD in little-endian */
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x44, data, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX16(0xDEAD, dxl_ct_read16(&control_table, 0x44));
}

void test_read_32bit_value(void)
{
    dxl_ct_write32(&control_table, 0x48, 0xDEADBEEF);
    
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x48, 4);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    
    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, value);
}

void test_write_32bit_value(void)
{
    uint8_t data[] = {0xEF, 0xBE, 0xAD, 0xDE};  /* 0xDEADBEEF in little-endian */
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0x4C, data, 4);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, dxl_ct_read32(&control_table, 0x4C));
}

/*============================================================================*/
/* Edge Case Tests                                                            */
/*============================================================================*/

void test_read_zero_length(void)
{
    /* Read with length 0 - should return empty or error */
    uint8_t packet[16];
    uint16_t len = test_build_read_packet(packet, 1, 0x00, 0);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should still respond (implementation may return empty data) */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
}

void test_write_max_data(void)
{
    /* Write a larger chunk of data */
    uint8_t data[64];
    for (int i = 0; i < 64; i++) {
        data[i] = (uint8_t)i;
    }
    
    uint8_t packet[128];
    uint16_t len = test_build_write_packet(packet, 1, 0x80, data, 64);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Verify all data written correctly */
    for (int i = 0; i < 64; i++) {
        TEST_ASSERT_EQUAL_HEX8((uint8_t)i, dxl_ct_read8(&control_table, 0x80 + i));
    }
}

void test_sync_write_large_data(void)
{
    /* Sync write with larger data per device */
    uint8_t ids[] = {1};
    uint8_t data[16];
    for (int i = 0; i < 16; i++) {
        data[i] = 0xA0 + i;
    }
    
    uint8_t packet[64];
    uint16_t len = test_build_sync_write_packet(packet, 0x60, 16, ids, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Verify data */
    for (int i = 0; i < 16; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xA0 + i, dxl_ct_read8(&control_table, 0x60 + i));
    }
}

void test_consecutive_writes_same_address(void)
{
    /* Multiple writes to same address - should keep last value */
    for (int i = 0; i < 5; i++) {
        uint8_t data[] = {(uint8_t)(0x10 + i)};
        uint8_t packet[24];
        uint16_t len = test_build_write_packet(packet, 1, 0x00, data, 1);
        
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slave);
        tx_capture_len = 0;  /* Reset for next iteration */
    }
    
    TEST_ASSERT_EQUAL_HEX8(0x14, dxl_ct_read8(&control_table, 0x00));
}

void test_reg_write_overwrite(void)
{
    /* Multiple Reg Writes before Action - should use last one */
    for (int i = 0; i < 3; i++) {
        uint8_t params[4];
        params[0] = 0x70;  /* Address L */
        params[1] = 0x00;  /* Address H */
        params[2] = 0x10 + i;
        params[3] = 0x20 + i;
        
        uint8_t packet[24];
        uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_REG_WRITE, params, 4);
        
        dxl_hal_mock_inject(mock_hal, packet, len);
        dxl_slave_process(&slave);
        tx_capture_len = 0;
    }
    
    /* Now Action */
    uint8_t action_pkt[16];
    uint16_t action_len = test_build_instruction_packet(action_pkt, 1, DXL_INST_ACTION, NULL, 0);
    
    dxl_hal_mock_inject(mock_hal, action_pkt, action_len);
    dxl_slave_process(&slave);
    
    /* Last reg write values should be written */
    TEST_ASSERT_EQUAL_HEX8(0x12, dxl_ct_read8(&control_table, 0x70));
    TEST_ASSERT_EQUAL_HEX8(0x22, dxl_ct_read8(&control_table, 0x71));
}

/*============================================================================*/
/* Status Return Level Tests                                                  */
/*============================================================================*/

void test_status_return_level_none(void)
{
    /* Set status return level to 0 (no status except ping) */
    dxl_slave_set_status_return_level(&slave, DXL_STATUS_RETURN_NONE);
    
    /* Write should not get response */
    uint8_t data[] = {0x55};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0xC0, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* No response */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);

    /* But data should be written */
    TEST_ASSERT_EQUAL_HEX8(0x55, dxl_ct_read8(&control_table, 0xC0));

    /* Read should also not get response at status return level 0 */
    tx_capture_len = 0;
    len = test_build_read_packet(packet, 1, 0xC0, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    
    /* Reset for ping test */
    tx_capture_len = 0;
    
    /* Ping should still respond */
    len = test_build_ping_packet(packet, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
}

void test_status_return_level_read_only(void)
{
    /* Set status return level to 1 (only for read) */
    dxl_slave_set_status_return_level(&slave, DXL_STATUS_RETURN_READ);
    
    /* Write should not get response */
    uint8_t data[] = {0x66};
    uint8_t packet[24];
    uint16_t len = test_build_write_packet(packet, 1, 0xD0, data, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    
    /* But read should respond */
    tx_capture_len = 0;
    len = test_build_read_packet(packet, 1, 0xD0, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
}

/*============================================================================*/
/* Bulk Read Tests                                                            */
/*============================================================================*/

void test_bulk_read_single_device(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0xA0, 0x11);
    dxl_ct_write8(&control_table, 0xA1, 0x22);
    
    /* Build bulk read packet for device 1 */
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0xA0};
    uint16_t lengths[] = {2};
    uint8_t packet[32];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x22, params[1]);
}

void test_bulk_read_not_in_list(void)
{
    /* Bulk read for devices 2, 3 - we are device 1 */
    uint8_t ids[] = {2, 3};
    uint16_t addresses[] = {0xA0, 0xA0};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[32];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should NOT respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_bulk_read_different_addresses(void)
{
    /* Write different data */
    dxl_ct_write8(&control_table, 0x50, 0xAA);
    dxl_ct_write8(&control_table, 0x60, 0xBB);
    
    /* Bulk read - device 1 reads from 0x50, device 2 reads from 0x60 */
    uint8_t ids[] = {1, 2};
    uint16_t addresses[] = {0x50, 0x60};
    uint16_t lengths[] = {1, 1};
    uint8_t packet[32];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond with data from 0x50 */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xAA, params[0]);
}

void test_bulk_read_different_lengths(void)
{
    /* Write test data at different addresses with different sizes */
    /* Address 0x40: 1 byte */
    dxl_ct_write8(&control_table, 0x40, 0x11);
    
    /* Address 0x50: 2 bytes */
    dxl_ct_write8(&control_table, 0x50, 0x22);
    dxl_ct_write8(&control_table, 0x51, 0x33);
    
    /* Address 0x60: 4 bytes */
    dxl_ct_write8(&control_table, 0x60, 0x44);
    dxl_ct_write8(&control_table, 0x61, 0x55);
    dxl_ct_write8(&control_table, 0x62, 0x66);
    dxl_ct_write8(&control_table, 0x63, 0x77);
    
    /* Bulk read with DIFFERENT LENGTHS per device:
       - Device 1: address 0x40, length 1
       - Device 2: address 0x50, length 2
       - Device 3: address 0x60, length 4
       We are device 1, should get 1 byte from 0x40 */
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0x40, 0x50, 0x60};
    uint16_t lengths[] = {1, 2, 4};  /* Different lengths! */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Device 1 should respond with 1 byte */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);  /* Only 1 byte for device 1 */
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);
}

void test_bulk_read_we_have_longer_length(void)
{
    /* Set up: We (device 1) read 4 bytes, others read 1 byte */
    dxl_ct_write32(&control_table, 0x70, 0xDEADBEEF);
    
    uint8_t ids[] = {2, 1, 3};  /* We're in the middle (position 1) */
    uint16_t addresses[] = {0x80, 0x70, 0x90};
    uint16_t lengths[] = {1, 4, 1};  /* We read 4 bytes */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT8(1, dxl_slave_get_responses_before(&slave));  /* Wait for 1 response */
    
    /* Simulate receiving 1 status response from preceding device */
    dxl_slave_notify_bus_response(&slave);
    TEST_ASSERT_TRUE(dxl_slave_should_send_deferred(&slave));
    
    /* Now send our deferred response */
    TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slave));
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    
    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, value);
}

void test_bulk_read_nonfirst_applies_own_return_delay(void)
{
    uint8_t ids[] = {2, 1, 3};
    uint16_t addresses[] = {0x80, 0x70, 0x90};
    uint16_t lengths[] = {1, 4, 1};
    uint8_t packet[48];
    uint16_t len;

    dxl_ct_write32(&control_table, 0x70, 0xDEADBEEF);
    mock_hal->delay_us = capture_delay_us;
    dxl_slave_set_return_delay(&slave, 20u);

    len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);

    advance_fake_time_us(200u);
    dxl_slave_notify_bus_response(&slave);
    TEST_ASSERT_TRUE(dxl_slave_should_send_deferred(&slave));
    TEST_ASSERT_TRUE(dxl_slave_send_deferred_response(&slave));

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));

    advance_fake_time_us(20u);
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, value);
}

void test_bulk_read_deferred_snoops_status_response(void)
{
    dxl_ct_write32(&control_table, 0x70, 0xDEADBEEF);

    uint8_t ids[] = {2, 1, 3};
    uint16_t addresses[] = {0x80, 0x70, 0x90};
    uint16_t lengths[] = {1, 4, 1};
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));

    uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t status[16];
    uint16_t status_len = test_build_instruction_packet(status, 2, DXL_INST_STATUS,
                                                        status_params, sizeof(status_params));
    dxl_hal_mock_inject(mock_hal, status, status_len);
    dxl_slave_process(&slave);

    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, value);
}

void test_bulk_read_timed_slot_deferred_response(void)
{
    dxl_slave_set_deferred_response_mode(&slave, DXL_DEFERRED_MODE_TIMED_SLOT);
    dxl_slave_set_deferred_slot_us(&slave, 20000u);
    dxl_ct_write32(&control_table, 0x70, 0xDEADBEEF);

    uint8_t ids[] = {2, 1, 3};
    uint16_t addresses[] = {0x80, 0x70, 0x90};
    uint16_t lengths[] = {1, 4, 1};
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(dxl_slave_should_send_deferred(&slave));

    advance_fake_time_us(20000u);
    dxl_slave_process(&slave);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);

    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(params[0], params[1]),
        DXL_MAKEWORD(params[2], params[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, value);
}

void test_bulk_read_timed_slot_deferred_stuffed_crc(void)
{
    dxl_slave_set_deferred_response_mode(&slave, DXL_DEFERRED_MODE_TIMED_SLOT);
    dxl_slave_set_deferred_slot_us(&slave, 20000u);
    dxl_ct_write8(&control_table, 0x70, 0xFF);
    dxl_ct_write8(&control_table, 0x71, 0xFF);
    dxl_ct_write8(&control_table, 0x72, 0xFD);
    dxl_ct_write8(&control_table, 0x73, 0x42);

    uint8_t ids[] = {2, 1};
    uint16_t addresses[] = {0x80, 0x70};
    uint16_t lengths[] = {1, 4};
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);

    advance_fake_time_us(20000u);
    dxl_slave_process(&slave);
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
    TEST_ASSERT_GREATER_THAN(11u + 4u, tx_capture_len);

    uint8_t unstuffed[64];
    memcpy(unstuffed, tx_capture, tx_capture_len);
    uint16_t unstuffed_len = dxl_remove_stuffing(unstuffed, tx_capture_len);
    TEST_ASSERT_LESS_THAN(tx_capture_len, unstuffed_len);

    uint16_t param_len;
    const uint8_t *params = test_get_status_params(unstuffed, &param_len);
    TEST_ASSERT_EQUAL_UINT16(4, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xFF, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFD, params[2]);
    TEST_ASSERT_EQUAL_HEX8(0x42, params[3]);
}

void test_bulk_read_3_bytes(void)
{
    /* Read 3 bytes (odd length) */
    dxl_ct_write8(&control_table, 0x74, 0xAA);
    dxl_ct_write8(&control_table, 0x75, 0xBB);
    dxl_ct_write8(&control_table, 0x76, 0xCC);
    
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0x74};
    uint16_t lengths[] = {3};
    uint8_t packet[32];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3, param_len);
    TEST_ASSERT_EQUAL_HEX8(0xAA, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0xBB, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0xCC, params[2]);
}

void test_bulk_read_5_bytes(void)
{
    /* Read 5 bytes (odd length > 4) */
    for (int i = 0; i < 5; i++) {
        dxl_ct_write8(&control_table, 0x78 + i, 0x10 + i);
    }
    
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0x78};
    uint16_t lengths[] = {5};
    uint8_t packet[32];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(5, param_len);
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x10 + i, params[i]);
    }
}

void test_bulk_read_mixed_odd_even(void)
{
    /* Mixed odd/even lengths: 1, 3, 2 bytes */
    dxl_ct_write8(&control_table, 0x7E, 0x11);  /* 1 byte for us */
    
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0x7E, 0x80, 0x84};
    uint16_t lengths[] = {1, 3, 2};  /* 1 odd, 3 odd, 2 even */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, params[0]);
}

void test_bulk_read_all_odd(void)
{
    /* All odd lengths: 1, 3, 5 bytes */
    dxl_ct_write8(&control_table, 0x88, 0x22);
    dxl_ct_write8(&control_table, 0x89, 0x33);
    dxl_ct_write8(&control_table, 0x8A, 0x44);
    
    uint8_t ids[] = {2, 1, 3};  /* We read 3 bytes, position 1 */
    uint16_t addresses[] = {0x90, 0x88, 0x94};
    uint16_t lengths[] = {1, 3, 5};  /* All odd */
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);  /* Simulate 1 response */
    dxl_slave_send_deferred_response(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3, param_len);
    TEST_ASSERT_EQUAL_HEX8(0x22, params[0]);
    TEST_ASSERT_EQUAL_HEX8(0x33, params[1]);
    TEST_ASSERT_EQUAL_HEX8(0x44, params[2]);
}

void test_bulk_read_large(void)
{
    /* Large lengths: 4, 8, 16 bytes - we read 8 */
    for (int i = 0; i < 8; i++) {
        dxl_ct_write8(&control_table, 0x98 + i, 0x60 + i);
    }
    
    uint8_t ids[] = {3, 1, 2};  /* We read 8 bytes, position 1 */
    uint16_t addresses[] = {0xA0, 0x98, 0xB0};
    uint16_t lengths[] = {4, 8, 16};
    uint8_t packet[48];
    uint16_t len = test_build_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);  /* Simulate 1 response from device 3 */
    dxl_slave_send_deferred_response(&slave);
    
    uint16_t param_len;
    const uint8_t *params = test_get_status_params(tx_capture, &param_len);
    TEST_ASSERT_EQUAL_UINT16(8, param_len);
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x60 + i, params[i]);
    }
}

/*============================================================================*/
/* Bulk Write Tests                                                           */
/*============================================================================*/

void test_bulk_write_single_device(void)
{
    /* Build bulk write packet for device 1 */
    uint8_t packet[48];
    uint8_t params[32];
    
    /* Bulk Write params: ID, Addr_L, Addr_H, Len_L, Len_H, Data... */
    params[0] = 1;          /* ID */
    params[1] = 0xB0;       /* Address L */
    params[2] = 0x00;       /* Address H */
    params[3] = 0x02;       /* Length L */
    params[4] = 0x00;       /* Length H */
    params[5] = 0xDE;       /* Data 1 */
    params[6] = 0xAD;       /* Data 2 */
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID, 
                                                  DXL_INST_BULK_WRITE, params, 7);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Check data was written */
    TEST_ASSERT_EQUAL_HEX8(0xDE, dxl_ct_read8(&control_table, 0xB0));
    TEST_ASSERT_EQUAL_HEX8(0xAD, dxl_ct_read8(&control_table, 0xB1));
    
    /* No response for bulk write */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_bulk_write_not_in_list(void)
{
    /* Preset value */
    dxl_ct_write8(&control_table, 0xB8, 0x00);
    
    /* Bulk write to device 2, we are device 1 */
    uint8_t packet[48];
    uint8_t params[16];
    
    params[0] = 2;          /* ID = 2 (not us) */
    params[1] = 0xB8;       /* Address L */
    params[2] = 0x00;       /* Address H */
    params[3] = 0x01;       /* Length L */
    params[4] = 0x00;       /* Length H */
    params[5] = 0xFF;       /* Data */
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, 6);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Our data should NOT be changed */
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_table, 0xB8));
}

void test_bulk_write_multiple_devices(void)
{
    /* Bulk write to devices 1 and 2, we are device 1 */
    uint8_t packet[64];
    uint8_t params[32];
    uint16_t offset = 0;
    
    /* Device 2 entry (we skip this) */
    params[offset++] = 2;       /* ID = 2 */
    params[offset++] = 0xC0;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x01;    /* Length L */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x22;    /* Data */
    
    /* Device 1 entry (us) */
    params[offset++] = 1;       /* ID = 1 */
    params[offset++] = 0xC0;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x02;    /* Length L */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x11;    /* Data 1 */
    params[offset++] = 0x12;    /* Data 2 */
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Our data should be written */
    TEST_ASSERT_EQUAL_HEX8(0x11, dxl_ct_read8(&control_table, 0xC0));
    TEST_ASSERT_EQUAL_HEX8(0x12, dxl_ct_read8(&control_table, 0xC1));
}

void test_bulk_write_different_lengths(void)
{
    /* Bulk write with DIFFERENT LENGTHS per device:
       - Device 2: 1 byte at 0xD0
       - Device 1 (us): 4 bytes at 0xD4
       - Device 3: 2 bytes at 0xD8
     */
    uint8_t packet[64];
    uint8_t params[48];
    uint16_t offset = 0;
    
    /* Device 2 entry: 1 byte */
    params[offset++] = 2;       /* ID */
    params[offset++] = 0xD0;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x01;    /* Length L = 1 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0xAA;    /* Data (1 byte) */
    
    /* Device 1 entry (us): 4 bytes */
    params[offset++] = 1;       /* ID */
    params[offset++] = 0xD4;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x04;    /* Length L = 4 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0xEF;    /* Data byte 0 */
    params[offset++] = 0xBE;    /* Data byte 1 */
    params[offset++] = 0xAD;    /* Data byte 2 */
    params[offset++] = 0xDE;    /* Data byte 3 = 0xDEADBEEF little-endian */
    
    /* Device 3 entry: 2 bytes */
    params[offset++] = 3;       /* ID */
    params[offset++] = 0xD8;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x02;    /* Length L = 2 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0xCC;    /* Data byte 0 */
    params[offset++] = 0xDD;    /* Data byte 1 */
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Our data (4 bytes) should be written correctly */
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, dxl_ct_read32(&control_table, 0xD4));
    
    /* No response for bulk write */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_bulk_write_we_have_shorter_length(void)
{
    /* We (device 1) write only 1 byte, while others write more */
    uint8_t packet[64];
    uint8_t params[48];
    uint16_t offset = 0;
    
    /* Device 1 (us): only 1 byte */
    params[offset++] = 1;       /* ID */
    params[offset++] = 0xE0;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x01;    /* Length L = 1 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x99;    /* Single data byte */
    
    /* Device 2: 4 bytes */
    params[offset++] = 2;       /* ID */
    params[offset++] = 0xE4;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x04;    /* Length L = 4 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x11;
    params[offset++] = 0x22;
    params[offset++] = 0x33;
    params[offset++] = 0x44;
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Only 1 byte at 0xE0 should be written */
    TEST_ASSERT_EQUAL_HEX8(0x99, dxl_ct_read8(&control_table, 0xE0));
    
    /* Address 0xE1 should NOT be affected (was 0x00) */
    TEST_ASSERT_EQUAL_HEX8(0x00, dxl_ct_read8(&control_table, 0xE1));
}

void test_bulk_write_3_bytes(void)
{
    uint8_t packet[48];
    uint8_t params[16];
    uint16_t offset = 0;
    
    params[offset++] = 1;       /* ID */
    params[offset++] = 0xE8;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x03;    /* Length L = 3 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0xAA;
    params[offset++] = 0xBB;
    params[offset++] = 0xCC;
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0xE8));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0xE9));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0xEA));
}

void test_bulk_write_5_bytes(void)
{
    uint8_t packet[48];
    uint8_t params[16];
    uint16_t offset = 0;
    
    params[offset++] = 1;       /* ID */
    params[offset++] = 0xEC;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x05;    /* Length L = 5 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x11;
    params[offset++] = 0x22;
    params[offset++] = 0x33;
    params[offset++] = 0x44;
    params[offset++] = 0x55;
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x11 * (i + 1), dxl_ct_read8(&control_table, 0xEC + i));
    }
}

void test_bulk_write_mixed_odd_even(void)
{
    /* Device 2 writes 1 byte, us (device 1) writes 3 bytes, device 3 writes 2 bytes */
    uint8_t packet[64];
    uint8_t params[32];
    uint16_t offset = 0;
    
    /* Device 2: 1 byte */
    params[offset++] = 2;
    params[offset++] = 0xF0;
    params[offset++] = 0x00;
    params[offset++] = 0x01;
    params[offset++] = 0x00;
    params[offset++] = 0x22;
    
    /* Device 1 (us): 3 bytes */
    params[offset++] = 1;
    params[offset++] = 0xF4;
    params[offset++] = 0x00;
    params[offset++] = 0x03;
    params[offset++] = 0x00;
    params[offset++] = 0xAA;
    params[offset++] = 0xBB;
    params[offset++] = 0xCC;
    
    /* Device 3: 2 bytes */
    params[offset++] = 3;
    params[offset++] = 0xF8;
    params[offset++] = 0x00;
    params[offset++] = 0x02;
    params[offset++] = 0x00;
    params[offset++] = 0x33;
    params[offset++] = 0x44;
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    TEST_ASSERT_EQUAL_HEX8(0xAA, dxl_ct_read8(&control_table, 0xF4));
    TEST_ASSERT_EQUAL_HEX8(0xBB, dxl_ct_read8(&control_table, 0xF5));
    TEST_ASSERT_EQUAL_HEX8(0xCC, dxl_ct_read8(&control_table, 0xF6));
}

void test_bulk_write_all_odd(void)
{
    /* All devices write odd lengths: 3, 5, 7 bytes - we write 5 */
    uint8_t packet[96];
    uint8_t params[48];
    uint16_t offset = 0;
    
    /* Device 2: 3 bytes at address 0x00 */
    params[offset++] = 2;       /* ID */
    params[offset++] = 0x00;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x03;    /* Length L = 3 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x21;
    params[offset++] = 0x22;
    params[offset++] = 0x23;
    
    /* Device 1 (us): 5 bytes at address 0x10 */
    params[offset++] = 1;       /* ID */
    params[offset++] = 0x10;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x05;    /* Length L = 5 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x11;
    params[offset++] = 0x12;
    params[offset++] = 0x13;
    params[offset++] = 0x14;
    params[offset++] = 0x15;
    
    /* Device 3: 7 bytes at address 0x20 */
    params[offset++] = 3;       /* ID */
    params[offset++] = 0x20;    /* Address L */
    params[offset++] = 0x00;    /* Address H */
    params[offset++] = 0x07;    /* Length L = 7 */
    params[offset++] = 0x00;    /* Length H */
    params[offset++] = 0x31;
    params[offset++] = 0x32;
    params[offset++] = 0x33;
    params[offset++] = 0x34;
    params[offset++] = 0x35;
    params[offset++] = 0x36;
    params[offset++] = 0x37;
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Verify our 5 bytes were written */
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x11 + i, dxl_ct_read8(&control_table, 0x10 + i));
    }
}

void test_bulk_write_large(void)
{
    /* Large lengths: 4, 8, 12 bytes - we write 8 */
    uint8_t packet[96];
    uint8_t params[48];
    uint16_t offset = 0;
    
    /* Device 2: 4 bytes */
    params[offset++] = 2;
    params[offset++] = 0x30;
    params[offset++] = 0x00;
    params[offset++] = 0x04;
    params[offset++] = 0x00;
    params[offset++] = 0x21;
    params[offset++] = 0x22;
    params[offset++] = 0x23;
    params[offset++] = 0x24;
    
    /* Device 1 (us): 8 bytes */
    params[offset++] = 1;
    params[offset++] = 0x40;
    params[offset++] = 0x00;
    params[offset++] = 0x08;
    params[offset++] = 0x00;
    for (int i = 0; i < 8; i++) {
        params[offset++] = 0x11 + i;
    }
    
    /* Device 3: 12 bytes */
    params[offset++] = 3;
    params[offset++] = 0x50;
    params[offset++] = 0x00;
    params[offset++] = 0x0C;
    params[offset++] = 0x00;
    for (int i = 0; i < 12; i++) {
        params[offset++] = 0x31 + i;
    }
    
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID,
                                                  DXL_INST_BULK_WRITE, params, offset);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Verify our 8 bytes were written */
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x11 + i, dxl_ct_read8(&control_table, 0x40 + i));
    }
}

/*============================================================================*/
/* Clear Instruction Tests                                                    */
/*============================================================================*/

void test_clear_instruction(void)
{
    /* Build Clear instruction packet
     * Parameters: Option (1), Reserved (4): 0x44 0x58 0x4C 0x22 = "DXL\"
     */
    uint8_t params[] = {0x01, 0x44, 0x58, 0x4C, 0x22};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, 1, DXL_INST_CLEAR, params, 5);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond with no error */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_clear_broadcast_no_response(void)
{
    /* Clear to broadcast should not respond */
    uint8_t params[] = {0x01, 0x44, 0x58, 0x4C, 0x22};
    uint8_t packet[24];
    uint16_t len = test_build_instruction_packet(packet, DXL_BROADCAST_ID, 
                                                  DXL_INST_CLEAR, params, 5);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should NOT respond (broadcast) */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

/*============================================================================*/
/* Fast Sync Read Tests                                                       */
/*============================================================================*/

void test_fast_sync_read_single_device(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0xC0, 0xAA);
    dxl_ct_write8(&control_table, 0xC1, 0xBB);
    
    /* Build fast sync read packet */
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xC0, 2, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    /* Validate combined response data */
    uint16_t data_len;
    uint8_t error, device_id;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(0, error);
    TEST_ASSERT_EQUAL_UINT8(1, device_id);
    TEST_ASSERT_EQUAL_UINT16(2, data_len);
    TEST_ASSERT_EQUAL_HEX8(0xAA, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xBB, data[1]);
}

void test_fast_sync_read_sets_alert_when_hardware_error_present(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x04);
    dxl_ct_write8(&control_table, 0xC0, 0xAA);
    dxl_ct_write8(&control_table, 0xC1, 0xBB);

    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xC0, 2, ids, 1);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    uint8_t error;
    uint8_t device_id;
    (void)test_get_fast_status_data(tx_capture, tx_capture_len, NULL, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_ALERT_BIT, error);
    TEST_ASSERT_EQUAL_UINT8(1, device_id);
}

void test_fast_sync_read_not_in_list(void)
{
    /* Fast sync read for devices 2, 3 - we are device 1 */
    uint8_t ids[] = {2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xC0, 2, ids, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should NOT respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_fast_sync_read_multiple_devices(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0xD0, 0x11);
    dxl_ct_write8(&control_table, 0xD1, 0x22);
    
    /* Fast sync read for devices 1, 2, 3 - we are device 1 (first in list) */
    uint8_t ids[] = {1, 2, 3};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xD0, 2, ids, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond (we're device 1) */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    /* Check position tracking */
    TEST_ASSERT_EQUAL_UINT8(0, slave.sync_position);  /* First in list */
    TEST_ASSERT_EQUAL_UINT8(3, slave.sync_total);     /* 3 devices total */
}

void test_fast_sync_nonfirst_ignores_return_delay_slot(void)
{
    uint8_t ids[] = {2, 1};
    uint8_t packet[32];
    uint8_t residue[32];
    const uint8_t first_data[] = {0xA5u, 0x5Au};
    uint16_t len;
    uint16_t bytes_before;
    uint16_t residue_len;
    uint16_t data_len;
    const uint8_t *data;

    dxl_ct_write8(&control_table, 0xD0, 0x11);
    dxl_ct_write8(&control_table, 0xD1, 0x22);
    mock_hal->delay_us = capture_delay_us;
    dxl_slave_set_return_delay(&slave, 20u);

    len = test_build_fast_sync_read_packet(packet, 0xD0, 2, ids, 2);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(slave.deferred_is_fast);
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);
    TEST_ASSERT_EQUAL_UINT8(0u, slave.return_delay_due_active);

    data = dxl_slave_get_deferred_data(&slave, &data_len);
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT16(6u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0u, data[data_len - 2u]);
    TEST_ASSERT_EQUAL_UINT8(0u, data[data_len - 1u]);

    bytes_before = slave.deferred_fast_bytes_before;
    residue_len = build_fast_first_response(residue, 2, first_data, 2, 2, 4);
    TEST_ASSERT_EQUAL_UINT16(bytes_before, residue_len);

    advance_fake_time_us(1u);
    dxl_hal_mock_inject(mock_hal, residue, residue_len);
    dxl_slave_process(&slave);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(1u, tx_capture_write_count);
    TEST_ASSERT_EQUAL_UINT32(0u, delay_us_call_count);

    data = test_get_deferred_fast_data(tx_capture,
                                       tx_capture_len,
                                       &data_len,
                                       NULL,
                                       NULL);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_HEX8(0x11u, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x22u, data[1]);
}

void test_fast_sync_read_3_bytes(void)
{
    /* Write 3 bytes */
    dxl_ct_write8(&control_table, 0xD4, 0xAA);
    dxl_ct_write8(&control_table, 0xD5, 0xBB);
    dxl_ct_write8(&control_table, 0xD6, 0xCC);
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xD4, 3, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(3, data_len);
    TEST_ASSERT_EQUAL_HEX8(0xAA, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xBB, data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xCC, data[2]);
}

void test_fast_sync_read_4_bytes(void)
{
    dxl_ct_write32(&control_table, 0xD8, 0xCAFEBABE);
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xD8, 4, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(4, data_len);
    
    uint32_t value = DXL_MAKEDWORD(
        DXL_MAKEWORD(data[0], data[1]),
        DXL_MAKEWORD(data[2], data[3])
    );
    TEST_ASSERT_EQUAL_HEX32(0xCAFEBABE, value);
}

void test_fast_sync_read_8_bytes(void)
{
    for (int i = 0; i < 8; i++) {
        dxl_ct_write8(&control_table, 0xDC + i, 0x70 + i);
    }
    
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xDC, 8, ids, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(8, data_len);
    for (int i = 0; i < 8; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x70 + i, data[i]);
    }
}

void test_fast_sync_read_rejects_length_larger_than_response_buffer(void)
{
    dxl_control_table_t oversized_control_table;
    uint8_t ids[] = {1};
    uint8_t packet[24];
    uint16_t len;

    memset(oversized_control_table_data,
           0xA5,
           sizeof(oversized_control_table_data));
    TEST_ASSERT_TRUE(dxl_ct_init(&oversized_control_table,
                                 oversized_control_table_data,
                                 sizeof(oversized_control_table_data)));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave,
                                                    &oversized_control_table));

    len = test_build_fast_sync_read_packet(
        packet, 0u, (uint16_t)(DXL_MAX_PARAM_SIZE + 1u), ids, 1u);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    /* Cannot fit the requested Fast slot: no truncated/misleading fragment. */
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));

}

void test_fast_sync_read_rejects_too_many_devices(void)
{
    uint8_t ids[DXL_FAST_MAX_DEVICES + 1u];
    uint8_t packet[DXL_MAX_PACKET_SIZE];
    uint16_t len;

    memset(ids, 2, sizeof(ids));
    ids[0] = slave.id;
    len = test_build_fast_sync_read_packet(packet,
                                           0u,
                                           1u,
                                           ids,
                                           (uint8_t)(DXL_FAST_MAX_DEVICES + 1u));

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_INT(1, event_count);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, last_event);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_sync_read_rejects_combined_length_overflow(void)
{
    uint8_t ids[] = {1u, 2u};
    uint8_t packet[32];
    uint16_t len;

    len = test_build_fast_sync_read_packet(packet,
                                           0u,
                                           UINT16_MAX,
                                           ids,
                                           2u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_INT(1, event_count);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, last_event);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

/*============================================================================*/
/* Fast Bulk Read Tests                                                       */
/*============================================================================*/

void test_fast_bulk_read_single_device(void)
{
    /* Write test data */
    dxl_ct_write8(&control_table, 0xE0, 0xCC);
    dxl_ct_write8(&control_table, 0xE1, 0xDD);
    dxl_ct_write8(&control_table, 0xE2, 0xEE);
    
    /* Build fast bulk read packet for device 1 */
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0xE0};
    uint16_t lengths[] = {3};
    uint8_t packet[32];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    /* Validate combined response */
    uint16_t data_len;
    uint8_t error, device_id;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(0, error);
    TEST_ASSERT_EQUAL_UINT8(1, device_id);
    TEST_ASSERT_EQUAL_UINT16(3, data_len);
    TEST_ASSERT_EQUAL_HEX8(0xCC, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0xDD, data[1]);
    TEST_ASSERT_EQUAL_HEX8(0xEE, data[2]);
}

void test_fast_bulk_read_sets_alert_when_hardware_error_present(void)
{
    dxl_ct_write8(&control_table, DXL_ADDR_HARDWARE_ERROR, 0x08);
    dxl_ct_write8(&control_table, 0xE0, 0xCC);
    dxl_ct_write8(&control_table, 0xE1, 0xDD);
    dxl_ct_write8(&control_table, 0xE2, 0xEE);

    uint8_t ids[] = {1};
    uint16_t addresses[] = {0xE0};
    uint16_t lengths[] = {3};
    uint8_t packet[32];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    uint8_t error;
    uint8_t device_id;
    (void)test_get_fast_status_data(tx_capture, tx_capture_len, NULL, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_ALERT_BIT, error);
    TEST_ASSERT_EQUAL_UINT8(1, device_id);
}

void test_fast_bulk_read_not_in_list(void)
{
    /* Fast bulk read for devices 2, 3 - we are device 1 */
    uint8_t ids[] = {2, 3};
    uint16_t addresses[] = {0xE0, 0xE0};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[32];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 2);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should NOT respond */
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
}

void test_fast_bulk_read_different_addresses(void)
{
    /* Write different data to different addresses */
    dxl_ct_write8(&control_table, 0x10, 0x11);
    dxl_ct_write8(&control_table, 0x20, 0x22);
    dxl_ct_write8(&control_table, 0x30, 0x33);
    
    /* Fast bulk read - each device reads from different address
       We (device 1) will read from 0x10 */
    uint8_t ids[] = {1, 2, 3};
    uint16_t addresses[] = {0x10, 0x20, 0x30};
    uint16_t lengths[] = {1, 1, 1};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* Should respond with our data (from 0x10) */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t data_len;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(1, data_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, data[0]);  /* Data from address 0x10 */
}

void test_fast_bulk_read_different_lengths(void)
{
    /* Write test data with different sizes */
    dxl_ct_write8(&control_table, 0x14, 0xAA);           /* 1 byte for device 2 */
    dxl_ct_write16(&control_table, 0x18, 0xBEEF);        /* 2 bytes for us (device 1) */
    dxl_ct_write32(&control_table, 0x1C, 0xCAFEBABE);    /* 4 bytes for device 3 */
    
    /* Fast bulk read with DIFFERENT LENGTHS:
       - Device 2: 1 byte from 0x14
       - Device 1 (us): 2 bytes from 0x18, position 1
       - Device 3: 4 bytes from 0x1C */
    uint8_t ids[] = {2, 1, 3};
    uint16_t addresses[] = {0x14, 0x18, 0x1C};
    uint16_t lengths[] = {1, 2, 4};  /* Different lengths! */
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);  /* Simulate 1 response from device 2 */
    dxl_slave_send_deferred_response(&slave);
    
    /* Device 1 should respond with 2 bytes from 0x18 */
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    
    uint16_t data_len;
    const uint8_t *data = test_get_deferred_fast_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(2, data_len);  /* 2 bytes for us */
    
    uint16_t value = DXL_MAKEWORD(data[0], data[1]);
    TEST_ASSERT_EQUAL_HEX16(0xBEEF, value);
}

void test_fast_bulk_read_3_bytes(void)
{
    dxl_ct_write8(&control_table, 0xE4, 0x11);
    dxl_ct_write8(&control_table, 0xE5, 0x22);
    dxl_ct_write8(&control_table, 0xE6, 0x33);
    
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0xE4};
    uint16_t lengths[] = {3};
    uint8_t packet[32];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_fast_status_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(3, data_len);
    TEST_ASSERT_EQUAL_HEX8(0x11, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x22, data[1]);
    TEST_ASSERT_EQUAL_HEX8(0x33, data[2]);
}

void test_fast_bulk_read_mixed_all_odd(void)
{
    /* All odd lengths: 3, 5, 7 - we read 5, position 1 */
    for (int i = 0; i < 5; i++) {
        dxl_ct_write8(&control_table, 0xE8 + i, 0x40 + i);
    }
    
    uint8_t ids[] = {2, 1, 3};
    uint16_t addresses[] = {0xF0, 0xE8, 0xF8};
    uint16_t lengths[] = {3, 5, 7};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);  /* Simulate 1 response from device 2 */
    dxl_slave_send_deferred_response(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_deferred_fast_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(5, data_len);
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x40 + i, data[i]);
    }
}

void test_fast_bulk_read_large(void)
{
    /* Large lengths: 8, 12, 16 - we read 12, position 1 */
    for (int i = 0; i < 12; i++) {
        dxl_ct_write8(&control_table, 0x20 + i, 0x80 + i);
    }
    
    uint8_t ids[] = {3, 1, 2};
    uint16_t addresses[] = {0x00, 0x20, 0x40};
    uint16_t lengths[] = {8, 12, 16};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 3);
    
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);
    
    /* We're not first, so response is deferred */
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    dxl_slave_notify_bus_response(&slave);  /* Simulate 1 response from device 3 */
    dxl_slave_send_deferred_response(&slave);
    
    uint16_t data_len;
    const uint8_t *data = test_get_deferred_fast_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(12, data_len);
    for (int i = 0; i < 12; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x80 + i, data[i]);
    }
}

void test_fast_bulk_read_rejects_length_larger_than_response_buffer(void)
{
    dxl_control_table_t oversized_control_table;
    uint8_t ids[] = {1};
    uint16_t addresses[] = {0u};
    uint16_t lengths[] = {(uint16_t)(DXL_MAX_PARAM_SIZE + 1u)};
    uint8_t packet[32];
    uint16_t len;

    memset(oversized_control_table_data,
           0x5A,
           sizeof(oversized_control_table_data));
    TEST_ASSERT_TRUE(dxl_ct_init(&oversized_control_table,
                                 oversized_control_table_data,
                                 sizeof(oversized_control_table_data)));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave,
                                                    &oversized_control_table));

    len = test_build_fast_bulk_read_packet(packet,
                                           ids,
                                           addresses,
                                           lengths,
                                           1u);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    /* Cannot fit the requested Fast slot: no truncated/misleading fragment. */
    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));

}

void test_fast_bulk_read_rejects_too_many_devices(void)
{
    uint8_t ids[DXL_FAST_MAX_DEVICES + 1u];
    uint16_t addresses[DXL_FAST_MAX_DEVICES + 1u];
    uint16_t lengths[DXL_FAST_MAX_DEVICES + 1u];
    uint8_t packet[DXL_MAX_PACKET_SIZE];
    uint16_t len;

    for (uint16_t i = 0u; i < DXL_FAST_MAX_DEVICES + 1u; i++) {
        ids[i] = i == 0u ? slave.id : 2u;
        addresses[i] = 0u;
        lengths[i] = 1u;
    }
    len = test_build_fast_bulk_read_packet(
        packet,
        ids,
        addresses,
        lengths,
        (uint8_t)(DXL_FAST_MAX_DEVICES + 1u));

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_INT(1, event_count);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, last_event);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_bulk_read_rejects_combined_length_overflow(void)
{
    uint8_t ids[] = {1u, 2u};
    uint16_t addresses[] = {0u, 0u};
    uint16_t lengths[] = {1u, UINT16_MAX};
    uint8_t packet[32];
    uint16_t len;

    len = test_build_fast_bulk_read_packet(packet,
                                           ids,
                                           addresses,
                                           lengths,
                                           2u);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_INT(1, event_count);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, last_event);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_bulk_read_rejects_partial_device_entry(void)
{
    uint8_t params[] = {1u, 0u, 0u, 1u, 0u, 0xA5u};
    uint8_t packet[32];
    uint16_t len;

    len = test_build_instruction_packet(packet,
                                        DXL_BROADCAST_ID,
                                        DXL_INST_FAST_BULK_READ,
                                        params,
                                        sizeof(params));

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0u, tx_capture_len);
    TEST_ASSERT_EQUAL_INT(1, event_count);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, last_event);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_bulk_deferred_timeout_cancels_and_next_ping_works(void)
{
    dxl_ct_write8(&control_table, 0xE8, 0x11);
    dxl_ct_write8(&control_table, 0xE9, 0x22);

    uint8_t ids[] = {2, 1};
    uint16_t addresses[] = {0xE8, 0xE8};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(slave.deferred_is_fast);
    TEST_ASSERT_TRUE((slave.deferred_fast_bytes_before) > 0u);
    TEST_ASSERT_EQUAL_UINT32(0, dxl_slave_get_fast_residue_timeout_count(&slave));

    advance_fake_time_us(DXL_FAST_RESIDUE_TIMEOUT_US + 1u);
    tx_capture_len = 0;
    len = test_build_ping_packet(packet, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(slave.deferred_is_fast);
    TEST_ASSERT_EQUAL_UINT16(0, slave.deferred_fast_bytes_before);
    TEST_ASSERT_EQUAL_UINT16(0, slave.fast_discard_bytes);
    TEST_ASSERT_EQUAL_UINT32(1, dxl_slave_get_fast_residue_timeout_count(&slave));
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_fast_bulk_deferred_bytes_before_timeout_send_response(void)
{
    dxl_ct_write8(&control_table, 0xE8, 0x40);
    dxl_ct_write8(&control_table, 0xE9, 0x41);

    uint8_t ids[] = {2, 1};
    uint16_t addresses[] = {0xE8, 0xE8};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    uint16_t bytes_before = slave.deferred_fast_bytes_before;
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE((bytes_before) > 0u);
    TEST_ASSERT_TRUE((bytes_before) <= 32u);

    uint8_t residue[32];
    const uint8_t first_data[] = {0xA5, 0x5A};
    uint16_t residue_len = build_fast_first_response(residue, 2, first_data, 2, 2, 4);
    TEST_ASSERT_EQUAL_UINT16(bytes_before, residue_len);
    advance_fake_time_us(DXL_FAST_RESIDUE_TIMEOUT_US - 1u);
    tx_capture_len = 0;
    dxl_hal_mock_inject(mock_hal, residue, bytes_before);
    dxl_slave_process(&slave);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_EQUAL_UINT32(0, dxl_slave_get_fast_residue_timeout_count(&slave));

    uint16_t data_len;
    const uint8_t *data = test_get_deferred_fast_data(tx_capture, tx_capture_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(2, data_len);
    TEST_ASSERT_EQUAL_HEX8(0x40, data[0]);
    TEST_ASSERT_EQUAL_HEX8(0x41, data[1]);
}

void test_fast_bulk_deferred_invalid_snooped_crc_drops_response(void)
{
    dxl_ct_write8(&control_table, 0xE8, 0x40);
    dxl_ct_write8(&control_table, 0xE9, 0x41);

    uint8_t ids[] = {2, 1};
    uint16_t addresses[] = {0xE8, 0xE8};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    uint16_t bytes_before = slave.deferred_fast_bytes_before;
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));

    uint8_t residue[32];
    const uint8_t first_data[] = {0xA5, 0x5A};
    uint16_t residue_len = build_fast_first_response(residue, 2, first_data, 2, 2, 4);
    TEST_ASSERT_EQUAL_UINT16(bytes_before, residue_len);
    residue[residue_len - 1u] ^= 0x01u;

    tx_capture_len = 0;
    dxl_hal_mock_inject(mock_hal, residue, bytes_before);
    dxl_slave_process(&slave);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0, tx_capture_len);
    TEST_ASSERT_EQUAL_UINT32(1, slave.fast_chain_validation_error_count);
}

void test_fast_bulk_first_responder_does_not_discard_next_ping(void)
{
    dxl_ct_write8(&control_table, 0xE8, 0x55);
    dxl_ct_write8(&control_table, 0xE9, 0x66);

    uint8_t ids[] = {1, 2};
    uint16_t addresses[] = {0xE8, 0xE8};
    uint16_t lengths[] = {2, 2};
    uint8_t packet[48];
    uint16_t len = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_EQUAL_UINT16(0, slave.fast_discard_bytes);
    TEST_ASSERT_FALSE(slave.deferred_is_fast);

    tx_capture_len = 0;
    len = test_build_ping_packet(packet, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_EQUAL_UINT16(0, slave.fast_discard_bytes);
    TEST_ASSERT_FALSE(slave.deferred_is_fast);
    TEST_ASSERT_EQUAL_UINT32(0, dxl_slave_get_fast_residue_timeout_count(&slave));
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

void test_fast_sync_deferred_timeout_cancels_and_next_ping_works(void)
{
    dxl_ct_write8(&control_table, 0xD8, 0xAA);
    dxl_ct_write8(&control_table, 0xD9, 0xBB);

    uint8_t ids[] = {2, 1};
    uint8_t packet[48];
    uint16_t len = test_build_fast_sync_read_packet(packet, 0xD8, 2, ids, 2);

    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(slave.deferred_is_fast);
    TEST_ASSERT_TRUE((slave.deferred_fast_bytes_before) > 0u);

    advance_fake_time_us(DXL_FAST_RESIDUE_TIMEOUT_US + 1u);
    tx_capture_len = 0;
    len = test_build_ping_packet(packet, 1);
    dxl_hal_mock_inject(mock_hal, packet, len);
    dxl_slave_process(&slave);

    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(slave.deferred_is_fast);
    TEST_ASSERT_EQUAL_UINT32(1, dxl_slave_get_fast_residue_timeout_count(&slave));
    TEST_ASSERT_GREATER_THAN(0, tx_capture_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(tx_capture, tx_capture_len, 1, DXL_ERR_NONE));
}

/*============================================================================*/
/* e-Manual Official Example Validation                                       */
/*============================================================================*/

/*
 * These tests reproduce the exact byte sequences from the official
 * Dynamixel Protocol 2.0 e-Manual and verify our output matches.
 * https://emanual.robotis.com/docs/en/dxl/protocol2/
 */

void test_emanual_fast_sync_read(void)
{
    /*
     * e-Manual Fast Sync Read example:
     *   ID3(XC330-T288): Present Position(132, 0x0084, 4B) = 166 (0x000000A6)
     *   ID7(XC330-T288): Present Position(132, 0x0084, 4B) = 2079 (0x0000081F)
     *   ID4(XC330-T288): Present Position(132, 0x0084, 4B) = 1023 (0x000003FF)
     *
     * Instruction packet (from e-Manual):
     *   FF FF FD 00 FE 0A 00 8A 84 00 04 00 03 07 04 20 F2
     *
     * ID3 status (first device, from e-Manual):
     *   FF FF FD 00 FE 19 00 55 00 03 A6 00 00 00 84 08
     */

    /* Reconfigure slave as ID=3 (first device in the e-Manual example) */
    slave.id = 3;
    dxl_ct_write8(&control_table, DXL_ADDR_ID, 3);

    /* Write Present Position = 166 at address 132 */
    dxl_ct_write32(&control_table, 132, 166);

    /* --- Verify instruction packet matches e-Manual --- */
    uint8_t ids[] = {3, 7, 4};
    uint8_t pkt[32];
    uint16_t pkt_len = test_build_fast_sync_read_packet(pkt, 132, 4, ids, 3);

    const uint8_t emanual_inst[] = {
        0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x0A, 0x00, 0x8A,
        0x84, 0x00, 0x04, 0x00, 0x03, 0x07, 0x04, 0x20, 0xF2
    };
    TEST_ASSERT_EQUAL_UINT16(sizeof(emanual_inst), pkt_len);
    TEST_ASSERT_EQUAL_MEMORY(emanual_inst, pkt, sizeof(emanual_inst));

    /* --- Process and verify status response matches e-Manual --- */
    dxl_hal_mock_inject(mock_hal, pkt, pkt_len);
    dxl_slave_process(&slave);

    const uint8_t emanual_status[] = {
        0xFF, 0xFF, 0xFD, 0x00,  /* header */
        0xFE,                    /* packet ID = broadcast */
        0x19, 0x00,              /* length = 25 (covers ALL 3 devices) */
        0x55,                    /* instruction = status */
        0x00,                    /* error = none */
        0x03,                    /* device ID = 3 */
        0xA6, 0x00, 0x00, 0x00,  /* data = 166 */
        0x84, 0x08               /* inner CRC (running CRC from header) */
    };

    TEST_ASSERT_EQUAL_UINT16(sizeof(emanual_status), tx_capture_len);
    for (uint16_t i = 0; i < sizeof(emanual_status); i++) {
        TEST_ASSERT_EQUAL_HEX8(emanual_status[i], tx_capture[i]);
    }
}

void test_emanual_fast_bulk_read(void)
{
    /*
     * e-Manual Fast Bulk Read example:
     *   ID3(XC330-T288): Present Position(132, 0x0084, 4B) = 166 (0x000000A6)
     *   ID7(XC330-T288): Present PWM(124, 0x007C, 2B)     = 421 (0x01A5)
     *   ID4(XC330-T288): Present Temperature(146, 0x0092, 1B) = 31 (0x1F)
     *
     * Instruction packet (from e-Manual):
     *   FF FF FD 00 FE 12 00 9A
     *   03 84 00 04 00
     *   07 7C 00 02 00
     *   04 92 00 01 00
     *   20 F2
     *
     * ID3 status (first device, from e-Manual):
     *   FF FF FD 00 FE 14 00 55 00 03 A6 00 00 00 67 A4
     */

    /* Reconfigure slave as ID=3 (first device in the e-Manual example) */
    slave.id = 3;
    dxl_ct_write8(&control_table, DXL_ADDR_ID, 3);

    /* Write Present Position = 166 at address 132 */
    dxl_ct_write32(&control_table, 132, 166);

    /* --- Verify instruction packet structure (e-Manual has CRC typo) --- */
    uint8_t ids[] = {3, 7, 4};
    uint16_t addresses[] = {132, 124, 146};
    uint16_t lengths[] = {4, 2, 1};
    uint8_t pkt[48];
    uint16_t pkt_len = test_build_fast_bulk_read_packet(pkt, ids, addresses, lengths, 3);

    /* e-Manual shows CRC=0x20,0xF2 but that's a typo (same CRC as the
       Fast Sync Read example).  Our CRC and real hardware both produce
       0xDA,0x2D for this packet.  Verify body bytes match the e-Manual
       exactly, and CRC matches our own computation. */
    const uint8_t emanual_body[] = {
        0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x12, 0x00, 0x9A,
        0x03, 0x84, 0x00, 0x04, 0x00,
        0x07, 0x7C, 0x00, 0x02, 0x00,
        0x04, 0x92, 0x00, 0x01, 0x00,
    };
    TEST_ASSERT_EQUAL_UINT16(sizeof(emanual_body) + 2, pkt_len);
    TEST_ASSERT_EQUAL_MEMORY(emanual_body, pkt, sizeof(emanual_body));
    /* Verify CRC is self-consistent */
    uint16_t inst_crc = dxl_crc16_calc(0, pkt, pkt_len - 2);
    TEST_ASSERT_EQUAL_HEX8(inst_crc & 0xFF, pkt[pkt_len - 2]);
    TEST_ASSERT_EQUAL_HEX8((inst_crc >> 8) & 0xFF, pkt[pkt_len - 1]);

    /* --- Process and verify status response matches e-Manual --- */
    dxl_hal_mock_inject(mock_hal, pkt, pkt_len);
    dxl_slave_process(&slave);

    /*
     * Key difference from Fast Sync Read: the Length field is 0x14 (20),
     * NOT 0x19 (25), because devices have different data lengths (4+2+1=7).
     * This also changes the inner CRC to 0xA467.
     */
    const uint8_t emanual_status[] = {
        0xFF, 0xFF, 0xFD, 0x00,  /* header */
        0xFE,                    /* packet ID = broadcast */
        0x14, 0x00,              /* length = 20 (4+2+1 data + 4*3 overhead + 1) */
        0x55,                    /* instruction = status */
        0x00,                    /* error = none */
        0x03,                    /* device ID = 3 */
        0xA6, 0x00, 0x00, 0x00,  /* data = 166 */
        0x67, 0xA4               /* inner CRC (different from sync read due to Length) */
    };

    TEST_ASSERT_EQUAL_UINT16(sizeof(emanual_status), tx_capture_len);
    for (uint16_t i = 0; i < sizeof(emanual_status); i++) {
        TEST_ASSERT_EQUAL_HEX8(emanual_status[i], tx_capture[i]);
    }
}

/*============================================================================*/
/* Main                                                                       */
/*============================================================================*/

int main(void)
{
    UNITY_BEGIN();
    
    /* Ping tests */
    RUN_TEST(test_ping_response);
    RUN_TEST(test_ping_broadcast_response);
    RUN_TEST(test_ping_wrong_id_no_response);

    /* Hardware error alert bit tests */
    RUN_TEST(test_status_no_alert_when_hardware_error_clear);
    RUN_TEST(test_status_sets_alert_when_hardware_error_present);
    RUN_TEST(test_status_preserves_error_number_with_alert);
    RUN_TEST(test_status_no_alert_without_control_table);
    RUN_TEST(test_status_uses_single_write_even_with_write_stream);
    RUN_TEST(test_status_single_write_with_byte_stuffing);
    RUN_TEST(test_status_blocking_transport_flushes_and_returns_rx);
    RUN_TEST(test_status_async_transport_does_not_flush_or_force_rx);
    RUN_TEST(test_return_delay_schedules_status_without_busy_wait);
    
    /* Read tests */
    RUN_TEST(test_read_single_byte);
    RUN_TEST(test_read_multiple_bytes);
    RUN_TEST(test_read_indirect_data_refreshes_shadow);
    RUN_TEST(test_read_uses_registered_view_before_read_callback);
    RUN_TEST(test_read_falls_back_when_registered_view_length_mismatches);
    RUN_TEST(test_read_broadcast_no_response);
    RUN_TEST(test_read_3_bytes);
    RUN_TEST(test_read_5_bytes);
    RUN_TEST(test_read_6_bytes);
    RUN_TEST(test_read_8_bytes);
    RUN_TEST(test_read_16_bytes);
    
    /* Write tests */
    RUN_TEST(test_write_single_byte);
    RUN_TEST(test_write_multiple_bytes);
    RUN_TEST(test_write_broadcast_no_response);
    RUN_TEST(test_write_3_bytes);
    RUN_TEST(test_write_5_bytes);
    RUN_TEST(test_write_6_bytes);
    RUN_TEST(test_write_8_bytes);
    RUN_TEST(test_write_16_bytes);
    
    /* Reg Write / Action tests */
    RUN_TEST(test_reg_write_then_action);
    RUN_TEST(test_reg_write_1_byte);
    RUN_TEST(test_reg_write_3_bytes);
    RUN_TEST(test_reg_write_4_bytes);
    RUN_TEST(test_reg_write_8_bytes);
    
    /* Factory Reset tests */
    RUN_TEST(test_factory_reset_prepare_success_precedes_status_and_post);
    RUN_TEST(test_factory_reset_addressed_waits_for_async_status_tx);
    RUN_TEST(test_factory_reset_broadcast_waits_for_active_async_tx);
    RUN_TEST(test_factory_reset_prepare_failure_reports_error_without_post);
    RUN_TEST(test_factory_reset_rejects_pending_side_effect_before_prepare);
    RUN_TEST(test_factory_reset_without_prepare_preserves_legacy_post);
    RUN_TEST(test_factory_reset_all);
    RUN_TEST(test_factory_reset_except_id);
    RUN_TEST(test_factory_reset_broadcast_no_response);
    
    /* Reboot tests */
    RUN_TEST(test_lifecycle_rejects_before_ack_and_preserves_accepted_intent);
    RUN_TEST(test_reboot_instruction);
    RUN_TEST(test_reboot_addressed_waits_for_async_status_tx);
    RUN_TEST(test_reboot_broadcast_waits_for_active_async_tx);
    RUN_TEST(test_reboot_rejects_pending_side_effect_conflict);
    RUN_TEST(test_reboot_broadcast_no_response);

    /* Bootloader Entry tests */
    RUN_TEST(test_bootloader_entry_instruction);
    RUN_TEST(test_bootloader_entry_missing_callback_fails);
    RUN_TEST(test_bootloader_entry_rejects_pending_side_effect_conflict);
    RUN_TEST(test_bootloader_entry_params_rejected);
    RUN_TEST(test_bootloader_entry_broadcast_ignored);
    
    /* Error response tests */
    RUN_TEST(test_invalid_instruction_returns_error);
    RUN_TEST(test_action_without_pending_reg_write);
    
    /* 16-bit and 32-bit tests */
    RUN_TEST(test_read_16bit_value);
    RUN_TEST(test_write_16bit_value);
    RUN_TEST(test_read_32bit_value);
    RUN_TEST(test_write_32bit_value);
    
    /* Edge case tests */
    RUN_TEST(test_read_zero_length);
    RUN_TEST(test_write_max_data);
    RUN_TEST(test_sync_write_large_data);
    RUN_TEST(test_consecutive_writes_same_address);
    RUN_TEST(test_reg_write_overwrite);
    
    /* Sync Write tests */
    RUN_TEST(test_sync_write_single_device);
    RUN_TEST(test_sync_write_multiple_devices);
    RUN_TEST(test_sync_write_not_in_list);
    RUN_TEST(test_sync_write_1_byte);
    RUN_TEST(test_sync_write_3_bytes);
    RUN_TEST(test_sync_write_4_bytes);
    RUN_TEST(test_sync_write_8_bytes);
    
    /* Sync Read tests */
    RUN_TEST(test_sync_read_single_device);
    RUN_TEST(test_sync_read_deferred_sets_alert_when_hardware_error_present);
    RUN_TEST(test_sync_read_deferred_snoops_status_response);
    RUN_TEST(test_sync_read_nonfirst_applies_own_return_delay);
    RUN_TEST(test_sync_read_timed_slot_deferred_response);
    RUN_TEST(test_sync_read_not_in_list);
    RUN_TEST(test_sync_read_3_bytes);
    RUN_TEST(test_sync_read_5_bytes);
    RUN_TEST(test_sync_read_8_bytes);
    
    /* Bulk Read tests */
    RUN_TEST(test_bulk_read_single_device);
    RUN_TEST(test_bulk_read_not_in_list);
    RUN_TEST(test_bulk_read_different_addresses);
    RUN_TEST(test_bulk_read_different_lengths);
    RUN_TEST(test_bulk_read_we_have_longer_length);
    RUN_TEST(test_bulk_read_nonfirst_applies_own_return_delay);
    RUN_TEST(test_bulk_read_deferred_snoops_status_response);
    RUN_TEST(test_bulk_read_timed_slot_deferred_response);
    RUN_TEST(test_bulk_read_timed_slot_deferred_stuffed_crc);
    RUN_TEST(test_bulk_read_3_bytes);
    RUN_TEST(test_bulk_read_5_bytes);
    RUN_TEST(test_bulk_read_mixed_odd_even);
    RUN_TEST(test_bulk_read_all_odd);
    RUN_TEST(test_bulk_read_large);
    
    /* Bulk Write tests */
    RUN_TEST(test_bulk_write_single_device);
    RUN_TEST(test_bulk_write_not_in_list);
    RUN_TEST(test_bulk_write_multiple_devices);
    RUN_TEST(test_bulk_write_different_lengths);
    RUN_TEST(test_bulk_write_we_have_shorter_length);
    RUN_TEST(test_bulk_write_3_bytes);
    RUN_TEST(test_bulk_write_5_bytes);
    RUN_TEST(test_bulk_write_mixed_odd_even);
    RUN_TEST(test_bulk_write_all_odd);
    RUN_TEST(test_bulk_write_large);
    
    /* Clear instruction tests */
    RUN_TEST(test_clear_instruction);
    RUN_TEST(test_clear_broadcast_no_response);
    
    /* Fast Sync Read tests */
    RUN_TEST(test_fast_sync_read_single_device);
    RUN_TEST(test_fast_sync_read_sets_alert_when_hardware_error_present);
    RUN_TEST(test_fast_sync_read_not_in_list);
    RUN_TEST(test_fast_sync_read_multiple_devices);
    RUN_TEST(test_fast_sync_nonfirst_ignores_return_delay_slot);
    RUN_TEST(test_fast_sync_read_3_bytes);
    RUN_TEST(test_fast_sync_read_4_bytes);
    RUN_TEST(test_fast_sync_read_8_bytes);
    RUN_TEST(test_fast_sync_read_rejects_length_larger_than_response_buffer);
    RUN_TEST(test_fast_sync_read_rejects_too_many_devices);
    RUN_TEST(test_fast_sync_read_rejects_combined_length_overflow);
    
    /* Fast Bulk Read tests */
    RUN_TEST(test_fast_bulk_read_single_device);
    RUN_TEST(test_fast_bulk_read_sets_alert_when_hardware_error_present);
    RUN_TEST(test_fast_bulk_read_not_in_list);
    RUN_TEST(test_fast_bulk_read_different_addresses);
    RUN_TEST(test_fast_bulk_read_different_lengths);
    RUN_TEST(test_fast_bulk_read_3_bytes);
    RUN_TEST(test_fast_bulk_read_mixed_all_odd);
    RUN_TEST(test_fast_bulk_read_large);
    RUN_TEST(test_fast_bulk_read_rejects_length_larger_than_response_buffer);
    RUN_TEST(test_fast_bulk_read_rejects_too_many_devices);
    RUN_TEST(test_fast_bulk_read_rejects_combined_length_overflow);
    RUN_TEST(test_fast_bulk_read_rejects_partial_device_entry);
    RUN_TEST(test_fast_bulk_deferred_timeout_cancels_and_next_ping_works);
    RUN_TEST(test_fast_bulk_deferred_bytes_before_timeout_send_response);
    RUN_TEST(test_fast_bulk_deferred_invalid_snooped_crc_drops_response);
    RUN_TEST(test_fast_bulk_first_responder_does_not_discard_next_ping);
    RUN_TEST(test_fast_sync_deferred_timeout_cancels_and_next_ping_works);
    
    /* Status return level tests */
    RUN_TEST(test_status_return_level_none);
    RUN_TEST(test_status_return_level_read_only);
    
    /* e-Manual official example validation */
    RUN_TEST(test_emanual_fast_sync_read);
    RUN_TEST(test_emanual_fast_bulk_read);
    
    return UNITY_END();
}
