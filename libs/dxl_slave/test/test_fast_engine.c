#include "unity.h"
#include "dxl_slave.h"
#include "test_utils.h"

#include <string.h>

typedef struct {
    uint8_t rx[DXL_MAX_PACKET_SIZE];
    uint16_t rx_len;
    uint16_t rx_tail;
    uint16_t rx_view_count;
    uint16_t rx_read_count;
    uint8_t tx[DXL_TX_BUFFER_SIZE];
    uint16_t tx_len;
    uint16_t tx_copy_count;
    uint16_t tx_view_count;
    const uint8_t *tx_view_ptr;
    uint16_t tx_stream_count;
    const uint8_t *tx_stream_payload_ptr;
    uint16_t tx_stream_payload_len;
} fast_hal_ctx_t;

static dxl_slave_t slave;
static dxl_hal_t hal;
static dxl_control_table_t ct;
static uint8_t ct_data[DXL_MAX_PARAM_SIZE];
static uint8_t ct_access[DXL_MAX_PARAM_SIZE];
static dxl_ct_indirect_map_entry_t indirect_map[64];
static fast_hal_ctx_t fast_hal;
static uint32_t fast_time_us;
static uint32_t status_cycle_now;
static uint32_t status_cycle_step;
static uint16_t notify_count;
static uint16_t notify_address;
static uint16_t notify_length;
static uint16_t notify_tx_len_at_callback;
static uint16_t fast_view_release_count;
static uint16_t fast_view_callback_count;
static uint16_t fast_view_copy_count;
static uint16_t fast_view_copy_last_offset;
static uint16_t fast_view_copy_last_length;
static uint16_t write_event_count;
static uint8_t write_event_packet_id;
static uint8_t write_event_instruction;
static uint16_t write_event_param_length;
static uint16_t reboot_count;
static uint16_t bootloader_entry_count;
static uint16_t reset_prepare_count;
static uint16_t reset_post_count;
static uint16_t reset_prepare_tx_len;
static uint8_t reset_prepare_option;
static uint8_t reset_post_option;
static uint8_t reset_prepare_result;
static bool fast_tx_busy;
static bool fast_tx_start_success;

static void load_rx(const uint8_t *packet, uint16_t length)
{
    memcpy(fast_hal.rx, packet, length);
    fast_hal.rx_len = length;
    fast_hal.rx_tail = 0u;
    fast_hal.tx_len = 0u;
}

static void set_access(uint16_t address, uint16_t length, uint8_t access)
{
    for (uint16_t i = 0u; i < length; i++) {
        ct_access[address + i] = access;
    }
}

static void hal_set_direction(dxl_hal_t *h, dxl_dir_t dir)
{
    (void)h;
    (void)dir;
}

static uint16_t hal_read(dxl_hal_t *h, uint8_t *buffer, uint16_t length)
{
    uint16_t count;
    (void)h;
    ++fast_hal.rx_read_count;
    count = hal.rx_pending(&hal);
    if (length > count) {
        length = count;
    }
    memcpy(buffer, &fast_hal.rx[fast_hal.rx_tail], length);
    fast_hal.rx_tail = (uint16_t)(fast_hal.rx_tail + length);
    return length;
}

static uint16_t hal_write(dxl_hal_t *h, const uint8_t *buffer, uint16_t length)
{
    (void)h;
    if (length > sizeof(fast_hal.tx)) {
        return 0u;
    }
    memcpy(fast_hal.tx, buffer, length);
    fast_hal.tx_len = length;
    return length;
}

static uint16_t hal_available(dxl_hal_t *h)
{
    (void)h;
    return hal.rx_pending(&hal);
}

static uint32_t hal_time_us(dxl_hal_t *h)
{
    (void)h;
    return fast_time_us;
}

static uint32_t status_cycle_now_cb(void *user)
{
    (void)user;
    status_cycle_now += status_cycle_step;
    return status_cycle_now;
}

static uint16_t hal_rx_pending(dxl_hal_t *h)
{
    (void)h;
    return (uint16_t)(fast_hal.rx_len - fast_hal.rx_tail);
}

static uint16_t hal_rx_peek(dxl_hal_t *h, uint16_t offset, uint8_t *buffer, uint16_t length)
{
    uint16_t pending;
    (void)h;
    pending = hal_rx_pending(h);
    if (offset >= pending) {
        return 0u;
    }
    if (length > (uint16_t)(pending - offset)) {
        length = (uint16_t)(pending - offset);
    }
    memcpy(buffer, &fast_hal.rx[fast_hal.rx_tail + offset], length);
    return length;
}

static uint16_t hal_rx_view(dxl_hal_t *h, uint16_t offset, const uint8_t **data, uint16_t length)
{
    uint16_t pending;
    (void)h;
    if (data == NULL) {
        return 0u;
    }
    *data = NULL;
    pending = hal_rx_pending(h);
    if (offset >= pending) {
        return 0u;
    }
    if (length > (uint16_t)(pending - offset)) {
        length = (uint16_t)(pending - offset);
    }
    *data = &fast_hal.rx[fast_hal.rx_tail + offset];
    fast_hal.rx_view_count++;
    return length;
}

static bool hal_rx_consume(dxl_hal_t *h, uint16_t length)
{
    uint16_t pending;
    (void)h;
    pending = hal_rx_pending(h);
    if (length > pending) {
        return false;
    }
    fast_hal.rx_tail = (uint16_t)(fast_hal.rx_tail + length);
    return true;
}

static bool hal_tx_start_copy(dxl_hal_t *h, const uint8_t *buffer, uint16_t length)
{
    fast_hal.tx_copy_count++;
    if (!fast_tx_start_success) {
        return false;
    }
    return hal_write(h, buffer, length) == length;
}

static bool hal_tx_start_view(dxl_hal_t *h, const uint8_t *buffer, uint16_t length)
{
    fast_hal.tx_view_count++;
    if (h->tx_start_async) fast_tx_busy = true;
    fast_hal.tx_view_ptr = buffer;
    return hal_write(h, buffer, length) == length;
}

static bool hal_tx_busy(dxl_hal_t *h)
{
    (void)h;
    return fast_tx_busy;
}

static void fast_reboot_cb(dxl_slave_t *s)
{
    (void)s;
    reboot_count++;
}

static void fast_bootloader_entry_cb(dxl_slave_t *s)
{
    (void)s;
    bootloader_entry_count++;
}

static uint8_t fast_reset_prepare_cb(dxl_slave_t *s, uint8_t option)
{
    (void)s;
    reset_prepare_count++;
    reset_prepare_option = option;
    reset_prepare_tx_len = fast_hal.tx_len;
    return reset_prepare_result;
}

static void fast_reset_post_cb(dxl_slave_t *s, uint8_t option)
{
    (void)s;
    reset_post_count++;
    reset_post_option = option;
}

static bool hal_tx_start_streaming(dxl_hal_t *h,
                                   const uint8_t *prefix,
                                   uint16_t prefix_length,
                                   const uint8_t *payload,
                                   uint16_t payload_length,
                                   uint16_t payload_prefill_length,
                                   uint16_t patch_length,
                                   uint16_t *payload_tail_offset,
                                   uint16_t *patch_offset)
{
    uint16_t total;
    (void)h;

    total = (uint16_t)(prefix_length + payload_length + patch_length);
    if (prefix == NULL ||
        (payload_length > 0u && payload == NULL) ||
        payload_prefill_length > payload_length ||
        total > sizeof(fast_hal.tx)) {
        return false;
    }

    fast_hal.tx_stream_count++;
    fast_hal.tx_stream_payload_ptr = payload;
    fast_hal.tx_stream_payload_len = payload_length;
    fast_hal.tx_len = total;
    memcpy(fast_hal.tx, prefix, prefix_length);
    if (payload_prefill_length > 0u) {
        memcpy(&fast_hal.tx[prefix_length], payload, payload_prefill_length);
    }
    if (payload_length > payload_prefill_length) {
        memset(&fast_hal.tx[prefix_length + payload_prefill_length],
               0,
               (uint16_t)(payload_length - payload_prefill_length));
    }
    memset(&fast_hal.tx[prefix_length + payload_length], 0, patch_length);

    if (payload_tail_offset != NULL) {
        *payload_tail_offset = (uint16_t)(prefix_length + payload_prefill_length);
    }
    if (patch_offset != NULL) {
        *patch_offset = (uint16_t)(prefix_length + payload_length);
    }
    return true;
}

static bool hal_tx_patch(dxl_hal_t *h, uint16_t offset, const uint8_t *data, uint16_t length)
{
    (void)h;
    if (data == NULL || (uint32_t)offset + length > sizeof(fast_hal.tx)) {
        return false;
    }
    memcpy(&fast_hal.tx[offset], data, length);
    return true;
}

static int16_t test_read_cb(uint16_t address, uint8_t *data, uint16_t length, void *user_data)
{
    (void)address;
    (void)user_data;
    if (data == NULL || length == 0u) {
        return -1;
    }
    memset(data, 0x66, length);
    return (int16_t)length;
}

static bool test_partial_fast_read_cb(dxl_slave_t *s,
                                      uint16_t address,
                                      uint16_t length,
                                      const uint8_t **data_ptr,
                                      void *user_data)
{
    (void)s;
    (void)user_data;
    if (data_ptr == NULL || address != 130u || length != 2u) {
        return false;
    }
    *data_ptr = &ct_data[130];
    return true;
}

static void test_fast_view_release_cb(void *user_data)
{
    (void)user_data;
    fast_view_release_count++;
}

static bool test_releasable_fast_read_view_cb(dxl_slave_t *s,
                                              uint16_t address,
                                              uint16_t length,
                                              uint8_t status_error,
                                              dxl_fast_read_view_t *view,
                                              void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = &ct_data[130];
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                  DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX;
    view->release_cb = test_fast_view_release_cb;
    view->release_user_data = NULL;
    return true;
}

static bool test_releasable_unstable_fast_read_view_cb(dxl_slave_t *s,
                                                       uint16_t address,
                                                       uint16_t length,
                                                       uint8_t status_error,
                                                       dxl_fast_read_view_t *view,
                                                       void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = &ct_data[130];
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
    view->release_cb = test_fast_view_release_cb;
    view->release_user_data = NULL;
    return true;
}

static bool test_stable_no_release_fast_read_view_cb(dxl_slave_t *s,
                                                     uint16_t address,
                                                     uint16_t length,
                                                     uint8_t status_error,
                                                     dxl_fast_read_view_t *view,
                                                     void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = &ct_data[130];
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                  DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX;
    view->release_cb = NULL;
    view->release_user_data = NULL;
    return true;
}

static bool test_capture_stable_fast_read_view_cb(dxl_slave_t *s,
                                                  uint16_t address,
                                                  uint16_t length,
                                                  uint8_t status_error,
                                                  dxl_fast_read_view_t *view,
                                                  void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = &ct_data[130];
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                  DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
    view->release_cb = test_fast_view_release_cb;
    view->release_user_data = NULL;
    return true;
}

static bool test_capture_stable_no_release_fast_read_view_cb(dxl_slave_t *s,
                                                             uint16_t address,
                                                             uint16_t length,
                                                             uint8_t status_error,
                                                             dxl_fast_read_view_t *view,
                                                             void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = &ct_data[130];
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                  DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
    view->release_cb = NULL;
    view->release_user_data = NULL;
    return true;
}

static bool test_chunked_fast_read_view_copy_cb(uint16_t offset,
                                                uint8_t *data,
                                                uint16_t length,
                                                void *user_data)
{
    (void)user_data;
    if (data == NULL || (uint32_t)offset + length > 52u) {
        return false;
    }

    fast_view_copy_count++;
    fast_view_copy_last_offset = offset;
    fast_view_copy_last_length = length;
    memcpy(data, &ct_data[130u + offset], length);
    return true;
}

static bool test_chunked_capture_fast_read_view_cb(dxl_slave_t *s,
                                                   uint16_t address,
                                                   uint16_t length,
                                                   uint8_t status_error,
                                                   dxl_fast_read_view_t *view,
                                                   void *user_data)
{
    (void)s;
    (void)status_error;
    (void)user_data;
    if (view == NULL || address != 130u || length != 52u) {
        return false;
    }

    fast_view_callback_count++;
    view->data = NULL;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                  DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
    view->release_cb = test_fast_view_release_cb;
    view->release_user_data = NULL;
    view->copy_cb = test_chunked_fast_read_view_copy_cb;
    view->copy_user_data = NULL;
    return true;
}

static void test_notify_cb(uint16_t address, uint16_t length, void *user_data)
{
    (void)user_data;
    notify_count++;
    notify_address = address;
    notify_length = length;
}

static void test_write_event_cb(dxl_slave_t *s,
                                dxl_event_t event,
                                const dxl_packet_t *packet)
{
    (void)s;
    if (event != DXL_EVENT_WRITE_REQUEST || packet == NULL) {
        return;
    }
    write_event_count++;
    write_event_packet_id = packet->data[DXL_PKT_ID];
    write_event_instruction = packet->data[DXL_PKT_INSTRUCTION];
    write_event_param_length = packet->param_length;
}

static void test_fast_write_notify_cb(dxl_slave_t *s, uint16_t address, uint16_t length, void *user_data)
{
    (void)s;
    (void)user_data;
    notify_count++;
    notify_address = address;
    notify_length = length;
    notify_tx_len_at_callback = fast_hal.tx_len;
}

static dxl_dispatch_decision_t defer_normal_read_policy(dxl_slave_t *s,
                                                        dxl_dispatch_context_t context,
                                                        uint8_t packet_id,
                                                        uint8_t instruction,
                                                        const uint8_t *packet,
                                                        uint16_t packet_length,
                                                        uint16_t total_length,
                                                        void *user_data)
{
    (void)s;
    (void)packet_id;
    (void)packet;
    (void)packet_length;
    (void)total_length;
    (void)user_data;

    if (context == DXL_DISPATCH_CONTEXT_REALTIME &&
        instruction == DXL_INST_READ) {
        return DXL_DISPATCH_DECISION_DEFER;
    }
    return DXL_DISPATCH_DECISION_ALLOW;
}

static dxl_dispatch_decision_t defer_non_fast_policy(dxl_slave_t *s,
                                                     dxl_dispatch_context_t context,
                                                     uint8_t packet_id,
                                                     uint8_t instruction,
                                                     const uint8_t *packet,
                                                     uint16_t packet_length,
                                                     uint16_t total_length,
                                                     void *user_data)
{
    (void)s;
    (void)packet_id;
    (void)packet;
    (void)packet_length;
    (void)total_length;
    (void)user_data;

    if (context != DXL_DISPATCH_CONTEXT_REALTIME) {
        return DXL_DISPATCH_DECISION_ALLOW;
    }
    return (instruction == DXL_INST_FAST_SYNC_READ ||
            instruction == DXL_INST_FAST_BULK_READ ||
            instruction == DXL_INST_FAST_SYNC_OPT) ?
           DXL_DISPATCH_DECISION_ALLOW :
           DXL_DISPATCH_DECISION_DEFER;
}

static void setup_fast_fixture(void)
{
    memset(&slave, 0, sizeof(slave));
    memset(&hal, 0, sizeof(hal));
    memset(&ct, 0, sizeof(ct));
    memset(&fast_hal, 0, sizeof(fast_hal));
    memset(ct_access, DXL_ACCESS_NONE, sizeof(ct_access));
    memset(indirect_map, 0, sizeof(indirect_map));
    notify_count = 0u;
    notify_address = 0u;
    notify_length = 0u;
    notify_tx_len_at_callback = 0u;
    fast_view_release_count = 0u;
    fast_view_callback_count = 0u;
    fast_view_copy_count = 0u;
    fast_view_copy_last_offset = 0u;
    fast_view_copy_last_length = 0u;
    write_event_count = 0u;
    write_event_packet_id = 0u;
    write_event_instruction = 0u;
    write_event_param_length = 0u;
    reboot_count = 0u;
    bootloader_entry_count = 0u;
    reset_prepare_count = 0u;
    reset_post_count = 0u;
    reset_prepare_tx_len = 0u;
    reset_prepare_option = 0u;
    reset_post_option = 0u;
    reset_prepare_result = DXL_ERR_NONE;
    fast_tx_busy = false;
    fast_tx_start_success = true;
    fast_time_us = 0u;
    status_cycle_now = 0u;
    status_cycle_step = 0u;

    dxl_hal_init_struct(&hal);
    hal.set_direction = hal_set_direction;
    hal.read = hal_read;
    hal.write = hal_write;
    hal.available = hal_available;
    hal.get_time_us = hal_time_us;
    hal.rx_pending = hal_rx_pending;
    hal.rx_peek = hal_rx_peek;
    hal.rx_view = hal_rx_view;
    hal.rx_consume = hal_rx_consume;
    hal.tx_start_copy = hal_tx_start_copy;

    TEST_ASSERT_TRUE(dxl_ct_init(&ct, ct_data, sizeof(ct_data)));
    set_access(0u, sizeof(ct_access), DXL_ACCESS_RW);
    dxl_ct_set_access_map(&ct, ct_access);

    TEST_ASSERT_TRUE(dxl_slave_init(&slave, 1u, 0x4267u, 27u));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, &hal));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &ct));
    dxl_slave_set_return_delay(&slave, 0u);
    dxl_slave_set_status_return_level(&slave, DXL_STATUS_RETURN_ALL);
}

void test_fast_engine_default_return_delay_is_zero(void)
{
    dxl_slave_t local_slave;
    TEST_ASSERT_TRUE(dxl_slave_init(&local_slave, 1u, 0x1234u, 1u));
    TEST_ASSERT_EQUAL_UINT16(0u, local_slave.return_delay_us);
}

void test_fast_engine_reboot_waits_for_delayed_status(void)
{
    uint8_t packet[32];
    uint16_t length;

    dxl_slave_set_return_delay(&slave, 500u);
    dxl_slave_set_reboot_callback(&slave, fast_reboot_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_REBOOT,
                                           NULL,
                                           0u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);

    fast_time_us += 500u;
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reboot_count);
}

void test_fast_engine_reboot_waits_for_async_tx_complete(void)
{
    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_REBOOT;
    dxl_slave_set_reboot_callback(&slave, fast_reboot_cb);
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;

    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_FALSE(dxl_slave_side_effect_ready(&slave));
    dxl_slave_process_deferred_side_effects(&slave);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);

    fast_tx_busy = false;
    TEST_ASSERT_TRUE(dxl_slave_side_effect_ready(&slave));
    dxl_slave_process_deferred_side_effects(&slave);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT16(1u, reboot_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_execute_count);

    dxl_slave_process_deferred_side_effects(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, reboot_count);
}

static uint8_t lifecycle_busy(const dxl_slave_t *s, uint8_t instruction)
{
    (void)s;
    if (instruction != DXL_INST_REBOOT && instruction != DXL_INST_BOOTLOADER_ENTRY)
        return DXL_ERR_INSTRUCTION;
    return DXL_ERR_RESULT_FAIL;
}

void test_fast_lifecycle_rejects_before_success(void)
{
    const uint8_t instructions[] = {DXL_INST_REBOOT, DXL_INST_BOOTLOADER_ENTRY};
    uint8_t packet[32];
    slave.lifecycle_ready_cb = lifecycle_busy;
    dxl_slave_set_reboot_callback(&slave, fast_reboot_cb);
    dxl_slave_set_bootloader_entry_callback(&slave, fast_bootloader_entry_cb);
    for (unsigned i = 0; i < sizeof(instructions); ++i) {
        uint16_t length = test_build_instruction_packet(packet, 1u, instructions[i], NULL, 0u);
        fast_hal.tx_len = 0;
        load_rx(packet, length);
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
        TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_RESULT_FAIL));
        TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
        TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);
        TEST_ASSERT_EQUAL_UINT16(0u, bootloader_entry_count);
    }
}

/* A boot request needs an explicit reply even on a write-silent device.
 * Exercise direct dispatch and dispatch with a packet observer installed. */
void test_lifecycle_status_return_policy(void)
{
    const uint8_t ops[] = {DXL_INST_BOOTLOADER_ENTRY, DXL_INST_FACTORY_RESET, DXL_INST_REBOOT};
    const uint8_t effects[] = {DXL_SIDE_EFFECT_BOOTLOADER_ENTRY,
                               DXL_SIDE_EFFECT_FACTORY_RESET, DXL_SIDE_EFFECT_REBOOT};
    uint8_t packet[32];

    for (unsigned observer = 0; observer < 2u; ++observer) {
        for (unsigned i = 0; i < sizeof(ops); ++i) {
            setup_fast_fixture();
            dxl_slave_set_status_return_level(&slave, DXL_STATUS_RETURN_NONE);
            dxl_slave_set_bootloader_entry_callback(&slave, fast_bootloader_entry_cb);
            dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
            if (observer) dxl_slave_set_event_callback(&slave, test_write_event_cb, NULL);
            uint16_t length = test_build_instruction_packet(packet, 1u, ops[i], NULL, 0u);
            load_rx(packet, length);
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
            if (ops[i] == DXL_INST_BOOTLOADER_ENTRY) {
                TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len,
                                                             1u, DXL_ERR_NONE));
            } else {
                TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
            }
            TEST_ASSERT_EQUAL_UINT8(effects[i], slave.pending_side_effect);
            TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_schedule_count);
            TEST_ASSERT_EQUAL_UINT16(ops[i] == DXL_INST_FACTORY_RESET, reset_prepare_count);
        }
    }
}

void test_fast_engine_reboot_rejects_pending_side_effect_conflict(void)
{
    uint8_t packet[32];
    uint16_t length;

    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_FACTORY_RESET;
    slave.pending_reset_option = DXL_RESET_EXCEPT_ID;
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    dxl_slave_set_reboot_callback(&slave, fast_reboot_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_REBOOT,
                                           NULL,
                                           0u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_FACTORY_RESET,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID,
                           slave.pending_reset_option);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_fast_engine_reboot_broadcast_waits_for_active_async_tx(void)
{
    uint8_t packet[32];
    uint16_t length;

    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    dxl_slave_set_reboot_callback(&slave, fast_reboot_cb);
    length = test_build_instruction_packet(packet,
                                           DXL_BROADCAST_ID,
                                           DXL_INST_REBOOT,
                                           NULL,
                                           0u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(0u, reboot_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));

    fast_tx_busy = false;
    dxl_slave_process_deferred_side_effects(&slave);

    TEST_ASSERT_EQUAL_UINT16(1u, reboot_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
}

void test_fast_engine_bootloader_rejects_pending_side_effect_conflict(void)
{
    uint8_t packet[32];
    uint16_t length;

    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_REBOOT;
    slave.pending_reset_option = 0x5au;
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    dxl_slave_set_bootloader_entry_callback(&slave,
                                            fast_bootloader_entry_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_BOOTLOADER_ENTRY,
                                           NULL,
                                           0u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_REBOOT,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(0x5au, slave.pending_reset_option);
    TEST_ASSERT_EQUAL_UINT16(0u, bootloader_entry_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_fast_engine_factory_reset_rejects_pending_side_effect_before_prepare(void)
{
    uint8_t params[] = {DXL_RESET_ALL};
    uint8_t packet[32];
    uint16_t length;

    slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_BOOTLOADER_ENTRY;
    slave.pending_reset_option = 0xa5u;
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_FACTORY_RESET,
                                           params,
                                           1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_EQUAL_HEX8(DXL_SIDE_EFFECT_BOOTLOADER_ENTRY,
                           slave.pending_side_effect);
    TEST_ASSERT_EQUAL_HEX8(0xa5u, slave.pending_reset_option);
    TEST_ASSERT_EQUAL_UINT16(0u, reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(0u, reset_post_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_replace_count);
}

void test_fast_engine_factory_reset_prepare_success_schedules_post(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID};
    uint8_t packet[32];
    uint16_t length;

    dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_FACTORY_RESET,
                                           params,
                                           1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_prepare_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID, reset_prepare_option);
    TEST_ASSERT_EQUAL_UINT16(0u, reset_prepare_tx_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, reset_post_count);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID, reset_post_option);
}

void test_fast_engine_factory_reset_prepare_failure_has_no_post(void)
{
    uint8_t params[] = {DXL_RESET_ALL};
    uint8_t packet[32];
    uint16_t length;

    reset_prepare_result = DXL_ERR_RESULT_FAIL;
    dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_FACTORY_RESET,
                                           params,
                                           1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_prepare_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_RESULT_FAIL));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, reset_post_count);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, reset_post_count);
}

void test_fast_engine_factory_reset_without_prepare_preserves_post(void)
{
    uint8_t params[] = {DXL_RESET_EXCEPT_ID_BAUD};
    uint8_t packet[32];
    uint16_t length;

    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_FACTORY_RESET,
                                           params,
                                           1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, reset_prepare_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_NONE));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_side_effect(&slave));

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE,
                      dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_EXCEPT_ID_BAUD, reset_post_option);
}

void test_streaming_factory_reset_prepare_is_not_retried_after_tx_failure(void)
{
    uint8_t params[] = {DXL_RESET_ALL};
    uint8_t packet[32];
    uint16_t length;

    fast_tx_start_success = false;
    dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    length = test_build_instruction_packet(packet,
                                           1u,
                                           DXL_INST_FACTORY_RESET,
                                           params,
                                           1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL_UINT16(length,
                             dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(1u, reset_post_count);
    TEST_ASSERT_EQUAL_HEX8(DXL_RESET_ALL, reset_post_option);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_schedule_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.side_effect_execute_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);

    TEST_ASSERT_EQUAL_UINT16(0u,
                             dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(1u, reset_post_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_side_effect(&slave));
}

void setUp(void)
{
    setup_fast_fixture();
}

void tearDown(void)
{
}

void test_fast_engine_ping(void)
{
    uint8_t packet[32];
    uint16_t length = test_build_ping_packet(packet, 1u);

    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(fast_hal.rx_view_count > 0u);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

static void test_ping_payload_is_stuffed_and_crc_covers_wire_bytes(void)
{
    uint8_t packet[32];
    const uint8_t payload[] = {0xffu, 0xffu, 0xfdu, 0xfdu};
    slave.model_number = 0xffffu;
    slave.firmware_version = 0xfdu;
    load_rx(packet, test_build_ping_packet(packet, 1u));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(DXL_MIN_STATUS_PACKET_SIZE + sizeof(payload), fast_hal.tx_len);
    TEST_ASSERT_EQUAL_MEMORY(payload, fast_hal.tx + DXL_PKT_STATUS_PARAM0, sizeof(payload));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_engine_normal_read_uses_generic_status_path(void)
{
    uint8_t packet[32];
    uint16_t length = test_build_read_packet(packet, 1u, 100u, 4u);

    hal.tx_start_view = hal_tx_start_view;
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(fast_hal.rx_view_count > 0u);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_view_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_engine_stuffed_request_falls_back_unconsumed(void)
{
    uint8_t packet[32];
    const uint8_t data[3] = { 0xffu, 0xffu, 0xfdu };
    uint16_t length = test_build_write_packet(packet, 1u, 100u, data, sizeof(data));
    uint16_t crc;

    length = dxl_add_stuffing(packet, length);
    crc = dxl_crc16_calc(0u, packet, (uint16_t)(length - 2u));
    packet[length - 2u] = DXL_LOBYTE(crc);
    packet[length - 1u] = DXL_HIBYTE(crc);

    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_FALLBACK, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(length, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
}

void test_fast_hold_short_partial_packet_expires(void)
{
    const uint8_t partial[] = {
        DXL_HEADER_0,
        DXL_HEADER_1,
        DXL_HEADER_2,
        DXL_RESERVED,
        1u,
        0x07u,
    };

    load_rx(partial, sizeof(partial));
    TEST_ASSERT_TRUE(dxl_slave_should_hold_for_fast_packet(&slave, hal_rx_pending(&hal), 32u));
    fast_time_us += DXL_FAST_RESIDUE_TIMEOUT_US - 1u;
    TEST_ASSERT_TRUE(dxl_slave_should_hold_for_fast_packet(&slave, hal_rx_pending(&hal), 32u));
    fast_time_us += 2u;
    TEST_ASSERT_FALSE(dxl_slave_should_hold_for_fast_packet(&slave, hal_rx_pending(&hal), 32u));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_slave_get_fast_residue_timeout_count(&slave));
}

void test_fast_hold_valid_partial_packet_expires(void)
{
    uint8_t packet[32];
    uint16_t length = test_build_read_packet(packet, 1u, 100u, 2u);

    TEST_ASSERT_TRUE(length > 1u);
    load_rx(packet, (uint16_t)(length - 1u));
    TEST_ASSERT_TRUE(dxl_slave_should_hold_for_fast_packet(&slave, hal_rx_pending(&hal), 32u));
    fast_time_us += DXL_FAST_RESIDUE_TIMEOUT_US + 1u;
    TEST_ASSERT_FALSE(dxl_slave_should_hold_for_fast_packet(&slave, hal_rx_pending(&hal), 32u));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_slave_get_fast_residue_timeout_count(&slave));
}

void test_fast_engine_short_partial_packet_expires_to_fallback(void)
{
    const uint8_t partial[] = {
        DXL_HEADER_0,
        DXL_HEADER_1,
        DXL_HEADER_2,
        DXL_RESERVED,
        1u,
        0x07u,
    };

    load_rx(partial, sizeof(partial));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING, dxl_slave_process_fast(&slave, 32u));
    fast_time_us += DXL_FAST_RESIDUE_TIMEOUT_US + 1u;
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_FALLBACK, dxl_slave_process_fast(&slave, 32u));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_slave_get_fast_residue_timeout_count(&slave));
    TEST_ASSERT_EQUAL_UINT16(sizeof(partial), hal_rx_pending(&hal));
}

void test_fast_engine_valid_partial_packet_expires_to_fallback(void)
{
    uint8_t packet[32];
    uint16_t length = test_build_read_packet(packet, 1u, 100u, 2u);

    TEST_ASSERT_TRUE(length > 1u);
    load_rx(packet, (uint16_t)(length - 1u));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING, dxl_slave_process_fast(&slave, 32u));
    fast_time_us += DXL_FAST_RESIDUE_TIMEOUT_US + 1u;
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_FALLBACK, dxl_slave_process_fast(&slave, 32u));
    TEST_ASSERT_EQUAL_UINT32(1u, dxl_slave_get_fast_residue_timeout_count(&slave));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(length - 1u), hal_rx_pending(&hal));
}

void test_fast_engine_direct_read(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    ct_data[100] = 0x11u;
    ct_data[101] = 0x22u;
    length = test_build_read_packet(packet, 1u, 100u, 2u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x11u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x22u, params[1]);
}

void test_fast_engine_sync_read_direct(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    ct_data[120] = 0x31u;
    ct_data[121] = 0x32u;
    length = test_build_sync_read_packet(packet, 120u, 2u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x31u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x32u, params[1]);
}

void test_fast_engine_bulk_read_direct(void)
{
    uint8_t ids[] = {1u};
    uint16_t addresses[] = {122u};
    uint16_t lengths[] = {3u};
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    ct_data[122] = 0x41u;
    ct_data[123] = 0x42u;
    ct_data[124] = 0x43u;
    length = test_build_bulk_read_packet(packet, ids, addresses, lengths, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(3u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x41u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x42u, params[1]);
    TEST_ASSERT_EQUAL_UINT8(0x43u, params[2]);
}

void test_fast_engine_fast_sync_read_direct(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x51u;
    ct_data[131] = 0x52u;
    length = test_build_fast_sync_read_packet(packet, 130u, 2u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x51u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x52u, data[1]);
}

void test_fast_engine_fast_sync_read_rejects_too_many_devices(void)
{
    uint8_t ids[DXL_FAST_MAX_DEVICES + 1u];
    uint8_t packet[DXL_MAX_PACKET_SIZE];
    uint16_t length;

    memset(ids, 2, sizeof(ids));
    ids[0] = slave.id;
    length = test_build_fast_sync_read_packet(
        packet,
        0u,
        1u,
        ids,
        (uint8_t)(DXL_FAST_MAX_DEVICES + 1u));
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, DXL_MAX_PACKET_SIZE));
    TEST_ASSERT_EQUAL_UINT16(length, fast_hal.rx_tail);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_engine_fast_read_window_serves_subrange_before_custom_read_cb(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x51u;
    ct_data[131] = 0x52u;
    ct_data[132] = 0x53u;
    ct_data[133] = 0x54u;
    dxl_ct_set_read_callback(&ct, test_read_cb, NULL);
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         130u,
                                                         4u,
                                                         &ct_data[130],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING));
    length = test_build_fast_sync_read_packet(packet, 131u, 2u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x52u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x53u, data[1]);
}

void test_fast_engine_fast_read_window_miss_uses_normal_path(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x51u;
    ct_data[131] = 0x52u;
    dxl_ct_set_read_callback(&ct, test_read_cb, NULL);
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         130u,
                                                         2u,
                                                         &ct_data[130],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING));
    length = test_build_fast_sync_read_packet(packet, 132u, 2u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x66u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x66u, data[1]);
}

void test_fast_engine_mutable_fast_read_window_uses_complete_packet_tx(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[96];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0x20u + i);
    }
    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         130u,
                                                         52u,
                                                         &ct_data[130],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING));
    length = test_build_fast_sync_read_packet(packet, 130u, 52u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(52u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x20u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x53u, data[51]);
}

void test_fast_engine_stable_fast_read_window_uses_complete_packet_tx(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[96];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0x70u + i);
    }
    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         130u,
                                                         52u,
                                                         &ct_data[130],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                                                         DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX));
    length = test_build_fast_sync_read_packet(packet, 130u, 52u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(52u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x70u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0xa3u, data[51]);
}

void test_fast_engine_releases_stable_fast_read_view_after_complete_packet_tx(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[96];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0xb0u + i);
    }
    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    dxl_slave_set_fast_unstuffed_read_view_callback(&slave,
                                                    test_releasable_fast_read_view_cb,
                                                    NULL);
    length = test_build_fast_sync_read_packet(packet, 130u, 52u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(52u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0xb0u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0xe3u, data[51]);
}

void test_fast_engine_indirect_fast_read_uses_stable_source_window(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[96];
    uint8_t map_data[104];
    uint16_t length;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    for (uint16_t i = 0u; i < 52u; i++) {
        map_data[i * 2u] = DXL_LOBYTE((uint16_t)(130u + i));
        map_data[(i * 2u) + 1u] = DXL_HIBYTE((uint16_t)(130u + i));
        ct_data[130u + i] = (uint8_t)(0x30u + i);
    }
    TEST_ASSERT_EQUAL_INT16((int16_t)sizeof(map_data),
                            dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         130u,
                                                         52u,
                                                         &ct_data[130],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                                                         DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX));
    length = test_build_fast_sync_read_packet(packet, 512u, 52u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
    TEST_ASSERT_EQUAL_UINT8(0u, ct_data[512]);
}

void test_fast_engine_partial_fast_read_cb_falls_back_for_other_ranges(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x51u;
    ct_data[131] = 0x52u;
    dxl_ct_set_read_callback(&ct, test_read_cb, NULL);
    dxl_slave_set_fast_callbacks(&slave, test_partial_fast_read_cb, NULL, NULL);

    length = test_build_fast_sync_read_packet(packet, 130u, 2u, ids, 1u);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x51u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x52u, data[1]);

    length = test_build_fast_sync_read_packet(packet, 132u, 2u, ids, 1u);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x66u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x66u, data[1]);
}

void test_fast_engine_fast_sync_read_uses_unstuffed_view(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0xffu;
    ct_data[131] = 0xffu;
    ct_data[132] = 0xfdu;
    length = test_build_fast_sync_read_packet(packet, 130u, 3u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(3u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0xffu, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0xffu, data[1]);
    TEST_ASSERT_EQUAL_UINT8(0xfdu, data[2]);
}

void test_fast_engine_fast_bulk_read_direct(void)
{
    uint8_t ids[] = {1u};
    uint16_t addresses[] = {132u};
    uint16_t lengths[] = {2u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[132] = 0x61u;
    ct_data[133] = 0x62u;
    length = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x61u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x62u, data[1]);
}

void test_fast_engine_fast_bulk_read_rejects_combined_length_overflow(void)
{
    uint8_t ids[] = {1u, 2u};
    uint16_t addresses[] = {0u, 0u};
    uint16_t lengths[] = {1u, UINT16_MAX};
    uint8_t packet[32];
    uint16_t length;

    length = test_build_fast_bulk_read_packet(packet,
                                              ids,
                                              addresses,
                                              lengths,
                                              2u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                      dxl_slave_process_fast(&slave, DXL_MAX_PACKET_SIZE));
    TEST_ASSERT_EQUAL_UINT16(length, fast_hal.rx_tail);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
}

void test_fast_engine_fast_bulk_read_uses_complete_packet_tx(void)
{
    uint8_t ids[] = {1u};
    uint16_t addresses[] = {144u};
    uint16_t lengths[] = {52u};
    uint8_t packet[96];
    uint16_t data_len;
    const uint8_t *data;
    uint16_t length;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[144u + i] = (uint8_t)(0x40u + i);
    }
    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         144u,
                                                         52u,
                                                         &ct_data[144],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                                                         DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX));
    length = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, NULL, NULL);
    TEST_ASSERT_EQUAL_UINT16(52u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x40u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x73u, data[51]);
}

void test_fast_engine_fast_bulk_indirect_uses_stable_source_window(void)
{
    uint8_t ids[] = {1u};
    uint16_t addresses[] = {512u};
    uint16_t lengths[] = {52u};
    uint8_t packet[96];
    uint8_t map_data[104];
    uint16_t length;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    for (uint16_t i = 0u; i < 52u; i++) {
        map_data[i * 2u] = DXL_LOBYTE((uint16_t)(160u + i));
        map_data[(i * 2u) + 1u] = DXL_HIBYTE((uint16_t)(160u + i));
        ct_data[160u + i] = (uint8_t)(0x80u + i);
    }
    TEST_ASSERT_EQUAL_INT16((int16_t)sizeof(map_data),
                            dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    TEST_ASSERT_TRUE(dxl_slave_register_fast_read_window(&slave,
                                                         160u,
                                                         52u,
                                                         &ct_data[160],
                                                         DXL_FAST_READ_VIEW_FLAG_NO_STUFFING |
                                                         DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX));
    length = test_build_fast_bulk_read_packet(packet, ids, addresses, lengths, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
}

void test_ct_prepare_read_view_direct(void)
{
    const uint8_t *data_ptr = NULL;

    ct_data[100] = 0x44u;
    ct_data[101] = 0x55u;

    TEST_ASSERT_TRUE(dxl_ct_prepare_read_view(&ct, 100u, 2u, &data_ptr));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[100]);
    TEST_ASSERT_EQUAL_UINT8(0x44u, data_ptr[0]);
    TEST_ASSERT_EQUAL_UINT8(0x55u, data_ptr[1]);
}

void test_ct_prepare_read_view_indirect_mapped(void)
{
    const uint8_t *data_ptr = NULL;
    uint8_t map_data[2] = { 80u, 0u };

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    ct_data[80] = 0x5au;
    TEST_ASSERT_EQUAL_INT16(2, dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    TEST_ASSERT_TRUE(dxl_ct_prepare_read_view(&ct, 512u, 1u, &data_ptr));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[512]);
    TEST_ASSERT_EQUAL_UINT8(0x5au, data_ptr[0]);
}

void test_ct_prepare_read_view_invalid_indirect_maps_zero(void)
{
    const uint8_t *data_ptr = NULL;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    ct_data[512] = 0xffu;

    TEST_ASSERT_TRUE(dxl_ct_prepare_read_view(&ct, 512u, 1u, &data_ptr));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[512]);
    TEST_ASSERT_EQUAL_UINT8(0u, data_ptr[0]);
}

void test_ct_indirect_data_contiguous_source_mapped(void)
{
    uint8_t map_data[6] = { 80u, 0u, 81u, 0u, 82u, 0u };
    uint16_t source_address = 0xffffu;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_INT16((int16_t)sizeof(map_data),
                            dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    TEST_ASSERT_TRUE(dxl_ct_indirect_data_contiguous_source(&ct,
                                                            512u,
                                                            3u,
                                                            &source_address));
    TEST_ASSERT_EQUAL_UINT16(80u, source_address);
}

void test_ct_indirect_data_contiguous_source_rejects_gap(void)
{
    uint8_t map_data[4] = { 80u, 0u, 82u, 0u };
    uint16_t source_address = 0xffffu;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_INT16((int16_t)sizeof(map_data),
                            dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    TEST_ASSERT_FALSE(dxl_ct_indirect_data_contiguous_source(&ct,
                                                             512u,
                                                             2u,
                                                             &source_address));
}

void test_ct_indirect_data_contiguous_source_rejects_unreadable_target(void)
{
    uint8_t map_data[4] = { 80u, 0u, 81u, 0u };
    uint16_t source_address = 0xffffu;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_INT16((int16_t)sizeof(map_data),
                            dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));
    set_access(81u, 1u, DXL_ACCESS_W);
    dxl_ct_refresh_access_cache(&ct);
    dxl_ct_rebuild_indirect_map(&ct);

    TEST_ASSERT_FALSE(dxl_ct_indirect_data_contiguous_source(&ct,
                                                             512u,
                                                             2u,
                                                             &source_address));
}

void test_ct_prepare_read_view_indirect_denies_unreadable_target(void)
{
    const uint8_t *data_ptr = NULL;
    uint8_t map_data[2] = { 80u, 0u };

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_INT16(2, dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));
    set_access(80u, 1u, DXL_ACCESS_W);
    dxl_ct_refresh_access_cache(&ct);
    dxl_ct_rebuild_indirect_map(&ct);

    TEST_ASSERT_FALSE(dxl_ct_prepare_read_view(&ct, 512u, 1u, &data_ptr));
}

void test_ct_prepare_read_view_all_readable_access_cache(void)
{
    const uint8_t *data_ptr = NULL;

    TEST_ASSERT_EQUAL_UINT8(1u, ct.access_map_all_readable);
    TEST_ASSERT_TRUE(dxl_ct_prepare_read_view(&ct, 0u, 296u, &data_ptr));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[0]);
}

void test_ct_prepare_status_read_view_marks_unstuffed_safe(void)
{
    const uint8_t *data_ptr = NULL;
    bool needs_stuffing = true;

    ct_data[100] = 0x11u;
    ct_data[101] = 0x22u;
    ct_data[102] = 0x33u;

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     100u,
                                                     3u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[100]);
    TEST_ASSERT_FALSE(needs_stuffing);
}

void test_ct_prepare_status_read_view_detects_status_error_boundary(void)
{
    const uint8_t *data_ptr = NULL;
    bool needs_stuffing = false;

    ct_data[100] = 0xffu;
    ct_data[101] = 0xfdu;

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     100u,
                                                     2u,
                                                     0xffu,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[100]);
    TEST_ASSERT_TRUE(needs_stuffing);
}

void test_ct_prepare_status_read_view_checks_requested_payload(void)
{
    const uint8_t *data_ptr = NULL;
    bool needs_stuffing = true;

    ct_data[130] = 0xffu;
    ct_data[131] = 0xffu;
    ct_data[132] = 0xfdu;

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     0u,
                                                     16u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[0]);
    TEST_ASSERT_FALSE(needs_stuffing);

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     128u,
                                                     8u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_TRUE(data_ptr == &ct_data[128]);
    TEST_ASSERT_TRUE(needs_stuffing);
}

void test_ct_prepare_status_read_view_direct_writes_checked_on_demand(void)
{
    const uint8_t *data_ptr = NULL;
    bool needs_stuffing = true;

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     100u,
                                                     3u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_FALSE(needs_stuffing);

    dxl_ct_write8(&ct, 100u, 0xffu);
    dxl_ct_write8(&ct, 101u, 0xffu);
    dxl_ct_write8(&ct, 102u, 0xfdu);

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     0u,
                                                     64u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_FALSE(needs_stuffing);
    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     100u,
                                                     3u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_TRUE(needs_stuffing);

    dxl_ct_write8(&ct, 100u, 0x11u);
    dxl_ct_write8(&ct, 101u, 0x22u);
    dxl_ct_write8(&ct, 102u, 0x33u);

    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     0u,
                                                     64u,
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_FALSE(needs_stuffing);
    TEST_ASSERT_TRUE(dxl_ct_prepare_status_read_view(&ct,
                                                     0u,
                                                     (uint16_t)sizeof(ct_data),
                                                     DXL_ERR_NONE,
                                                     &data_ptr,
                                                     &needs_stuffing));
    TEST_ASSERT_FALSE(needs_stuffing);
}

void test_ct_direct_same_value_write_does_not_notify(void)
{
    const uint8_t same = 0x5au;
    const uint8_t changed = 0xa5u;

    dxl_ct_set_notify_callback(&ct, test_notify_cb, NULL);
    ct_data[120] = same;

    TEST_ASSERT_EQUAL_INT16(1, dxl_ct_write(&ct, 120u, &same, 1u));
    TEST_ASSERT_EQUAL_UINT16(0u, notify_count);

    TEST_ASSERT_EQUAL_INT16(1, dxl_ct_write(&ct, 120u, &changed, 1u));
    TEST_ASSERT_EQUAL_UINT16(1u, notify_count);
    TEST_ASSERT_EQUAL_UINT16(120u, notify_address);
    TEST_ASSERT_EQUAL_UINT16(1u, notify_length);
    TEST_ASSERT_EQUAL_UINT8(changed, ct_data[120]);
}

void test_fast_engine_custom_read_cb_direct_falls_back(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    dxl_ct_set_read_callback(&ct, test_read_cb, NULL);
    length = test_build_read_packet(packet, 1u, 100u, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x66u, params[0]);
}

void test_fast_engine_write_ack_and_mutation(void)
{
    uint8_t packet[32];
    uint8_t data[2] = { 0xabu, 0xcdu };
    uint16_t length = test_build_write_packet(packet, 1u, 120u, data, sizeof(data));

    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT8(0xabu, ct_data[120]);
    TEST_ASSERT_EQUAL_UINT8(0xcdu, ct_data[121]);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_engine_write_event_preserves_packet_context(void)
{
    uint8_t packet[32];
    uint8_t data[2] = { 0xabu, 0xcdu };
    uint16_t length;

    dxl_slave_set_event_callback(&slave, test_write_event_cb, NULL);

    length = test_build_write_packet(
        packet, 1u, 120u, data, sizeof(data));
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(
        DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, write_event_count);
    TEST_ASSERT_EQUAL_UINT8(1u, write_event_packet_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_INST_WRITE, write_event_instruction);
    TEST_ASSERT_EQUAL_UINT16(4u, write_event_param_length);
    TEST_ASSERT_TRUE(test_validate_status_packet(
        fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));

    length = test_build_write_packet(
        packet, DXL_BROADCAST_ID, 120u, data, sizeof(data));
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(
        DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(2u, write_event_count);
    TEST_ASSERT_EQUAL_UINT8(DXL_BROADCAST_ID, write_event_packet_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_INST_WRITE, write_event_instruction);
    TEST_ASSERT_EQUAL_UINT16(4u, write_event_param_length);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
}

void test_fast_engine_direct_write_calls_fast_notify(void)
{
    uint8_t packet[32];
    uint8_t data[2] = { 0xabu, 0xcdu };
    uint16_t length = test_build_write_packet(packet, 1u, 120u, data, sizeof(data));

    dxl_slave_set_fast_callbacks(&slave, NULL, test_fast_write_notify_cb, NULL);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, notify_count);
    TEST_ASSERT_EQUAL_UINT16(120u, notify_address);
    TEST_ASSERT_EQUAL_UINT16(2u, notify_length);
    TEST_ASSERT_EQUAL_UINT16(0u, notify_tx_len_at_callback);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_engine_indirect_read_shadow(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint8_t map_data[2] = { 80u, 0u };

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    ct_data[80] = 0x5au;
    TEST_ASSERT_EQUAL_INT16(2, dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));
    TEST_ASSERT_EQUAL_UINT16(80u, indirect_map[0].target);
    TEST_ASSERT_EQUAL_UINT8(1u, indirect_map[0].valid);

    length = test_build_read_packet(packet, 1u, 512u, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT8(0x5au, ct_data[512]);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(1u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x5au, params[0]);
}

void test_fast_engine_indirect_address_fast_write_updates_cache(void)
{
    uint8_t packet[32];
    uint8_t map_data[2] = { 81u, 0u };
    uint16_t length;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_UINT8(0u, indirect_map[0].valid);

    length = test_build_write_packet(packet, 1u, 384u, map_data, sizeof(map_data));
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(81u, indirect_map[0].target);
    TEST_ASSERT_EQUAL_UINT8(1u, indirect_map[0].valid);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_engine_indirect_data_fast_write_maps_target(void)
{
    uint8_t packet[32];
    uint8_t map_data[2] = { 82u, 0u };
    uint8_t value = 0xa5u;
    uint16_t length;

    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_configure_indirect_map_cache(&ct, indirect_map, 64u);
    TEST_ASSERT_EQUAL_INT16(2, dxl_ct_write(&ct, 384u, map_data, sizeof(map_data)));

    length = test_build_write_packet(packet, 1u, 512u, &value, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT8(0xa5u, ct_data[82]);
    TEST_ASSERT_EQUAL_UINT8(0xa5u, ct_data[512]);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_streaming_fast_sync_read_consumes_incrementally_without_rx_view(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x51u;
    ct_data[131] = 0x52u;
    length = test_build_fast_sync_read_packet(packet, 130u, 2u, ids, 1u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL_UINT16(8u, dxl_slave_process_streaming(&slave, 8u));
    TEST_ASSERT_EQUAL(DXL_PARSE_DATA, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_view_count);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(length - 8u), hal_rx_pending(&hal));

    TEST_ASSERT_EQUAL_UINT16((uint16_t)(length - 8u),
                             dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_view_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);

    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x51u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x52u, data[1]);
}

void test_streaming_read_uses_incremental_crc_and_fast_dispatch(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    ct_data[100] = 0x11u;
    ct_data[101] = 0x22u;
    length = test_build_read_packet(packet, 1u, 100u, 2u);
    load_rx(packet, length);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_view_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x11u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x22u, params[1]);
}

void test_streaming_stale_partial_packet_resets_before_next_ping(void)
{
    uint8_t partial[] = {
        0xffu, 0xffu, 0xfdu, 0x00u,
        0x01u, 0x54u, 0x00u, DXL_INST_FAST_SYNC_READ,
        0x54u, 0x00u, 0x28u, 0x00u, 0x01u
    };
    uint8_t ping[32];
    uint16_t ping_length;

    load_rx(partial, sizeof(partial));
    TEST_ASSERT_EQUAL_UINT16(sizeof(partial),
                             dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_DATA, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(sizeof(partial), slave.rx_write_idx);
    TEST_ASSERT_EQUAL_UINT16(91u, slave.rx_expected_length);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.parser_stale_timeout_count);

    fast_time_us += DXL_PACKET_STALE_TIMEOUT_US + 1u;
    ping_length = test_build_ping_packet(ping, 1u);
    load_rx(ping, ping_length);

    TEST_ASSERT_EQUAL_UINT16(ping_length,
                             dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.parser_stale_timeout_count);
    TEST_ASSERT_EQUAL_UINT32(DXL_RX_ERROR_STALE_PARTIAL,
                             slave.last_rx_error_reason);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx,
                                                 fast_hal.tx_len,
                                                 1u,
                                                 DXL_ERR_NONE));
}

void test_streaming_policy_defers_read_until_background_dispatch(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    ct_data[100] = 0x31u;
    ct_data[101] = 0x32u;
    length = test_build_read_packet(packet, 1u, 100u, 2u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_process_count);

    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_process_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(2u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x31u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x32u, params[1]);
}

void test_streaming_policy_defers_max_payload_read_until_background_dispatch(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;

    memset(ct_data, 0x66, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_read_packet(packet, 1u, 0u, DXL_MAX_PARAM_SIZE);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_process_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_process_count);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PACKET_SIZE, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT8(DXL_HEADER_0, fast_hal.tx[DXL_PKT_HEADER0]);
    TEST_ASSERT_EQUAL_UINT8(DXL_HEADER_1, fast_hal.tx[DXL_PKT_HEADER1]);
    TEST_ASSERT_EQUAL_UINT8(DXL_HEADER_2, fast_hal.tx[DXL_PKT_HEADER2]);
    TEST_ASSERT_EQUAL_UINT8(DXL_RESERVED, fast_hal.tx[DXL_PKT_RESERVED]);
    TEST_ASSERT_EQUAL_UINT8(1u, fast_hal.tx[DXL_PKT_ID]);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE + 4u,
                             DXL_MAKEWORD(fast_hal.tx[DXL_PKT_LENGTH_L],
                                          fast_hal.tx[DXL_PKT_LENGTH_H]));
    TEST_ASSERT_EQUAL_UINT8(DXL_INST_STATUS, fast_hal.tx[DXL_PKT_INSTRUCTION]);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, fast_hal.tx[DXL_PKT_ERROR]);
    TEST_ASSERT_EQUAL_UINT16(dxl_crc16_calc(0u, fast_hal.tx, (uint16_t)(fast_hal.tx_len - 2u)),
                             DXL_MAKEWORD(fast_hal.tx[fast_hal.tx_len - 2u],
                                          fast_hal.tx[fast_hal.tx_len - 1u]));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x66u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x66u, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_normal_read_status_builds_over_steps(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    memset(ct_data, 0x77, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_read_packet(packet, 1u, 0u, DXL_MAX_PARAM_SIZE);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_start_count);
    TEST_ASSERT_EQUAL_UINT16(0u, slave.pending_status_read_address);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, slave.pending_status_param_length);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_EQUAL_UINT8(0u, slave.pending_status_known_unstuffed);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (dxl_slave_has_pending_status(&slave)) {
            TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        }
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PACKET_SIZE, fast_hal.tx_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x77u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x77u, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_normal_read_stuffs_payload_once(void)
{
    uint8_t packet[32];
    uint8_t unstuffed[32];
    uint8_t expected[] = {
        0x12u, 0xffu, 0xffu, 0xfdu,
        0x42u, 0x24u, 0x11u, 0x10u,
    };
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t unstuffed_len;
    uint16_t steps = 0u;

    memcpy(&ct_data[100u], expected, sizeof(expected));
    length = test_build_read_packet(packet, 1u, 100u, sizeof(expected));
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 3u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT8(0u, slave.pending_status_known_unstuffed);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 3u));
        steps++;
        TEST_ASSERT_TRUE(steps < 32u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    memcpy(unstuffed, fast_hal.tx, fast_hal.tx_len);
    unstuffed_len = dxl_remove_stuffing(unstuffed, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)(unstuffed_len + 1u), fast_hal.tx_len);
    params = test_get_status_params(unstuffed, &param_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), param_len);
    TEST_ASSERT_EQUAL_MEMORY(expected, params, sizeof(expected));
}

void test_streaming_policy_pending_status_cycle_budget_yields_and_resumes(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;
    dxl_status_build_budget_t budget;

    memset(ct_data, 0x81, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_read_packet(packet, 1u, 0u, DXL_MAX_PARAM_SIZE);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));

    status_cycle_now = 0u;
    status_cycle_step = 50u;
    memset(&budget, 0, sizeof(budget));
    budget.byte_budget = 128u;
    budget.start_cycle = status_cycle_now;
    budget.cycle_budget = 150u;
    budget.cycle_now = status_cycle_now_cb;
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status_budgeted(&slave, &budget));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT8(1u, budget.cycle_budget_exhausted);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_cycle_budget_exhaust_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        memset(&budget, 0, sizeof(budget));
        budget.byte_budget = 128u;
        budget.start_cycle = status_cycle_now;
        budget.cycle_budget = 150u;
        budget.cycle_now = status_cycle_now_cb;
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status_budgeted(&slave, &budget));
        steps++;
        TEST_ASSERT_TRUE(steps < 256u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_TRUE(slave.pending_status_cycle_budget_exhaust_count > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PACKET_SIZE, fast_hal.tx_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x81u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x81u, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_normal_read_captures_and_releases_view(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0xc0u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_releasable_unstable_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    ct_data[130u] = 0x11u;
    ct_data[181u] = 0x22u;

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0xc0u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0xf3u, params[51]);
}

void test_streaming_policy_budgeted_normal_read_capture_phase_releases_after_copy(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;
    bool mutated_after_release = false;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0xa0u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_capture_stable_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_TRUE(slave.pending_status_capture_source == &ct_data[130u]);
    TEST_ASSERT_EQUAL_UINT16(8u, slave.pending_status_param_index);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (fast_view_release_count == 1u && !mutated_after_release) {
            TEST_ASSERT_NULL(slave.pending_status_capture_source);
            ct_data[130u] = 0x11u;
            ct_data[181u] = 0x22u;
            mutated_after_release = true;
        }
    }

    TEST_ASSERT_TRUE(mutated_after_release);
    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(slave.pending_status_byte_budget_exhaust_count > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0xa0u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0xd3u, params[51]);
}

void test_streaming_policy_budgeted_normal_read_captures_no_release_view_over_steps(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0x30u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_capture_stable_no_release_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_EQUAL_UINT16(0u, slave.pending_status_param_index);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(slave.pending_status_capture_source == &ct_data[130u]);
    TEST_ASSERT_EQUAL_UINT16(8u, slave.pending_status_param_index);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(slave.pending_status_byte_budget_exhaust_count > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x30u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x63u, params[51]);
}

void test_streaming_policy_budgeted_normal_read_uses_chunked_capture_view(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;
    bool mutated_after_release = false;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0x70u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_chunked_capture_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_NULL(slave.pending_status_capture_copy_cb);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_copy_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_NOT_NULL(slave.pending_status_capture_copy_cb);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_copy_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_copy_last_offset);
    TEST_ASSERT_EQUAL_UINT16(8u, fast_view_copy_last_length);
    TEST_ASSERT_EQUAL_UINT16(8u, slave.pending_status_param_index);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (fast_view_release_count == 1u && !mutated_after_release) {
            TEST_ASSERT_NULL(slave.pending_status_capture_copy_cb);
            ct_data[130u] = 0x99u;
            ct_data[181u] = 0x88u;
            mutated_after_release = true;
        }
    }

    TEST_ASSERT_TRUE(mutated_after_release);
    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_TRUE(fast_view_copy_count > 1u);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(slave.pending_status_byte_budget_exhaust_count > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x70u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0xa3u, params[51]);
}

void test_streaming_policy_budgeted_normal_read_borrows_stable_view_until_build_finishes(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;
    bool mutated_after_release = false;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0xd0u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_releasable_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_TRUE(slave.pending_status_param_source == &ct_data[130u]);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (fast_view_release_count == 1u && !mutated_after_release) {
            TEST_ASSERT_NULL(slave.pending_status_param_source);
            ct_data[130u] = 0x55u;
            ct_data[181u] = 0x66u;
            mutated_after_release = true;
        }
    }

    TEST_ASSERT_TRUE(mutated_after_release);
    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0xd0u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x03u, params[51]);
}

void test_streaming_policy_budgeted_normal_read_borrows_stable_view_without_release(void)
{
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0x40u + i);
    }
    length = test_build_read_packet(packet, 1u, 130u, 52u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_stable_no_release_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_TRUE(slave.pending_status_param_source == &ct_data[130u]);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x40u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x73u, params[51]);
}

void test_streaming_policy_budgeted_sync_read_first_status_builds_over_steps(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    memset(ct_data, 0x78, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_sync_read_packet(packet, 0u, DXL_MAX_PARAM_SIZE, ids, 1u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_start_count);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (dxl_slave_has_pending_status(&slave)) {
            TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        }
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PACKET_SIZE, fast_hal.tx_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x78u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x78u, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_bulk_read_first_status_builds_over_steps(void)
{
    uint8_t ids[] = {1u};
    uint16_t addresses[] = {0u};
    uint16_t lengths[] = {DXL_MAX_PARAM_SIZE};
    uint8_t packet[32];
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    memset(ct_data, 0x79, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_bulk_read_packet(packet, ids, addresses, lengths, 1u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_start_count);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (dxl_slave_has_pending_status(&slave)) {
            TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        }
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PACKET_SIZE, fast_hal.tx_len);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x79u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x79u, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_sync_read_nonfirst_snoops_while_building(void)
{
    uint8_t ids[] = {2u, 1u};
    uint8_t packet[32];
    uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t status[16];
    uint16_t status_len;
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    memset(ct_data, 0x7au, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_sync_read_packet(packet, 0u, DXL_MAX_PARAM_SIZE, ids, 2u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, slave.deferred_response_len);
    TEST_ASSERT_EQUAL_UINT8(1u, dxl_slave_get_responses_before(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    status_len = test_build_instruction_packet(status,
                                               2u,
                                               DXL_INST_STATUS,
                                               status_params,
                                               sizeof(status_params));
    load_rx(status, status_len);
    TEST_ASSERT_EQUAL_UINT16(status_len, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT8(1u, dxl_slave_get_responses_seen(&slave));
    TEST_ASSERT_FALSE(dxl_slave_should_send_deferred(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(fast_hal.tx_len > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x7au, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x7au, params[DXL_MAX_PARAM_SIZE - 1u]);
}

void test_streaming_policy_budgeted_sync_read_nonfirst_captures_and_releases_view(void)
{
    uint8_t ids[] = {2u, 1u};
    uint8_t packet[32];
    uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t status[16];
    uint16_t status_len;
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    for (uint16_t i = 0u; i < 52u; i++) {
        ct_data[130u + i] = (uint8_t)(0xd0u + i);
    }
    length = test_build_sync_read_packet(packet, 130u, 52u, ids, 2u);
    load_rx(packet, length);

    dxl_slave_set_fast_read_view_callback(&slave,
                                          test_releasable_fast_read_view_cb,
                                          NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_deferred_status(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, slave.deferred_response_len);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_callback_count);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    steps++;
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_TRUE(slave.pending_status_param_source == &ct_data[130u]);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
        if (fast_view_release_count == 1u) {
            TEST_ASSERT_NULL(slave.pending_status_param_source);
        }
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(dxl_slave_should_send_deferred(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    status_len = test_build_instruction_packet(status,
                                               2u,
                                               DXL_INST_STATUS,
                                               status_params,
                                               sizeof(status_params));
    load_rx(status, status_len);
    TEST_ASSERT_EQUAL_UINT16(status_len, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(fast_hal.tx_len > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(52u, param_len);
    TEST_ASSERT_EQUAL_UINT8(0xd0u, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x03u, params[51]);
}

void test_streaming_policy_budgeted_bulk_read_nonfirst_defers_after_build(void)
{
    uint8_t ids[] = {2u, 1u};
    uint16_t addresses[] = {4u, 0u};
    uint16_t lengths[] = {2u, DXL_MAX_PARAM_SIZE};
    uint8_t packet[32];
    uint8_t status_params[] = {DXL_ERR_NONE};
    uint8_t status[16];
    uint16_t status_len;
    uint16_t param_len;
    const uint8_t *params;
    uint16_t length;
    uint16_t steps = 0u;

    memset(ct_data, 0x7bu, DXL_MAX_PARAM_SIZE);
    ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
    length = test_build_bulk_read_packet(packet, ids, addresses, lengths, 2u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 128u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));

    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, slave.deferred_response_len);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    while (dxl_slave_has_pending_status(&slave)) {
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 128u));
        steps++;
        TEST_ASSERT_TRUE(steps < 128u);
    }

    TEST_ASSERT_TRUE(steps > 1u);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.pending_status_complete_count);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(slave.deferred_response_len > 0u);
    TEST_ASSERT_FALSE(dxl_slave_should_send_deferred(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);

    status_len = test_build_instruction_packet(status,
                                               2u,
                                               DXL_INST_STATUS,
                                               status_params,
                                               sizeof(status_params));
    load_rx(status, status_len);
    TEST_ASSERT_EQUAL_UINT16(status_len, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_TRUE(fast_hal.tx_len > 0u);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
    params = test_get_status_params(fast_hal.tx, &param_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE, param_len);
    TEST_ASSERT_EQUAL_UINT8(0x7bu, params[0]);
    TEST_ASSERT_EQUAL_UINT8(0x7bu, params[DXL_MAX_PARAM_SIZE - 1u]);
}

static void test_fast_parser_preserves_wire_order_behind_deferred_request(void)
{
    uint8_t packet[32];
    uint16_t bytes = test_build_read_packet(packet, 1u, 100u, 2u);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    load_rx(packet, bytes);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));

    bytes = test_build_ping_packet(packet, 1u);
    load_rx(packet, bytes);
    uint16_t consumed = 1u;
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(0u, consumed);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(bytes, consumed);
}

void test_dispatch_policy_stats_reset_preserves_pending_packet(void)
{
    uint8_t packet[32];
    uint16_t length;

    length = test_build_read_packet(packet, 1u, 100u, 2u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_count);

    dxl_slave_reset_dispatch_policy_stats(&slave);
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_process_count);
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_overflow_count);
}

void test_streaming_policy_allows_fast_sync_read_in_realtime(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t data_len;
    uint8_t error;
    uint8_t device_id;
    const uint8_t *data;
    uint16_t length;

    ct_data[130] = 0x61u;
    ct_data[131] = 0x62u;
    length = test_build_fast_sync_read_packet(packet, 130u, 2u, ids, 1u);
    load_rx(packet, length);

    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(0u, slave.deferred_instruction_count);
    TEST_ASSERT_TRUE(fast_hal.tx_len > 0u);

    data = test_get_fast_status_data(fast_hal.tx, fast_hal.tx_len, &data_len, &error, &device_id);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, error);
    TEST_ASSERT_EQUAL_UINT8(1u, device_id);
    TEST_ASSERT_EQUAL_UINT16(2u, data_len);
    TEST_ASSERT_EQUAL_UINT8(0x61u, data[0]);
    TEST_ASSERT_EQUAL_UINT8(0x62u, data[1]);
}

void test_streaming_crc_error_drops_broadcast_fast_read(void)
{
    uint8_t ids[] = {1u};
    uint8_t packet[32];
    uint16_t length;

    length = test_build_fast_sync_read_packet(packet, 130u, 2u, ids, 1u);
    packet[length - 1u] ^= 0x80u;
    load_rx(packet, length);

    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL(DXL_PARSE_IDLE, slave.parse_state);
    TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.rx_error_count);
    TEST_ASSERT_EQUAL_UINT32(DXL_RX_ERROR_STREAM_CRC, slave.last_rx_error_reason);
}


static int16_t counting_write_cb(uint16_t address, const uint8_t *data,
                                 uint16_t length, void *user)
{
    (void)user;
    write_event_count++;
    memcpy(&ct_data[address], data, length);
    return (int16_t)length;
}

void test_write_tx_failure_does_not_reexecute(void)
{
    uint8_t packet[32], value = 0x5au;
    uint16_t length = test_build_write_packet(packet, 1u, 120u, &value, 1u);
    dxl_ct_set_write_callback(&ct, counting_write_cb, NULL);
    fast_tx_start_success = false;
    load_rx(packet, length);
    dxl_fast_result_t result = dxl_slave_process_fast(&slave, 64u);
    TEST_ASSERT_TRUE(result == DXL_FAST_RESULT_HANDLED || result == DXL_FAST_RESULT_ERROR);
    TEST_ASSERT_EQUAL_UINT16(length, fast_hal.rx_tail);
    TEST_ASSERT_EQUAL_UINT16(1u, write_event_count);
    (void)dxl_slave_process_streaming(&slave, 64u);
    TEST_ASSERT_EQUAL_UINT16(1u, write_event_count);
}

void test_streamed_write_tx_failure_does_not_reexecute(void)
{
    uint8_t packet[32], value = 0x5au;
    uint16_t length = test_build_write_packet(packet, 1u, 120u, &value, 1u);
    dxl_ct_set_write_callback(&ct, counting_write_cb, NULL);
    fast_tx_start_success = false;
    load_rx(packet, length);
    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, write_event_count);
}

static void replay_with_failed_status(uint8_t *packet, uint16_t length)
{
    fast_tx_start_success = false;
    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    TEST_ASSERT_FALSE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.deferred_instruction_process_count);
}

void test_deferred_write_tx_failure_does_not_reexecute(void)
{
    uint8_t packet[32], value = 0x5au;
    uint16_t length = test_build_write_packet(packet, 1u, 120u, &value, 1u);
    dxl_ct_set_write_callback(&ct, counting_write_cb, NULL);
    replay_with_failed_status(packet, length);
    TEST_ASSERT_EQUAL_UINT16(1u, write_event_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.rx_packet_count);
}

void test_deferred_factory_reset_tx_failure_does_not_reexecute(void)
{
    uint8_t packet[32], option = DXL_RESET_ALL;
    uint16_t length = test_build_instruction_packet(packet, 1u, DXL_INST_FACTORY_RESET, &option, 1u);
    dxl_slave_set_reset_prepare_callback(&slave, fast_reset_prepare_cb);
    dxl_slave_set_reset_callback(&slave, fast_reset_post_cb);
    replay_with_failed_status(packet, length);
    dxl_slave_process_deferred_side_effects(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, reset_prepare_count);
    TEST_ASSERT_EQUAL_UINT16(1u, reset_post_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.rx_packet_count);
}

void test_fast_first_consumes_request_before_tail_drain(void)
{
    uint8_t packet[96], ids[] = {1u, 2u};
    uint16_t length = test_build_fast_sync_read_packet(packet, 100u, 2u, ids, 2u);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT32(0u, slave.fast_tail_drain_byte_count);
    setUp();
    memset(packet + length, 0x55, 6u); /* Next responder's ERR/ID/data/CRC. */
    uint16_t ping = test_build_ping_packet(packet + length + 6u, 1u);
    load_rx(packet, (uint16_t)(length + 6u + ping));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(length + 6u, fast_hal.rx_tail);
    TEST_ASSERT_EQUAL_UINT32(6u, slave.fast_tail_drain_byte_count);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 96u));
    TEST_ASSERT_EQUAL_UINT16(length + 6u + ping, fast_hal.rx_tail);
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_unknown_opcode_response_policy_matches_dispatchers(void)
{
    uint8_t packet[32];
    uint16_t length = test_build_instruction_packet(packet, 1u, 0x7fu, NULL, 0u);
    for (uint8_t mode = 0u; mode < 3u; mode++) {
        for (uint8_t level = 0u; level < 3u; level++) {
            setUp(); slave.status_return_level = level;
            load_rx(packet, length);
            if (mode == 0u) (void)dxl_slave_process_fast(&slave, 64u);
            else if (mode == 1u) (void)dxl_slave_process_streaming(&slave, 64u);
            else {
                memcpy(slave.rx_packet.data, packet, length);
                slave.rx_expected_length = length;
                (void)dxl_slave_handle_packet(&slave);
            }
            if (level == DXL_STATUS_RETURN_ALL)
                TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_INSTRUCTION));
            else TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        }
    }
}

void test_generic_fast_reply_never_uses_tx_patch(void)
{
    uint8_t packet[96], ids[] = {1u};
    uint16_t length = test_build_fast_sync_read_packet(packet, 100u, 52u, ids, 1u);
    hal.tx_start_streaming = hal_tx_start_streaming;
    hal.tx_patch = hal_tx_patch;
    memcpy(slave.rx_packet.data, packet, length);
    slave.rx_expected_length = length;
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, dxl_slave_handle_packet(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_stream_count);
    TEST_ASSERT_EQUAL_UINT16(64u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(DXL_MAKEWORD(fast_hal.tx[fast_hal.tx_len - 2u], fast_hal.tx[fast_hal.tx_len - 1u]), dxl_crc16_calc(0u, fast_hal.tx, fast_hal.tx_len - 2u));
}

/* Fast-chain regression oracle:
 * Official readers use N+4 bytes per device regardless of ERR. Zero filling is
 * our deterministic policy, not a claim about undocumented vendor error data.
 */
static uint16_t contract_crc(const uint8_t *data, uint16_t size)
{
    uint16_t crc = 0u;
    for (uint16_t i = 0u; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x8005u : 0u));
        }
    }
    return crc;
}

void test_pending_crc_budget_preserves_stuffed_frame_and_capture_budget(void)
{
    uint8_t request[32];
    uint8_t expected[181];
    uint8_t unstuffed[sizeof(expected) + 16u];
    const uint8_t pattern[] = {0xffu, 0xffu, 0xfdu};
    const uint8_t offsets[] = {6u, 62u, 125u};
    dxl_status_build_budget_t budget = {.byte_budget = 8u, .crc_byte_budget = 64u};
    uint16_t steps = 0u;
    uint16_t param_len;
    bool used_full_crc_budget = false;
    bool checked_expired_deadline = false;

    memset(expected, 0x41, sizeof(expected));
    for (size_t i = 0; i < sizeof(offsets); ++i) {
        memcpy(expected + offsets[i], pattern, sizeof(pattern));
    }
    memcpy(ct_data + 130u, expected, sizeof(expected));
    uint16_t length = test_build_read_packet(request, 1u, 130u, sizeof(expected));
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, budget.byte_budget);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    load_rx(request, length);
    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    while (dxl_slave_has_pending_status(&slave)) {
        uint16_t prev_crc = slave.pending_status_crc_index;
        uint16_t prev_param = slave.pending_status_param_index;
        uint8_t prev_phase = slave.pending_status_phase;
        if (prev_crc > 4u && !checked_expired_deadline) {
            dxl_status_build_budget_t expired = budget;
            status_cycle_now = 0u;
            status_cycle_step = 1u;
            expired.cycle_now = status_cycle_now_cb;
            expired.cycle_budget = 1u;
            TEST_ASSERT_FALSE(dxl_slave_process_pending_status_budgeted(&slave, &expired));
            TEST_ASSERT_EQUAL_UINT8(1u, expired.cycle_budget_exhausted);
            TEST_ASSERT_EQUAL_UINT16(prev_crc, slave.pending_status_crc_index);
            checked_expired_deadline = true;
        }
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status_budgeted(&slave, &budget));
        TEST_ASSERT_TRUE(++steps < 200u);
        if (prev_phase == slave.pending_status_phase) {
            TEST_ASSERT_TRUE(slave.pending_status_param_index <= prev_param + budget.byte_budget);
            TEST_ASSERT_TRUE(slave.pending_status_crc_index <= prev_crc + budget.crc_byte_budget);
            if (slave.pending_status_crc_index == prev_crc + budget.crc_byte_budget) {
                used_full_crc_budget = true;
            }
        }
    }
    TEST_ASSERT_TRUE(used_full_crc_budget);
    TEST_ASSERT_TRUE(checked_expired_deadline);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected) + 11u + sizeof(offsets), fast_hal.tx_len);
    uint16_t end = fast_hal.tx_len - 2u;
    TEST_ASSERT_EQUAL_HEX16(contract_crc(fast_hal.tx, end),
                            fast_hal.tx[end] | ((uint16_t)fast_hal.tx[end + 1u] << 8));
    memcpy(unstuffed, fast_hal.tx, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected) + 11u,
                            dxl_remove_stuffing(unstuffed, fast_hal.tx_len));
    const uint8_t *params = test_get_status_params(unstuffed, &param_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), param_len);
    TEST_ASSERT_EQUAL_MEMORY(expected, params, sizeof(expected));
}

static unsigned span_calls;
static bool empty_span_on_resume;
static const uint8_t *test_span(void *user, uint16_t offset, uint16_t *length)
{
    (void)user;
    ++span_calls;
    if (offset != 0u && empty_span_on_resume) { *length = 0u; return NULL; }
    const uint16_t end = offset < 8u ? 8u : (offset < 32u ? 32u : 181u);
    *length = end - offset;
    return ct_data + 130u + offset;
}

static bool span_view(dxl_slave_t *s, uint16_t address, uint16_t length, uint8_t error,
                      dxl_fast_read_view_t *view, void *user)
{
    (void)s; (void)error; (void)user;
    if (address != 130u || length != 181u) return false;
    span_calls = 0u;
    *view = (dxl_fast_read_view_t){
        .length = length,
        .flags = DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE | DXL_FAST_READ_VIEW_FLAG_SPANS,
        .span_cb = test_span,
        .copy_cb = test_chunked_fast_read_view_copy_cb,
        .release_cb = test_fast_view_release_cb
    };
    return true;
}

void test_span_builder_matches_wire_and_releases_once(void)
{
    uint8_t request[32];
    uint8_t expected[181];
    uint8_t unstuffed[sizeof(expected) + 16u];
    const uint8_t pattern[] = {0xffu, 0xffu, 0xfdu};
    const uint8_t offsets[] = {6u, 30u, 62u, 125u};
    dxl_status_build_budget_t budget = {.byte_budget = 8u, .crc_byte_budget = 64u};
    uint16_t steps = 0u;
    uint16_t param_len;
    bool used_full_crc_budget = false;
    bool checked_expired_deadline = false;

    memset(expected, 0x41, sizeof(expected));
    for (size_t i = 0; i < sizeof(offsets); ++i) {
        memcpy(expected + offsets[i], pattern, sizeof(pattern));
    }
    memcpy(ct_data + 130u, expected, sizeof(expected));
    uint16_t length = test_build_read_packet(request, 1u, 130u, sizeof(expected));
    dxl_slave_set_fast_read_view_callback(&slave, span_view, NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, budget.byte_budget);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    load_rx(request, length);
    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    while (dxl_slave_has_pending_status(&slave)) {
        uint16_t prev_crc = slave.pending_status_crc_index;
        uint16_t prev_param = slave.pending_status_param_index;
        uint8_t prev_phase = slave.pending_status_phase;
        if (prev_crc > 4u && !checked_expired_deadline) {
            dxl_status_build_budget_t expired = budget;
            status_cycle_now = 0u;
            status_cycle_step = 1u;
            expired.cycle_now = status_cycle_now_cb;
            expired.cycle_budget = 1u;
            TEST_ASSERT_FALSE(dxl_slave_process_pending_status_budgeted(&slave, &expired));
            TEST_ASSERT_EQUAL_UINT8(1u, expired.cycle_budget_exhausted);
            TEST_ASSERT_EQUAL_UINT16(prev_crc, slave.pending_status_crc_index);
            checked_expired_deadline = true;
        }
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status_budgeted(&slave, &budget));
        TEST_ASSERT_TRUE(++steps < 200u);
        if (prev_phase == slave.pending_status_phase) {
            TEST_ASSERT_TRUE(slave.pending_status_param_index <= prev_param + budget.byte_budget);
            TEST_ASSERT_TRUE(slave.pending_status_crc_index <= prev_crc + budget.crc_byte_budget);
            if (slave.pending_status_crc_index == prev_crc + budget.crc_byte_budget) {
                used_full_crc_budget = true;
            }
        }
    }
    TEST_ASSERT_EQUAL_UINT16(0, fast_view_copy_count);
    TEST_ASSERT_EQUAL_UINT16(1, fast_view_release_count);
    TEST_ASSERT_EQUAL_UINT16(3, span_calls);
    TEST_ASSERT_TRUE(used_full_crc_budget);
    TEST_ASSERT_TRUE(checked_expired_deadline);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected) + 11u + sizeof(offsets), fast_hal.tx_len);
    uint16_t end = fast_hal.tx_len - 2u;
    TEST_ASSERT_EQUAL_HEX16(contract_crc(fast_hal.tx, end),
                            fast_hal.tx[end] | ((uint16_t)fast_hal.tx[end + 1u] << 8));
    memcpy(unstuffed, fast_hal.tx, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected) + 11u,
                            dxl_remove_stuffing(unstuffed, fast_hal.tx_len));
    const uint8_t *params = test_get_status_params(unstuffed, &param_len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(expected), param_len);
    TEST_ASSERT_EQUAL_MEMORY(expected, params, sizeof(expected));
}

static void begin_span_request(void)
{
    uint8_t bytes[32];
    uint16_t n = test_build_read_packet(bytes, 1u, 130u, 181u);
    dxl_slave_set_fast_read_view_callback(&slave, span_view, NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_normal_read_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    load_rx(bytes, n);
    TEST_ASSERT_EQUAL_UINT16(n, dxl_slave_process_streaming(&slave, 64u));
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0, fast_view_release_count);
}

void test_span_provider_end_releases_job(void)
{
    empty_span_on_resume = true;
    begin_span_request();
    (void)dxl_slave_process_pending_status(&slave, 8u);
    empty_span_on_resume = false;
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(0, fast_hal.tx_len);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1, fast_view_release_count);
}

void test_partial_span_deinit_releases_job(void)
{
    begin_span_request();
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(0, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(1, fast_view_release_count);
}

static int16_t contract_partial_error_cb(uint16_t address, uint8_t *data,
                                          uint16_t length, void *user)
{
    (void)address;
    /* Deliberately write a recognizable prefix before reporting failure. */
    if (length != 0u) data[0] = 0xABu;
    return user == NULL ? -1 : (int16_t)(length - 1u);
}

static void contract_run_chain(bool bulk, bool generic, uint8_t error_position,
                               uint8_t error_mode, uint16_t first_budget)
{
    uint8_t ids[] = {1u, 2u, 3u};
    uint16_t addresses[] = {132u, 132u, 132u};
    uint16_t lengths[] = {4u, 4u, 4u};
    uint8_t request[64], aggregate[128];
    uint16_t aggregate_length = 0u;
    uint16_t total_data = 0u;
    if (bulk) { lengths[0] = 3u; lengths[2] = 5u; }
    for (uint8_t i = 0u; i < 3u; ++i) total_data += lengths[i];
    uint16_t request_length = bulk ?
        test_build_fast_bulk_read_packet(request, ids, addresses, lengths, 3u) :
        test_build_fast_sync_read_packet(request, addresses[0], lengths[0], ids, 3u);

    for (uint8_t position = 0u; position < 3u; ++position) {
        setup_fast_fixture();
        TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, ids[position]));
        memset(ct_data, 0xE7, sizeof(ct_data));
        ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
        for (uint16_t j = 0u; j < lengths[position]; ++j)
            ct_data[addresses[position] + j] = (uint8_t)(0x20u + 16u * position + j);
        if (position == error_position) {
            if (error_mode == 0u) {
                set_access(addresses[position], lengths[position], DXL_ACCESS_NONE);
                dxl_ct_set_access_map(&ct, ct_access);
            } else {
                dxl_ct_set_read_callback(&ct, contract_partial_error_cb,
                                        error_mode == 2u ? &ct : NULL);
            }
        }
        if (generic) hal.rx_peek = NULL; /* Force generic streamed dispatcher. */
        load_rx(request, request_length);
        if (generic) {
            TEST_ASSERT_EQUAL_UINT16(request_length,
                                    dxl_slave_process_streaming(&slave, 0u));
        } else {
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                              dxl_slave_process_fast(&slave, 64u));
        }
        TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
        if (position != 0u) {
            TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
            TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
            uint8_t stream[160];
            memcpy(stream, aggregate, aggregate_length);
            uint16_t next_length = test_build_ping_packet(stream + aggregate_length, ids[position]);
            load_rx(stream, aggregate_length + next_length);
            uint16_t views_before = fast_hal.rx_view_count;
            uint16_t (*service)(dxl_slave_t *, uint16_t) = generic ?
                dxl_slave_process_streaming : dxl_slave_process_deferred_response_streaming;
            uint16_t first = first_budget < aggregate_length ? first_budget : aggregate_length;
            TEST_ASSERT_EQUAL_UINT16(first, service(&slave, first_budget));
            if (first < aggregate_length) {
                TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
                TEST_ASSERT_EQUAL_HEX16(contract_crc(aggregate, first), slave.bus_crc_accum);
                TEST_ASSERT_EQUAL_UINT16(aggregate_length - first, service(&slave, 0u));
            }
            TEST_ASSERT_EQUAL_UINT16(first < aggregate_length ? 2u : 1u,
                                     (uint16_t)(fast_hal.rx_view_count - views_before));
            TEST_ASSERT_EQUAL_UINT16(next_length, hal_rx_pending(&hal));
            TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
        }
        uint16_t expected_segment_length = lengths[position] + (position == 0u ? 12u : 4u);
        TEST_ASSERT_EQUAL_UINT16(expected_segment_length, fast_hal.tx_len);
        uint16_t entry_offset = position == 0u ? 8u : 0u;
        TEST_ASSERT_EQUAL_UINT8(position == error_position ? DXL_ERR_ACCESS : DXL_ERR_NONE,
                               fast_hal.tx[entry_offset]);
        TEST_ASSERT_EQUAL_UINT8(ids[position], fast_hal.tx[entry_offset + 1u]);
        for (uint16_t j = 0u; j < lengths[position]; ++j) {
            TEST_ASSERT_EQUAL_UINT8(position == error_position ? 0u :
                                   (uint8_t)(0x20u + 16u * position + j),
                                   fast_hal.tx[entry_offset + 2u + j]);
        }
        memcpy(aggregate + aggregate_length, fast_hal.tx, fast_hal.tx_len);
        aggregate_length += fast_hal.tx_len;
        TEST_ASSERT_EQUAL_HEX16(contract_crc(aggregate, aggregate_length - 2u),
                               DXL_MAKEWORD(aggregate[aggregate_length - 2u],
                                            aggregate[aggregate_length - 1u]));
        TEST_ASSERT_EQUAL_UINT16(1u + total_data + 4u * 3u,
                                DXL_MAKEWORD(aggregate[5], aggregate[6]));
    }
    TEST_ASSERT_EQUAL_UINT16(DXL_MAKEWORD(aggregate[5], aggregate[6]) + 7u,
                            aggregate_length);
}

void test_fast_chain_error_geometry_all_positions_and_paths(void)
{
    for (uint8_t bulk = 0u; bulk < 2u; ++bulk)
        for (uint8_t generic = 0u; generic < 2u; ++generic)
            for (uint8_t position = 0u; position < 3u; ++position)
                for (uint8_t error_mode = 0u; error_mode < 3u; ++error_mode)
                    contract_run_chain(bulk != 0u, generic != 0u, position, error_mode, 3u);
}

void test_fast_chain_success_geometry_all_paths(void)
{
    for (uint8_t bulk = 0u; bulk < 2u; ++bulk)
        for (uint8_t generic = 0u; generic < 2u; ++generic)
            /* The two predecessors occupy up to 24 bytes, including both wire CRCs. */
            for (uint16_t split = 1u; split <= 24u; ++split)
                contract_run_chain(bulk != 0u, generic != 0u, 0xFFu, 0u, split);
}

void test_fast_chain_oversized_local_slot_is_silent_and_bounded(void)
{
    uint8_t request[64];
    uint8_t ids[] = {1u, 2u, 3u};
    uint16_t addresses[] = {132u, 132u, 132u};
    for (uint8_t bulk = 0u; bulk < 2u; ++bulk) {
        for (uint8_t generic = 0u; generic < 2u; ++generic) {
            for (uint8_t position = 0u; position < 3u; ++position) {
                uint16_t lengths[] = {4u, 4u, 4u};
                setup_fast_fixture();
                TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, ids[position]));
                lengths[position] = DXL_MAX_PARAM_SIZE + 1u;
                uint16_t request_length = bulk ?
                    test_build_fast_bulk_read_packet(request, ids, addresses, lengths, 3u) :
                    test_build_fast_sync_read_packet(request, addresses[0],
                                                     DXL_MAX_PARAM_SIZE + 1u, ids, 3u);
                if (generic) hal.rx_peek = NULL;
                load_rx(request, request_length);
                if (generic) dxl_slave_process_streaming(&slave, 0u);
                else TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED,
                                       dxl_slave_process_fast(&slave, 64u));
                TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
                TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
                TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
                TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
            }
        }
    }
}

void test_async_tx_view_remains_immutable_until_complete(void)
{
    uint8_t packet[32], saved[64];
    uint16_t length = test_build_read_packet(packet, 1u, 120u, 2u);
    ct_data[120] = 0x23u;
    hal.tx_start_view = hal_tx_start_view;
    hal.tx_start_async = true;
    hal.tx_busy = hal_tx_busy;
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    uint16_t saved_length = fast_hal.tx_len;
    memcpy(saved, fast_hal.tx_view_ptr, saved_length);
    fast_tx_busy = true;
    length = test_build_ping_packet(packet, 1u);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_FALSE(dxl_slave_send_status(&slave, DXL_ERR_ACCESS, NULL, 0u));
    TEST_ASSERT_EQUAL_MEMORY(saved, fast_hal.tx_view_ptr, saved_length);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_tail);
    fast_tx_busy = false;
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
}

void test_fast_write_notifications_have_one_owner_and_skip_same_value(void)
{
    uint8_t packet[32], value = 0xA5u;
    uint16_t length = test_build_write_packet(packet, 1u, 120u, &value, 1u);
    dxl_ct_set_notify_callback(&ct, test_notify_cb, NULL);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, notify_count);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(1u, notify_count);
    dxl_slave_set_fast_callbacks(&slave, NULL, test_fast_write_notify_cb, NULL);
    value = 0x5Au;
    length = test_build_write_packet(packet, 1u, 120u, &value, 1u);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(2u, notify_count);
    load_rx(packet, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(2u, notify_count);
}

void test_streaming_stops_after_async_tx_takes_ownership(void)
{
    uint8_t requests[64], saved[32];
    uint16_t first = test_build_read_packet(requests, 1u, 120u, 2u);
    uint16_t second = test_build_ping_packet(requests + first, 1u);
    hal.tx_start_view = hal_tx_start_view;
    hal.tx_start_async = true;
    hal.tx_busy = hal_tx_busy;
    load_rx(requests, first + second);
    TEST_ASSERT_EQUAL_UINT16(first, dxl_slave_process_streaming(&slave, 0u));
    TEST_ASSERT_TRUE(fast_tx_busy);
    uint16_t saved_length = fast_hal.tx_len;
    memcpy(saved, fast_hal.tx_view_ptr, saved_length);
    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_streaming(&slave, 0u));
    TEST_ASSERT_EQUAL_MEMORY(saved, fast_hal.tx_view_ptr, saved_length);
    fast_tx_busy = false;
    TEST_ASSERT_EQUAL_UINT16(second, dxl_slave_process_streaming(&slave, 0u));
}

void test_delayed_status_reserves_finalized_packet(void)
{
    uint8_t request[32], saved[32];
    uint16_t length = test_build_ping_packet(request, 1u);
    dxl_slave_set_return_delay(&slave, 500u);
    load_rx(request, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(slave.delayed_tx_active);
    uint16_t saved_length = slave.delayed_tx_len;
    memcpy(saved, slave.tx_buffer, saved_length);
    TEST_ASSERT_FALSE(dxl_slave_send_status(&slave, DXL_ERR_ACCESS, NULL, 0u));
    TEST_ASSERT_EQUAL_MEMORY(saved, slave.tx_buffer, saved_length);
    load_rx(request, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_tail);
    TEST_ASSERT_EQUAL_MEMORY(saved, slave.tx_buffer, saved_length);
}

/* The clock never advances. Each first response must be submitted on dispatch. */
static void check_fast_read_without_ct_delay(bool bulk, bool streaming, uint8_t count)
{
    uint8_t request[32], ids[] = {1u, 2u};
    uint16_t addresses[] = {132u, 132u}, lengths[] = {2u, 2u};

    setup_fast_fixture();
    dxl_slave_set_return_delay(&slave, 500u);
    uint16_t length = bulk ?
        test_build_fast_bulk_read_packet(request, ids, addresses, lengths, count) :
        test_build_fast_sync_read_packet(request, addresses[0], lengths[0], ids, count);
    load_rx(request, length);
    if (streaming) {
        dxl_slave_process_streaming(&slave, 0u);
    } else {
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    }
    TEST_ASSERT_EQUAL_UINT16(14u, fast_hal.tx_len);
    TEST_ASSERT_FALSE(slave.delayed_tx_active);
    TEST_ASSERT_FALSE(slave.return_delay_due_active);
    TEST_ASSERT_EQUAL_UINT16(500u, slave.return_delay_us);
}

void test_fast_reads_ignore_ct_delay(void)
{
    for (uint8_t count = 1u; count <= 2u; count++) {
        check_fast_read_without_ct_delay(false, false, count);
        check_fast_read_without_ct_delay(true, false, count);
        check_fast_read_without_ct_delay(false, true, count);
        check_fast_read_without_ct_delay(true, true, count);
    }
}

#if DXL_TX_BUFFER_SIZE >= DXL_MAX_STUFFED_STATUS_SIZE
static void check_stuffed_payload(uint16_t expected_len)
{
    TEST_ASSERT_EQUAL_UINT16(expected_len, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(expected_len - 7u, dxl_get_packet_length(fast_hal.tx));
    TEST_ASSERT_EQUAL_HEX16(contract_crc(fast_hal.tx, expected_len - 2u),
                           DXL_MAKEWORD(fast_hal.tx[expected_len - 2u],
                                        fast_hal.tx[expected_len - 1u]));
    TEST_ASSERT_EQUAL_UINT16(DXL_MAX_PARAM_SIZE + DXL_MIN_STATUS_PACKET_SIZE,
                             dxl_remove_stuffing(fast_hal.tx, expected_len));
    TEST_ASSERT_EQUAL_MEMORY(ct_data, fast_hal.tx + DXL_PKT_STATUS_PARAM0,
                             DXL_MAX_PARAM_SIZE);
}

void test_max_read_reserves_stuffing_across_build_steps(void)
{
    static const uint8_t marker[] = {0xffu, 0xffu, 0xfdu};
    static const uint8_t budgets[] = {0u, 1u, 7u, 32u, 128u};
    uint8_t request[16];

    for (size_t b = 0; b < sizeof(budgets); ++b) {
        setup_fast_fixture();
        for (size_t i = 0; i < sizeof(ct_data); ++i) ct_data[i] = marker[i % 3u];
        ct_data[DXL_ADDR_HARDWARE_ERROR] = 0u;
        uint16_t expected = DXL_MAX_PARAM_SIZE + DXL_MIN_STATUS_PACKET_SIZE;
        for (uint16_t i = 2; i < sizeof(ct_data); ++i) {
            if (memcmp(ct_data + i - 2u, marker, sizeof(marker)) == 0) ++expected;
        }
        uint16_t n = test_build_read_packet(request, 1u, 0u, DXL_MAX_PARAM_SIZE);
        load_rx(request, n);
        dxl_slave_set_normal_status_build_budget(&slave, budgets[b]);
        TEST_ASSERT_EQUAL_UINT16(n, dxl_slave_process_streaming(&slave, 64u));
        for (unsigned step = 0; dxl_slave_has_pending_status(&slave); ++step) {
            TEST_ASSERT_TRUE(step < 5u * DXL_TX_BUFFER_SIZE);
            TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, budgets[b]));
        }
        TEST_ASSERT_EQUAL_UINT32(0u, slave.pending_status_cancel_count);
        check_stuffed_payload(expected);
    }
}

void test_direct_status_reserves_error_payload_boundary(void)
{
    /* The first two parameter bytes can finish a marker begun by the error. */
    static const uint8_t data[] = {0xffu, 0xfdu, 0xffu};
    for (size_t i = 0; i < sizeof(ct_data); ++i) ct_data[i] = data[i % 3u];
    TEST_ASSERT_TRUE(dxl_slave_send_status(&slave, 0xffu, ct_data, sizeof(ct_data)));
    check_stuffed_payload(DXL_MAX_STUFFED_STATUS_SIZE);
}

void test_status_headroom_is_not_extra_parameter_space(void)
{
    uint8_t oversized[DXL_MAX_PARAM_SIZE + 1u] = {0};
    TEST_ASSERT_FALSE(dxl_slave_send_status(&slave, 0u, oversized, sizeof(oversized)));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
}
#endif

void test_fast_first_slot_capacity_boundary(void)
{
    uint8_t ids[] = {1u}, request[32];
    const uint16_t limit = DXL_TX_BUFFER_SIZE < DXL_MAX_PACKET_SIZE
                               ? DXL_TX_BUFFER_SIZE : DXL_MAX_PACKET_SIZE;
    const uint16_t fitting = limit - 12u;
    TEST_ASSERT_TRUE(fitting <= DXL_MAX_PARAM_SIZE);
    for (uint8_t generic = 0u; generic < 2u; generic++) {
        for (uint8_t excess = 0u; excess < 2u; excess++) {
            setup_fast_fixture();
            if (generic) hal.rx_peek = NULL;
            uint16_t length = test_build_fast_sync_read_packet(request, 0u, fitting + excess, ids, 1u);
            load_rx(request, length);
            if (generic) (void)dxl_slave_process_streaming(&slave, 0u);
            else TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
            TEST_ASSERT_EQUAL_UINT16(excess ? 0u : limit, fast_hal.tx_len);
            if (!excess) TEST_ASSERT_EQUAL_UINT16(contract_crc(fast_hal.tx, fast_hal.tx_len - 2u),
                DXL_MAKEWORD(fast_hal.tx[fast_hal.tx_len - 2u], fast_hal.tx[fast_hal.tx_len - 1u]));
        }
    }
}

static unsigned contract_ct_notifies;
static unsigned contract_fast_notifies;

static void contract_ct_notify(uint16_t address, uint16_t length, void *user)
{
    (void)address;
    (void)length;
    (void)user;
    contract_ct_notifies++;
}

static void contract_fast_notify(dxl_slave_t *s, uint16_t address,
                                  uint16_t length, void *user)
{
    (void)s;
    (void)address;
    (void)length;
    (void)user;
    contract_fast_notifies++;
}

static void contract_write_one(uint16_t address, uint8_t value)
{
    uint8_t request[32];
    uint16_t length = test_build_write_packet(request, 1u, address, &value, 1u);
    load_rx(request, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
}

void test_write_notification_routing_preserves_indirect_and_custom_callbacks(void)
{
    for (unsigned fast = 0u; fast < 2u; fast++) {
        setup_fast_fixture();
        ct_data[120] = 0x11u;
        contract_ct_notifies = contract_fast_notifies = 0u;
        dxl_ct_set_notify_callback(&ct, contract_ct_notify, NULL);
        if (fast) dxl_slave_set_fast_callbacks(&slave, NULL, contract_fast_notify, NULL);
        contract_write_one(120u, 0x22u);
        TEST_ASSERT_EQUAL_UINT32(fast ? 0u : 1u, contract_ct_notifies);
        TEST_ASSERT_EQUAL_UINT32(fast ? 1u : 0u, contract_fast_notifies);
        contract_write_one(120u, 0x22u);
        TEST_ASSERT_EQUAL_UINT32(fast ? 0u : 1u, contract_ct_notifies);
        TEST_ASSERT_EQUAL_UINT32(fast ? 1u : 0u, contract_fast_notifies);
        dxl_ct_set_write_callback(&ct, counting_write_cb, NULL);
        contract_write_one(120u, 0x22u);
        TEST_ASSERT_EQUAL_UINT32(fast ? 0u : 2u, contract_ct_notifies);
        TEST_ASSERT_EQUAL_UINT32(fast ? 2u : 0u, contract_fast_notifies);
    }
    setup_fast_fixture();
    ct_data[120] = 0x11u;
    contract_ct_notifies = contract_fast_notifies = 0u;
    dxl_ct_configure_indirect(&ct, 384u, 64u, 512u, 64u);
    dxl_ct_write16(&ct, 384u, 120u);
    dxl_ct_set_notify_callback(&ct, contract_ct_notify, NULL);
    dxl_slave_set_fast_callbacks(&slave, NULL, contract_fast_notify, NULL);
    contract_write_one(512u, 0x22u);
    TEST_ASSERT_EQUAL_UINT32(2u, contract_ct_notifies); /* Target + aggregate. */
    TEST_ASSERT_EQUAL_UINT32(0u, contract_fast_notifies);
    TEST_ASSERT_EQUAL_UINT8(0x22u, ct_data[120]);
    contract_write_one(384u, 121u); /* Indirect address stays CT-notified. */
    TEST_ASSERT_EQUAL_UINT32(3u, contract_ct_notifies);
    TEST_ASSERT_EQUAL_UINT32(0u, contract_fast_notifies);
}

void test_deferred_crc_retry_preserves_length_and_busy_storage(void)
{
    slave.deferred_pending = true;
    slave.deferred_is_fast = true;
    slave.deferred_response_len = 2u;
    slave.deferred_response[0] = 0u;
    slave.deferred_response[1] = 1u;
    hal.tx_start_async = true;
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    slave.deferred_response[2] = 0xA5u;
    TEST_ASSERT_FALSE(dxl_slave_send_deferred_with_crc(&slave, 0x1234u));
    TEST_ASSERT_EQUAL_UINT16(2u, slave.deferred_response_len);
    TEST_ASSERT_EQUAL_UINT8(0xA5u, slave.deferred_response[2]);
    fast_tx_busy = false;
    fast_tx_start_success = false;
    TEST_ASSERT_FALSE(dxl_slave_send_deferred_with_crc(&slave, 0x1234u));
    TEST_ASSERT_EQUAL_UINT16(2u, slave.deferred_response_len);
    fast_tx_start_success = true;
    TEST_ASSERT_TRUE(dxl_slave_send_deferred_with_crc(&slave, 0x1234u));
    TEST_ASSERT_EQUAL_UINT16(4u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT8(0x34u, fast_hal.tx[2]);
    TEST_ASSERT_EQUAL_UINT8(0x12u, fast_hal.tx[3]);
}

/* Disconnect/deinit must not strand snapshot holds while a response is built. */
static void start_held_status(bool capture, bool deferred)
{
    uint8_t packet[32];
    uint16_t length;
    if (deferred) {
        const uint8_t ids[] = {2u, 1u};
        length = test_build_sync_read_packet(packet, 130u, 52u, ids, 2u);
    } else {
        length = test_build_read_packet(packet, 1u, 130u, 52u);
    }
    load_rx(packet, length);
    dxl_slave_set_fast_read_view_callback(&slave,
        capture ? test_capture_stable_fast_read_view_cb : test_releasable_fast_read_view_cb,
        NULL);
    dxl_slave_set_dispatch_policy(&slave, defer_non_fast_policy, NULL);
    dxl_slave_set_normal_status_build_budget(&slave, 8u);
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    TEST_ASSERT_EQUAL_UINT16(length, dxl_slave_process_streaming(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
    TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
    TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_view_release_count);
}

/* The read view already exists when board policy moves the reply to background. */
static bool switch_to_background_with_read_view(dxl_slave_t *s, uint16_t address,
                                                 uint16_t length, uint8_t status_error,
                                                 dxl_fast_read_view_t *view, void *user_data)
{
    if (!test_releasable_fast_read_view_cb(s, address, length, status_error, view, NULL)) {
        return false;
    }
    view->flags = *(const uint8_t *)user_data;
    dxl_slave_set_dispatch_context(s, DXL_DISPATCH_CONTEXT_BACKGROUND);
    return true;
}

void test_prepared_read_view_retains_snapshot_through_tx_retry(void)
{
    uint8_t flags[] = {0u, DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE,
                       DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX};
    for (size_t i = 0u; i < sizeof(flags); ++i) {
        uint8_t request[16];
        setup_fast_fixture();
        ct_data[130] = 0x31u;
        dxl_slave_set_fast_read_view_callback(&slave, switch_to_background_with_read_view, &flags[i]);
        dxl_slave_set_normal_status_build_budget(&slave, 8u);
        dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
        uint16_t len = test_build_read_packet(request, 1u, 130u, 52u);
        load_rx(request, len);
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
        TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));
        TEST_ASSERT_EQUAL_UINT16(flags[i] == 0u ? 1u : 0u, fast_view_release_count);

        fast_tx_start_success = false;
        for (unsigned step = 0u; fast_hal.tx_copy_count == 0u && step < 64u; ++step) {
            if (fast_view_release_count != 0u) ct_data[130] = 0x99u;
            (void)dxl_slave_process_pending_status(&slave, 8u);
        }
        TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.tx_copy_count);
        TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
        TEST_ASSERT_TRUE(dxl_slave_has_pending_status(&slave));

        fast_tx_start_success = true;
        TEST_ASSERT_TRUE(dxl_slave_process_pending_status(&slave, 8u));
        TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
        TEST_ASSERT_EQUAL_UINT8(0x31u, fast_hal.tx[DXL_PKT_STATUS_PARAM0]);
        TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
        TEST_ASSERT_EQUAL_UINT16(1u, fast_view_callback_count);
        TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    }
}

void test_deinit_releases_ordinary_capture_once(void)
{
    start_held_status(true, false);
    TEST_ASSERT_NOT_NULL(slave.pending_status_capture_release_cb);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    TEST_ASSERT_NULL(slave.pending_status_capture_release_cb);
    TEST_ASSERT_NULL(slave.pending_status_capture_source);
    TEST_ASSERT_NULL(slave.hal);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_TRUE(dxl_slave_init(&slave, 1u, 0x1234u, 1u));
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
}

void test_deinit_releases_ordinary_borrow_once(void)
{
    start_held_status(false, false);
    TEST_ASSERT_NOT_NULL(slave.pending_status_release_cb);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_NULL(slave.pending_status_release_cb);
    TEST_ASSERT_NULL(slave.pending_status_param_source);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
}

void test_deinit_releases_deferred_borrow_once(void)
{
    start_held_status(false, true);
    TEST_ASSERT_TRUE(dxl_slave_has_pending_deferred_status(&slave));
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    dxl_slave_cancel_deferred(&slave);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
}

void test_cancel_then_deinit_does_not_release_twice(void)
{
    start_held_status(true, true);
    dxl_slave_cancel_deferred(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
    dxl_slave_deinit(&slave);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_view_release_count);
}

/* Expose at most three contiguous bytes, as at a DMA ring boundary. */
static uint16_t short_rx_view(dxl_hal_t *h, uint16_t offset, const uint8_t **data, uint16_t length)
{
    return hal_rx_view(h, offset, data, length < 3u ? length : 3u);
}

static void test_fast_tail_stops_before_partial_header(void)
{
    uint8_t packet[128], ids[] = {1u, 2u, 3u};
    uint16_t len = test_build_fast_sync_read_packet(packet, 100u, 16u, ids, 3u);
    for (unsigned mode = 0; mode < 3; ++mode) {
        for (uint16_t n = 0u; n <= 40u; ++n) {
            setup_fast_fixture();
            if (mode == 1) hal.rx_view = short_rx_view;
            if (mode == 2) hal.rx_view = NULL;
            memset(packet + len, 0x55, n);
            uint16_t ping = test_build_ping_packet(packet + len + n, 1u);
            /* Only the first header byte has arrived. Finish the Ping later. */
            load_rx(packet, (uint16_t)(len + n + 1u));
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, sizeof(packet)));
            TEST_ASSERT_EQUAL_UINT16(1u, hal_rx_pending(&hal));
            TEST_ASSERT_EQUAL_UINT32(n, slave.fast_tail_drain_byte_count);
            TEST_ASSERT_EQUAL_UINT32(n < 40u ? 1u : 0u, slave.fast_tail_drain_incomplete_count);
            if (mode != 2) TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.rx_read_count);
            memcpy(fast_hal.rx + fast_hal.rx_len, packet + len + n + 1u, ping - 1u);
            fast_hal.rx_len = (uint16_t)(len + n + ping);
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, sizeof(packet)));
            TEST_ASSERT_EQUAL_UINT16(0u, hal_rx_pending(&hal));
            TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 1u, DXL_ERR_NONE));
        }
    }
}

static bool reject_predecessor(dxl_hal_t *h, uint16_t length)
{
    (void)h;
    (void)length;
    return false;
}

static void test_expired_predecessor_view_cancels_reply(void)
{
    uint8_t ids[] = {1u, 2u}, request[32], reply[32];
    uint16_t n = test_build_fast_sync_read_packet(request, 132u, 4u, ids, 2u);
    load_rx(request, n);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_EQUAL_UINT16(16u, fast_hal.tx_len);
    memcpy(reply, fast_hal.tx, 16u);

    setup_fast_fixture();
    TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, 2u));
    load_rx(request, n);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    load_rx(reply, 16u);
    hal.rx_consume = reject_predecessor;
    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_deferred_response_streaming(&slave, 0u));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT16(16u, hal_rx_pending(&hal));
}

static void test_fast_predecessor_crc_recovery_preserves_following_ping(void)
{
    uint8_t ids[] = {1u, 2u};
    uint8_t request[32], stream[64];
    uint16_t request_length = test_build_fast_sync_read_packet(request, 132u, 4u, ids, 2u);
    load_rx(request, request_length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    uint16_t predecessor_length = fast_hal.tx_len;
    TEST_ASSERT_EQUAL_UINT16(16u, predecessor_length);
    memcpy(stream, fast_hal.tx, predecessor_length);
    stream[predecessor_length - 1u] ^= 1u;
    uint16_t ping_length = test_build_ping_packet(stream + predecessor_length, 2u);

    for (unsigned mode = 0u; mode < 2u; ++mode) {
        setup_fast_fixture();
        TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, 2u));
        hal.rx_view = mode == 0u ? short_rx_view : NULL;
        load_rx(request, request_length);
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
        load_rx(stream, predecessor_length + ping_length);
        TEST_ASSERT_EQUAL_UINT16(predecessor_length, dxl_slave_process_deferred_response_streaming(&slave, 0u));
        TEST_ASSERT_EQUAL_UINT32(1u, slave.fast_chain_validation_error_count);
        TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
        TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
        TEST_ASSERT_EQUAL_UINT16(ping_length, hal_rx_pending(&hal));
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
        TEST_ASSERT_TRUE(test_validate_status_packet(fast_hal.tx, fast_hal.tx_len, 2u, DXL_ERR_NONE));
    }
}

static void test_response_only_timeout_tracks_last_partial_span(void)
{
    uint8_t ids[] = {1u, 2u};
    uint8_t request[32], prefix[3] = {0xffu, 0xffu, 0xfdu};
    uint16_t length = test_build_fast_sync_read_packet(request, 132u, 4u, ids, 2u);
    TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, 2u));
    dxl_slave_set_fast_residue_timeout_us(&slave, 10u);
    fast_time_us = UINT32_MAX - 12u;
    load_rx(request, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    fast_time_us += 9u;
    load_rx(prefix, sizeof(prefix));
    TEST_ASSERT_EQUAL_UINT16(3u, dxl_slave_process_deferred_response_streaming(&slave, 3u));
    fast_time_us += 9u;
    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_deferred_response_streaming(&slave, 0u));
    TEST_ASSERT_TRUE(dxl_slave_has_deferred_response(&slave));
    ++fast_time_us;
    load_rx(prefix, sizeof(prefix));
    TEST_ASSERT_EQUAL_UINT16(0u, dxl_slave_process_deferred_response_streaming(&slave, 0u));
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(3u, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.fast_residue_timeout_count);
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
}

static uint32_t clock_with_gap_after_first_byte(dxl_hal_t *h)
{
    uint32_t now = hal_time_us(h);
    if (slave.deferred_fast_bytes_seen == 1u) {
        fast_time_us += slave.fast_residue_timeout_us;
    }
    return now;
}

static void test_generic_preemption_between_predecessor_bytes_expires(void)
{
    uint8_t ids[] = {1u, 2u};
    uint8_t request[32], prefix[] = {0xffu, 0xffu, 0xfdu};
    uint16_t length = test_build_fast_sync_read_packet(request, 132u, 4u, ids, 2u);
    TEST_ASSERT_TRUE(dxl_slave_set_id(&slave, 2u));
    dxl_slave_set_fast_residue_timeout_us(&slave, 10u);
    load_rx(request, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
    load_rx(prefix, sizeof(prefix));
    hal.get_time_us = clock_with_gap_after_first_byte;
    (void)dxl_slave_process_streaming(&slave, sizeof(prefix));
    TEST_ASSERT_EQUAL_UINT32(1u, slave.fast_snoop_byte_count);
    TEST_ASSERT_EQUAL_UINT32(1u, slave.fast_residue_timeout_count);
    TEST_ASSERT_FALSE(dxl_slave_has_deferred_response(&slave));
    TEST_ASSERT_EQUAL_UINT16(0u, fast_hal.tx_len);
}

static void test_fast_counted_reports_only_consumed_request(void)
{
    uint8_t stream[64];
    uint16_t consumed = 999u;
    uint16_t length = test_build_ping_packet(stream, 2u);
    uint16_t next = test_build_ping_packet(stream + length, 1u);
    load_rx(stream, length + next);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(length, consumed);
    TEST_ASSERT_EQUAL_UINT16(1u, fast_hal.rx_view_count);
    TEST_ASSERT_EQUAL_UINT16(next, hal_rx_pending(&hal));
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(next, consumed);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_IDLE, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(0u, consumed);

    stream[length - 1u] ^= 1u;
    stream[4] = 1u;
    load_rx(stream, length + next);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_ERROR, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(length, consumed);
    TEST_ASSERT_EQUAL_UINT16(next, hal_rx_pending(&hal));
    stream[0] = 0u;
    load_rx(stream, length);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_FALLBACK, dxl_slave_process_fast_counted(&slave, 64u, &consumed));
    TEST_ASSERT_EQUAL_UINT16(0u, consumed);
    TEST_ASSERT_EQUAL_UINT16(length, hal_rx_pending(&hal));
}

/* Public packet dispatch (with events) and direct dispatch must agree on
 * both the payload and the portion of the chain the follower validates. */
static void test_fast_chain_uses_only_predecessors(void)
{
    const uint8_t bulk[] = {8u, 40u, 0u, 4u, 0u, 9u, 44u, 0u, 7u, 0u,
                            1u, 64u, 0u, 3u, 0u, 7u, 72u, 0u, 8u, 0u};
    const uint8_t sync[] = {64u, 0u, 3u, 0u, 8u, 9u, 1u, 7u};
    uint8_t packet[48];
    for (unsigned callback = 0; callback < 2; ++callback) {
        for (unsigned mixed = 0; mixed < 2; ++mixed) {
            setup_fast_fixture();
            if (callback) dxl_slave_set_event_callback(&slave, test_write_event_cb, NULL);
            /* Fast slots remain unstuffed. Sentinel metadata belongs to
             * non-predecessors and need not be replaced. */
            const uint8_t payload[] = {0xffu, 0xffu, 0xfdu};
            memcpy(ct_data + 64u, payload, sizeof(payload));
            slave.fast_chain_ids[2] = 55u;
            slave.fast_chain_lengths[2] = 77u;
            const uint16_t len = test_build_instruction_packet(
                packet, DXL_BROADCAST_ID, mixed ? DXL_INST_FAST_BULK_READ : DXL_INST_FAST_SYNC_READ,
                mixed ? bulk : sync, mixed ? sizeof(bulk) : sizeof(sync));
            load_rx(packet, len);
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, 64u));
            TEST_ASSERT_TRUE(slave.deferred_pending);
            TEST_ASSERT_EQUAL_UINT16(mixed ? 27u : 22u, slave.deferred_fast_bytes_before);
            TEST_ASSERT_EQUAL_UINT16(mixed ? 12u : 7u, slave.deferred_fast_bytes_after);
            TEST_ASSERT_EQUAL_UINT8(4u, slave.fast_chain_count);
            TEST_ASSERT_EQUAL_UINT8(2u, slave.fast_chain_position);
            TEST_ASSERT_EQUAL_UINT8(8u, slave.fast_chain_ids[0]);
            TEST_ASSERT_EQUAL_UINT8(9u, slave.fast_chain_ids[1]);
            TEST_ASSERT_EQUAL_UINT16(mixed ? 4u : 3u, slave.fast_chain_lengths[0]);
            TEST_ASSERT_EQUAL_UINT16(mixed ? 7u : 3u, slave.fast_chain_lengths[1]);
            TEST_ASSERT_EQUAL_UINT8(55u, slave.fast_chain_ids[2]);
            TEST_ASSERT_EQUAL_UINT16(77u, slave.fast_chain_lengths[2]);
            TEST_ASSERT_EQUAL_UINT16(7u, slave.deferred_response_len);
            TEST_ASSERT_EQUAL_MEMORY(payload, slave.deferred_response + 2u, sizeof(payload));
        }
    }
}

static int16_t read_into_owned_buffer(uint16_t address, uint8_t *dest, uint16_t length, void *expected)
{
    (void)address;
    if (dest != expected) return -1;
    memset(dest, 0xabu, length);
    if (length >= 3u) {
        dest[length - 3u] = 0xffu;
        dest[length - 2u] = 0xffu;
        dest[length - 1u] = 0xfdu;
    }
    return (int16_t)length;
}

static void test_packet_read_captures_once_and_preserves_busy_buffers(void)
{
    const uint8_t ids[] = {1u};
    const uint8_t range[] = {64u, 0u, 32u, 0u};
    uint8_t packet[32];
    dxl_ct_set_read_callback(&ct, read_into_owned_buffer, slave.deferred_response);
    uint16_t n = test_build_instruction_packet(packet, 1u, DXL_INST_READ, range, sizeof(range));
    memcpy(slave.rx_packet.data, packet, n);
    slave.rx_expected_length = n;
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, dxl_slave_handle_packet(&slave));
    TEST_ASSERT_EQUAL_UINT16(44u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT8(0xfdu, fast_hal.tx[41]);
    TEST_ASSERT_EQUAL_UINT16(dxl_crc16_calc(0u, fast_hal.tx, 42u),
                             DXL_MAKEWORD(fast_hal.tx[42], fast_hal.tx[43]));

    n = test_build_fast_sync_read_packet(packet, 64u, 32u, ids, 1u);
    memcpy(slave.rx_packet.data, packet, n);
    slave.rx_expected_length = n;
    dxl_ct_set_read_callback(&ct, read_into_owned_buffer, slave.tx_buffer + 10u);
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_NONE, dxl_slave_handle_packet(&slave));
    TEST_ASSERT_EQUAL_UINT16(44u, fast_hal.tx_len);
    TEST_ASSERT_EQUAL_UINT8(0xffu, fast_hal.tx[40]);
    TEST_ASSERT_EQUAL_UINT8(0xfdu, fast_hal.tx[41]);
    TEST_ASSERT_EQUAL_UINT16(dxl_crc16_calc(0u, fast_hal.tx, 42u),
                             DXL_MAKEWORD(fast_hal.tx[42], fast_hal.tx[43]));

    hal.tx_start_async = true;
    hal.tx_busy = hal_tx_busy;
    fast_tx_busy = true;
    slave.tx_buffer[10] = 0x5au;
    slave.deferred_response[0] = 0xa5u;
    TEST_ASSERT_EQUAL_UINT8(DXL_ERR_RESULT_FAIL, dxl_slave_handle_packet(&slave));
    TEST_ASSERT_EQUAL_UINT8(0x5au, slave.tx_buffer[10]);
    TEST_ASSERT_EQUAL_UINT8(0xa5u, slave.deferred_response[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_fast_chain_uses_only_predecessors);
    RUN_TEST(test_packet_read_captures_once_and_preserves_busy_buffers);
    RUN_TEST(test_response_only_timeout_tracks_last_partial_span);
    RUN_TEST(test_generic_preemption_between_predecessor_bytes_expires);
    RUN_TEST(test_expired_predecessor_view_cancels_reply);
    RUN_TEST(test_fast_predecessor_crc_recovery_preserves_following_ping);
    RUN_TEST(test_fast_counted_reports_only_consumed_request);
    RUN_TEST(test_prepared_read_view_retains_snapshot_through_tx_retry);
    RUN_TEST(test_deinit_releases_ordinary_capture_once);
    RUN_TEST(test_deinit_releases_ordinary_borrow_once);
    RUN_TEST(test_deinit_releases_deferred_borrow_once);
    RUN_TEST(test_cancel_then_deinit_does_not_release_twice);
    RUN_TEST(test_deferred_crc_retry_preserves_length_and_busy_storage);
    RUN_TEST(test_write_notification_routing_preserves_indirect_and_custom_callbacks);
    RUN_TEST(test_fast_reads_ignore_ct_delay);
#if DXL_TX_BUFFER_SIZE >= DXL_MAX_STUFFED_STATUS_SIZE
    RUN_TEST(test_max_read_reserves_stuffing_across_build_steps);
    RUN_TEST(test_direct_status_reserves_error_payload_boundary);
    RUN_TEST(test_status_headroom_is_not_extra_parameter_space);
#endif
    RUN_TEST(test_fast_first_slot_capacity_boundary);
    RUN_TEST(test_delayed_status_reserves_finalized_packet);
    RUN_TEST(test_streaming_stops_after_async_tx_takes_ownership);
    RUN_TEST(test_fast_write_notifications_have_one_owner_and_skip_same_value);
    RUN_TEST(test_async_tx_view_remains_immutable_until_complete);
    RUN_TEST(test_fast_chain_oversized_local_slot_is_silent_and_bounded);
    RUN_TEST(test_fast_chain_success_geometry_all_paths);
    RUN_TEST(test_fast_chain_error_geometry_all_positions_and_paths);
    RUN_TEST(test_generic_fast_reply_never_uses_tx_patch);
    RUN_TEST(test_unknown_opcode_response_policy_matches_dispatchers);
    RUN_TEST(test_fast_first_consumes_request_before_tail_drain);
    RUN_TEST(test_fast_tail_stops_before_partial_header);
    RUN_TEST(test_deferred_write_tx_failure_does_not_reexecute);
    RUN_TEST(test_deferred_factory_reset_tx_failure_does_not_reexecute);
    RUN_TEST(test_streamed_write_tx_failure_does_not_reexecute);
    RUN_TEST(test_write_tx_failure_does_not_reexecute);
    RUN_TEST(test_fast_engine_default_return_delay_is_zero);
    RUN_TEST(test_fast_engine_reboot_waits_for_delayed_status);
    RUN_TEST(test_fast_engine_reboot_waits_for_async_tx_complete);
    RUN_TEST(test_fast_lifecycle_rejects_before_success);
    RUN_TEST(test_lifecycle_status_return_policy);
    RUN_TEST(test_fast_engine_reboot_rejects_pending_side_effect_conflict);
    RUN_TEST(test_fast_engine_reboot_broadcast_waits_for_active_async_tx);
    RUN_TEST(test_fast_engine_bootloader_rejects_pending_side_effect_conflict);
    RUN_TEST(test_fast_engine_factory_reset_rejects_pending_side_effect_before_prepare);
    RUN_TEST(test_fast_engine_factory_reset_prepare_success_schedules_post);
    RUN_TEST(test_fast_engine_factory_reset_prepare_failure_has_no_post);
    RUN_TEST(test_fast_engine_factory_reset_without_prepare_preserves_post);
    RUN_TEST(test_streaming_factory_reset_prepare_is_not_retried_after_tx_failure);
    RUN_TEST(test_fast_engine_ping);
    RUN_TEST(test_ping_payload_is_stuffed_and_crc_covers_wire_bytes);
    RUN_TEST(test_fast_engine_normal_read_uses_generic_status_path);
    RUN_TEST(test_fast_engine_stuffed_request_falls_back_unconsumed);
    RUN_TEST(test_fast_hold_short_partial_packet_expires);
    RUN_TEST(test_fast_hold_valid_partial_packet_expires);
    RUN_TEST(test_fast_engine_short_partial_packet_expires_to_fallback);
    RUN_TEST(test_fast_engine_valid_partial_packet_expires_to_fallback);
    RUN_TEST(test_fast_engine_direct_read);
    RUN_TEST(test_fast_engine_sync_read_direct);
    RUN_TEST(test_fast_engine_bulk_read_direct);
    RUN_TEST(test_fast_engine_fast_sync_read_direct);
    RUN_TEST(test_fast_engine_fast_sync_read_rejects_too_many_devices);
    RUN_TEST(test_fast_engine_fast_read_window_serves_subrange_before_custom_read_cb);
    RUN_TEST(test_fast_engine_fast_read_window_miss_uses_normal_path);
    RUN_TEST(test_fast_engine_mutable_fast_read_window_uses_complete_packet_tx);
    RUN_TEST(test_fast_engine_stable_fast_read_window_uses_complete_packet_tx);
    RUN_TEST(test_fast_engine_releases_stable_fast_read_view_after_complete_packet_tx);
    RUN_TEST(test_fast_engine_indirect_fast_read_uses_stable_source_window);
    RUN_TEST(test_fast_engine_partial_fast_read_cb_falls_back_for_other_ranges);
    RUN_TEST(test_fast_engine_fast_sync_read_uses_unstuffed_view);
    RUN_TEST(test_fast_engine_fast_bulk_read_direct);
    RUN_TEST(test_fast_engine_fast_bulk_read_rejects_combined_length_overflow);
    RUN_TEST(test_fast_engine_fast_bulk_read_uses_complete_packet_tx);
    RUN_TEST(test_fast_engine_fast_bulk_indirect_uses_stable_source_window);
    RUN_TEST(test_ct_prepare_read_view_direct);
    RUN_TEST(test_ct_prepare_read_view_all_readable_access_cache);
    RUN_TEST(test_ct_prepare_read_view_indirect_mapped);
    RUN_TEST(test_ct_prepare_read_view_invalid_indirect_maps_zero);
    RUN_TEST(test_ct_indirect_data_contiguous_source_mapped);
    RUN_TEST(test_ct_indirect_data_contiguous_source_rejects_gap);
    RUN_TEST(test_ct_indirect_data_contiguous_source_rejects_unreadable_target);
    RUN_TEST(test_ct_prepare_read_view_indirect_denies_unreadable_target);
    RUN_TEST(test_ct_prepare_status_read_view_marks_unstuffed_safe);
    RUN_TEST(test_ct_prepare_status_read_view_detects_status_error_boundary);
    RUN_TEST(test_ct_prepare_status_read_view_checks_requested_payload);
    RUN_TEST(test_ct_prepare_status_read_view_direct_writes_checked_on_demand);
    RUN_TEST(test_ct_direct_same_value_write_does_not_notify);
    RUN_TEST(test_fast_engine_custom_read_cb_direct_falls_back);
    RUN_TEST(test_fast_engine_write_ack_and_mutation);
    RUN_TEST(test_fast_engine_write_event_preserves_packet_context);
    RUN_TEST(test_fast_engine_direct_write_calls_fast_notify);
    RUN_TEST(test_fast_engine_indirect_read_shadow);
    RUN_TEST(test_fast_engine_indirect_address_fast_write_updates_cache);
    RUN_TEST(test_fast_engine_indirect_data_fast_write_maps_target);
    RUN_TEST(test_streaming_fast_sync_read_consumes_incrementally_without_rx_view);
    RUN_TEST(test_streaming_read_uses_incremental_crc_and_fast_dispatch);
    RUN_TEST(test_streaming_stale_partial_packet_resets_before_next_ping);
    RUN_TEST(test_streaming_policy_defers_read_until_background_dispatch);
    RUN_TEST(test_streaming_policy_defers_max_payload_read_until_background_dispatch);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_status_builds_over_steps);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_stuffs_payload_once);
    RUN_TEST(test_streaming_policy_pending_status_cycle_budget_yields_and_resumes);
    RUN_TEST(test_pending_crc_budget_preserves_stuffed_frame_and_capture_budget);
    RUN_TEST(test_span_builder_matches_wire_and_releases_once);
    RUN_TEST(test_span_provider_end_releases_job);
    RUN_TEST(test_partial_span_deinit_releases_job);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_captures_and_releases_view);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_capture_phase_releases_after_copy);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_captures_no_release_view_over_steps);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_uses_chunked_capture_view);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_borrows_stable_view_until_build_finishes);
    RUN_TEST(test_streaming_policy_budgeted_normal_read_borrows_stable_view_without_release);
    RUN_TEST(test_streaming_policy_budgeted_sync_read_first_status_builds_over_steps);
    RUN_TEST(test_streaming_policy_budgeted_bulk_read_first_status_builds_over_steps);
    RUN_TEST(test_streaming_policy_budgeted_sync_read_nonfirst_snoops_while_building);
    RUN_TEST(test_streaming_policy_budgeted_sync_read_nonfirst_captures_and_releases_view);
    RUN_TEST(test_streaming_policy_budgeted_bulk_read_nonfirst_defers_after_build);
    RUN_TEST(test_dispatch_policy_stats_reset_preserves_pending_packet);
    RUN_TEST(test_fast_parser_preserves_wire_order_behind_deferred_request);
    RUN_TEST(test_streaming_policy_allows_fast_sync_read_in_realtime);
    RUN_TEST(test_streaming_crc_error_drops_broadcast_fast_read);
    return UNITY_END();
}
