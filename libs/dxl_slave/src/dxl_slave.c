/* Transport, bus ordering and combined status packets. */
#include "dxl_internal.h"
#include "dxl_packet_bytes.h"
#include <string.h>

#ifndef DXL_CRC_STM32_STRICT_HW
#define DXL_CRC_STM32_STRICT_HW 0
#endif

#if DXL_CRC_STM32_STRICT_HW != 0 && DXL_CRC_STM32_STRICT_HW != 1
#error "DXL_CRC_STM32_STRICT_HW must be 0 or 1"
#endif

/* Combined responses are not stuffed. Their payload offsets never move. */
enum {
    DXL_FAST_FIRST_PREFIX = DXL_PKT_STATUS_PARAM0 + 1u,
    DXL_FAST_FOLLOWER_PREFIX = 2u
};

#include "dxl_fast_profile.h"

#if DXL_ENABLE_FAST_SYNC_OPT
static bool dxl_slave_opt_start_read(dxl_slave_t *slave, uint8_t error);
#endif
static void dxl_slave_mark_fast_residue_activity(dxl_slave_t *slave);
static bool dxl_slave_parser_partial_active(const dxl_slave_t *slave);
static bool dxl_slave_fast_transport_ready(const dxl_slave_t *slave);
static bool dxl_slave_stream_crc_valid(const dxl_slave_t *slave);
static bool dxl_slave_deferred_instruction_blocks_realtime(const dxl_slave_t *slave);
static bool dxl_slave_fast_open_unstuffed_read(dxl_slave_t *slave,
                                               uint16_t address,
                                               uint16_t length,
                                               dxl_fast_read_view_t *view,
                                               bool *fast_supported);
static dxl_fast_result_t dxl_slave_dispatch_owned(dxl_slave_t *slave,
                                                   const uint8_t *packet,
                                                   uint16_t total_length,
                                                   bool direct);
static bool dxl_slave_packet_may_need_return_delay(const dxl_slave_t *slave,
                                                   const uint8_t *packet);
static bool dxl_slave_defer_fast_status_read_view(dxl_slave_t *slave, uint8_t error,
                                                  dxl_fast_read_view_t *view,
                                                  uint8_t position);
static bool dxl_send_prefilled_fast(dxl_slave_t *slave, uint8_t error,
                                    uint16_t data_length, uint16_t all_devices_data_total,
                                    bool use_ct_delay);
static bool send_fast_status_combined_read_view(dxl_slave_t *slave, uint8_t error,
                                                dxl_fast_read_view_t *view,
                                                uint16_t all_devices_data_total);

static uint32_t dxl_debug_first_word(const uint8_t *packet, uint16_t length)
{
    uint32_t word = 0u;
    uint16_t count = length < 4u ? length : 4u;

    if (packet == NULL) {
        return 0u;
    }
    for (uint16_t i = 0u; i < count; i++) {
        word |= (uint32_t)packet[i] << (i * 8u);
    }
    return word;
}

static uint32_t dxl_debug_word_at(const uint8_t *packet, uint16_t length, uint16_t offset)
{
    uint32_t word = 0u;
    uint16_t available;

    if (packet == NULL || offset >= length) {
        return 0u;
    }
    available = (uint16_t)(length - offset);
    if (available > 4u) {
        available = 4u;
    }
    for (uint16_t i = 0u; i < available; i++) {
        word |= (uint32_t)packet[offset + i] << (i * 8u);
    }
    return word;
}

static void dxl_slave_mark_rx_error(dxl_slave_t *slave,
                                    dxl_rx_error_reason_t reason,
                                    uint32_t detail0,
                                    uint32_t detail1,
                                    uint32_t detail2,
                                    uint32_t detail3)
{
    if (slave == NULL) {
        return;
    }

    slave->rx_error_count++;
    slave->last_rx_error_reason = (uint32_t)reason;
    slave->last_rx_error_detail0 = detail0;
    slave->last_rx_error_detail1 = detail1;
    slave->last_rx_error_detail2 = detail2;
    slave->last_rx_error_detail3 = detail3;
}

static uint16_t dxl_fast_crc16_calc(dxl_slave_t *slave,
                                    uint16_t crc_accum,
                                    const uint8_t *data,
                                    uint16_t data_size)
{
    if (data == NULL || data_size == 0u) {
        return crc_accum;
    }

#if DXL_CRC_STM32_STRICT_HW
    /*
     * The target startup gate has already proved the accelerated backend.
     * Do not retain or silently enter a software path whose latency can break
     * the realtime response contract at 6 Mbps.
     */
    (void)slave;
    return dxl_crc16_calc(crc_accum, data, data_size);
#else
    uint16_t sw_max = DXL_FAST_SW_CRC_MAX_BYTES;
    if (slave != NULL && slave->fast_crc_policy.software_max_bytes != 0u) {
        sw_max = slave->fast_crc_policy.software_max_bytes;
    }

    if (data_size <= sw_max) {
        return dxl_crc16_calc_sw(crc_accum, data, data_size);
    }

    return dxl_crc16_calc(crc_accum, data, data_size);
#endif
}

static bool dxl_fast_tx_started_async(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->hal != NULL &&
           slave->hal->tx_start_async &&
           slave->hal->tx_busy != NULL;
}

static void dxl_fast_prepare_tx_direction(dxl_slave_t *slave)
{
    if (slave != NULL &&
        slave->hal != NULL &&
        !slave->hal->tx_start_controls_direction) {
        slave->hal->set_direction(slave->hal, DXL_DIR_TX);
    }
}

bool dxl_slave_start_packet_tx_now(dxl_slave_t *slave,
                                   const uint8_t *packet,
                                   uint16_t length)
{
    if (dxl_slave_async_tx_busy(slave)) return false;

    bool tx_ok = false;
    bool tx_started_async = false;

    if (slave == NULL || slave->hal == NULL || packet == NULL || length == 0u) {
        return false;
    }

    dxl_fast_prepare_tx_direction(slave);

    if (slave->hal->tx_start_view != NULL) {
        tx_ok = slave->hal->tx_start_view(slave->hal, packet, length);
    } else if (slave->hal->tx_start_copy != NULL) {
        tx_ok = slave->hal->tx_start_copy(slave->hal, packet, length);
    } else if (slave->hal->write != NULL) {
        tx_ok = slave->hal->write(slave->hal, packet, length) == length;
    } else if (slave->hal->write_stream != NULL) {
        tx_ok = slave->hal->write_stream(slave->hal, packet, length) == length;
    }

    if (tx_ok) {
        tx_started_async = dxl_fast_tx_started_async(slave);
    }
    if (!tx_started_async && slave->hal->flush_tx != NULL) {
        slave->hal->flush_tx(slave->hal);
    }
    if (!tx_started_async) {
        slave->hal->set_direction(slave->hal, DXL_DIR_RX);
    }
    if (tx_ok) {
        slave->tx_packet_count++;
    }
    return tx_ok;
}

static void dxl_slave_mark_response_due_from_now(dxl_slave_t *slave)
{
    if (slave == NULL ||
        slave->return_delay_us == 0u ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL) {
        return;
    }

    slave->return_delay_due_time_us =
        slave->hal->get_time_us(slave->hal) + slave->return_delay_us;
    slave->return_delay_due_active = 1u;
}

/* A zero Return Delay Time needs neither a clock read nor an opcode lookup.
 * Deferred followers explicitly restart the timer when their slot opens. */
static void dxl_slave_mark_response_due(dxl_slave_t *slave, const uint8_t *packet)
{
    if (slave->return_delay_us && !slave->return_delay_due_active &&
        dxl_slave_packet_may_need_return_delay(slave, packet)) {
        dxl_slave_mark_response_due_from_now(slave);
    }
}

void dxl_slave_clear_response_due(dxl_slave_t *slave)
{
    if (slave != NULL) {
        slave->return_delay_due_active = 0u;
        slave->return_delay_due_time_us = 0u;
    }
}

static bool dxl_slave_return_delay_waiting(dxl_slave_t *slave,
                                           uint32_t *due_time_us)
{
    uint32_t now;
    uint32_t due;

    if (slave == NULL ||
        slave->return_delay_us == 0u ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL) {
        if (slave != NULL) {
            slave->return_delay_due_active = 0u;
        }
        return false;
    }

    now = slave->hal->get_time_us(slave->hal);
    due = slave->return_delay_due_active != 0u ?
          slave->return_delay_due_time_us :
          now + slave->return_delay_us;

    if ((int32_t)(now - due) >= 0) {
        slave->return_delay_due_active = 0u;
        return false;
    }

    if (due_time_us != NULL) {
        *due_time_us = due;
    }
    return true;
}

static void dxl_slave_schedule_tx(dxl_slave_t *slave, dxl_delayed_tx_source_t source,
                                  uint16_t length, uint32_t due_time_us)
{
    slave->delayed_tx_active = 1u;
    slave->delayed_tx_source = (uint8_t)source;
    slave->delayed_tx_len = length;
    slave->delayed_tx_due_time_us = due_time_us;
    slave->return_delay_due_active = 0u;
}

bool dxl_slave_arm_delayed_tx(dxl_slave_t *slave,
                              dxl_delayed_tx_source_t source,
                              uint16_t length)
{
    uint32_t due_time_us = 0u;

    if (slave == NULL || length == 0u) {
        return false;
    }
    if (!dxl_slave_return_delay_waiting(slave, &due_time_us)) {
        return false;
    }
    if (slave->delayed_tx_active != 0u) {
        return false;
    }

    dxl_slave_schedule_tx(slave, source, length, due_time_us);
    return true;
}

static void dxl_slave_clear_deferred_after_tx(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    if (slave->deferred_is_fast) {
        slave->deferred_fast_bytes_before = 0u;
        slave->deferred_fast_bytes_seen = 0u;
        slave->deferred_fast_bytes_after = 0u;
        slave->deferred_responses_before = 0u;
        slave->deferred_responses_seen = 0u;
        slave->bus_crc_accum = 0u;
        slave->deferred_is_fast = false;
        slave->fast_residue_last_us = 0u;
    }
#if DXL_ENABLE_TIMED_SLOT
    slave->deferred_due_time_us = 0u;
#endif
    slave->deferred_pending = false;
    dxl_slave_clear_normal_snoop_timeout(slave);
}

bool dxl_slave_resume_delayed_tx(dxl_slave_t *slave)
{
    const uint8_t *packet;
    bool tx_ok;

    if (slave->hal == NULL || slave->hal->get_time_us == NULL) {
        dxl_slave_cancel_deferred(slave);
        slave->delayed_tx_active = 0u;
        return false;
    }
    if ((int32_t)(slave->hal->get_time_us(slave->hal) -
                  slave->delayed_tx_due_time_us) < 0) {
        return false;
    }

#if DXL_ENABLE_FAST_SYNC_OPT
    if (slave->delayed_tx_source == DXL_DELAYED_TX_OPT_READ) {
        if (dxl_slave_async_tx_busy(slave)) return false;
        slave->delayed_tx_active = 0u; /* Allow the common Fast builder to own TX storage. */
        bool started = dxl_slave_opt_start_read(slave, slave->opt_delayed_read_error);
        if (slave->delayed_tx_active == 0u) slave->delayed_tx_source = DXL_DELAYED_TX_NONE;
        return started;
    }
#endif
    packet = slave->delayed_tx_source == (uint8_t)DXL_DELAYED_TX_DEFERRED ?
             slave->deferred_response :
             slave->tx_buffer;
    tx_ok = dxl_slave_start_packet_tx_now(slave, packet, slave->delayed_tx_len);
    if (tx_ok) {
        if (slave->delayed_tx_source == (uint8_t)DXL_DELAYED_TX_DEFERRED) {
            dxl_slave_clear_deferred_after_tx(slave);
        }
        slave->delayed_tx_active = 0u;
        slave->delayed_tx_source = (uint8_t)DXL_DELAYED_TX_NONE;
        slave->delayed_tx_len = 0u;
        slave->delayed_tx_due_time_us = 0u;
    }
    return tx_ok;
}

bool dxl_slave_send_or_delay_tx_buffer(dxl_slave_t *slave,
                                       uint16_t length)
{
    if (slave == NULL || slave->delayed_tx_active != 0u) {
        return false;
    }
    if (dxl_slave_arm_delayed_tx(slave, DXL_DELAYED_TX_BUFFER, length)) {
        return true;
    }
    return dxl_slave_start_packet_tx_now(slave, slave->tx_buffer, length);
}

static bool dxl_fast_combined_length_valid(uint32_t all_data_total,
                                           uint16_t device_count,
                                           uint16_t *checked_data_total)
{
    uint32_t combined_length;

    if (checked_data_total == NULL ||
        device_count == 0u ||
        device_count > DXL_FAST_MAX_DEVICES) {
        return false;
    }

    /*
     * Fast Read's first status length covers all device payloads plus one
     * [ERR, ID, CRC_L, CRC_H] entry per device and the STATUS instruction.
     */
    combined_length = all_data_total + (4u * device_count) + 1u;
    if (all_data_total > UINT16_MAX || combined_length > UINT16_MAX) {
        return false;
    }

    *checked_data_total = (uint16_t)all_data_total;
    return true;
}

static bool dxl_fast_slot_fits_tx(uint16_t length, uint8_t position)
{
    /* Extra storage for escaped status packets is not a larger Fast slot. */
    const uint32_t prefix = position == 0u ? DXL_FAST_FIRST_PREFIX : DXL_FAST_FOLLOWER_PREFIX;
    const uint32_t slot = prefix + length + 2u;
    return length <= DXL_MAX_PARAM_SIZE && slot <= DXL_MAX_PACKET_SIZE &&
           slot <= DXL_TX_BUFFER_SIZE;
}

static uint16_t dxl_fast_entry_total_len(uint8_t index, uint16_t data_length)
{
    return index == 0u ? (uint16_t)(12u + data_length)
                       : (uint16_t)(4u + data_length);
}

static uint16_t dxl_fast_entry_id_offset(uint8_t index)
{
    return index == 0u ? 9u : 1u;
}

static uint16_t dxl_fast_entry_crc_offset(uint8_t index, uint16_t data_length)
{
    return index == 0u ? (uint16_t)(10u + data_length)
                       : (uint16_t)(2u + data_length);
}

static void dxl_slave_fast_chain_clear(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    slave->fast_chain_count = 0;
    slave->fast_chain_position = 0;
    slave->fast_chain_snoop_index = 0;
    slave->fast_chain_entry_byte_index = 0;
    slave->fast_chain_entry_crc_expected = 0;
    slave->fast_chain_entry_crc_l = 0;
    slave->fast_chain_validation_failed = false;
}

static void dxl_slave_fast_chain_begin(dxl_slave_t *slave, uint8_t count, uint8_t position)
{
    slave->fast_chain_count = count;
    slave->fast_chain_position = position;
    slave->fast_chain_snoop_index = 0;
    slave->fast_chain_entry_byte_index = 0;
    slave->fast_chain_entry_crc_expected = 0;
    slave->fast_chain_entry_crc_l = 0;
    slave->fast_chain_validation_failed = false;
}

/* Bytes since crc_start have been validated structurally, but their CRC
 * is folded only at a wire CRC boundary or before returning the DMA view. */
static bool dxl_slave_fast_chain_validate_snoop_byte(dxl_slave_t *slave,
                                                      const uint8_t *cursor,
                                                      const uint8_t **crc_start)
{
    const uint8_t byte = *cursor;
    uint8_t entry_index;
    uint16_t data_length;
    uint16_t id_offset;
    uint16_t crc_offset;
    uint16_t total_len;

    if (slave == NULL ||
        slave->fast_chain_count == 0u ||
        slave->fast_chain_snoop_index >= slave->fast_chain_position ||
        slave->fast_chain_snoop_index >= slave->fast_chain_count) {
        return true;
    }

    entry_index = slave->fast_chain_snoop_index;
    data_length = slave->fast_chain_lengths[entry_index];
    id_offset = dxl_fast_entry_id_offset(entry_index);
    crc_offset = dxl_fast_entry_crc_offset(entry_index, data_length);
    total_len = dxl_fast_entry_total_len(entry_index, data_length);

    if (slave->fast_chain_entry_byte_index == id_offset &&
        byte != slave->fast_chain_ids[entry_index]) {
        slave->fast_chain_validation_error_count++;
        slave->fast_chain_validation_failed = true;
        return false;
    }

    if (slave->fast_chain_entry_byte_index == crc_offset) {
        if (cursor != *crc_start) {
            slave->bus_crc_accum = dxl_crc16_calc(slave->bus_crc_accum, *crc_start,
                                                  (uint16_t)(cursor - *crc_start));
            *crc_start = cursor;
        }
        slave->fast_chain_entry_crc_expected = slave->bus_crc_accum;
        slave->fast_chain_entry_crc_l = byte;
    } else if (slave->fast_chain_entry_byte_index == (uint16_t)(crc_offset + 1u)) {
        uint16_t received_crc = (uint16_t)slave->fast_chain_entry_crc_l |
                                ((uint16_t)byte << 8);
        if (received_crc != slave->fast_chain_entry_crc_expected) {
            slave->fast_chain_validation_error_count++;
            slave->fast_chain_validation_failed = true;
            return false;
        }
    }

    slave->fast_chain_entry_byte_index++;
    if (slave->fast_chain_entry_byte_index >= total_len) {
        slave->fast_chain_snoop_index++;
        slave->fast_chain_entry_byte_index = 0;
        slave->fast_chain_entry_crc_expected = 0;
        slave->fast_chain_entry_crc_l = 0;
    }

    return true;
}

static void dxl_slave_set_fast_deferred_wait(dxl_slave_t *slave,
                                             uint16_t bytes_before,
                                             uint16_t bytes_after)
{
    if (slave == NULL) {
        return;
    }

    slave->deferred_fast_bytes_before = bytes_before;
    slave->deferred_fast_bytes_seen = 0;
    slave->deferred_fast_bytes_after = bytes_after;
    slave->deferred_responses_before = bytes_before > 0 ? 1u : 0u;
    slave->deferred_responses_seen = 0;
    slave->bus_crc_accum = 0;
    slave->fast_deferred_wait_count++;
    dxl_slave_mark_fast_residue_activity(slave);
}

static void dxl_slave_clear_fast_residue_state(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    if (slave->deferred_is_fast) {
        slave->deferred_pending = false;
        slave->deferred_response_len = 0;
    }

    slave->deferred_responses_before = 0;
    slave->deferred_responses_seen = 0;
    slave->deferred_is_fast = false;
    slave->bus_crc_accum = 0;
    slave->deferred_fast_bytes_before = 0;
    slave->deferred_fast_bytes_seen = 0;
    slave->deferred_fast_bytes_after = 0;
    slave->fast_residue_last_us = 0;
    dxl_slave_fast_chain_clear(slave);
}

#if DXL_ENABLE_FAST_SYNC_OPT
void dxl_slave_opt_clear(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    if (slave->delayed_tx_active && slave->delayed_tx_source == DXL_DELAYED_TX_OPT_READ) {
        dxl_slave_cancel_deferred(slave);
    }
    slave->opt_chain_loaded = false;
    slave->opt_read_configured = false;
    slave->opt_write_configured = false;
    slave->opt_read_address = 0u;
    slave->opt_read_length = 0u;
    slave->opt_read_total = 0u;
    slave->opt_write_address = 0u;
    slave->opt_write_length = 0u;
    slave->opt_write_total = 0u;
    slave->opt_write_offset = 0u;
    slave->opt_write_layout_known = false;
    slave->opt_id_count = 0u;
    slave->opt_position = 0xffu;
}

static bool dxl_slave_opt_same_ids(const dxl_slave_t *slave,
                                   const uint8_t *ids,
                                   uint8_t id_count)
{
    if (slave == NULL || ids == NULL || id_count != slave->opt_id_count) {
        return false;
    }

    for (uint8_t i = 0u; i < id_count; i++) {
        if (ids[i] != slave->opt_ids[i]) {
            return false;
        }
    }
    return true;
}

/* Open a correctly sized Fast slot. The builder captures it before releasing the view. */
static uint8_t dxl_slave_opt_open_read(dxl_slave_t *slave, dxl_fast_read_view_t *view)
{
    if (dxl_slave_fast_open_unstuffed_read(slave, slave->opt_read_address,
                                           slave->opt_read_length, view, NULL) &&
        view->length == slave->opt_read_length) {
        return DXL_ERR_NONE;
    }
    dxl_slave_release_fast_read_view(view);
    *view = (dxl_fast_read_view_t){ .length = slave->opt_read_length };
    return DXL_ERR_ACCESS;
}

static bool dxl_slave_opt_start_response(dxl_slave_t *slave, uint8_t error,
                                         bool read_data, const uint8_t *ids, uint8_t count, uint8_t position)
{
    uint16_t length = read_data ? slave->opt_read_length : 0u;
    uint16_t total;

    if (position >= count || !dxl_fast_slot_fits_tx(length, position) ||
        !dxl_fast_combined_length_valid(read_data ? slave->opt_read_total : 0u, count, &total)) {
        return false;
    }
    slave->sync_position = position;
    slave->sync_total = count;
    dxl_fast_read_view_t view;
    if (read_data && !slave->opt_capture_reserved) {
        /* The provider initializes the view, including on failure. */
        uint8_t read_error = dxl_slave_opt_open_read(slave, &view);
        if (error == DXL_ERR_NONE) error = read_error;
    } else {
        view = (dxl_fast_read_view_t){0};
        if (read_data) {
            slave->opt_finish_capture(false);
            slave->opt_capture_reserved = false;
            view.data = slave->fast_response_snapshot;
            view.length = length;
        }
    }
    if (position == 0u) {
        if (read_data) return send_fast_status_combined_read_view(slave, error, &view, total);
        return dxl_send_prefilled_fast(slave, error, 0u, total, true);
    }
    if (!dxl_slave_defer_fast_status_read_view(slave, error, &view, position)) return false;

    /* Preserve only the immutable predecessor layout between reads. Fast
     * commands, setup ACKs and read reconfiguration invalidate it. The
     * snapshot above and the validation cursor below are always fresh. */
    if (!read_data || !slave->opt_chain_loaded) {
        size_t length_bytes = position * sizeof(slave->fast_chain_lengths[0]);
        memcpy(slave->fast_chain_ids, ids, position);
        if (read_data) {
            memcpy(slave->fast_chain_lengths, slave->opt_read_lengths, length_bytes);
        } else {
            memset(slave->fast_chain_lengths, 0, length_bytes);
        }
        slave->opt_chain_loaded = read_data;
    }
    uint16_t before = read_data ? slave->opt_read_bytes_before : 8u + 4u * position;
    uint16_t after = read_data ? slave->opt_read_bytes_after : 4u * (count - position - 1u);
    dxl_slave_fast_chain_begin(slave, count, position);
    dxl_slave_set_fast_deferred_wait(slave, before, after);
    return true;
}

static bool dxl_slave_opt_start_read(dxl_slave_t *slave, uint8_t error)
{
    return slave->opt_read_configured &&
           dxl_slave_opt_start_response(slave, error, true, slave->opt_ids, slave->opt_id_count, slave->opt_position);
}

/* The caller validated the frame against the configured layout. Plain
 * Optimized Write requires access to the entire addressed span. Only Read
 * After Write skips protected bytes while preserving each field's offset. */
static bool dxl_opt_apply_write(dxl_slave_t *slave, const uint8_t *params, bool combined)
{
    dxl_control_table_t *ct = slave->control_table;
    const uint16_t address = slave->opt_write_address;
    const uint16_t length = slave->opt_write_length;
    const uint8_t *data = params + 1u + slave->opt_write_offset;
    if (dxl_ct_can_write(ct, address, length)) {
        return dxl_slave_fast_write_span(slave, address, data, length) == length;
    }
    if (!combined || ct == NULL) return false;

    /* Keep contiguous fields together for validation and notification. */
    bool ok = true;
    uint16_t offset = 0u;
    while (offset < length && (uint32_t)address + offset < ct->size) {
        uint16_t start = offset;
        if (!dxl_ct_can_write(ct, address + offset, 1u)) {
            ++offset;
            continue;
        }
        do {
            ++offset;
        } while (offset < length && (uint32_t)address + offset < ct->size &&
                 address + offset != ct->indirect_data_base &&
                 dxl_ct_can_write(ct, address + offset, 1u));
        uint16_t count = offset - start;
        if (dxl_slave_fast_write_span(slave, address + start, data + start, count) != count) {
            ok = false;
        }
    }
    return ok;
}
#endif

static bool dxl_slave_waiting_for_fast_predecessors(const dxl_slave_t *slave)
{
    return slave->deferred_pending && slave->deferred_is_fast &&
           slave->deferred_fast_bytes_seen < slave->deferred_fast_bytes_before;
}

static void dxl_slave_mark_fast_residue_activity(dxl_slave_t *slave)
{
    if (slave == NULL || slave->hal == NULL || slave->hal->get_time_us == NULL) {
        return;
    }

    slave->fast_residue_last_us = slave->hal->get_time_us(slave->hal);
}

static bool dxl_slave_check_fast_residue_timeout(dxl_slave_t *slave)
{
    if (slave == NULL || slave->hal == NULL || slave->hal->get_time_us == NULL ||
        slave->fast_residue_timeout_us == 0u ||
        !dxl_slave_waiting_for_fast_predecessors(slave)) {
        return false;
    }

    if (dxl_time_elapsed_us(slave->hal, slave->fast_residue_last_us) < slave->fast_residue_timeout_us) {
        return false;
    }

    dxl_slave_clear_fast_residue_state(slave);
    dxl_slave_reset_parser(slave);
    slave->fast_residue_timeout_count++;
    return true;
}

static void dxl_slave_clear_fast_hold_state(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    slave->fast_hold_last_us = 0u;
    slave->fast_hold_pending_count = 0u;
}

static bool dxl_slave_should_keep_fast_hold(dxl_slave_t *slave, uint16_t pending)
{
    uint32_t now;

    if (slave == NULL || pending == 0u) {
        return false;
    }
    if (slave->hal == NULL ||
        slave->hal->get_time_us == NULL ||
        slave->fast_residue_timeout_us == 0u) {
        return true;
    }

    now = slave->hal->get_time_us(slave->hal);
    if (slave->fast_hold_pending_count == 0u ||
        slave->fast_hold_pending_count != pending) {
        slave->fast_hold_last_us = now;
        slave->fast_hold_pending_count = pending;
        return true;
    }

    if (dxl_time_elapsed_us(slave->hal, slave->fast_hold_last_us) < slave->fast_residue_timeout_us) {
        return true;
    }

    dxl_slave_clear_fast_hold_state(slave);
    slave->fast_residue_timeout_count++;
    return false;
}

#if DXL_ENABLE_TIMED_SLOT
static bool dxl_slave_timed_deferred_due(const dxl_slave_t *slave)
{
    uint32_t now;

    if (slave == NULL ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL ||
        !slave->deferred_pending ||
        slave->deferred_is_fast ||
        slave->deferred_response_mode != (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT ||
        slave->deferred_slot_us == 0u ||
        slave->deferred_due_time_us == 0u) {
        return false;
    }

    now = slave->hal->get_time_us(slave->hal);
    return (int32_t)(now - slave->deferred_due_time_us) >= 0;
}

static bool dxl_slave_timed_deferred_waiting(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->deferred_pending &&
           !slave->deferred_is_fast &&
           slave->deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT &&
           slave->deferred_slot_us > 0u &&
           slave->deferred_due_time_us != 0u;
}

static bool dxl_slave_check_timed_deferred(dxl_slave_t *slave)
{
    if (!dxl_slave_timed_deferred_due(slave)) {
        return false;
    }

    (void)dxl_slave_send_deferred_response(slave);
    return true;
}
#else
#define dxl_slave_timed_deferred_waiting(slave_) \
    ((void)(slave_), false)
#define dxl_slave_check_timed_deferred(slave_) \
    ((void)(slave_), false)
#endif

static bool dxl_slave_snoop_deferred_waiting(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->deferred_pending &&
           !slave->deferred_is_fast &&
#if DXL_ENABLE_TIMED_SLOT
           slave->deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_SNOOP &&
#endif
           slave->deferred_responses_before > slave->deferred_responses_seen;
}

static bool dxl_slave_normal_predecessor_waiting(
    const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->deferred_pending &&
           !slave->deferred_is_fast &&
           slave->deferred_responses_before >
               slave->deferred_responses_seen;
}

void dxl_slave_clear_normal_snoop_timeout(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }
    slave->deferred_snoop_last_activity_us = 0u;
    slave->deferred_snoop_activity_valid = false;
}

void dxl_slave_note_normal_snoop_activity(dxl_slave_t *slave)
{
    if (!dxl_slave_snoop_deferred_waiting(slave) ||
        slave->deferred_snoop_timeout_us == 0u ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL) {
        return;
    }
    slave->deferred_snoop_last_activity_us =
        slave->hal->get_time_us(slave->hal);
    slave->deferred_snoop_activity_valid = true;
}

void dxl_slave_arm_normal_snoop_timeout(dxl_slave_t *slave)
{
    dxl_slave_clear_normal_snoop_timeout(slave);
    dxl_slave_note_normal_snoop_activity(slave);
}

static bool dxl_slave_check_normal_snoop_timeout(dxl_slave_t *slave)
{
    if (!dxl_slave_snoop_deferred_waiting(slave) ||
        dxl_slave_has_pending_deferred_status(slave) ||
        slave->deferred_snoop_timeout_us == 0u ||
        !slave->deferred_snoop_activity_valid ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL ||
        dxl_time_elapsed_us(slave->hal,
                            slave->deferred_snoop_last_activity_us) <
            slave->deferred_snoop_timeout_us) {
        return false;
    }

    dxl_slave_cancel_deferred(slave);
    dxl_slave_reset_parser(slave);
    if (slave->deferred_snoop_timeout_count != UINT32_MAX) {
        slave->deferred_snoop_timeout_count++;
    }
    return true;
}

/* Called only for a complete frame while a normal predecessor is due. */
static bool dxl_slave_finish_snoop(dxl_slave_t *slave, bool allow_instruction_dispatch)
{
    bool sent = false;
    if (dxl_slave_stream_crc_valid(slave)) {
        slave->rx_expected_length = dxl_remove_stuffing(slave->rx_packet.data, slave->rx_expected_length);
        if (slave->rx_packet.data[DXL_PKT_INSTRUCTION] == DXL_INST_STATUS) {
            dxl_slave_notify_bus_response(slave);
            sent = dxl_slave_should_send_deferred(slave) && dxl_slave_send_deferred_response(slave);
        } else if (allow_instruction_dispatch) {
            (void)dxl_slave_handle_packet(slave);
        } else {
            dxl_slave_mark_rx_error(
                slave,
                DXL_RX_ERROR_SNOOP_NON_STATUS,
                slave->rx_expected_length,
                slave->rx_packet.data[DXL_PKT_INSTRUCTION],
                dxl_debug_first_word(slave->rx_packet.data,
                                     slave->rx_expected_length),
                dxl_debug_word_at(slave->rx_packet.data,
                                  slave->rx_expected_length,
                                  4u));
        }
    } else {
        const uint16_t actual = slave->crc_accum;
        const uint16_t expected = DXL_MAKEWORD(slave->rx_packet.data[slave->rx_expected_length - 2u],
                                               slave->rx_packet.data[slave->rx_expected_length - 1u]);
        dxl_slave_mark_rx_error(slave,
                                DXL_RX_ERROR_SNOOP_CRC,
                                slave->rx_expected_length,
                                ((uint32_t)expected << 16) | actual,
                                dxl_debug_first_word(slave->rx_packet.data,
                                                     slave->rx_expected_length),
                                dxl_debug_word_at(slave->rx_packet.data,
                                                  slave->rx_expected_length,
                                                  4u));
    }

    dxl_slave_reset_parser(slave);
    return sent;
}

/*
 * A normal status packet is variable length, so response-only service first
 * peeks through the fixed instruction byte before consuming an idle parser.
 * This is fail-closed when the HAL cannot peek: a newer instruction remains
 * untouched for the normal parser rather than being consumed under a response
 * fence. A parser already part-way through a snooped status may continue.
 */
static bool dxl_slave_response_owned_normal_snoop_ready(
    const dxl_slave_t *slave)
{
    uint8_t prefix[DXL_PKT_INSTRUCTION + 1u];
    uint16_t available;
    uint16_t packet_length;

    if (!dxl_slave_normal_predecessor_waiting(slave) ||
        slave->hal == NULL) {
        return false;
    }
    if (dxl_slave_parser_partial_active(slave)) {
        return true;
    }
    if (slave->parse_state != DXL_PARSE_IDLE ||
        slave->hal->rx_peek == NULL) {
        return false;
    }

    if (slave->hal->rx_pending != NULL) {
        available = slave->hal->rx_pending(slave->hal);
    } else if (slave->hal->available != NULL) {
        available = slave->hal->available(slave->hal);
    } else {
        return false;
    }
    if (available < sizeof(prefix) ||
        slave->hal->rx_peek(slave->hal,
                            0u,
                            prefix,
                            sizeof(prefix)) != sizeof(prefix)) {
        return false;
    }
    if (!dxl_is_valid_header(prefix) ||
        prefix[DXL_PKT_INSTRUCTION] != DXL_INST_STATUS) {
        return false;
    }

    packet_length =
        DXL_MAKEWORD(prefix[DXL_PKT_LENGTH_L],
                     prefix[DXL_PKT_LENGTH_H]);
    return packet_length >= 4u &&
           dxl_get_total_packet_size(packet_length) <= DXL_RX_BUFFER_SIZE;
}

/*============================================================================*/
/* Packet Parser State Machine                                                */
/*============================================================================*/

void dxl_slave_reset_parser(dxl_slave_t *slave)
{
    if (slave != NULL) {
        slave->parse_state = DXL_PARSE_IDLE;
        slave->rx_write_idx = 0;
        slave->rx_expected_length = 0;
        slave->crc_accum = 0;
        slave->parser_last_byte_us = 0u;
        slave->stuff_state = 0;
    }
}

void dxl_slave_reset_rx_stream(dxl_slave_t *slave)
{
    dxl_slave_cancel_deferred(slave);
    dxl_slave_clear_fast_hold_state(slave);
    dxl_slave_reset_parser(slave);
}

static bool dxl_slave_parser_partial_active(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->parse_state != DXL_PARSE_IDLE &&
           slave->parse_state != DXL_PARSE_COMPLETE &&
           slave->parse_state != DXL_PARSE_ERROR;
}

static bool dxl_slave_check_parser_stale(dxl_slave_t *slave)
{
    uint32_t now;

    if (slave == NULL ||
        slave->hal == NULL ||
        slave->hal->get_time_us == NULL ||
        slave->parser_stale_timeout_us == 0u ||
        !dxl_slave_parser_partial_active(slave)) {
        return false;
    }

    now = slave->hal->get_time_us(slave->hal);
    if ((uint32_t)(now - slave->parser_last_byte_us) <= slave->parser_stale_timeout_us) {
        return false;
    }

    slave->parser_stale_timeout_count++;
    dxl_slave_mark_rx_error(slave,
                            DXL_RX_ERROR_STALE_PARTIAL,
                            ((uint32_t)slave->parse_state << 16) |
                                slave->rx_write_idx,
                            slave->rx_expected_length,
                            dxl_debug_first_word(slave->rx_packet.data,
                                                 slave->rx_write_idx),
                            dxl_debug_word_at(slave->rx_packet.data,
                                              slave->rx_write_idx,
                                              4u));
    dxl_slave_reset_parser(slave);
    return true;
}

static void dxl_slave_accept_header(dxl_slave_t *slave)
{
    const uint16_t len = dxl_get_packet_length(slave->rx_packet.data);
    slave->rx_write_idx = DXL_PKT_INSTRUCTION;
    if (len < 3u || len > DXL_RX_BUFFER_SIZE - DXL_PKT_INSTRUCTION) {
        dxl_slave_mark_rx_error(slave, DXL_RX_ERROR_BAD_LENGTH,
                                (uint32_t)len + DXL_PKT_INSTRUCTION, 0u,
                                dxl_debug_first_word(slave->rx_packet.data, DXL_PKT_INSTRUCTION),
                                dxl_debug_word_at(slave->rx_packet.data, DXL_PKT_INSTRUCTION, DXL_PKT_ID));
        dxl_slave_reset_parser(slave);
        return;
    }
    slave->rx_expected_length = dxl_get_total_packet_size(len);
    slave->crc_accum = DXL_PACKET_PREFIX_CRC;
    slave->parse_state = DXL_PARSE_DATA;
}

/* Include ID and length in the first CRC feed. The two wire CRC bytes are
 * never fed back, even if the transport returns them in separate reads. */
static void dxl_slave_accept_data(dxl_slave_t *slave, uint16_t count)
{
    uint16_t begin = slave->rx_write_idx;
    const uint16_t end = slave->rx_expected_length - 2u;
    slave->rx_write_idx += count;
    if (begin < end) {
        const uint16_t stop = slave->rx_write_idx < end ? slave->rx_write_idx : end;
        if (begin == DXL_PKT_INSTRUCTION) begin = DXL_PKT_ID;
        slave->crc_accum = dxl_crc16_calc(slave->crc_accum, slave->rx_packet.data + begin, stop - begin);
    }
    if (slave->rx_write_idx == slave->rx_expected_length) {
        slave->parse_state = DXL_PARSE_COMPLETE;
    }
}

dxl_parse_state_t dxl_slave_process_byte(dxl_slave_t *slave, uint8_t byte)
{
    if (slave == NULL) return DXL_PARSE_ERROR;

    switch (slave->parse_state) {
        case DXL_PARSE_IDLE:
            if (byte != DXL_HEADER_0) return DXL_PARSE_IDLE;
            slave->parse_state = DXL_PARSE_HEADER1;
            break;
        case DXL_PARSE_HEADER1:
            if (byte != DXL_HEADER_1) {
                dxl_slave_reset_parser(slave);
                return DXL_PARSE_IDLE;
            }
            slave->parse_state = DXL_PARSE_HEADER2;
            break;
        case DXL_PARSE_HEADER2:
            /* Keep the last FF FF of a longer run. */
            if (byte == DXL_HEADER_0) return DXL_PARSE_HEADER2;
            if (byte != DXL_HEADER_2) {
                dxl_slave_reset_parser(slave);
                return DXL_PARSE_IDLE;
            }
            slave->parse_state = DXL_PARSE_RESERVED;
            break;
        case DXL_PARSE_RESERVED:
            if (byte != DXL_RESERVED) {
                dxl_slave_reset_parser(slave);
                return DXL_PARSE_IDLE;
            }
            slave->parse_state = DXL_PARSE_ID;
            break;
        case DXL_PARSE_ID:
            slave->parse_state = DXL_PARSE_LENGTH_L;
            break;
        case DXL_PARSE_LENGTH_L:
            slave->parse_state = DXL_PARSE_LENGTH_H;
            break;
        case DXL_PARSE_LENGTH_H:
            slave->rx_packet.data[slave->rx_write_idx] = byte;
            dxl_slave_accept_header(slave);
            return slave->parse_state;
        case DXL_PARSE_DATA:
            slave->rx_packet.data[slave->rx_write_idx] = byte;
            dxl_slave_accept_data(slave, 1u);
            return slave->parse_state;
        case DXL_PARSE_COMPLETE:
        case DXL_PARSE_ERROR:
            return slave->parse_state;
    }
    slave->rx_packet.data[slave->rx_write_idx++] = byte;
    return slave->parse_state;
}

/* Read directly into owned storage. Stop at the length field or frame end:
 * dispatch may give ownership of the very next byte to a response chain. */
static uint16_t dxl_slave_read_frame_part(dxl_slave_t *slave, uint16_t limit)
{
    const uint16_t start = slave->rx_write_idx;
    const bool body = slave->parse_state == DXL_PARSE_DATA;
    const uint16_t end = body ? slave->rx_expected_length : DXL_PKT_INSTRUCTION;
    if (start >= end || end > DXL_RX_BUFFER_SIZE) return 0u;
    if (limit > end - start) limit = end - start;
    const uint16_t n = slave->hal->read(slave->hal, slave->rx_packet.data + start, limit);
    if (n == 0u) return 0u;

    if (body) {
        dxl_slave_accept_data(slave, n);
    } else if (start + n == DXL_PKT_INSTRUCTION && dxl_is_valid_header(slave->rx_packet.data)) {
        dxl_slave_accept_header(slave);
    } else {
        /* Split header or noise. Resync only writes at or behind the cursor. */
        for (uint16_t i = start; i < start + n; ++i) {
            dxl_slave_process_byte(slave, slave->rx_packet.data[i]);
        }
    }
    if (dxl_slave_parser_partial_active(slave) && slave->hal->get_time_us != NULL) {
        slave->parser_last_byte_us = slave->hal->get_time_us(slave->hal);
    }
    return n;
}

/* Process one contiguous predecessor span, or one byte on a read-only HAL. */
static uint16_t dxl_process_fast_predecessor(dxl_slave_t *slave, uint16_t limit,
                                             bool check_between_bytes, bool *tx_attempted)
{
    const uint8_t *view = NULL;
    uint8_t byte;
    uint16_t count = 0u;
    uint16_t remaining = slave->deferred_fast_bytes_before - slave->deferred_fast_bytes_seen;
    if (limit != 0u && limit < remaining) remaining = limit;

    if (slave->hal->rx_view != NULL && slave->hal->rx_consume != NULL) {
        count = slave->hal->rx_view(slave->hal, 0u, &view, remaining);
    }
    bool borrowed = count != 0u && view != NULL;
    if (!borrowed) {
        if (slave->hal->read(slave->hal, &byte, 1u) != 1u) return 0u;
        view = &byte;
        count = 1u;
    }

    const uint8_t *crc_start = view;
    uint16_t used = 0u;
    while (used < count) {
        if (used != 0u && check_between_bytes && dxl_slave_check_fast_residue_timeout(slave)) {
            break;
        }
        const uint8_t *cursor = &view[used++];
        if (!dxl_slave_fast_chain_validate_snoop_byte(slave, cursor, &crc_start)) {
            dxl_slave_clear_fast_residue_state(slave);
            dxl_slave_reset_parser(slave);
            break;
        }
        slave->fast_snoop_byte_count++;
        slave->deferred_fast_bytes_seen++;
        if (check_between_bytes) {
            dxl_slave_mark_fast_residue_activity(slave);
        }
    }
    /* The response-only service checks expiry at entry. All bytes in this
     * view have arrived, so one activity timestamp covers the whole span. */
    if (!check_between_bytes && slave->deferred_pending && used != 0u) {
        dxl_slave_mark_fast_residue_activity(slave);
    }
    if (slave->deferred_pending && crc_start < view + used) {
        slave->bus_crc_accum = dxl_crc16_calc(slave->bus_crc_accum, crc_start,
                                              (uint16_t)((view + used) - crc_start));
    }
    if (borrowed && !slave->hal->rx_consume(slave->hal, used)) {
        /* The predecessor CRC and byte count came from an expired view. */
        dxl_slave_reset_rx_stream(slave);
        return 0u;
    }
    if (slave->deferred_pending &&
        slave->deferred_fast_bytes_seen == slave->deferred_fast_bytes_before) {
        slave->deferred_responses_seen = slave->deferred_responses_before;
        *tx_attempted = true;
        (void)dxl_slave_send_deferred_response(slave);
    }
    return used;
}

static void dxl_slave_finish_stream(dxl_slave_t *slave)
{
    uint8_t *packet = slave->rx_packet.data;
    uint16_t len = slave->rx_expected_length;
    if (!dxl_slave_stream_crc_valid(slave)) {
        const uint16_t expected = DXL_MAKEWORD(packet[len - 2u], packet[len - 1u]);
        if (packet[DXL_PKT_ID] == slave->id) {
            (void)dxl_slave_fast_ack(slave, DXL_ERR_CRC);
        }
        dxl_slave_mark_rx_error(slave, DXL_RX_ERROR_STREAM_CRC, len,
                                ((uint32_t)expected << 16) | slave->crc_accum,
                                dxl_debug_first_word(packet, len),
                                dxl_debug_word_at(packet, len, DXL_PKT_ID));
        dxl_slave_reset_parser(slave);
        return;
    }

    len = dxl_remove_stuffing(packet, len);
    slave->rx_expected_length = len;
    dxl_fast_profile(slave, DXL_FAST_PROFILE_REQUEST_CRC_DONE,
                     packet[DXL_PKT_INSTRUCTION], slave->crc_accum);
    (void)dxl_slave_dispatch_owned(slave, packet, len, dxl_slave_fast_transport_ready(slave));
}

static inline void service_pending_command(dxl_slave_t *slave)
{
    if (slave->pending_side_effect != DXL_SIDE_EFFECT_NONE) {
        dxl_slave_process_deferred_side_effects(slave);
    }
}

uint16_t dxl_slave_process_streaming(dxl_slave_t *slave, uint16_t max_bytes)
{
    if (slave == NULL || slave->hal == NULL ||
        slave->hal->available == NULL || slave->hal->read == NULL) return 0u;

    uint16_t bytes_processed = 0u;
    service_pending_command(slave);
    (void)dxl_slave_process_delayed_tx(slave);
    const uint16_t limit = max_bytes ? max_bytes : UINT16_MAX;
    while (bytes_processed < limit && !dxl_slave_tx_storage_owned(slave)) {
        (void)dxl_slave_check_fast_residue_timeout(slave);
        (void)dxl_slave_check_normal_snoop_timeout(slave);
        (void)dxl_slave_check_parser_stale(slave);
        if (dxl_slave_deferred_instruction_blocks_realtime(slave)) break;
        if (dxl_slave_timed_deferred_waiting(slave)) {
            if (bytes_processed != 0u) break;
            return dxl_slave_process_deferred_response_streaming(slave, max_bytes);
        }

        uint16_t available = slave->hal->available(slave->hal);
        if (available == 0u) break;
        if (available > limit - bytes_processed) available = limit - bytes_processed;

        if (dxl_slave_waiting_for_fast_predecessors(slave)) {
            bool tx_attempted = false;
            uint16_t used = dxl_process_fast_predecessor(slave, available, true, &tx_attempted);
            bytes_processed += used;
            if (tx_attempted || used == 0u) break;
            continue;
        }

        const uint16_t used = dxl_slave_read_frame_part(slave, available);
        if (used == 0u) break;
        bytes_processed += used;
        if (dxl_slave_normal_predecessor_waiting(slave)) {
            dxl_slave_note_normal_snoop_activity(slave);
            if (slave->parse_state == DXL_PARSE_COMPLETE && dxl_slave_finish_snoop(slave, true)) break;
        } else if (slave->parse_state == DXL_PARSE_COMPLETE) {
            dxl_slave_finish_stream(slave);
        }
    }

    service_pending_command(slave);
    return bytes_processed;
}

uint16_t dxl_slave_process_deferred_response_streaming(
    dxl_slave_t *slave,
    uint16_t max_bytes)
{
    uint16_t bytes_processed = 0u;

    if (slave == NULL || slave->hal == NULL) {
        return 0u;
    }

    /*
     * Only protocol-owned response mechanics are advanced here. In
     * particular, do not call dxl_slave_process_deferred_side_effects().
     */
    (void)dxl_slave_process_delayed_tx(slave);
    (void)dxl_slave_check_fast_residue_timeout(slave);
    (void)dxl_slave_check_normal_snoop_timeout(slave);
    (void)dxl_slave_check_parser_stale(slave);

    if (!slave->deferred_pending) {
        return 0u;
    }

    if (slave->deferred_is_fast) {
        if (dxl_slave_should_send_deferred(slave)) {
            (void)dxl_slave_send_deferred_response(slave);
            return 0u;
        }
        if (slave->hal->read == NULL ||
            slave->hal->available == NULL) {
            return 0u;
        }
        while (dxl_slave_waiting_for_fast_predecessors(slave) &&
               (max_bytes == 0u || bytes_processed < max_bytes) &&
               slave->hal->available(slave->hal) > 0u) {
            bool tx_attempted = false;
            uint16_t budget = max_bytes == 0u ? 0u : (uint16_t)(max_bytes - bytes_processed);
            uint16_t used = dxl_process_fast_predecessor(slave, budget, false, &tx_attempted);
            bytes_processed += used;
            if (tx_attempted || used == 0u) break;
        }
        return bytes_processed;
    }

    if (slave->hal->read == NULL ||
        slave->hal->available == NULL) {
        if (!dxl_slave_parser_partial_active(slave)) {
            (void)dxl_slave_check_timed_deferred(slave);
        }
        return 0u;
    }

    while (dxl_slave_normal_predecessor_waiting(slave) &&
           (max_bytes == 0u || bytes_processed < max_bytes)) {
        uint16_t available = slave->hal->available(slave->hal);
        if (available == 0u || !dxl_slave_response_owned_normal_snoop_ready(slave)) break;
        if (max_bytes && available > max_bytes - bytes_processed) {
            available = max_bytes - bytes_processed;
        }
        const uint16_t used = dxl_slave_read_frame_part(slave, available);
        if (used == 0u) break;
        bytes_processed += used;
        dxl_slave_note_normal_snoop_activity(slave);
        if (slave->parse_state == DXL_PARSE_COMPLETE && dxl_slave_finish_snoop(slave, false)) break;
    }

    /*
     * A due timed-slot response may pass a newer instruction, but never an
     * owned predecessor status that is only partly consumed. This prevents the
     * remainder of an old status packet from reaching the instruction parser.
     */
    if (!dxl_slave_parser_partial_active(slave)) {
        (void)dxl_slave_check_timed_deferred(slave);
    }

    return bytes_processed;
}

uint16_t dxl_slave_process(dxl_slave_t *slave)
{
    return dxl_slave_process_streaming(slave, 0u);
}

static bool dxl_slave_fast_transport_ready(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->hal != NULL &&
           slave->hal->rx_pending != NULL &&
           slave->hal->rx_peek != NULL &&
           slave->hal->rx_consume != NULL &&
           (slave->hal->tx_start_view != NULL ||
            slave->hal->tx_start_copy != NULL ||
            slave->hal->write_stream != NULL);
}

/* The caller has at least a minimum-sized packet pending. NULL requests
 * the partial-frame timeout. Zero length sends noise to the stream parser.
 * Prefer a contiguous view. When the ring wraps, peek the missing bytes
 * directly into the owned packet, never into a second staging buffer. */
static const uint8_t *dxl_slave_peek_frame(dxl_slave_t *slave, uint16_t pending,
                                           uint16_t max_size, uint16_t *size)
{
    dxl_hal_t *hal = slave->hal;
    uint8_t *owned = slave->rx_packet.data;
    const uint8_t *data = NULL;
    uint16_t available = hal->rx_view ? hal->rx_view(hal, 0u, &data, pending) : 0u;
    if (data == NULL || available < DXL_PKT_INSTRUCTION) {
        /* A single peek covers short commands including an ordinary Read. */
        available = pending < 14u ? pending : 14u;
        if (hal->rx_peek(hal, 0u, owned, available) != available) return NULL;
        data = owned;
    }

    *size = 0u;
    if (!dxl_is_valid_header(data)) return data;
    const uint16_t field = dxl_get_packet_length(data);
    if (field < 3u || field > max_size - DXL_PKT_INSTRUCTION) return data;
    const uint16_t total = dxl_get_total_packet_size(field);
    if (total > pending) return NULL;
    if (total > available) {
        if (data != owned) memcpy(owned, data, available);
        const uint16_t tail = total - available;
        if (hal->rx_peek(hal, available, owned + available, tail) != tail) return NULL;
        data = owned;
    }
    *size = total;
    return data;
}

bool dxl_slave_should_hold_for_fast_packet(dxl_slave_t *slave,
                                           uint16_t pending,
                                           uint16_t max_packet_size)
{
    uint8_t header[7];
    uint16_t packet_length;
    uint16_t total_length;

    if (!dxl_slave_fast_transport_ready(slave) || pending == 0u) {
        dxl_slave_clear_fast_hold_state(slave);
        return false;
    }
    if (pending < sizeof(header)) {
        return dxl_slave_should_keep_fast_hold(slave, pending);
    }
    if (slave->hal->rx_peek(slave->hal, 0u, header, sizeof(header)) != sizeof(header)) {
        return dxl_slave_should_keep_fast_hold(slave, pending);
    }
    if (!dxl_is_valid_header(header)) {
        dxl_slave_clear_fast_hold_state(slave);
        return false;
    }

    packet_length = dxl_get_packet_length(header);
    total_length = dxl_get_total_packet_size(packet_length);
    if (total_length <= max_packet_size &&
        total_length >= DXL_MIN_INST_PACKET_SIZE &&
        pending < total_length) {
        return dxl_slave_should_keep_fast_hold(slave, pending);
    }

    dxl_slave_clear_fast_hold_state(slave);
    return false;
}

static bool dxl_slave_fast_prepare_window_read_view(dxl_slave_t *slave,
                                                    uint16_t address,
                                                    uint16_t length,
                                                    dxl_fast_read_view_t *view)
{
    uint32_t request_end;

    if (slave == NULL || view == NULL || length == 0u) {
        return false;
    }

    request_end = (uint32_t)address + length;
    for (uint8_t i = 0u; i < slave->fast_read_window_count; i++) {
        const dxl_fast_read_window_t *window = &slave->fast_read_windows[i];
        uint32_t window_end = (uint32_t)window->address + window->length;

        if (window->data != NULL &&
            address >= window->address &&
            request_end <= window_end) {
            uint16_t offset = (uint16_t)(address - window->address);
            view->data = &window->data[offset];
            view->length = length;
            view->flags = window->flags;
            return true;
        }
    }
    return false;
}

static bool dxl_slave_fast_prepare_indirect_source_window_read_view(dxl_slave_t *slave,
                                                                    uint16_t address,
                                                                    uint16_t length,
                                                                    dxl_fast_read_view_t *view)
{
    uint16_t source_address;

    if (slave == NULL || slave->control_table == NULL || view == NULL || length == 0u) {
        return false;
    }
    if (!dxl_ct_indirect_data_contiguous_source(slave->control_table,
                                                address,
                                                length,
                                                &source_address)) {
        return false;
    }

    return dxl_slave_fast_prepare_window_read_view(slave, source_address, length, view);
}

/* Normal and combined reads share the source priority and ownership rules.
 * Combined status packets have fixed offsets, so they skip stuffing analysis
 * and never ask a normal-only provider to assemble their payload. */
bool dxl_slave_open_read_view(dxl_slave_t *slave, uint16_t address, uint16_t length,
                              uint8_t status_error, dxl_fast_read_view_t *view,
                              bool *fast_supported, bool combined)
{
    if (fast_supported != NULL) *fast_supported = true;
    if (view == NULL) return false;
    *view = (dxl_fast_read_view_t){0};
    if (slave == NULL || slave->control_table == NULL) return false;

    if (slave->fast_read_window_count != 0u &&
        (dxl_slave_fast_prepare_indirect_source_window_read_view(slave, address, length, view) ||
         dxl_slave_fast_prepare_window_read_view(slave, address, length, view))) {
        if (combined) view->flags |= DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
        return true;
    }

    void *user = slave->fast_read_user_data;
    if (!combined && slave->fast_read_view_cb &&
        slave->fast_read_view_cb(slave, address, length, status_error, view, user) &&
        view->length == length) {
        return true;
    }
    if (slave->fast_unstuffed_read_view_cb &&
        slave->fast_unstuffed_read_view_cb(slave, address, length, DXL_ERR_NONE, view, user) &&
        view->length == length) {
        view->flags |= DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
        return true;
    }

    bool needs_stuffing = !combined;
    const uint8_t *data = NULL;
    if (!slave->fast_read_cb || !slave->fast_read_cb(slave, address, length, &data, user) || !data) {
        dxl_control_table_t *ct = slave->control_table;
        if (ct->read_cb != NULL && !dxl_ct_range_overlaps_indirect_data(ct, address, length)) {
            if (fast_supported != NULL) *fast_supported = false;
            return false;
        }
        bool ok = combined ? dxl_ct_prepare_read_view(ct, address, length, &data)
                           : dxl_ct_prepare_status_read_view(ct, address, length, status_error,
                                                             &data, &needs_stuffing);
        if (!ok) return false;
    }
    view->data = data;
    view->length = length;
    view->flags = needs_stuffing ? 0u : DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
    return true;
}

static bool dxl_slave_stream_crc_valid(const dxl_slave_t *slave)
{
    uint16_t expected;

    if (slave == NULL ||
        slave->rx_expected_length < DXL_MIN_INST_PACKET_SIZE ||
        slave->rx_expected_length > DXL_RX_BUFFER_SIZE) {
        return false;
    }

    expected = DXL_MAKEWORD(slave->rx_packet.data[slave->rx_expected_length - 2u],
                            slave->rx_packet.data[slave->rx_expected_length - 1u]);
    return slave->crc_accum == expected;
}

dxl_dispatch_context_t dxl_slave_get_dispatch_context(const dxl_slave_t *slave)
{
    if (slave == NULL ||
        slave->dispatch_context != (uint8_t)DXL_DISPATCH_CONTEXT_REALTIME) {
        return DXL_DISPATCH_CONTEXT_BACKGROUND;
    }
    return DXL_DISPATCH_CONTEXT_REALTIME;
}

bool dxl_slave_has_deferred_instruction(const dxl_slave_t *slave)
{
    return slave != NULL && slave->deferred_instruction_pending != 0u;
}

bool dxl_slave_has_pending_status(const dxl_slave_t *slave)
{
    return slave != NULL &&
           (slave->pending_status_active != 0u ||
            slave->delayed_tx_active != 0u);
}

static bool dxl_slave_deferred_instruction_blocks_realtime(const dxl_slave_t *slave)
{
    return dxl_slave_has_deferred_instruction(slave) &&
           dxl_slave_get_dispatch_context(slave) == DXL_DISPATCH_CONTEXT_REALTIME;
}

static bool dxl_slave_should_defer_instruction(dxl_slave_t *slave,
                                               const uint8_t *packet,
                                               uint8_t packet_id,
                                               uint8_t instruction,
                                               uint16_t packet_length,
                                               uint16_t total_length)
{
    if (slave == NULL ||
        slave->dispatch_policy_cb == NULL ||
        dxl_slave_get_dispatch_context(slave) != DXL_DISPATCH_CONTEXT_REALTIME) {
        return false;
    }

    return slave->dispatch_policy_cb(slave,
                                     DXL_DISPATCH_CONTEXT_REALTIME,
                                     packet_id,
                                     instruction,
                                     packet,
                                     packet_length,
                                     total_length,
                                     slave->dispatch_policy_user_data) ==
           DXL_DISPATCH_DECISION_DEFER;
}

#if DXL_ENABLE_FAST_SYNC_OPT
static uint32_t dxl_opt_rx_time(dxl_hal_t *hal)
{
    uint32_t timestamp;
    if (hal->rx_end_time_us != NULL && hal->rx_end_time_us(hal, &timestamp)) {
        return timestamp;
    }
    return hal->get_time_us(hal);
}
#endif

static bool dxl_slave_defer_instruction_packet(dxl_slave_t *slave,
                                               const uint8_t *packet,
                                               uint16_t total_length)
{
    if (slave == NULL ||
        packet == NULL ||
        total_length < DXL_MIN_INST_PACKET_SIZE ||
        total_length > DXL_RX_BUFFER_SIZE) {
        return false;
    }

    if (slave->deferred_instruction_pending != 0u) {
        slave->deferred_instruction_overflow_count++;
        return false;
    }

#if DXL_ENABLE_FAST_SYNC_OPT
    if (packet[DXL_PKT_INSTRUCTION] == DXL_INST_FAST_SYNC_OPT &&
        dxl_get_packet_length(packet) > 3u && packet[DXL_PKT_PARAMETER0] == DXL_FAST_SYNC_OPT_READ_WRITE &&
        slave->hal != NULL && slave->hal->get_time_us != NULL) {
        slave->opt_queue_time_us = dxl_opt_rx_time(slave->hal);
    }
#endif
    memcpy(slave->deferred_instruction, packet, total_length);
    slave->deferred_instruction_total_length = total_length;
    slave->deferred_instruction_pending = 1u;
    slave->deferred_instruction_count++;
    return true;
}

bool dxl_slave_process_deferred_instruction(dxl_slave_t *slave)
{
    dxl_dispatch_context_t saved_context;
    dxl_fast_result_t result;
    uint16_t total_length;
    uint16_t packet_length;
    bool handled = false;

    if (dxl_slave_has_pending_status(slave) ||
        !dxl_slave_has_deferred_instruction(slave)) {
        return false;
    }

    total_length = slave->deferred_instruction_total_length;
    if (total_length < DXL_MIN_INST_PACKET_SIZE ||
        total_length > DXL_RX_BUFFER_SIZE ||
        !dxl_is_valid_header(slave->deferred_instruction)) {
        slave->deferred_instruction_pending = 0u;
        slave->deferred_instruction_total_length = 0u;
        slave->deferred_instruction_overflow_count++;
        dxl_slave_reset_parser(slave);
        return false;
    }

    packet_length = dxl_get_packet_length(slave->deferred_instruction);
    if (dxl_get_total_packet_size(packet_length) != total_length) {
        slave->deferred_instruction_pending = 0u;
        slave->deferred_instruction_total_length = 0u;
        slave->deferred_instruction_overflow_count++;
        dxl_slave_reset_parser(slave);
        return false;
    }

    saved_context = dxl_slave_get_dispatch_context(slave);
    slave->deferred_instruction_pending = 0u;
    slave->deferred_instruction_total_length = 0u;
    dxl_slave_set_dispatch_context(slave, DXL_DISPATCH_CONTEXT_BACKGROUND);

#if DXL_ENABLE_FAST_SYNC_OPT
    slave->opt_replaying_request =
        slave->deferred_instruction[DXL_PKT_INSTRUCTION] == DXL_INST_FAST_SYNC_OPT &&
        packet_length > 3u &&
        slave->deferred_instruction[DXL_PKT_PARAMETER0] == DXL_FAST_SYNC_OPT_READ_WRITE;
#endif
    result = dxl_slave_dispatch_owned(slave, slave->deferred_instruction, total_length, true);
    /* ERROR is terminal too. A write or reset may already be committed. */
    handled = result == DXL_FAST_RESULT_HANDLED || result == DXL_FAST_RESULT_ERROR;

#if DXL_ENABLE_FAST_SYNC_OPT
    slave->opt_replaying_request = false;
#endif
    dxl_slave_set_dispatch_context(slave, saved_context);
    if (handled) {
        slave->deferred_instruction_process_count++;
    }
    return handled;
}

/* Both normal and first-in-chain replies have the same fixed prefix. */
uint16_t dxl_slave_append_tx_crc(dxl_slave_t *slave, uint16_t offset)
{
    const uint16_t crc = dxl_fast_crc16_calc(slave, DXL_PACKET_PREFIX_CRC,
                                            slave->tx_buffer + DXL_PKT_ID, offset - DXL_PKT_ID);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_PARAM_CRC_DONE, offset, crc);
    slave->tx_buffer[offset++] = DXL_LOBYTE(crc);
    slave->tx_buffer[offset++] = DXL_HIBYTE(crc);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_CRC_PATCHED, offset, crc);
    return offset;
}

static bool dxl_slave_fast_open_unstuffed_read(dxl_slave_t *slave,
                                               uint16_t address,
                                               uint16_t length,
                                               dxl_fast_read_view_t *view,
                                               bool *fast_supported)
{
    bool can_read;

    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_READ_VIEW_BEGIN, length, address);
    can_read = dxl_slave_open_read_view(slave, address, length, DXL_ERR_NONE, view,
                                        fast_supported, true);
    /* Leave capture leases open until the sender owns the final payload. */
    dxl_fast_profile_detail(slave,
                            DXL_FAST_PROFILE_READ_VIEW_READY,
                            length,
                            (can_read ? 1u : 0u) |
                            ((can_read &&
                              (view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u) ? 2u : 0u));
    return can_read;
}

#if DXL_ENABLE_FAST_SYNC_OPT
/* Only setup parses the full group. Keep its scratch arrays off the
 * recurring read/write path. Sync IDs already form a contiguous list. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static uint8_t dxl_configure_optimized(dxl_slave_t *slave, const uint8_t *params,
                                       uint16_t param_length)
{
    const uint8_t opt = params[0];
    const bool bulk = opt == DXL_FAST_SYNC_OPT_CONFIG_BULK_READ ||
                      opt == DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE;
    const bool read = opt == DXL_FAST_SYNC_OPT_CONFIG_READ ||
                      opt == DXL_FAST_SYNC_OPT_CONFIG_BULK_READ;
    uint8_t bulk_ids[DXL_FAST_MAX_DEVICES];
    uint16_t lengths[DXL_FAST_MAX_DEVICES];
    uint8_t count;
    uint16_t address = 0u;
    uint32_t total = 0u;
    uint32_t offset = 0u;
    uint16_t combined_length;
    bool valid = true;
    int position = -1;

    if (read && !bulk) {
        dxl_slave_opt_clear(slave);
    } else if (read) {
        slave->opt_chain_loaded = false;
        slave->opt_read_configured = false;
    } else {
        slave->opt_write_configured = false;
        slave->opt_write_layout_known = false;
    }
    if (param_length < 6u ||
        (bulk && (param_length - 1u) % 5u != 0u)) {
        return DXL_ERR_DATA_LENGTH;
    }
    uint16_t entries = bulk ? (param_length - 1u) / 5u :
                              param_length - 5u;
    if (entries > DXL_FAST_MAX_DEVICES) {
        return DXL_ERR_DATA_LENGTH;
    }
    const uint8_t *ids = bulk ? bulk_ids : params + 5u;
    for (uint16_t i = 0; i < entries; ++i) {
        /* Bulk entries are ID, address LE16, length LE16. Sync
         * entries share the address/length preceding their ID list. */
        const uint8_t *range = bulk ? &params[2u + 5u * i] : &params[1];
        if (bulk) bulk_ids[i] = params[1u + 5u * i];
        lengths[i] = DXL_MAKEWORD(range[2], range[3]);
        if (ids[i] == slave->id && position < 0) {
            position = (int)i;
            address = DXL_MAKEWORD(range[0], range[1]);
            offset = total;
        }
        if (!lengths[i] || lengths[i] > DXL_MAX_PARAM_SIZE ||
            (bulk && (ids[i] > DXL_MAX_ID || memchr(ids, ids[i], i) != NULL))) {
            valid = false;
        }
        total += lengths[i];
    }
    if (bulk && !valid) {
        return DXL_ERR_DATA_LENGTH;
    }
    if (!read && valid && total < DXL_MAX_PARAM_SIZE) {
        slave->opt_write_layout_known = true;
        slave->opt_write_total = total;
    }
    count = (uint8_t)entries;
    if (position < 0) {
        return DXL_ERR_NONE;
    }
    /* Bulk members may have different CT sizes. Validate only our slot. */
    if (valid && (uint32_t)address + lengths[position] > slave->control_table->size) {
        return dxl_slave_opt_start_response(slave, DXL_ERR_ACCESS, false, ids, count,
                                            (uint8_t)position) ?
               DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
    }
    uint8_t error = DXL_ERR_NONE;
    if (read) {
        memcpy(slave->opt_ids, ids, count);
        slave->opt_id_count = count;
        slave->opt_position = (uint8_t)position;
        /* offset and total already include the data lengths from the setup scan. */
        uint32_t before = position ? 8u + 4u * (uint32_t)position + offset : 0u;
        uint32_t after = 4u * (count - position - 1u) + total - offset - lengths[position];
        if (valid && before <= UINT16_MAX && after <= UINT16_MAX &&
            dxl_fast_slot_fits_tx(lengths[position], (uint8_t)position) &&
            dxl_fast_combined_length_valid(total, count, &combined_length)) {
            memcpy(slave->opt_read_lengths, lengths, count * sizeof(lengths[0]));
            slave->opt_read_address = address;
            slave->opt_read_length = lengths[position];
            slave->opt_read_total = total;
            slave->opt_read_bytes_before = (uint16_t)before;
            slave->opt_read_bytes_after = (uint16_t)after;
            slave->opt_read_configured = true;
        } else {
            error = DXL_ERR_DATA_LENGTH;
        }
    } else if (slave->opt_write_layout_known && (bulk ||
               (slave->opt_read_configured && dxl_slave_opt_same_ids(slave, ids, count)))) {
        slave->opt_write_address = address;
        slave->opt_write_length = lengths[position];
        slave->opt_write_offset = offset;
        slave->opt_write_configured = true;
    } else {
        slave->opt_write_configured = false;
        slave->opt_write_layout_known = false;
        error = DXL_ERR_ACCESS;
    }
    const uint8_t *ack_ids = ids;
    if (!read && !bulk) {
        ack_ids = slave->opt_ids;
        count = slave->opt_id_count;
        position = slave->opt_position;
    }
    return dxl_slave_opt_start_response(slave, error, false, ack_ids, count, (uint8_t)position) ?
           DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
}

/* The parser owns params in rx_packet.data or deferred_instruction for this call.
 * Delayed reads keep the configured slots and deadline, never this pointer. */
uint8_t dxl_execute_optimized(dxl_slave_t *slave, const uint8_t *params,
                              uint16_t param_length)
{
    if (param_length == 0u) {
        return DXL_ERR_DATA_LENGTH;
    }
    const uint8_t opt = params[0];

    switch (opt) {
        case DXL_FAST_SYNC_OPT_CONFIG_READ:
        case DXL_FAST_SYNC_OPT_CONFIG_WRITE:
        case DXL_FAST_SYNC_OPT_CONFIG_BULK_READ:
        case DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE:
            return dxl_configure_optimized(slave, params, param_length);

        case DXL_FAST_SYNC_OPT_READ:
            if (param_length != 1u || !slave->opt_read_configured) {
                return DXL_ERR_NONE;
            }
            return dxl_slave_opt_start_read(slave, DXL_ERR_NONE) ?
                   DXL_ERR_NONE :
                   DXL_ERR_RESULT_FAIL;

        case DXL_FAST_SYNC_OPT_WRITE:
            if (!slave->opt_write_configured || param_length != 1u + slave->opt_write_total) {
                return DXL_ERR_NONE;
            }
            (void)dxl_opt_apply_write(slave, params, false);
            return DXL_ERR_NONE;

        case DXL_FAST_SYNC_OPT_READ_WRITE: {
            bool timed = slave->hal != NULL && slave->hal->get_time_us != NULL;
            uint32_t start = slave->opt_replaying_request ? slave->opt_queue_time_us :
                             (timed ? dxl_opt_rx_time(slave->hal) : 0u);
            if (!slave->opt_write_layout_known || param_length != 3u + slave->opt_write_total) {
                return DXL_ERR_NONE;
            }
            uint16_t delay_offset = (uint16_t)(1u + slave->opt_write_total);
            uint16_t return_delay_us = DXL_MAKEWORD(params[delay_offset], params[delay_offset + 1u]);
            uint8_t write_error = DXL_ERR_NONE;
            if (slave->opt_write_configured && !dxl_opt_apply_write(slave, params, true)) {
                write_error = DXL_ERR_ACCESS;
            }
            if (!slave->opt_read_configured) return DXL_ERR_NONE;
            uint32_t due = start + return_delay_us;
            if (timed && return_delay_us != 0u &&
                (int32_t)(slave->hal->get_time_us(slave->hal) - due) < 0) {
                slave->opt_delayed_read_error = write_error;
                dxl_slave_schedule_tx(slave, DXL_DELAYED_TX_OPT_READ, 0u, due);
                if (slave->opt_arm_capture != NULL && slave->opt_finish_capture != NULL) {
                    slave->opt_capture_reserved = slave->opt_arm_capture(slave, due);
                }
                return DXL_ERR_NONE;
            }
            return dxl_slave_opt_start_read(slave, write_error) ?
                   DXL_ERR_NONE :
                   DXL_ERR_RESULT_FAIL;
        }

        default:
            break;
    }

    return DXL_ERR_INSTRUCTION;
}

uint8_t dxl_handle_fast_sync_opt(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (slave == NULL || packet == NULL || slave->control_table == NULL ||
        packet->param_length > sizeof(packet->data) - DXL_MIN_INST_PACKET_SIZE) {
        return DXL_ERR_DATA_LENGTH;
    }
    return dxl_execute_optimized(slave, packet->data + DXL_PKT_PARAMETER0,
                                 packet->param_length);
}
#endif

static void dxl_slave_notify_request(dxl_slave_t *slave, uint8_t id, uint8_t instruction)
{
    if (slave->request_cb != NULL && instruction != DXL_INST_STATUS) {
        slave->request_cb(slave, id, instruction);
    }
}

/* All callers have validated the CRC and removed stuffing. The caller
 * owns the bytes until return and has already consumed any DMA request.
 * Only FALLBACK permits a second dispatch through the generic handler. */
static dxl_fast_result_t dxl_slave_dispatch_owned(dxl_slave_t *slave,
                                                   const uint8_t *packet,
                                                   uint16_t total_length,
                                                   bool direct)
{
    if (slave == NULL ||
        packet == NULL ||
        total_length < DXL_MIN_INST_PACKET_SIZE ||
        total_length > DXL_RX_BUFFER_SIZE) {
        return DXL_FAST_RESULT_FALLBACK;
    }

    const uint8_t packet_id = packet[DXL_PKT_ID];
    const uint8_t instruction = packet[DXL_PKT_INSTRUCTION];
    const uint16_t packet_length = dxl_get_packet_length(packet);
    if (packet_id != slave->id && packet_id != DXL_BROADCAST_ID) {
        dxl_slave_reset_parser(slave);
        return DXL_FAST_RESULT_HANDLED;
    }

    if (packet != slave->deferred_instruction) {
        dxl_slave_notify_request(slave, packet_id, instruction);
    }
    dxl_slave_mark_response_due(slave, packet);

    if (dxl_slave_should_defer_instruction(slave,
                                           packet,
                                           packet_id,
                                           instruction,
                                           packet_length,
                                           total_length) &&
        dxl_slave_defer_instruction_packet(slave, packet, total_length)) {
        dxl_slave_reset_parser(slave);
        return DXL_FAST_RESULT_HANDLED;
    }

    dxl_fast_profile(slave, DXL_FAST_PROFILE_DISPATCH_BEGIN, instruction,
                     ((uint32_t)packet_length << 16) | total_length);

    dxl_fast_result_t result = DXL_FAST_RESULT_FALLBACK;
    if (direct && slave->event_cb == NULL) {
        result = dxl_slave_try_direct(slave, packet, total_length);
    }
    if (result == DXL_FAST_RESULT_FALLBACK) {
        /* A queued request owns a separate buffer. Live RX is already here. */
        if (packet != slave->rx_packet.data) memcpy(slave->rx_packet.data, packet, total_length);
        slave->rx_expected_length = total_length;
        (void)dxl_slave_dispatch_packet(slave);
        result = DXL_FAST_RESULT_HANDLED;
    }

    dxl_fast_profile(slave, DXL_FAST_PROFILE_DISPATCH_DONE, instruction, slave->tx_packet_count);
    slave->rx_packet_count++;
    dxl_slave_reset_parser(slave);
    dxl_fast_profile(slave, DXL_FAST_PROFILE_DONE, instruction, slave->tx_packet_count);
    return result;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
dxl_fast_result_t dxl_slave_process_fast_counted(dxl_slave_t *slave, uint16_t max_packet_size,
                                                 uint16_t *consumed_bytes)
{
    const uint8_t *packet;
    uint8_t packet_id;
    uint16_t pending;
    uint16_t packet_length;
    uint16_t total_length;

    if (consumed_bytes != NULL) *consumed_bytes = 0u;
    if (!dxl_slave_fast_transport_ready(slave) ||
        slave->control_table == NULL ||
        max_packet_size < DXL_MIN_INST_PACKET_SIZE ||
        max_packet_size > DXL_RX_BUFFER_SIZE) {
        return DXL_FAST_RESULT_FALLBACK;
    }

    if (slave->parse_state != DXL_PARSE_IDLE) {
        return DXL_FAST_RESULT_FALLBACK;
    }

    service_pending_command(slave);
    (void)dxl_slave_process_delayed_tx(slave);
    if (dxl_slave_tx_storage_owned(slave) ||
        dxl_slave_deferred_instruction_blocks_realtime(slave)) {
        return slave->hal->rx_pending(slave->hal) != 0u ?
               DXL_FAST_RESULT_WAITING : DXL_FAST_RESULT_IDLE;
    }

    pending = slave->hal->rx_pending(slave->hal);
    dxl_fast_profile(slave, DXL_FAST_PROFILE_ENTER, pending, slave->rx_packet_count);
    if (pending < DXL_MIN_INST_PACKET_SIZE) {
        if (pending == 0u) {
            dxl_slave_clear_fast_hold_state(slave);
            return DXL_FAST_RESULT_IDLE;
        }
        return dxl_slave_should_keep_fast_hold(slave, pending) ?
               DXL_FAST_RESULT_WAITING :
               DXL_FAST_RESULT_FALLBACK;
    }

    packet = dxl_slave_peek_frame(slave, pending, max_packet_size, &total_length);
    if (packet == NULL) {
        return dxl_slave_should_keep_fast_hold(slave, pending) ?
               DXL_FAST_RESULT_WAITING : DXL_FAST_RESULT_FALLBACK;
    }
    dxl_slave_clear_fast_hold_state(slave);
    if (total_length == 0u) return DXL_FAST_RESULT_FALLBACK;
    packet_length = total_length - DXL_PKT_INSTRUCTION;

    packet_id = packet[DXL_PKT_ID];
    dxl_fast_profile(slave, DXL_FAST_PROFILE_PACKET_VALID, packet[DXL_PKT_INSTRUCTION],
                     ((uint32_t)packet_length << 16) | total_length);

    if (packet_id != slave->id && packet_id != DXL_BROADCAST_ID) {
        if (!slave->hal->rx_consume(slave->hal, total_length)) return DXL_FAST_RESULT_WAITING;
        if (consumed_bytes != NULL) *consumed_bytes = total_length;
        dxl_slave_reset_parser(slave);
        return DXL_FAST_RESULT_HANDLED;
    }

    /* Validate exactly the bytes that will execute. The DMA view expires
     * at consume, and dispatch may immediately drain a response chain. */
    if (packet != slave->rx_packet.data) {
        memcpy(slave->rx_packet.data, packet, total_length);
        packet = slave->rx_packet.data;
    }
    const uint16_t body_size = packet_length - 2u;
    if (dxl_find_marker(packet + DXL_PKT_INSTRUCTION, body_size, true) != body_size) {
        return DXL_FAST_RESULT_FALLBACK;
    }
    const bool intact = dxl_is_valid_header(packet) && dxl_get_packet_length(packet) == packet_length &&
                        packet[DXL_PKT_ID] == packet_id;
    const uint16_t crc = dxl_fast_crc16_calc(slave, DXL_PACKET_PREFIX_CRC, packet + DXL_PKT_ID,
                                            (uint16_t)(total_length - 6u));
    const uint16_t received = DXL_MAKEWORD(packet[total_length - 2u], packet[total_length - 1u]);
    /* DMA may have lapped the reader during the copy. A rejected window
     * cannot authorize a command, a CRC error reply, or master activity. */
    if (!slave->hal->rx_consume(slave->hal, total_length)) return DXL_FAST_RESULT_WAITING;
    if (consumed_bytes != NULL) *consumed_bytes = total_length;
    if (!intact || crc != received) {
        if (packet_id != DXL_BROADCAST_ID) {
            (void)dxl_slave_fast_ack(slave, DXL_ERR_CRC);
        }
        dxl_slave_mark_rx_error(slave,
                                DXL_RX_ERROR_FAST_CRC,
                                ((uint32_t)packet_length << 16) | total_length,
                                ((uint32_t)received << 16) | crc,
                                dxl_debug_first_word(packet, total_length),
                                dxl_debug_word_at(packet, total_length, DXL_PKT_ID));
        dxl_slave_reset_parser(slave);
        return DXL_FAST_RESULT_ERROR;
    }
    dxl_fast_profile(slave, DXL_FAST_PROFILE_REQUEST_CRC_DONE, packet[DXL_PKT_INSTRUCTION], crc);
    return dxl_slave_dispatch_owned(slave, slave->rx_packet.data, total_length, true);
}

dxl_fast_result_t dxl_slave_process_fast(dxl_slave_t *slave, uint16_t max_packet_size)
{
    return dxl_slave_process_fast_counted(slave, max_packet_size, NULL);
}

static bool dxl_slave_packet_may_need_return_delay(const dxl_slave_t *slave,
                                                   const uint8_t *packet)
{
    uint8_t instruction = packet[DXL_PKT_INSTRUCTION];
#if DXL_ENABLE_FAST_SYNC_OPT
    /* Optimized reads own their timing. Only configuration replies use CT RDT. */
    if (instruction == DXL_INST_FAST_SYNC_OPT &&
        (dxl_get_packet_length(packet) <= 3u ||
         (packet[DXL_PKT_PARAMETER0] != DXL_FAST_SYNC_OPT_CONFIG_READ &&
          packet[DXL_PKT_PARAMETER0] != DXL_FAST_SYNC_OPT_CONFIG_WRITE &&
          packet[DXL_PKT_PARAMETER0] != DXL_FAST_SYNC_OPT_CONFIG_BULK_READ &&
          packet[DXL_PKT_PARAMETER0] != DXL_FAST_SYNC_OPT_CONFIG_BULK_WRITE))) {
        return false;
    }
#endif

    if (instruction == DXL_INST_FAST_SYNC_READ || instruction == DXL_INST_FAST_BULK_READ) {
        return false;
    }

    if (packet[DXL_PKT_ID] == DXL_BROADCAST_ID) {
        switch (instruction) {
            case DXL_INST_SYNC_READ:
            case DXL_INST_BULK_READ:
#if DXL_ENABLE_FAST_SYNC_OPT
            case DXL_INST_FAST_SYNC_OPT:
#endif
                return true;
            default:
                return false;
        }
    }

    if (instruction == DXL_INST_BOOTLOADER_ENTRY) {
        return true;
    }
    return dxl_slave_should_respond(slave, packet[DXL_PKT_ID], instruction);
}

uint8_t dxl_slave_handle_packet(dxl_slave_t *slave)
{
    if (slave == NULL) return DXL_ERR_RESULT_FAIL;
    const uint8_t *pkt = slave->rx_packet.data;
    if (slave->rx_expected_length < DXL_MIN_INST_PACKET_SIZE ||
        slave->rx_expected_length > DXL_RX_BUFFER_SIZE ||
        dxl_get_packet_length(pkt) < 3u ||
        dxl_get_packet_length(pkt) > slave->rx_expected_length - DXL_PKT_INSTRUCTION) {
        return DXL_ERR_DATA_LENGTH;
    }
    if (!dxl_slave_is_for_me(slave, pkt[DXL_PKT_ID])) return DXL_ERR_NONE;
    dxl_slave_notify_request(slave, pkt[DXL_PKT_ID], pkt[DXL_PKT_INSTRUCTION]);
    dxl_slave_mark_response_due(slave, pkt);
    return dxl_slave_dispatch_packet(slave);
}

/* Final slots have fixed sizes. Even a failed provider which left a
 * partial prefix must contribute the full length, filled with zeros. */
static uint8_t dxl_capture_fast_payload(uint8_t *payload, const dxl_fast_read_view_t *view,
                                        uint8_t error)
{
    if (dxl_copy_read_view(payload, view)) return error;
    memset(payload, 0, view->length);
    return error == DXL_ERR_NONE ? DXL_ERR_ACCESS : error;
}

/* Payload is already at offset 2. The running CRC is finalized only
 * when the preceding entries have been received and validated. */
static void dxl_build_fast_follower(dxl_slave_t *slave, uint8_t error, uint16_t length,
                                    uint8_t position)
{
    uint8_t *buf = slave->deferred_response;
    buf[0] = dxl_slave_status_error_byte(slave, error);
    buf[1] = slave->id;
    const uint16_t crc = DXL_FAST_FOLLOWER_PREFIX + length;
    buf[crc] = 0u;
    buf[crc + 1u] = 0u;
    slave->deferred_response_len = crc + 2u;
    slave->deferred_responses_before = position;
    slave->deferred_responses_seen = 0;
    slave->deferred_pending = true;
    slave->deferred_is_fast = true;
    slave->deferred_fast_bytes_before = 0;
    slave->deferred_fast_bytes_seen = 0;
    slave->deferred_fast_bytes_after = 0;
    slave->return_delay_due_active = 0u;
}

static bool dxl_slave_defer_fast_status_read_view(dxl_slave_t *slave, uint8_t error,
                                                  dxl_fast_read_view_t *view,
                                                  uint8_t position)
{
    bool staged = false;
    if (view != NULL && dxl_fast_slot_fits_tx(view->length, position) &&
        !dxl_slave_status_storage_busy(slave)) {
        error = dxl_capture_fast_payload(slave->deferred_response + DXL_FAST_FOLLOWER_PREFIX,
                                         view, error);
        dxl_build_fast_follower(slave, error, view->length, position);
        staged = true;
    }
    dxl_slave_release_fast_read_view(view);
    return staged;
}

/*============================================================================*/
/* Fast Sync/Bulk Read Handlers                                               */
/*============================================================================*/

/* A following device may already have appended data while we switched to
 * RX. Consume only buffered bytes up to the first possible header, even a
 * lone FF. Never wait for missing entries or carry a discard into a request. */
static void dxl_slave_fast_tail_drain_after_first(dxl_slave_t *slave,
                                                  uint16_t data_length,
                                                  uint16_t all_devices_data_total)
{
    if (slave->sync_total < 2u || all_devices_data_total < data_length) return;

    dxl_hal_t *hal = slave->hal;
    const uint16_t total = (uint16_t)(all_devices_data_total - data_length +
                                      4u * (slave->sync_total - 1u));
    uint16_t drained = 0u;
    while (drained < total && hal->rx_peek && hal->available(hal)) {
        if (hal->rx_view && hal->rx_consume) {
            const uint8_t *data = NULL;
            uint16_t n = hal->rx_view(hal, 0u, &data, total - drained);
            if (data && n) {
                const uint8_t *header = memchr(data, DXL_HEADER_0, n);
                const uint16_t used = header ? (uint16_t)(header - data) : n;
                if (used && !hal->rx_consume(hal, used)) break;
                drained += used;
                if (used < n) break;
                continue;
            }
        }
        uint8_t byte;
        if (hal->rx_peek(hal, 0u, &byte, 1u) != 1u || byte == DXL_HEADER_0 ||
            hal->read(hal, &byte, 1u) != 1u) break;
        ++drained;
    }
    slave->fast_tail_drain_byte_count += drained;
    if (drained < total) ++slave->fast_tail_drain_incomplete_count;
}

/* The first device emits the header and its own data. The length field
 * describes the entire chain, while only this device's bytes enter TX DMA. */
static uint16_t dxl_build_first_fast_status(dxl_slave_t *slave, uint8_t error,
                                            uint16_t data_length, uint16_t all_devices_data_total)
{
    uint8_t *header = slave->tx_buffer;
    uint32_t length = (uint32_t)data_length + 5u;
    if (slave->sync_total > 1u) {
        length = (uint32_t)all_devices_data_total + 4u * slave->sync_total + 1u;
    }
    if (length > UINT16_MAX || !dxl_fast_slot_fits_tx(data_length, 0u)) {
        return 0u;
    }

    header[0] = DXL_HEADER_0;
    header[1] = DXL_HEADER_1;
    header[2] = DXL_HEADER_2;
    header[3] = DXL_RESERVED;
    header[4] = DXL_BROADCAST_ID;
    header[5] = DXL_LOBYTE(length);
    header[6] = DXL_HIBYTE(length);
    header[7] = DXL_INST_STATUS;
    header[8] = dxl_slave_status_error_byte(slave, error);
    header[9] = slave->id;

    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_BEGIN, data_length, all_devices_data_total);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_STUFFING_READY, header[8], data_length);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_HEADER_READY, data_length, length);

    uint16_t offset = (uint16_t)(DXL_FAST_FIRST_PREFIX + data_length);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_PAYLOAD_PATCHED, data_length, offset);
    return dxl_slave_append_tx_crc(slave, offset);
}

static bool dxl_slave_send_first_fast_buffer(dxl_slave_t *slave, uint16_t size,
                                             uint16_t data_length, uint16_t all_devices_data_total,
                                             bool use_ct_delay)
{
    if (size == 0u) {
        return false;
    }
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_TX_START_BEGIN, size, data_length);
    if (use_ct_delay && dxl_slave_arm_delayed_tx(slave, DXL_DELAYED_TX_BUFFER, size)) {
        dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_TX_STARTED, size, data_length);
        return true;
    }
    bool sent = dxl_slave_start_packet_tx_now(slave, slave->tx_buffer, size);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_TX_STARTED, size, data_length);
    if (sent) {
        dxl_slave_fast_tail_drain_after_first(slave, data_length, all_devices_data_total);
    }
#if DXL_ENABLE_FAST_SYNC_OPT
    if (!sent && slave->delayed_tx_source == DXL_DELAYED_TX_OPT_READ) {
        /* Retry with the exact bytes captured at the group deadline. */
        dxl_slave_schedule_tx(slave, DXL_DELAYED_TX_BUFFER, size, slave->delayed_tx_due_time_us);
        return true;
    }
#endif
    return sent;
}

static bool dxl_send_prefilled_fast(dxl_slave_t *slave, uint8_t error,
                                    uint16_t data_length, uint16_t all_devices_data_total,
                                    bool use_ct_delay)
{
    if (slave == NULL || slave->hal == NULL || dxl_slave_tx_storage_owned(slave)) {
        return false;
    }
    uint16_t size = dxl_build_first_fast_status(slave, error, data_length,
                                                all_devices_data_total);
    return dxl_slave_send_first_fast_buffer(slave, size, data_length, all_devices_data_total, use_ct_delay);
}

static bool send_fast_status_combined_read_view(dxl_slave_t *slave, uint8_t error,
                                                dxl_fast_read_view_t *view,
                                                uint16_t all_devices_data_total)
{
    if (slave == NULL || slave->hal == NULL || view == NULL ||
        !dxl_fast_slot_fits_tx(view->length, 0u) ||
        dxl_slave_status_storage_busy(slave)) {
        dxl_slave_release_fast_read_view(view);
        return false;
    }
    error = dxl_capture_fast_payload(slave->tx_buffer + DXL_FAST_FIRST_PREFIX, view, error);
    uint16_t size = dxl_build_first_fast_status(slave, error, view->length,
                                                all_devices_data_total);
    uint16_t length = view->length;
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_DIR_TX, length, 0u);
    dxl_slave_release_fast_read_view(view);  /* TX buffer now owns the bytes. */
    return dxl_slave_send_first_fast_buffer(slave, size, length, all_devices_data_total, false);
}

/* A Fast Read needs the complete wire length, but only the preceding
 * devices will be inspected by this slave. Entries point into the owned
 * request and never outlive dispatch. No temporary per-device arrays. */
typedef struct {
    const uint8_t *entries;
    uint16_t address;
    uint16_t length;
    uint16_t total;
    uint8_t count;
    uint8_t position; /* count means that the ID was not requested */
    bool bulk;
} dxl_fast_group_t;

static bool parse_fast_group(dxl_fast_group_t *group, uint8_t id, const uint8_t *params,
                             uint16_t size, bool bulk, bool callback_path)
{
    if (size < 5u || (bulk && size % 5u != 0u)) return false;
    const uint16_t count = bulk ? size / 5u : size - 4u;
    if (count > DXL_FAST_MAX_DEVICES || count > UINT8_MAX) return false;

    group->count = (uint8_t)count;
    group->position = group->count;
    group->bulk = bulk;
    if (!bulk) {
        group->entries = params + 4u;
        group->address = DXL_MAKEWORD(params[0], params[1]);
        group->length = DXL_MAKEWORD(params[2], params[3]);
        if (!dxl_fast_combined_length_valid((uint32_t)group->length * count, count,
                                             &group->total)) return false;
        for (uint16_t i = 0u; i < count; ++i) {
            if (group->entries[i] == id) {
                group->position = (uint8_t)i;
                break;
            }
        }
        return true;
    }

    group->entries = params;
    uint32_t total = 0u;
    for (uint16_t i = 0u; i < count; ++i, params += 5u) {
        const uint16_t length = DXL_MAKEWORD(params[3], params[4]);
        total += length;
        /* Keep legacy duplicate-ID behavior. The packet API selected the
         * last Bulk entry, while direct dispatch selected the first. */
        if (params[0] == id && (callback_path || group->position == count)) {
            group->position = (uint8_t)i;
            group->address = DXL_MAKEWORD(params[1], params[2]);
            group->length = length;
        }
    }
    return dxl_fast_combined_length_valid(total, count, &group->total);
}

static void wait_for_predecessors(dxl_slave_t *slave, const dxl_fast_group_t *group)
{
    const uint8_t pos = group->position;
    const uint8_t *p = group->entries;
    uint32_t prefix = 0u;
#if DXL_ENABLE_FAST_SYNC_OPT
    slave->opt_chain_loaded = false;
#endif
    if (group->bulk) {
        for (uint8_t i = 0u; i < pos; ++i, p += 5u) {
            slave->fast_chain_ids[i] = p[0];
            slave->fast_chain_lengths[i] = DXL_MAKEWORD(p[3], p[4]);
            prefix += slave->fast_chain_lengths[i];
        }
    } else {
        memcpy(slave->fast_chain_ids, p, pos);
        for (uint8_t i = 0u; i < pos; ++i) slave->fast_chain_lengths[i] = group->length;
        prefix = (uint32_t)pos * group->length;
    }
    /* Header + status instruction precede the first entry. Every device
     * contributes ERR, ID and two CRC bytes in addition to its payload. */
    const uint16_t before = (uint16_t)(8u + 4u * pos + prefix);
    const uint16_t after = (uint16_t)(group->total - prefix - group->length +
                                     4u * (group->count - pos - 1u));
    dxl_slave_fast_chain_begin(slave, group->count, pos);
    dxl_slave_set_fast_deferred_wait(slave, before, after);
}

/* One-device requests have no order to retain and no other slots to sum. */
static bool try_single_fast_read(dxl_slave_t *slave, const uint8_t *params, bool bulk)
{
    if (params[bulk ? 0u : 4u] != slave->id) return false;
    if (bulk) ++params;
    const uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    const uint16_t length = DXL_MAKEWORD(params[2], params[3]);
    if (length == 0u || !dxl_fast_slot_fits_tx(length, 0u)) return false;
    slave->sync_position = 0u;
    slave->sync_total = 1u;
    dxl_fast_read_view_t view;
    if (!dxl_slave_fast_open_unstuffed_read(slave, address, length, &view, NULL)) return false;
    if (view.length != length) {
        dxl_slave_release_fast_read_view(&view);
        return false;
    }
    return send_fast_status_combined_read_view(slave, DXL_ERR_NONE, &view, length);
}

bool dxl_slave_try_fast_read(dxl_slave_t *slave, const uint8_t *packet, uint16_t total_length)
{
    const uint8_t *params = packet + DXL_PKT_PARAMETER0;
    const bool bulk = packet[DXL_PKT_INSTRUCTION] == DXL_INST_FAST_BULK_READ;
    const uint16_t field = dxl_get_packet_length(packet);
    if (field == 8u && packet[DXL_PKT_ID] == DXL_BROADCAST_ID &&
        total_length == dxl_get_total_packet_size(field) && try_single_fast_read(slave, params, bulk)) {
        return true;
    }

    dxl_fast_group_t group;
    if (!slave->control_table || field < 8u ||
        !parse_fast_group(&group, slave->id, params, field - 3u, bulk, false)) return false;
    if (!bulk) {
        dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_FAST_SYNC_PARAMS_DONE, group.count,
                                group.position == group.count ? UINT32_MAX : group.position);
    }
    if (group.position == group.count || !dxl_fast_slot_fits_tx(group.length, group.position)) {
        dxl_slave_clear_response_due(slave);
        return true;
    }

    slave->sync_position = group.position;
    slave->sync_total = group.count;
    dxl_fast_read_view_t view;
    bool supported = true;
    bool ok = dxl_slave_fast_open_unstuffed_read(slave, group.address, group.length, &view, &supported);
    if (!supported) return false;
    if (ok && view.length != group.length) {
        dxl_slave_release_fast_read_view(&view);
        ok = false;
    }
    if (!bulk) {
        dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_FAST_SYNC_BEFORE_SEND, view.length, group.total);
    }
    if (!ok) {
        /* A failed read must still occupy its entire slot. */
        view = (dxl_fast_read_view_t){ .length = group.length };
    }
    const uint8_t error = ok ? DXL_ERR_NONE : DXL_ERR_ACCESS;
    if (group.position == 0u) return send_fast_status_combined_read_view(slave, error, &view, group.total);
    if (!dxl_slave_defer_fast_status_read_view(slave, error, &view, group.position)) return false;
    wait_for_predecessors(slave, &group);
    return true;
}

static uint8_t handle_fast_group(dxl_slave_t *slave, const dxl_packet_t *packet, bool bulk)
{
    if (!slave->control_table) return DXL_ERR_ACCESS;
    if ((!bulk && packet->param_length < 5u) ||
        packet->param_length > sizeof(packet->data) - DXL_MIN_INST_PACKET_SIZE) {
        return DXL_ERR_DATA_LENGTH;
    }
    dxl_fast_group_t group;
    if (!parse_fast_group(&group, slave->id, packet->data + DXL_PKT_PARAMETER0,
                          packet->param_length, bulk, true)) {
        dxl_slave_clear_response_due(slave);
        return DXL_ERR_DATA_LENGTH;
    }
    if (group.position == group.count) {
        dxl_slave_clear_response_due(slave);
        return DXL_ERR_NONE;
    }
    if (slave->event_cb) {
        slave->event_cb(slave, bulk ? DXL_EVENT_BULK_READ_REQUEST : DXL_EVENT_SYNC_READ_REQUEST, packet);
    }
    slave->sync_position = group.position;
    slave->sync_total = group.count;
    if (!dxl_fast_slot_fits_tx(group.length, group.position)) {
        dxl_slave_clear_response_due(slave);
        return DXL_ERR_ACCESS;
    }

    /* No payload may overwrite an active transfer or pending status. */
    if (slave->deferred_pending || dxl_slave_status_storage_busy(slave)) {
        return DXL_ERR_RESULT_FAIL;
    }
    uint8_t *data = group.position ? slave->deferred_response + DXL_FAST_FOLLOWER_PREFIX
                                   : slave->tx_buffer + DXL_FAST_FIRST_PREFIX;
    int16_t n = -1;
    if (dxl_ct_can_read(slave->control_table, group.address, group.length)) {
        n = dxl_ct_read(slave->control_table, group.address, data, group.length);
    }
    uint8_t error = DXL_ERR_NONE;
    if (n < 0 || (uint16_t)n != group.length) {
        memset(data, 0, group.length);
        error = DXL_ERR_ACCESS;
    }
    if (group.position == 0u) {
        dxl_send_prefilled_fast(slave, error, group.length, group.total, false);
    } else {
        dxl_build_fast_follower(slave, error, group.length, group.position);
        wait_for_predecessors(slave, &group);
    }
    return error;
}

uint8_t dxl_handle_fast_sync_read(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return handle_fast_group(slave, packet, false);
}

uint8_t dxl_handle_fast_bulk_read(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return handle_fast_group(slave, packet, true);
}

/*============================================================================*/
/* Deferred Response API for Sync/Bulk Read Ordering                          */
/*============================================================================*/

void dxl_slave_notify_bus_response(dxl_slave_t *slave)
{
    if (slave == NULL || !slave->deferred_pending) {
        return;
    }

    if (slave->deferred_is_fast) {
        return;
    }

    slave->deferred_responses_seen++;
}

void dxl_slave_snoop_byte(dxl_slave_t *slave, uint8_t byte)
{
    if (slave == NULL) {
        return;
    }

    /* Update running CRC with this byte */
    slave->bus_crc_accum = dxl_crc16_update(slave->bus_crc_accum, byte);
    slave->fast_snoop_byte_count++;
}

void dxl_slave_reset_bus_crc(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    slave->bus_crc_accum = 0;
}

bool dxl_slave_should_send_deferred(const dxl_slave_t *slave)
{
    if (slave == NULL || !slave->deferred_pending) {
        return false;
    }

    if (dxl_slave_has_pending_deferred_status(slave) ||
        slave->deferred_response_len == 0u) {
        return false;
    }

    if (slave->deferred_is_fast) {
        return slave->deferred_fast_bytes_seen >= slave->deferred_fast_bytes_before;
    }

#if DXL_ENABLE_TIMED_SLOT
    if (dxl_slave_timed_deferred_waiting(slave)) {
        return dxl_slave_timed_deferred_due(slave);
    }
#endif

    return slave->deferred_responses_seen >= slave->deferred_responses_before;
}

bool dxl_slave_send_deferred_response(dxl_slave_t *slave)
{
    if (dxl_slave_async_tx_busy(slave)) return false;

    bool sent;

    if (slave == NULL ||
        !slave->deferred_pending ||
        slave->hal == NULL ||
        slave->delayed_tx_active != 0u ||
        dxl_slave_has_pending_deferred_status(slave) ||
        slave->deferred_response_len == 0u) {
        return false;
    }

    if (slave->deferred_is_fast && slave->deferred_response_len >= 2u) {
        /* Continue the wire CRC over our error, ID and payload. */
        uint16_t data_len = slave->deferred_response_len - 2u;
        uint16_t running_crc = dxl_crc16_calc(slave->bus_crc_accum,
                                              slave->deferred_response,
                                              data_len);
        slave->deferred_response[data_len] = DXL_LOBYTE(running_crc);
        slave->deferred_response[data_len + 1] = DXL_HIBYTE(running_crc);
        slave->fast_deferred_send_count++;
    }

    if (!slave->deferred_is_fast &&
        slave->deferred_responses_before > 0u) {
        dxl_slave_mark_response_due_from_now(slave);
    }

    if (!slave->deferred_is_fast &&
        dxl_slave_arm_delayed_tx(slave,
                                 DXL_DELAYED_TX_DEFERRED,
                                 slave->deferred_response_len)) {
        return true;
    }

    sent = dxl_slave_start_packet_tx_now(slave,
                                         slave->deferred_response,
                                         slave->deferred_response_len);
    if (sent) {
        dxl_slave_clear_deferred_after_tx(slave);
    }
    return sent;
}

void dxl_slave_cancel_deferred(dxl_slave_t *slave)
{
    if (slave != NULL) {
#if DXL_ENABLE_FAST_SYNC_OPT
        if (slave->opt_capture_reserved) {
            slave->opt_finish_capture(true);
            slave->opt_capture_reserved = false;
        }
#endif
        if (dxl_slave_has_pending_deferred_status(slave)) {
            dxl_slave_cancel_pending_status(slave);
        }
        if (slave->delayed_tx_active != 0u &&
            (slave->delayed_tx_source == DXL_DELAYED_TX_DEFERRED ||
             slave->delayed_tx_source == DXL_DELAYED_TX_OPT_READ)) {
            slave->delayed_tx_active = 0u;
            slave->delayed_tx_source = (uint8_t)DXL_DELAYED_TX_NONE;
            slave->delayed_tx_len = 0u;
            slave->delayed_tx_due_time_us = 0u;
        }
        slave->deferred_pending = false;
        slave->deferred_response_len = 0;
        slave->deferred_responses_seen = 0;
        slave->deferred_responses_before = 0;
#if DXL_ENABLE_TIMED_SLOT
        slave->deferred_due_time_us = 0u;
#endif
        dxl_slave_clear_normal_snoop_timeout(slave);
        if (slave->deferred_is_fast) {
            dxl_slave_clear_fast_residue_state(slave);
        }
    }
}

const uint8_t *dxl_slave_get_deferred_data(const dxl_slave_t *slave, uint16_t *length)
{
    if (slave == NULL || !slave->deferred_pending) {
        if (length != NULL) *length = 0;
        return NULL;
    }

    if (length != NULL) {
        *length = slave->deferred_response_len;
    }
    return slave->deferred_response;
}

bool dxl_slave_is_deferred_fast(const dxl_slave_t *slave)
{
    return slave != NULL && slave->deferred_pending && slave->deferred_is_fast;
}

bool dxl_slave_send_deferred_with_crc(dxl_slave_t *slave, uint16_t crc)
{
    uint16_t length;
    bool sent;

    if (dxl_slave_tx_storage_owned(slave)) return false;
    if (slave == NULL ||
        !slave->deferred_pending ||
        slave->hal == NULL ||
        slave->delayed_tx_active != 0u ||
        dxl_slave_has_pending_deferred_status(slave)) {
        return false;
    }
    if (slave->deferred_response_len > (uint16_t)(DXL_TX_BUFFER_SIZE - 2u)) {
        return false;
    }
    slave->deferred_response[slave->deferred_response_len] = crc & 0xFFu;
    slave->deferred_response[slave->deferred_response_len + 1u] = (crc >> 8) & 0xFFu;

    length = (uint16_t)(slave->deferred_response_len + 2u);
    slave->deferred_response_len = length;

    if (!slave->deferred_is_fast &&
        slave->deferred_responses_before > 0u) {
        dxl_slave_mark_response_due_from_now(slave);
    }

    if (!slave->deferred_is_fast &&
        dxl_slave_arm_delayed_tx(slave, DXL_DELAYED_TX_DEFERRED, length)) {
        return true;
    }

    sent = dxl_slave_start_packet_tx_now(slave,
                                         slave->deferred_response,
                                         length);
    if (sent) {
        dxl_slave_clear_deferred_after_tx(slave);
    } else {
        /* A failed start is retryable; do not append another CRC next time. */
        slave->deferred_response_len = (uint16_t)(length - 2u);
    }
    return sent;
}
