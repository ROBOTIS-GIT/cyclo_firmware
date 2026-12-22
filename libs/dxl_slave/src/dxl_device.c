/* Device configuration. */
#include "dxl_internal.h"
#include <string.h>

/*============================================================================*/
/* Initialization and Configuration                                           */
/*============================================================================*/

bool dxl_slave_init(dxl_slave_t *slave, uint8_t id, uint16_t model_number,
                    uint8_t firmware_version)
{
    if (slave == NULL || id > DXL_MAX_ID) {
        return false;
    }

    /* Clear entire structure */
    memset(slave, 0, sizeof(dxl_slave_t));

    /* Set identification */
    slave->id = id;
    slave->model_number = model_number;
    slave->firmware_version = firmware_version;

    /* Default configuration */
    slave->status_return_level = DXL_STATUS_RETURN_ALL;
    slave->return_delay_us = 0u;
    slave->fast_crc_policy.software_max_bytes = DXL_FAST_SW_CRC_MAX_BYTES;
    slave->fast_residue_timeout_us = DXL_FAST_RESIDUE_TIMEOUT_US;
    slave->parser_stale_timeout_us = DXL_PACKET_STALE_TIMEOUT_US;
    slave->deferred_snoop_timeout_us = DXL_DEFERRED_SNOOP_TIMEOUT_US;
#if DXL_ENABLE_TIMED_SLOT
    slave->deferred_response_mode = DXL_DEFERRED_MODE_SNOOP;
    slave->deferred_slot_us = 0u;
#endif

    /* Initialize parser state */
    slave->parse_state = DXL_PARSE_IDLE;
    slave->rx_write_idx = 0;
    slave->rx_expected_length = 0;
    slave->crc_accum = 0;
    slave->parser_last_byte_us = 0u;
    slave->stuff_state = 0;

    return true;
}

void dxl_slave_deinit(dxl_slave_t *slave)
{
    if (slave != NULL) {
        /* The transport owner must cancel in-flight hardware TX first.
         * Release both budgeted capture and borrowed snapshot ownership before
         * detaching: reinitialization would otherwise silently lose callbacks.
         */
        dxl_slave_cancel_pending_status(slave);
        dxl_slave_cancel_deferred(slave);
        /* Reset state */
        slave->hal = NULL;
        slave->control_table = NULL;
        slave->parse_state = DXL_PARSE_IDLE;
    }
}

bool dxl_slave_attach_hal(dxl_slave_t *slave, dxl_hal_t *hal)
{
    if (slave == NULL || hal == NULL) {
        return false;
    }

    if (!dxl_hal_is_valid(hal)) {
        return false;
    }

    slave->hal = hal;
    return true;
}

bool dxl_slave_attach_control_table(dxl_slave_t *slave, dxl_control_table_t *ct)
{
    if (slave == NULL || ct == NULL) {
        return false;
    }

    slave->control_table = ct;
    return true;
}

bool dxl_slave_set_id(dxl_slave_t *slave, uint8_t id)
{
    if (slave == NULL || id > DXL_MAX_ID) {
        return false;
    }

    dxl_slave_opt_clear(slave);
    slave->id = id;

    /* Update control table if attached */
    if (slave->control_table != NULL) {
        dxl_ct_write8(slave->control_table, DXL_ADDR_ID, id);
    }

    return true;
}

void dxl_slave_set_status_return_level(dxl_slave_t *slave, uint8_t level)
{
    if (slave != NULL && level <= 2) {
        slave->status_return_level = level;
    }
}

void dxl_slave_set_return_delay(dxl_slave_t *slave, uint16_t delay_us)
{
    if (slave != NULL) {
        slave->return_delay_us = delay_us;
    }
}

void dxl_slave_set_fast_crc_policy(dxl_slave_t *slave,
                                   const dxl_fast_crc_policy_t *policy)
{
    if (slave == NULL) {
        return;
    }
    if (policy == NULL || policy->software_max_bytes == 0u) {
        slave->fast_crc_policy.software_max_bytes = DXL_FAST_SW_CRC_MAX_BYTES;
        return;
    }
    slave->fast_crc_policy = *policy;
}

void dxl_slave_set_dispatch_policy(dxl_slave_t *slave,
                                   dxl_dispatch_policy_cb_t policy_cb,
                                   void *user_data)
{
    if (slave == NULL) {
        return;
    }
    slave->dispatch_policy_cb = policy_cb;
    slave->dispatch_policy_user_data = user_data;
}

void dxl_slave_set_dispatch_context(dxl_slave_t *slave,
                                    dxl_dispatch_context_t context)
{
    if (slave == NULL) {
        return;
    }
    slave->dispatch_context = (uint8_t)context;
}

void dxl_slave_reset_dispatch_policy_stats(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }
    slave->deferred_instruction_count = 0u;
    slave->deferred_instruction_process_count = 0u;
    slave->deferred_instruction_overflow_count = 0u;
}

bool dxl_slave_set_deferred_response_mode(
    dxl_slave_t *slave,
    dxl_deferred_response_mode_t mode)
{
    if (slave == NULL) {
        return false;
    }

#if DXL_ENABLE_TIMED_SLOT
    if (mode == DXL_DEFERRED_MODE_TIMED_SLOT) {
        slave->deferred_response_mode =
            (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT;
        dxl_slave_clear_normal_snoop_timeout(slave);
        return true;
    }
    slave->deferred_response_mode = (uint8_t)DXL_DEFERRED_MODE_SNOOP;
#endif
    dxl_slave_arm_normal_snoop_timeout(slave);
    return mode == DXL_DEFERRED_MODE_SNOOP;
}

bool dxl_slave_set_deferred_slot_us(dxl_slave_t *slave, uint32_t slot_us)
{
    if (slave == NULL) {
        return false;
    }
#if DXL_ENABLE_TIMED_SLOT
    slave->deferred_slot_us = slot_us;
    return true;
#else
    return slot_us == 0u;
#endif
}

void dxl_slave_set_deferred_snoop_timeout_us(dxl_slave_t *slave,
                                             uint32_t timeout_us)
{
    if (slave == NULL) {
        return;
    }
    slave->deferred_snoop_timeout_us = timeout_us;
    dxl_slave_arm_normal_snoop_timeout(slave);
}

void dxl_slave_set_fast_residue_timeout_us(dxl_slave_t *slave, uint32_t timeout_us)
{
    if (slave != NULL) {
        slave->fast_residue_timeout_us = timeout_us;
    }
}

bool dxl_slave_register_fast_read_window(dxl_slave_t *slave,
                                         uint16_t address,
                                         uint16_t length,
                                         const uint8_t *data,
                                         uint8_t flags)
{
    if (slave == NULL || data == NULL || length == 0u ||
        slave->fast_read_window_count >= DXL_FAST_READ_WINDOW_MAX) {
        return false;
    }

    slave->fast_read_windows[slave->fast_read_window_count].address = address;
    slave->fast_read_windows[slave->fast_read_window_count].length = length;
    slave->fast_read_windows[slave->fast_read_window_count].data = data;
    slave->fast_read_windows[slave->fast_read_window_count].flags = flags;
    slave->fast_read_window_count++;
    return true;
}

bool dxl_slave_update_fast_read_window_data(dxl_slave_t *slave,
                                            uint16_t address,
                                            uint16_t length,
                                            const uint8_t *data)
{
    if (slave == NULL || data == NULL || length == 0u) {
        return false;
    }

    for (uint8_t i = 0u; i < slave->fast_read_window_count; i++) {
        dxl_fast_read_window_t *window = &slave->fast_read_windows[i];
        if (window->address == address && window->length == length) {
            window->data = data;
            return true;
        }
    }
    return false;
}

void dxl_slave_clear_fast_read_windows(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }
    memset(slave->fast_read_windows, 0, sizeof(slave->fast_read_windows));
    slave->fast_read_window_count = 0u;
}

/*============================================================================*/
/* Callback Registration                                                      */
/*============================================================================*/

void dxl_slave_set_event_callback(dxl_slave_t *slave, dxl_event_cb_t cb, void *user_data)
{
    if (slave != NULL) {
        slave->event_cb = cb;
        slave->user_data = user_data;
    }
}

void dxl_slave_set_reboot_callback(dxl_slave_t *slave, dxl_reboot_cb_t cb)
{
    if (slave != NULL) {
        slave->reboot_cb = cb;
    }
}

void dxl_slave_set_bootloader_entry_callback(dxl_slave_t *slave, dxl_bootloader_entry_cb_t cb)
{
    if (slave != NULL) {
        slave->bootloader_entry_cb = cb;
    }
}

void dxl_slave_set_reset_prepare_callback(dxl_slave_t *slave,
                                          dxl_reset_prepare_cb_t cb)
{
    if (slave != NULL) {
        slave->reset_prepare_cb = cb;
    }
}

void dxl_slave_set_reset_callback(dxl_slave_t *slave, dxl_reset_cb_t cb)
{
    if (slave != NULL) {
        slave->reset_cb = cb;
    }
}

void dxl_slave_set_fast_callbacks(dxl_slave_t *slave,
                                  dxl_fast_read_cb_t read_cb,
                                  dxl_fast_write_notify_cb_t write_notify_cb,
                                  void *user_data)
{
    if (slave != NULL) {
        slave->fast_read_cb = read_cb;
        slave->fast_write_notify_cb = write_notify_cb;
        slave->fast_read_user_data = user_data;
        slave->fast_write_user_data = user_data;
    }
}

void dxl_slave_set_fast_read_view_callback(dxl_slave_t *slave,
                                           dxl_fast_read_view_cb_t read_view_cb,
                                           void *user_data)
{
    if (slave != NULL) {
        slave->fast_read_view_cb = read_view_cb;
        slave->fast_read_user_data = user_data;
    }
}

void dxl_slave_set_fast_unstuffed_read_view_callback(dxl_slave_t *slave,
                                                     dxl_fast_read_view_cb_t read_view_cb,
                                                     void *user_data)
{
    if (slave != NULL) {
        slave->fast_unstuffed_read_view_cb = read_view_cb;
        slave->fast_read_user_data = user_data;
    }
}

/*============================================================================*/
/* Statistics                                                                 */
/*============================================================================*/

void dxl_slave_get_stats(const dxl_slave_t *slave, uint32_t *rx_count,
                         uint32_t *tx_count, uint32_t *err_count)
{
    if (slave != NULL) {
        if (rx_count != NULL) *rx_count = slave->rx_packet_count;
        if (tx_count != NULL) *tx_count = slave->tx_packet_count;
        if (err_count != NULL) *err_count = slave->rx_error_count;
    }
}

void dxl_slave_get_fast_diagnostics(const dxl_slave_t *slave,
                                    uint32_t *deferred_wait_count,
                                    uint32_t *snoop_byte_count,
                                    uint32_t *deferred_send_count,
                                    uint32_t *tail_drain_byte_count,
                                    uint32_t *tail_drain_incomplete_count,
                                    uint32_t *chain_validation_error_count)
{
    if (slave != NULL) {
        if (deferred_wait_count != NULL) {
            *deferred_wait_count = slave->fast_deferred_wait_count;
        }
        if (snoop_byte_count != NULL) {
            *snoop_byte_count = slave->fast_snoop_byte_count;
        }
        if (deferred_send_count != NULL) {
            *deferred_send_count = slave->fast_deferred_send_count;
        }
        if (tail_drain_byte_count != NULL) {
            *tail_drain_byte_count = slave->fast_tail_drain_byte_count;
        }
        if (tail_drain_incomplete_count != NULL) {
            *tail_drain_incomplete_count = slave->fast_tail_drain_incomplete_count;
        }
        if (chain_validation_error_count != NULL) {
            *chain_validation_error_count = slave->fast_chain_validation_error_count;
        }
    }
}

uint32_t dxl_slave_get_fast_residue_timeout_count(const dxl_slave_t *slave)
{
    return slave != NULL ? slave->fast_residue_timeout_count : 0u;
}

void dxl_slave_reset_stats(dxl_slave_t *slave)
{
    if (slave != NULL) {
        slave->rx_packet_count = 0;
        slave->tx_packet_count = 0;
        slave->rx_error_count = 0;
        slave->parser_stale_timeout_count = 0;
        slave->fast_residue_timeout_count = 0;
        slave->fast_deferred_wait_count = 0;
        slave->fast_snoop_byte_count = 0;
        slave->fast_deferred_send_count = 0;
        slave->fast_tail_drain_byte_count = 0;
        slave->fast_tail_drain_incomplete_count = 0;
        slave->fast_chain_validation_error_count = 0;
        slave->deferred_snoop_timeout_count = 0;
    }
}

uint32_t dxl_slave_get_deferred_snoop_timeout_count(
    const dxl_slave_t *slave)
{
    return slave != NULL ? slave->deferred_snoop_timeout_count : 0u;
}
