/* Private interfaces between transport, commands and reply generation.
 * The public API and slave storage are defined in dxl_slave.h. */
#ifndef DXL_INTERNAL_H
#define DXL_INTERNAL_H

#include "dxl_slave.h"
#include <string.h>

#ifndef DXL_FAST_SW_CRC_MAX_BYTES
#define DXL_FAST_SW_CRC_MAX_BYTES 32u
#endif

/* CRC of FF FF FD 00, the fixed Dynamixel Protocol 2.0 packet prefix. */
#define DXL_PACKET_PREFIX_CRC 0x0E28u

typedef enum {
    DXL_DELAYED_TX_NONE = 0,
    DXL_DELAYED_TX_BUFFER,
    DXL_DELAYED_TX_DEFERRED,
    DXL_DELAYED_TX_OPT_READ,
} dxl_delayed_tx_source_t;

void dxl_build_packet_header(uint8_t *packet, uint8_t id, uint16_t length, uint8_t instruction);

#if defined(__GNUC__)
#pragma GCC visibility push(hidden)
#endif

#if DXL_ENABLE_FAST_SYNC_OPT
void dxl_slave_opt_clear(dxl_slave_t *slave);
uint8_t dxl_execute_optimized(dxl_slave_t *slave, const uint8_t *params,
                              uint16_t param_length);
#else
#define dxl_slave_opt_clear(slave_) ((void)(slave_))
#endif

/* Transport, bus ordering and combined status packets */
bool dxl_slave_start_packet_tx_now(dxl_slave_t *slave,
                                   const uint8_t *packet,
                                   uint16_t length);
void dxl_slave_clear_response_due(dxl_slave_t *slave);
bool dxl_slave_arm_delayed_tx(dxl_slave_t *slave,
                              dxl_delayed_tx_source_t source,
                              uint16_t length);
bool dxl_slave_resume_delayed_tx(dxl_slave_t *slave);
bool dxl_slave_send_or_delay_tx_buffer(dxl_slave_t *slave,
                                       uint16_t length);
void dxl_slave_clear_normal_snoop_timeout(dxl_slave_t *slave);
void dxl_slave_note_normal_snoop_activity(dxl_slave_t *slave);
void dxl_slave_arm_normal_snoop_timeout(dxl_slave_t *slave);
bool dxl_slave_open_read_view(dxl_slave_t *slave, uint16_t address, uint16_t length,
                              uint8_t status_error, dxl_fast_read_view_t *view,
                              bool *fast_supported, bool combined);
uint16_t dxl_slave_append_tx_crc(dxl_slave_t *slave, uint16_t offset);
bool dxl_slave_try_fast_read(dxl_slave_t *slave, const uint8_t *packet, uint16_t total_length);

/* Normal status packets and Read handlers */
void dxl_slave_cancel_pending_status(dxl_slave_t *slave);
bool dxl_slave_fast_ack(dxl_slave_t *slave, uint8_t error);
uint8_t dxl_slave_execute_read(dxl_slave_t *slave, const uint8_t *data,
                               uint16_t param_length, const dxl_packet_t *packet);
bool dxl_slave_fast_handle_sync_read(dxl_slave_t *slave,
                                     const uint8_t *packet);
bool dxl_slave_fast_handle_bulk_read(dxl_slave_t *slave,
                                     const uint8_t *packet,
                                     uint16_t packet_length);

/* Command dispatch and control table writes */
/* Permissions must be checked immediately before committing a contiguous span.
 * Return the board's actual byte count, or a negative value on failure. */
int16_t dxl_slave_fast_write_span(dxl_slave_t *slave, uint16_t address,
                                  const uint8_t *data, uint16_t length);
dxl_fast_result_t dxl_slave_try_direct(dxl_slave_t *slave, const uint8_t *packet,
                                        uint16_t total_length);
uint8_t dxl_slave_dispatch_packet(dxl_slave_t *slave);

#if defined(__GNUC__)
#pragma GCC visibility pop
#endif

static inline void dxl_slave_release_fast_read_view(dxl_fast_read_view_t *view)
{
    dxl_fast_read_view_release_cb_t release_cb;
    void *release_user_data;

    if (view == NULL || view->release_cb == NULL) {
        return;
    }

    release_cb = view->release_cb;
    release_user_data = view->release_user_data;
    view->release_cb = NULL;
    view->release_user_data = NULL;
    release_cb(release_user_data);
}

/* The caller owns a destination at least view->length bytes long and
 * releases the source lease once the last use of the view has finished. */
static inline bool dxl_copy_read_view(uint8_t *dest, const dxl_fast_read_view_t *view)
{
    if (!view->length) return true;
    if (view->data != NULL) {
        if (dest != view->data) memcpy(dest, view->data, view->length);
        return true;
    }
    return view->copy_cb != NULL &&
           (view->flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u &&
           view->copy_cb(0u, dest, view->length, view->copy_user_data);
}

static inline bool dxl_slave_fast_read_view_borrowable(const dxl_fast_read_view_t *view)
{
    return view != NULL &&
           (view->length == 0u || view->data != NULL) &&
           (view->flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u;
}

static inline bool dxl_slave_fast_read_view_capture_borrowable(const dxl_fast_read_view_t *view)
{
    return view != NULL &&
           (view->length == 0u ||
            view->data != NULL ||
            view->copy_cb != NULL) &&
           (view->flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u;
}

/* TX storage has a single foreground owner. A delayed packet also reserves it. */
static inline bool dxl_slave_async_tx_busy(const dxl_slave_t *slave)
{
    return slave != NULL && slave->hal != NULL && slave->hal->tx_start_async &&
           slave->hal->tx_busy != NULL && slave->hal->tx_busy(slave->hal);
}

static inline bool dxl_slave_tx_storage_owned(const dxl_slave_t *slave)
{
    return slave != NULL &&
           (slave->delayed_tx_active != 0u || dxl_slave_async_tx_busy(slave));
}

/* An active normal reply can still be building in one buffer and
 * capturing in the other. Only the owning job can use the pair then. */
static inline bool dxl_slave_status_storage_busy(const dxl_slave_t *slave)
{
    return slave->pending_status_active != 0u || dxl_slave_tx_storage_owned(slave);
}

static inline bool dxl_slave_process_delayed_tx(dxl_slave_t *slave)
{
    return slave->delayed_tx_active && dxl_slave_resume_delayed_tx(slave);
}

static inline uint8_t dxl_slave_status_error_byte(const dxl_slave_t *slave, uint8_t error)
{
    if (slave != NULL &&
        slave->control_table != NULL &&
        DXL_ADDR_HARDWARE_ERROR < slave->control_table->size &&
        dxl_ct_read8(slave->control_table, DXL_ADDR_HARDWARE_ERROR) != 0u) {
        error |= DXL_ERR_ALERT_BIT;
    }

    return error;
}

static inline bool dxl_slave_should_respond(const dxl_slave_t *slave, uint8_t id, uint8_t instruction)
{
    if (instruction == DXL_INST_PING) return true;
    if (instruction == DXL_INST_ACTION || id == DXL_BROADCAST_ID) return false;
    if (slave->status_return_level == DXL_STATUS_RETURN_NONE) return false;
    return slave->status_return_level != DXL_STATUS_RETURN_READ || instruction == DXL_INST_READ;
}

#endif
