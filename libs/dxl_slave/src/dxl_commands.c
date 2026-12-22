/* Command dispatch and control table writes. */
#include "dxl_internal.h"
#include "dxl_ct_internal.h"
#include <string.h>

#include "dxl_fast_profile.h"

bool dxl_slave_has_pending_side_effect(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->pending_side_effect != (uint8_t)DXL_SIDE_EFFECT_NONE;
}

bool dxl_slave_side_effect_ready(const dxl_slave_t *slave)
{
    if (!dxl_slave_has_pending_side_effect(slave) ||
        dxl_slave_has_pending_status(slave) ||
        slave->deferred_pending) {
        return false;
    }
    if (slave->lifecycle_ready_cb != NULL) {
        uint8_t instruction = 0u;
        if (slave->pending_side_effect == DXL_SIDE_EFFECT_REBOOT)
            instruction = DXL_INST_REBOOT;
        else if (slave->pending_side_effect == DXL_SIDE_EFFECT_BOOTLOADER_ENTRY)
            instruction = DXL_INST_BOOTLOADER_ENTRY;
        if (instruction != 0u &&
            slave->lifecycle_ready_cb(slave, instruction) != DXL_ERR_NONE)
            return false;
    }
    return slave->hal == NULL ||
           slave->hal->tx_busy == NULL ||
           !slave->hal->tx_busy(slave->hal);
}

void dxl_slave_process_deferred_side_effects(dxl_slave_t *slave)
{
    uint8_t pending;
    uint8_t option;

    if (!dxl_slave_side_effect_ready(slave)) {
        return;
    }

    pending = slave->pending_side_effect;
    option = slave->pending_reset_option;
    slave->pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_NONE;
    slave->pending_reset_option = 0u;
    slave->side_effect_execute_count++;

    switch ((dxl_side_effect_t)pending) {
        case DXL_SIDE_EFFECT_REBOOT:
            dxl_slave_opt_clear(slave);
            if (slave->reboot_cb != NULL) {
                slave->reboot_cb(slave);
            }
            break;
        case DXL_SIDE_EFFECT_BOOTLOADER_ENTRY:
            dxl_slave_opt_clear(slave);
            if (slave->bootloader_entry_cb != NULL) {
                slave->bootloader_entry_cb(slave);
            }
            break;
        case DXL_SIDE_EFFECT_FACTORY_RESET:
            dxl_slave_opt_clear(slave);
            if (slave->reset_cb != NULL) {
                slave->reset_cb(slave, option);
            }
            break;
        case DXL_SIDE_EFFECT_NONE:
        default:
            break;
    }
}

static void dxl_slave_schedule_side_effect(dxl_slave_t *slave,
                                           dxl_side_effect_t side_effect,
                                           uint8_t option)
{
    if (slave == NULL || side_effect == DXL_SIDE_EFFECT_NONE) {
        return;
    }
    if (dxl_slave_has_pending_side_effect(slave)) {
        slave->side_effect_replace_count++;
        return;
    }
    slave->pending_side_effect = (uint8_t)side_effect;
    slave->pending_reset_option = option;
    slave->side_effect_schedule_count++;
}

/* A reset may commit persistent data during preparation. Reboot and loader
 * entry only query readiness here and recheck it after transmission. */
static uint8_t prepare_lifecycle(dxl_slave_t *slave, uint8_t instruction,
                                 uint8_t option)
{
    if (dxl_slave_has_pending_side_effect(slave)) {
        slave->side_effect_replace_count++;
        return DXL_ERR_RESULT_FAIL;
    }
    if (instruction == DXL_INST_FACTORY_RESET) {
        return slave->reset_prepare_cb ? slave->reset_prepare_cb(slave, option) : DXL_ERR_NONE;
    }
    return slave->lifecycle_ready_cb ? slave->lifecycle_ready_cb(slave, instruction) : DXL_ERR_NONE;
}

static dxl_side_effect_t lifecycle_effect(uint8_t instruction)
{
    switch (instruction) {
        case DXL_INST_REBOOT: return DXL_SIDE_EFFECT_REBOOT;
        case DXL_INST_FACTORY_RESET: return DXL_SIDE_EFFECT_FACTORY_RESET;
        case DXL_INST_BOOTLOADER_ENTRY: return DXL_SIDE_EFFECT_BOOTLOADER_ENTRY;
        default: return DXL_SIDE_EFFECT_NONE;
    }
}

static bool lifecycle_response(const dxl_slave_t *slave, uint8_t id, uint8_t instruction)
{
    /* Addressed bootloader entry always requires a reply. */
    return instruction == DXL_INST_BOOTLOADER_ENTRY ||
           dxl_slave_should_respond(slave, id, instruction);
}

static dxl_fast_result_t direct_lifecycle(dxl_slave_t *slave, uint8_t id,
                                          uint8_t instruction, uint8_t option)
{
    const bool unsupported = instruction == DXL_INST_BOOTLOADER_ENTRY &&
                             slave->bootloader_entry_cb == NULL;
    const uint8_t error = unsupported ? DXL_ERR_RESULT_FAIL :
                          prepare_lifecycle(slave, instruction, option);
    const bool acknowledged = !lifecycle_response(slave, id, instruction) ||
                              dxl_slave_fast_ack(slave, error);
    if (!acknowledged && instruction != DXL_INST_FACTORY_RESET) {
        return DXL_FAST_RESULT_FALLBACK;
    }

    /* Never repeat reset preparation after a failed TX. Apply a successful
     * reset even then, so RAM agrees with the committed configuration. */
    if (error == DXL_ERR_NONE) {
        dxl_slave_schedule_side_effect(slave, lifecycle_effect(instruction), option);
    }
    return acknowledged ? DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_ERROR;
}

int16_t dxl_slave_fast_write_span(dxl_slave_t *slave, uint16_t address,
                                  const uint8_t *data, uint16_t length)
{
    dxl_control_table_t *ct = slave->control_table;
    const bool indirect = dxl_ct_range_overlaps_indirect_data(ct, address, length) ||
                          dxl_ct_range_overlaps_indirect_address(ct, address, length);
    const bool deferred = !indirect && slave->fast_write_notify_cb != NULL;
    bool changed = true;
    int16_t written;

    /* No callback runs between the access check and this commit. Share
     * one comparison with the CT instead of pre-reading the bytes here.
     * Indirect transactions still need preflight and target notifications. */
    if (!indirect && ct->write_cb == NULL) {
        changed = dxl_ct_commit_bytes(ct, address, data, length, !deferred);
        written = (int16_t)length;
    } else if (deferred) {
        written = dxl_ct_write_without_notify(ct, address, data, length);
    } else {
        written = dxl_ct_write(ct, address, data, length);
    }
    if (written < 0) {
        return written;
    }
    if (address <= DXL_ADDR_ID && (uint32_t)DXL_ADDR_ID < (uint32_t)address + (uint16_t)written) {
        dxl_slave_opt_clear(slave);
    }
    if (!indirect && changed &&
        slave->fast_write_notify_cb != NULL && written > 0) {
        slave->fast_write_notify_cb(slave, address, (uint16_t)written, slave->fast_write_user_data);
    }
    return written;
}

/* ACTION can arrive after the RX buffer has been recycled. The registered
 * bytes must be owned by the slave until that later instruction. */
static void register_write(dxl_slave_t *slave, uint16_t address,
                           const uint8_t *data, uint16_t length)
{
    memcpy(slave->reg_buffer, data, length);
    slave->reg_address = address;
    slave->reg_length = length;
    slave->reg_pending = true;
}

static dxl_fast_result_t direct_write(dxl_slave_t *slave, const uint8_t *packet,
                                      uint16_t packet_length)
{
    if (packet_length < 6u) return DXL_FAST_RESULT_FALLBACK;

    const uint8_t id = packet[DXL_PKT_ID];
    const uint8_t *params = packet + DXL_PKT_PARAMETER0;
    const uint8_t instruction = packet[DXL_PKT_INSTRUCTION];
    const uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    const uint16_t length = (uint16_t)(packet_length - 5u);
    const bool registered = instruction == DXL_INST_REG_WRITE;
    bool ok = (!registered || length <= DXL_REG_WRITE_BUFFER_SIZE) &&
              dxl_ct_can_write(slave->control_table, address, length);
    if (ok) {
        if (registered) {
            register_write(slave, address, params + 2u, length);
        } else {
            ok = dxl_slave_fast_write_span(slave, address, params + 2u, length) >= 0;
        }
    }
    if (dxl_slave_should_respond(slave, id, instruction) &&
        !dxl_slave_fast_ack(slave, ok ? DXL_ERR_NONE : DXL_ERR_ACCESS)) {
        return DXL_FAST_RESULT_ERROR;
    }
    return DXL_FAST_RESULT_HANDLED;
}

/* FALLBACK means no side effect was committed. Never retry a committed
 * operation through the full packet handlers after a failed status TX. */
dxl_fast_result_t dxl_slave_try_direct(dxl_slave_t *slave, const uint8_t *packet,
                                        uint16_t total_length)
{
    const uint8_t packet_id = packet[DXL_PKT_ID];
    const uint8_t instruction = packet[DXL_PKT_INSTRUCTION];
    const uint16_t packet_length = dxl_get_packet_length(packet);
    switch (instruction) {
        case DXL_INST_PING:
            if (packet_length == 3u) {
                dxl_fast_profile(slave, DXL_FAST_PROFILE_TX_REQUEST, instruction, 3u);
                return dxl_slave_send_ping_response(slave) ?
                       DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_ERROR;
            }
            break;

        case DXL_INST_READ:
            if (packet_id != DXL_BROADCAST_ID && packet_length == 7u) {
                return dxl_slave_execute_read(slave, packet, 4u, NULL) == DXL_ERR_NONE ?
                       DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_FALLBACK;
            }
            break;

        case DXL_INST_WRITE:
        case DXL_INST_REG_WRITE:
            return direct_write(slave, packet, packet_length);

        case DXL_INST_CLEAR:
            if (dxl_slave_should_respond(slave, packet_id, DXL_INST_CLEAR)) {
                if (!dxl_slave_fast_ack(slave, DXL_ERR_NONE)) {
                    return DXL_FAST_RESULT_FALLBACK;
                }
            }
            return DXL_FAST_RESULT_HANDLED;

        case DXL_INST_ACTION:
        case DXL_INST_SYNC_WRITE:
        case DXL_INST_BULK_WRITE:
            return DXL_FAST_RESULT_FALLBACK;

        case DXL_INST_SYNC_READ:
            return dxl_slave_fast_handle_sync_read(slave, packet) ?
                   DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_FALLBACK;

        case DXL_INST_BULK_READ:
            return dxl_slave_fast_handle_bulk_read(slave, packet, packet_length) ?
                   DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_FALLBACK;

        case DXL_INST_FAST_SYNC_READ:
        case DXL_INST_FAST_BULK_READ:
            return dxl_slave_try_fast_read(slave, packet, total_length) ?
                   DXL_FAST_RESULT_HANDLED : DXL_FAST_RESULT_FALLBACK;

#if DXL_ENABLE_FAST_SYNC_OPT
        case DXL_INST_FAST_SYNC_OPT:
            if (slave->control_table != NULL) {
                (void)dxl_execute_optimized(slave, packet + DXL_PKT_PARAMETER0,
                                            (uint16_t)(total_length - DXL_MIN_INST_PACKET_SIZE));
                return DXL_FAST_RESULT_HANDLED;
            }
            break;
#endif

        case DXL_INST_REBOOT:
            return direct_lifecycle(slave, packet_id, instruction, 0u);

        case DXL_INST_BOOTLOADER_ENTRY:
            if (packet_id == DXL_BROADCAST_ID || packet_length != 3u) {
                return DXL_FAST_RESULT_FALLBACK;
            }
            return direct_lifecycle(slave, packet_id, instruction, 0u);

        case DXL_INST_FACTORY_RESET:
            if (packet_id == DXL_BROADCAST_ID) return DXL_FAST_RESULT_FALLBACK;
            return direct_lifecycle(slave, packet_id, instruction,
                packet_length >= 4u ? packet[DXL_PKT_PARAMETER0] : DXL_RESET_ALL);

        default:
            if (dxl_slave_should_respond(slave, packet_id, instruction)) {
                if (!dxl_slave_fast_ack(slave, DXL_ERR_INSTRUCTION)) {
                    return DXL_FAST_RESULT_FALLBACK;
                }
                return DXL_FAST_RESULT_HANDLED;
            }
            break;
    }

    return DXL_FAST_RESULT_FALLBACK;
}

uint8_t dxl_slave_dispatch_packet(dxl_slave_t *slave)
{
    dxl_packet_t *packet = &slave->rx_packet;
    const uint8_t pkt_id = packet->data[DXL_PKT_ID];
    const uint8_t instruction = packet->data[DXL_PKT_INSTRUCTION];
    packet->length = dxl_get_packet_length(packet->data);
    packet->param_length = packet->length - 3u;
    if (slave->event_cb != NULL) {
        dxl_event_t event = pkt_id == DXL_BROADCAST_ID ?
                            DXL_EVENT_PACKET_BROADCAST : DXL_EVENT_PACKET_RECEIVED;
        slave->event_cb(slave, event, packet);
    }

    switch (instruction) {
        case DXL_INST_PING:
            return dxl_handle_ping(slave, packet);
        case DXL_INST_READ:
            return dxl_handle_read(slave, packet);
        case DXL_INST_WRITE:
            return dxl_handle_write(slave, packet);
        case DXL_INST_REG_WRITE:
            return dxl_handle_reg_write(slave, packet);
        case DXL_INST_ACTION:
            return dxl_handle_action(slave, packet);
        case DXL_INST_FACTORY_RESET:
            return dxl_handle_factory_reset(slave, packet);
        case DXL_INST_REBOOT:
            return dxl_handle_reboot(slave, packet);
        case DXL_INST_BOOTLOADER_ENTRY:
            return dxl_handle_bootloader_entry(slave, packet);
        case DXL_INST_CLEAR:
            return dxl_handle_clear(slave, packet);
        case DXL_INST_SYNC_READ:
            return dxl_handle_sync_read(slave, packet);
        case DXL_INST_SYNC_WRITE:
            return dxl_handle_sync_write(slave, packet);
        case DXL_INST_BULK_READ:
            return dxl_handle_bulk_read(slave, packet);
        case DXL_INST_BULK_WRITE:
            return dxl_handle_bulk_write(slave, packet);
        case DXL_INST_FAST_SYNC_READ:
            return dxl_handle_fast_sync_read(slave, packet);
        case DXL_INST_FAST_BULK_READ:
            return dxl_handle_fast_bulk_read(slave, packet);
#if DXL_ENABLE_FAST_SYNC_OPT
        case DXL_INST_FAST_SYNC_OPT:
            return dxl_handle_fast_sync_opt(slave, packet);
#endif
        default:
            if (dxl_slave_should_respond(slave, pkt_id, instruction)) {
                dxl_slave_send_status_error(slave, DXL_ERR_INSTRUCTION);
            }
            return DXL_ERR_INSTRUCTION;
    }
}

static uint8_t handle_write(dxl_slave_t *slave, const dxl_packet_t *packet,
                            uint8_t instruction)
{
    if (slave->control_table == NULL) return DXL_ERR_ACCESS;
    if (packet->param_length < 3u) return DXL_ERR_DATA_LENGTH;

    const uint8_t *params = packet->data + DXL_PKT_PARAMETER0;
    const uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    const uint16_t length = packet->param_length - 2u;
    const bool registered = instruction == DXL_INST_REG_WRITE;
    uint8_t error = DXL_ERR_NONE;

    if (!dxl_ct_can_write(slave->control_table, address, length)) {
        error = DXL_ERR_ACCESS;
    } else {
        if (registered && length > DXL_REG_WRITE_BUFFER_SIZE) return DXL_ERR_DATA_LENGTH;
        if (slave->event_cb != NULL) {
            slave->event_cb(slave, registered ? DXL_EVENT_REG_WRITE_REQUEST :
                            DXL_EVENT_WRITE_REQUEST, packet);
        }

        if (registered) {
            register_write(slave, address, params + 2u, length);
        } else {
            const int16_t written = dxl_ct_write(slave->control_table, address,
                                                 params + 2u, length);
            if (written < 0) {
                error = DXL_ERR_ACCESS;
            } else if (address <= DXL_ADDR_ID &&
                       DXL_ADDR_ID < (uint32_t)address + (uint16_t)written) {
                dxl_slave_opt_clear(slave);
            }
        }
    }
    if (dxl_slave_should_respond(slave, packet->data[DXL_PKT_ID], instruction)) {
        dxl_slave_send_status_error(slave, error);
    }
    return error;
}

uint8_t dxl_handle_write(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return handle_write(slave, packet, DXL_INST_WRITE);
}

uint8_t dxl_handle_reg_write(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return handle_write(slave, packet, DXL_INST_REG_WRITE);
}

uint8_t dxl_handle_action(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    (void)packet;

    /* Fire event */
    if (slave->event_cb != NULL) {
        slave->event_cb(slave, DXL_EVENT_ACTION_REQUEST, packet);
    }

    /* Execute registered write if pending */
    if (slave->reg_pending && slave->control_table != NULL) {
        dxl_ct_write(slave->control_table, slave->reg_address,
                     slave->reg_buffer, slave->reg_length);
        if (slave->reg_address <= DXL_ADDR_ID &&
            (uint32_t)DXL_ADDR_ID < (uint32_t)slave->reg_address + slave->reg_length) {
            dxl_slave_opt_clear(slave);
        }
        slave->reg_pending = false;
    }

    /* Action never sends response */
    return DXL_ERR_NONE;
}

static uint8_t handle_lifecycle(dxl_slave_t *slave, const dxl_packet_t *packet,
                                uint8_t instruction, dxl_event_t event, uint8_t option)
{
    if (slave->event_cb != NULL) {
        slave->event_cb(slave, event, packet);
    }
    const uint8_t error = prepare_lifecycle(slave, instruction, option);
    if (lifecycle_response(slave, packet->data[DXL_PKT_ID], instruction)) {
        dxl_slave_send_status_error(slave, error);
    }

    /* Broadcast requests share the deferred slot so they cannot interrupt
     * another response that the transport is still transmitting. */
    if (error == DXL_ERR_NONE) {
        if (instruction == DXL_INST_BOOTLOADER_ENTRY) dxl_slave_opt_clear(slave);
        dxl_slave_schedule_side_effect(slave, lifecycle_effect(instruction), option);
    }
    return error;
}

uint8_t dxl_handle_factory_reset(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    const uint8_t option = packet->param_length != 0u ?
                           packet->data[DXL_PKT_PARAMETER0] : DXL_RESET_ALL;
    return handle_lifecycle(slave, packet, DXL_INST_FACTORY_RESET,
                            DXL_EVENT_RESET_REQUEST, option);
}

uint8_t dxl_handle_reboot(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return handle_lifecycle(slave, packet, DXL_INST_REBOOT, DXL_EVENT_REBOOT_REQUEST, 0u);
}

uint8_t dxl_handle_bootloader_entry(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (packet->data[DXL_PKT_ID] == DXL_BROADCAST_ID) return DXL_ERR_NONE;
    if (packet->param_length != 0u) {
        dxl_slave_send_status_error(slave, DXL_ERR_DATA_LENGTH);
        return DXL_ERR_DATA_LENGTH;
    }
    if (slave->bootloader_entry_cb == NULL) {
        dxl_slave_send_status_error(slave, DXL_ERR_RESULT_FAIL);
        return DXL_ERR_RESULT_FAIL;
    }
    return handle_lifecycle(slave, packet, DXL_INST_BOOTLOADER_ENTRY,
                            DXL_EVENT_BOOTLOADER_ENTRY_REQUEST, 0u);
}

uint8_t dxl_handle_clear(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    /* Clear instruction typically clears multi-turn position data */
    /* The actual implementation depends on the device type */

    /* Send response (if not broadcast) */
    uint8_t pkt_id = packet->data[DXL_PKT_ID];
    if (dxl_slave_should_respond(slave, pkt_id, DXL_INST_CLEAR)) {
        dxl_slave_send_status_error(slave, DXL_ERR_NONE);
    }

    return DXL_ERR_NONE;
}

/*============================================================================*/

uint8_t dxl_handle_sync_write(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (slave->control_table == NULL) {
        return DXL_ERR_ACCESS;
    }

    /* Sync Write parameters: Address(2) + Length(2) + [ID + Data]... */
    const uint8_t *params = &packet->data[DXL_PKT_PARAMETER0];
    if (packet->param_length < 5) {
        return DXL_ERR_DATA_LENGTH;
    }

    uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    uint16_t data_length = DXL_MAKEWORD(params[2], params[3]);

    const uint32_t payload = packet->param_length - 4u;
    const uint32_t block_size = 1u + data_length;
    if (!data_length || block_size > payload || payload % block_size != 0u) {
        return DXL_ERR_DATA_LENGTH;
    }

    for (uint32_t offset = 4; offset < packet->param_length; offset += block_size) {
        uint8_t target_id = params[offset];

        if (target_id == slave->id) {
            /* This block is for us */
            const uint8_t *data = &params[offset + 1];

            /* Validate */
            if (dxl_ct_can_write(slave->control_table, address, data_length)) {
                dxl_ct_write(slave->control_table, address, data, data_length);
            }

            break;
        }
    }

    /* Sync Write never sends response */
    return DXL_ERR_NONE;
}

uint8_t dxl_handle_bulk_write(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (slave->control_table == NULL) {
        return DXL_ERR_ACCESS;
    }

    /* Bulk Write parameters: [ID + Address(2) + Length(2) + Data]... */
    const uint8_t *params = &packet->data[DXL_PKT_PARAMETER0];
    uint16_t offset = 0;

    while (offset + 5 < packet->param_length) {
        uint8_t target_id = params[offset];
        uint16_t address = DXL_MAKEWORD(params[offset + 1], params[offset + 2]);
        uint16_t data_length = DXL_MAKEWORD(params[offset + 3], params[offset + 4]);

        /* Bounds check */
        if (offset + 5 + data_length > packet->param_length) {
            break;
        }

        if (target_id == slave->id) {
            /* This block is for us */
            const uint8_t *data = &params[offset + 5];

            /* Validate and write */
            if (dxl_ct_can_write(slave->control_table, address, data_length)) {
                dxl_ct_write(slave->control_table, address, data, data_length);
            }

            break;
        }

        offset += 5 + data_length;
    }

    /* Bulk Write never sends response */
    return DXL_ERR_NONE;
}
