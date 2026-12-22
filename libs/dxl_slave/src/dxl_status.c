/* Normal status packets and Read handlers. */
#include "dxl_internal.h"
#include "dxl_packet_bytes.h"
#include <string.h>

#ifndef DXL_PENDING_STATUS_CYCLE_CHECK_BYTES
#define DXL_PENDING_STATUS_CYCLE_CHECK_BYTES 8u
#endif

/* Cap a single payload operation independently of the deadline check cadence. */
#ifndef DXL_STATUS_PAYLOAD_CHUNK_BYTES
#define DXL_STATUS_PAYLOAD_CHUNK_BYTES DXL_PENDING_STATUS_CYCLE_CHECK_BYTES
#endif
#if DXL_STATUS_PAYLOAD_CHUNK_BYTES < 1 || DXL_STATUS_PAYLOAD_CHUNK_BYTES > 65535
#error "DXL_STATUS_PAYLOAD_CHUNK_BYTES must fit a nonzero uint16_t"
#endif

typedef enum {
    DXL_PENDING_STATUS_IDLE = 0,
    DXL_PENDING_STATUS_PREPARE_READ_VIEW,
    DXL_PENDING_STATUS_CAPTURE_PARAMS,
    DXL_PENDING_STATUS_BUILD_PACKET,
    DXL_PENDING_STATUS_CRC,
    DXL_PENDING_STATUS_SEND,
    DXL_PENDING_STATUS_PREPARE_UNICAST_READ,
    DXL_PENDING_STATUS_RESOLVING_UNICAST_READ,
} dxl_pending_status_phase_t;

typedef enum {
    DXL_PENDING_STATUS_SOURCE_COPY = 0,
    DXL_PENDING_STATUS_SOURCE_BORROW_VIEW,
    DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW,
} dxl_pending_status_source_t;

#include "dxl_fast_profile.h"
#include "dxl_status_profile.h"
#if DXL_NORMAL_PROFILE_DETAIL
__attribute__((used)) volatile uint32_t dxl_normal_profile_probe[DXL_NORMAL_PROFILE_WORDS];
#endif

typedef enum {
    DXL_READ_IMMEDIATE,  /* Contiguous bytes used in this call. */
    DXL_READ_CAPTURE,    /* Budgeted producer may provide a capture lease. */
    DXL_READ_FOLLOWER    /* Retain a stable snapshot while waiting for a slot. */
} dxl_read_use_t;

static bool dxl_slave_should_defer_normal_status(const dxl_slave_t *slave);
static bool dxl_slave_start_pending_view(dxl_slave_t *slave, uint8_t status_error,
                                         dxl_fast_read_view_t *view,
                                         dxl_pending_status_source_t source,
                                         bool deferred, uint8_t position);
static bool dxl_slave_pending_status_begin_build(dxl_slave_t *slave);
static bool dxl_slave_send_or_queue_status_prepared(dxl_slave_t *slave,
                                                    uint8_t status_error,
                                                    const uint8_t *params,
                                                    uint16_t param_length,
                                                    bool params_known_unstuffed);
static bool dxl_slave_open_normal_read(dxl_slave_t *slave, uint16_t address, uint16_t length,
                                       uint8_t status_error, dxl_fast_read_view_t *view,
                                       dxl_read_use_t use, bool *fast_supported);
static bool dxl_slave_defer_status(dxl_slave_t *slave, uint8_t error,
                                   const uint8_t *params, uint16_t param_length,
                                   uint8_t position, bool params_known_unstuffed);

static void dxl_slave_release_pending_status_capture_source(dxl_slave_t *slave)
{
    dxl_fast_read_view_release_cb_t release_cb;
    void *release_user_data;

    if (slave == NULL) {
        return;
    }

    release_cb = slave->pending_status_capture_release_cb;
    release_user_data = slave->pending_status_capture_release_user_data;
    slave->pending_status_span_cb = NULL;
    slave->pending_status_span_cursor = NULL;
    slave->pending_status_span_remaining = 0u;
    slave->pending_status_capture_source = NULL;
    slave->pending_status_capture_copy_cb = NULL;
    slave->pending_status_capture_copy_user_data = NULL;
    slave->pending_status_capture_release_cb = NULL;
    slave->pending_status_capture_release_user_data = NULL;
    if (release_cb != NULL) {
        release_cb(release_user_data);
    }
}

static void dxl_slave_release_pending_status_source(dxl_slave_t *slave)
{
    dxl_fast_read_view_release_cb_t release_cb;
    void *release_user_data;

    if (slave == NULL) {
        return;
    }

    release_cb = slave->pending_status_release_cb;
    release_user_data = slave->pending_status_release_user_data;
    slave->pending_status_param_source = NULL;
    slave->pending_status_release_cb = NULL;
    slave->pending_status_release_user_data = NULL;
    if (release_cb != NULL) {
        release_cb(release_user_data);
    }
}

static dxl_pending_status_source_t dxl_slave_pending_view_source(const dxl_fast_read_view_t *view)
{
    if (dxl_slave_fast_read_view_borrowable(view)) {
        return DXL_PENDING_STATUS_SOURCE_BORROW_VIEW;
    }
    if (dxl_slave_fast_read_view_capture_borrowable(view)) {
        return DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW;
    }
    return DXL_PENDING_STATUS_SOURCE_COPY;
}

static bool dxl_slave_send_or_queue_status_read_view(dxl_slave_t *slave,
                                                     uint8_t status_error,
                                                     dxl_fast_read_view_t *view)
{
    bool sent_or_queued;
    bool params_known_unstuffed;

    if (view == NULL) {
        return false;
    }

    params_known_unstuffed =
        (view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u;
    sent_or_queued =
        dxl_slave_send_or_queue_status_prepared(slave,
                                                status_error,
                                                view->data,
                                                view->length,
                                                params_known_unstuffed);
    dxl_slave_release_fast_read_view(view);
    return sent_or_queued;
}

static bool dxl_slave_defer_status_read_view(dxl_slave_t *slave,
                                             uint8_t error,
                                             dxl_fast_read_view_t *view,
                                             uint8_t position)
{
    bool deferred;

    if (view == NULL) {
        return false;
    }

    if (dxl_slave_should_defer_normal_status(slave)) {
        dxl_pending_status_source_t source = dxl_slave_pending_view_source(view);
        if (source != DXL_PENDING_STATUS_SOURCE_COPY) {
            deferred = dxl_slave_start_pending_view(slave, dxl_slave_status_error_byte(slave, error),
                                                    view, source, true, position);
            dxl_slave_release_fast_read_view(view);
            return deferred;
        }
    }

    deferred = dxl_slave_defer_status(slave,
                                      error,
                                      view->data,
                                      view->length,
                                      position,
                                      (view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
    dxl_slave_release_fast_read_view(view);
    return deferred;
}

static bool dxl_slave_should_defer_normal_status(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->normal_status_build_budget != 0u &&
           dxl_slave_get_dispatch_context(slave) == DXL_DISPATCH_CONTEXT_BACKGROUND;
}

bool dxl_slave_has_pending_deferred_status(const dxl_slave_t *slave)
{
    return slave != NULL &&
           slave->pending_status_active != 0u &&
           slave->pending_status_deferred != 0u;
}

static uint8_t *dxl_slave_pending_status_owned_params(dxl_slave_t *slave,
                                                      bool deferred)
{
    if (slave == NULL) {
        return NULL;
    }
    return deferred ? slave->tx_buffer : slave->deferred_response;
}

static const uint8_t *dxl_slave_pending_status_params(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return NULL;
    }
    if (slave->pending_status_param_source != NULL) {
        return slave->pending_status_param_source;
    }
    return dxl_slave_pending_status_owned_params(
        slave,
        dxl_slave_has_pending_deferred_status(slave));
}

static uint8_t *dxl_slave_pending_status_packet(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return NULL;
    }
    return dxl_slave_has_pending_deferred_status(slave) ?
           slave->deferred_response :
           slave->tx_buffer;
}

static void dxl_slave_pending_status_setup_deferred(dxl_slave_t *slave,
                                                    uint8_t position)
{
    if (slave == NULL) {
        return;
    }

    slave->deferred_response_len = 0u;
    slave->deferred_responses_before = position;
    slave->deferred_responses_seen = 0u;
    slave->deferred_pending = true;
    slave->deferred_is_fast = false;
    slave->deferred_fast_bytes_before = 0u;
    slave->deferred_fast_bytes_seen = 0u;
    slave->deferred_fast_bytes_after = 0u;
#if DXL_ENABLE_TIMED_SLOT
    slave->deferred_due_time_us = 0u;
    if (slave->deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT &&
        slave->hal != NULL &&
        slave->hal->get_time_us != NULL &&
        slave->deferred_slot_us > 0u) {
        slave->deferred_due_time_us =
            slave->hal->get_time_us(slave->hal) +
            ((uint32_t)position * slave->deferred_slot_us);
    }
#endif
    dxl_slave_arm_normal_snoop_timeout(slave);
}

void dxl_slave_cancel_pending_status(dxl_slave_t *slave)
{
    if (slave == NULL) {
        return;
    }

    dxl_slave_release_pending_status_capture_source(slave);
    dxl_slave_release_pending_status_source(slave);
    slave->pending_status_active = 0u;
    slave->pending_status_phase = (uint8_t)DXL_PENDING_STATUS_IDLE;
    slave->pending_status_param_length = 0u;
    slave->pending_status_param_index = 0u;
    slave->pending_status_tx_index = 0u;
    slave->pending_status_crc_index = 0u;
    slave->pending_status_pre_crc_len = 0u;
    slave->pending_status_packet_len = 0u;
    slave->pending_status_stuff_count = 0u;
    slave->pending_status_crc = 0u;
    slave->pending_status_insert_stuff = 0u;
    slave->pending_status_known_unstuffed = 0u;
    slave->pending_status_read_address = 0u;
    slave->pending_status_deferred = 0u;
}

static bool dxl_status_length_fits(uint16_t length)
{
    return length <= DXL_MAX_PARAM_SIZE &&
           (uint32_t)length + DXL_MIN_STATUS_PACKET_SIZE <= DXL_TX_BUFFER_SIZE;
}

static bool dxl_slave_can_start_pending_status(const dxl_slave_t *slave, uint16_t length)
{
    return slave != NULL && slave->hal != NULL &&
           slave->pending_status_active == 0u && !slave->deferred_pending &&
           dxl_status_length_fits(length);
}

static void dxl_slave_open_pending_status(dxl_slave_t *slave, uint8_t status_error,
                                          uint16_t length, bool deferred, uint8_t position)
{
    /* Init and cancellation clear the cursors and release both source handles. */
    if (deferred) {
        dxl_slave_pending_status_setup_deferred(slave, position);
    }
    slave->pending_status_active = 1u;
    slave->pending_status_deferred = deferred;
    slave->pending_status_error = status_error;
    slave->pending_status_param_length = length;
}

/* For a borrowed or captured view, the job takes the release callback.
 * For an immediate copy, the caller retains the view until the copy returns. */
static void dxl_slave_attach_pending_source(dxl_slave_t *slave, dxl_fast_read_view_t *view,
                                            dxl_pending_status_source_t source, bool deferred)
{
    bool known_unstuffed = (view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u;
    slave->pending_status_known_unstuffed = known_unstuffed;
    dxl_normal_profile_mark_job_known_unstuffed(known_unstuffed);

    switch (source) {
        case DXL_PENDING_STATUS_SOURCE_COPY: {
            uint32_t start = dxl_normal_profile_cycle_now(slave);
            uint8_t *owned = dxl_slave_pending_status_owned_params(slave, deferred);
            if (view->length && view->data != owned) memmove(owned, view->data, view->length);
            dxl_normal_profile_observe_elapsed(slave, DXL_NORMAL_PROFILE_CAPTURE_LAST,
                                               DXL_NORMAL_PROFILE_CAPTURE_MAX, start);
            return;
        }
        case DXL_PENDING_STATUS_SOURCE_BORROW_VIEW:
            slave->pending_status_param_source = view->data;
            slave->pending_status_release_cb = view->release_cb;
            slave->pending_status_release_user_data = view->release_user_data;
            dxl_normal_profile_observe(DXL_NORMAL_PROFILE_CAPTURE_LAST, DXL_NORMAL_PROFILE_CAPTURE_MAX, 0u);
            break;
        case DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW:
            if ((view->flags & DXL_FAST_READ_VIEW_FLAG_SPANS) != 0u) {
                slave->pending_status_span_cb = view->span_cb;
            }
            slave->pending_status_capture_source = view->data;
            slave->pending_status_capture_copy_cb = view->copy_cb;
            slave->pending_status_capture_copy_user_data = view->copy_user_data;
            slave->pending_status_capture_release_cb = view->release_cb;
            slave->pending_status_capture_release_user_data = view->release_user_data;
            slave->pending_status_phase = (uint8_t)DXL_PENDING_STATUS_CAPTURE_PARAMS;
            view->copy_cb = NULL;
            view->copy_user_data = NULL;
            break;
    }
    view->release_cb = NULL;
    view->release_user_data = NULL;
}

static bool dxl_slave_start_pending_view(dxl_slave_t *slave, uint8_t status_error,
                                         dxl_fast_read_view_t *view,
                                         dxl_pending_status_source_t source,
                                         bool deferred, uint8_t position)
{
    if (!dxl_slave_can_start_pending_status(slave, view->length) ||
        (view->length != 0u && view->data == NULL && source != DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW)) {
        return false;
    }
    dxl_normal_profile_start_job(slave, view->length);
    dxl_slave_attach_pending_source(slave, view, source, deferred);
    dxl_slave_open_pending_status(slave, status_error, view->length, deferred, position);
    if ((source != DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW || slave->pending_status_span_cb != NULL) &&
        !dxl_slave_pending_status_begin_build(slave)) {
        slave->pending_status_cancel_count++;
        dxl_slave_cancel_pending_status(slave);
        return false;
    }
    slave->pending_status_start_count++;
    return true;
}

static bool dxl_slave_start_pending_status_prepared(dxl_slave_t *slave, uint8_t status_error,
                                                    const uint8_t *params, uint16_t length,
                                                    bool known_unstuffed, bool deferred, uint8_t position)
{
    dxl_fast_read_view_t view = {
        .data = params,
        .length = length,
        .flags = known_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u,
    };
    return dxl_slave_start_pending_view(slave, status_error, &view, DXL_PENDING_STATUS_SOURCE_COPY,
                                        deferred, position);
}

static bool dxl_slave_start_pending_status_read_request(dxl_slave_t *slave, uint8_t status_error,
                                                       uint16_t address, uint16_t length,
                                                       bool deferred, uint8_t position)
{
    if (length == 0u || !dxl_slave_can_start_pending_status(slave, length)) {
        return false;
    }
    dxl_normal_profile_start_job(slave, length);
    dxl_slave_open_pending_status(slave, status_error, length, deferred, position);
    slave->pending_status_read_address = address;
    slave->pending_status_phase = (uint8_t)DXL_PENDING_STATUS_PREPARE_READ_VIEW;
    dxl_normal_profile_mark_job_known_unstuffed(false);
    slave->pending_status_start_count++;
    return true;
}

bool dxl_slave_preparing_unicast_read(const dxl_slave_t *slave)
{
    return slave != NULL && slave->pending_status_phase == DXL_PENDING_STATUS_RESOLVING_UNICAST_READ;
}

static uint16_t dxl_slave_pending_status_resolve_byte_budget(
    const dxl_slave_t *slave,
    const dxl_status_build_budget_t *build_budget)
{
    uint16_t byte_budget = 0u;

    if (build_budget != NULL) {
        byte_budget = build_budget->byte_budget;
    }
    if (byte_budget == 0u && slave != NULL) {
        byte_budget = slave->normal_status_build_budget;
    }
    return byte_budget == 0u ? UINT16_MAX : byte_budget;
}

static bool dxl_slave_pending_status_cycle_budget_active(
    const dxl_status_build_budget_t *build_budget)
{
    return build_budget != NULL &&
           build_budget->cycle_now != NULL &&
           build_budget->cycle_budget != 0u;
}

static bool dxl_slave_pending_status_cycle_expired(
    dxl_slave_t *slave,
    dxl_status_build_budget_t *build_budget)
{
    uint32_t now;

    if (!dxl_slave_pending_status_cycle_budget_active(build_budget)) {
        return false;
    }

    now = build_budget->cycle_now(build_budget->user);
    if ((uint32_t)(now - build_budget->start_cycle) <
        build_budget->cycle_budget) {
        return false;
    }

    if (build_budget->cycle_budget_exhausted == 0u) {
        build_budget->cycle_budget_exhausted = 1u;
        if (slave != NULL) {
            slave->pending_status_cycle_budget_exhaust_count++;
        }
    }
    return true;
}

static bool dxl_slave_pending_status_cycle_checkpoint(
    dxl_slave_t *slave,
    dxl_status_build_budget_t *build_budget,
    uint8_t *check_count)
{
    if (!dxl_slave_pending_status_cycle_budget_active(build_budget)) {
        return false;
    }
    if (check_count == NULL) {
        return dxl_slave_pending_status_cycle_expired(slave, build_budget);
    }
    *check_count = (uint8_t)(*check_count + 1u);
    if (*check_count < DXL_PENDING_STATUS_CYCLE_CHECK_BYTES) {
        return false;
    }
    *check_count = 0u;
    return dxl_slave_pending_status_cycle_expired(slave, build_budget);
}

static uint16_t dxl_slave_pending_status_chunk_limit(
    uint16_t remaining,
    uint16_t byte_budget,
    const dxl_status_build_budget_t *build_budget)
{
    uint16_t chunk = remaining < byte_budget ? remaining : byte_budget;

    if (dxl_slave_pending_status_cycle_budget_active(build_budget) &&
        chunk > DXL_STATUS_PAYLOAD_CHUNK_BYTES) {
        chunk = DXL_STATUS_PAYLOAD_CHUNK_BYTES;
    }
    return chunk;
}

static void dxl_slave_pending_status_note_byte_exhausted(
    dxl_slave_t *slave,
    dxl_status_build_budget_t *build_budget)
{
    if (slave == NULL || slave->pending_status_active == 0u) {
        return;
    }
    if (build_budget != NULL) {
        if (build_budget->byte_budget_exhausted == 0u) {
            build_budget->byte_budget_exhausted = 1u;
            slave->pending_status_byte_budget_exhaust_count++;
        }
    } else {
        slave->pending_status_byte_budget_exhaust_count++;
    }
}

static bool dxl_slave_pending_status_begin_build(dxl_slave_t *slave)
{
    uint8_t *packet;
    uint16_t length_field;

    if (slave == NULL) {
        return false;
    }

    if (!dxl_status_length_fits(slave->pending_status_param_length)) {
        return false;
    }

    packet = dxl_slave_pending_status_packet(slave);
    if (packet == NULL) {
        return false;
    }

    length_field = (uint16_t)(slave->pending_status_param_length + 4u);
    dxl_build_packet_header(packet, slave->id, length_field, DXL_INST_STATUS);
    packet[DXL_PKT_ERROR] = slave->pending_status_error;
    slave->pending_status_param_index = 0u;
    slave->pending_status_tx_index = DXL_PKT_STATUS_PARAM0;
    slave->pending_status_insert_stuff = 0u;
    slave->pending_status_pre_crc_len = 0u;
    slave->pending_status_phase = (uint8_t)DXL_PENDING_STATUS_BUILD_PACKET;
    return true;
}

static bool dxl_slave_pending_status_prepare_error_response(dxl_slave_t *slave,
                                                            uint8_t status_error)
{
    if (slave == NULL) {
        return false;
    }

    dxl_slave_release_pending_status_capture_source(slave);
    dxl_slave_release_pending_status_source(slave);
    slave->pending_status_error = status_error;
    slave->pending_status_insert_stuff = 0u;
    slave->pending_status_param_source = NULL;
    slave->pending_status_param_length = 0u;
    slave->pending_status_param_index = 0u;
    slave->pending_status_known_unstuffed = 1u;
    dxl_normal_profile_mark_job_known_unstuffed(true);
    return dxl_slave_pending_status_begin_build(slave);
}

static bool dxl_slave_pending_status_use_read_view(dxl_slave_t *slave,
                                                   dxl_fast_read_view_t *view)
{
    dxl_pending_status_source_t source = dxl_slave_pending_view_source(view);
    if (!dxl_status_length_fits(view->length) ||
        (view->length > 0u && view->data == NULL && source != DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW)) {
        return false;
    }
    slave->pending_status_param_length = view->length;
    dxl_slave_attach_pending_source(slave, view, source, dxl_slave_has_pending_deferred_status(slave));
    if (source == DXL_PENDING_STATUS_SOURCE_CAPTURE_VIEW && slave->pending_status_span_cb == NULL) {
        return true;
    }
    dxl_slave_release_fast_read_view(view);
    return dxl_slave_pending_status_begin_build(slave);
}

static bool dxl_slave_pending_status_prepare_read_view(dxl_slave_t *slave,
                                                       dxl_status_build_budget_t *build_budget)
{
    dxl_fast_read_view_t view;
    uint32_t read_view_start;
    bool fast_supported = true;
    bool can_read;

    if (slave == NULL) {
        return false;
    }
    if (dxl_slave_pending_status_cycle_expired(slave, build_budget)) {
        return true;
    }

    read_view_start = dxl_normal_profile_cycle_now(slave);
    if (slave->pending_status_phase == DXL_PENDING_STATUS_PREPARE_UNICAST_READ) {
        slave->pending_status_phase = DXL_PENDING_STATUS_RESOLVING_UNICAST_READ;
    }
    can_read = dxl_slave_open_normal_read(slave, slave->pending_status_read_address,
                                           slave->pending_status_param_length,
                                           slave->pending_status_error, &view,
                                           DXL_READ_CAPTURE, &fast_supported);
    if (slave->pending_status_phase == DXL_PENDING_STATUS_RESOLVING_UNICAST_READ) {
        slave->pending_status_phase = DXL_PENDING_STATUS_PREPARE_UNICAST_READ;
    }
    dxl_normal_profile_observe_elapsed(slave,
                                       DXL_NORMAL_PROFILE_READ_VIEW_LAST,
                                       DXL_NORMAL_PROFILE_READ_VIEW_MAX,
                                       read_view_start);
    if (!fast_supported || !can_read) {
        dxl_slave_release_fast_read_view(&view);
        return dxl_slave_pending_status_prepare_error_response(
            slave,
            dxl_slave_status_error_byte(slave, DXL_ERR_ACCESS));
    }

    if (!dxl_slave_pending_status_use_read_view(slave, &view)) {
        dxl_slave_release_fast_read_view(&view);
        return false;
    }
    dxl_slave_release_fast_read_view(&view);
    return true;
}

static bool dxl_slave_pending_status_has_room_for_output_span(const dxl_slave_t *slave,
                                                              uint16_t length)
{
    if (slave == NULL) {
        return false;
    }
    return (uint32_t)slave->pending_status_tx_index + length + 2u <=
           DXL_TX_BUFFER_SIZE;
}

static bool dxl_slave_pending_status_finish_build(dxl_slave_t *slave)
{
    uint8_t *packet;
    uint16_t length_field;
    uint16_t expected_pre_crc_len;

    if (slave == NULL) {
        return false;
    }

    packet = dxl_slave_pending_status_packet(slave);
    if (packet == NULL) {
        return false;
    }

    expected_pre_crc_len = (uint16_t)(9u + slave->pending_status_param_length +
                                      slave->pending_status_stuff_count);
    if (slave->pending_status_tx_index != expected_pre_crc_len ||
        (uint32_t)slave->pending_status_tx_index + 2u > DXL_TX_BUFFER_SIZE) {
        return false;
    }

    length_field = (uint16_t)(slave->pending_status_param_length + 4u +
                              slave->pending_status_stuff_count);
    packet[DXL_PKT_LENGTH_L] = DXL_LOBYTE(length_field);
    packet[DXL_PKT_LENGTH_H] = DXL_HIBYTE(length_field);
    if (slave->pending_status_span_cb != NULL) {
        dxl_slave_release_pending_status_capture_source(slave);
    }
    dxl_slave_release_pending_status_source(slave);
    slave->pending_status_pre_crc_len = slave->pending_status_tx_index;
    slave->pending_status_crc = DXL_PACKET_PREFIX_CRC;
    slave->pending_status_crc_index = DXL_PKT_ID;
    slave->pending_status_phase = (uint8_t)DXL_PENDING_STATUS_CRC;
    return true;
}

static bool dxl_slave_pending_status_start_tx(dxl_slave_t *slave)
{
    uint8_t *packet;
    uint32_t tx_start_cycle;
    bool tx_ok = false;

    if (slave == NULL || slave->hal == NULL) {
        return false;
    }

    packet = dxl_slave_pending_status_packet(slave);
    if (packet == NULL) {
        return false;
    }

    if (dxl_slave_has_pending_deferred_status(slave)) {
        slave->deferred_response_len = slave->pending_status_packet_len;
        slave->pending_status_complete_count++;
        if (slave->pending_status_packet_len > slave->pending_status_max_packet_len) {
            slave->pending_status_max_packet_len = slave->pending_status_packet_len;
        }
        dxl_normal_profile_complete_job(slave, slave->pending_status_packet_len);
        dxl_slave_cancel_pending_status(slave);
        dxl_slave_note_normal_snoop_activity(slave);
        if (dxl_slave_should_send_deferred(slave)) {
            return dxl_slave_send_deferred_response(slave);
        }
        return true;
    }

    if (dxl_slave_arm_delayed_tx(slave,
                                 DXL_DELAYED_TX_BUFFER,
                                 slave->pending_status_packet_len)) {
        slave->pending_status_complete_count++;
        if (slave->pending_status_packet_len > slave->pending_status_max_packet_len) {
            slave->pending_status_max_packet_len = slave->pending_status_packet_len;
        }
        dxl_normal_profile_complete_job(slave, slave->pending_status_packet_len);
        dxl_slave_cancel_pending_status(slave);
        return true;
    }

    tx_start_cycle = dxl_normal_profile_cycle_now(slave);
    tx_ok = dxl_slave_start_packet_tx_now(slave,
                                          packet,
                                          slave->pending_status_packet_len);
    dxl_normal_profile_observe_elapsed(slave,
                                       DXL_NORMAL_PROFILE_TX_START_LAST,
                                       DXL_NORMAL_PROFILE_TX_START_MAX,
                                       tx_start_cycle);
    if (tx_ok) {
        slave->pending_status_complete_count++;
        if (slave->pending_status_packet_len > slave->pending_status_max_packet_len) {
            slave->pending_status_max_packet_len = slave->pending_status_packet_len;
        }
        dxl_normal_profile_complete_job(slave, slave->pending_status_packet_len);
        dxl_slave_cancel_pending_status(slave);
        return true;
    }

    return false;
}

/* Transient state for one scheduler call. The slave retains the cursor and
 * source lease across calls. No payload or new persistent storage is needed. */
typedef struct {
    dxl_status_build_budget_t *limit;
    uint16_t remaining;
    uint16_t crc_budget;
    uint8_t checks;
    bool progressed;
} dxl_status_step_t;

static bool capture_params(dxl_slave_t *slave, dxl_status_step_t *step)
{
    const uint8_t *source = slave->pending_status_capture_source;
    dxl_fast_read_view_copy_cb_t copy = slave->pending_status_capture_copy_cb;
    uint8_t *dest = dxl_slave_pending_status_owned_params(
        slave, dxl_slave_has_pending_deferred_status(slave));
    if (slave->pending_status_param_length && source == NULL && copy == NULL) return false;

    while (step->remaining && slave->pending_status_param_index < slave->pending_status_param_length) {
        const uint16_t at = slave->pending_status_param_index;
        const uint16_t n = dxl_slave_pending_status_chunk_limit(
            slave->pending_status_param_length - at, step->remaining, step->limit);
        if (copy != NULL) {
            if (!copy(at, dest + at, n, slave->pending_status_capture_copy_user_data)) return false;
        } else {
            memcpy(dest + at, source + at, n);
        }
        slave->pending_status_param_index += n;
        step->remaining -= n;
        step->progressed = true;
        if (dxl_slave_pending_status_cycle_checkpoint(slave, step->limit, &step->checks)) break;
    }
    if (slave->pending_status_param_index < slave->pending_status_param_length) return true;
    dxl_slave_release_pending_status_capture_source(slave);
    if (!dxl_slave_pending_status_begin_build(slave)) return false;
    step->progressed = true;
    return true;
}

/* The span can be shorter than the requested chunk. On a split marker the
 * two preceding bytes in the packet are authoritative, even after a yield. */
static bool append_payload(dxl_slave_t *slave, dxl_status_step_t *step,
                           const uint8_t *params, uint8_t *packet)
{
    const uint16_t at = slave->pending_status_param_index;
    const uint16_t remaining = slave->pending_status_param_length - at;
    uint16_t n = dxl_slave_pending_status_chunk_limit(remaining, step->remaining, step->limit);
    const uint8_t *span;
    if (slave->pending_status_span_cb == NULL) {
        span = params + at;
    } else {
        if (!slave->pending_status_span_remaining) {
            slave->pending_status_span_cursor = slave->pending_status_span_cb(
                slave->pending_status_capture_copy_user_data, at, &slave->pending_status_span_remaining);
            if (slave->pending_status_span_cursor == NULL || !slave->pending_status_span_remaining ||
                slave->pending_status_span_remaining > remaining) return false;
        }
        span = slave->pending_status_span_cursor;
        if (n > slave->pending_status_span_remaining) n = slave->pending_status_span_remaining;
    }

    const uint16_t out = slave->pending_status_tx_index;
    if (!slave->pending_status_known_unstuffed) {
        const uint32_t start = dxl_normal_profile_cycle_now(slave);
        const uint16_t fd = dxl_status_marker(packet[out - 2u], packet[out - 1u], span, n);
        dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_STUFF_FD_SEARCH_LAST,
                                      DXL_NORMAL_PROFILE_STUFF_FD_SEARCH_MAX, start);
        if (fd < n) {
            n = fd + 1u;
            slave->pending_status_insert_stuff = 1u;
            dxl_normal_profile_add(DXL_NORMAL_PROFILE_STUFF_CANDIDATE_LAST,
                                   DXL_NORMAL_PROFILE_STUFF_CANDIDATE_MAX, 1u);
        }
    }
    if (!dxl_slave_pending_status_has_room_for_output_span(slave, n)) return false;
    const uint32_t start = dxl_normal_profile_cycle_now(slave);
    memcpy(packet + out, span, n);
    dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_STUFF_COPY_LAST,
                                  DXL_NORMAL_PROFILE_STUFF_COPY_MAX, start);
    slave->pending_status_param_index += n;
    slave->pending_status_tx_index += n;
    if (slave->pending_status_span_cb != NULL) {
        slave->pending_status_span_cursor += n;
        slave->pending_status_span_remaining -= n;
    }
    step->remaining -= n;
    step->progressed = true;
    return true;
}

static bool build_payload(dxl_slave_t *slave, dxl_status_step_t *step)
{
    const uint8_t *params = dxl_slave_pending_status_params(slave);
    uint8_t *packet = dxl_slave_pending_status_packet(slave);
    while (step->remaining && (slave->pending_status_insert_stuff ||
           slave->pending_status_param_index < slave->pending_status_param_length)) {
        if (!slave->pending_status_insert_stuff &&
            !append_payload(slave, step, params, packet)) return false;

        /* Same path for an immediate insert and for resuming at the next byte.
         * Preserve the single cycle checkpoint per chunk, including its FD. */
        if (slave->pending_status_insert_stuff && step->remaining) {
            if (!dxl_slave_pending_status_has_room_for_output_span(slave, 1u)) return false;
            const uint32_t start = dxl_normal_profile_cycle_now(slave);
            packet[slave->pending_status_tx_index++] = 0xfdu;
            dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_STUFF_INSERT_LAST,
                                          DXL_NORMAL_PROFILE_STUFF_INSERT_MAX, start);
            slave->pending_status_stuff_count++;
            dxl_normal_profile_add(DXL_NORMAL_PROFILE_STUFF_INSERT_COUNT_LAST,
                                   DXL_NORMAL_PROFILE_STUFF_INSERT_COUNT_MAX, 1u);
            slave->pending_status_insert_stuff = 0u;
            step->remaining--;
            step->progressed = true;
        }
        if (dxl_slave_pending_status_cycle_checkpoint(slave, step->limit, &step->checks)) break;
    }
    if (slave->pending_status_insert_stuff ||
        slave->pending_status_param_index < slave->pending_status_param_length) return true;
    if (!dxl_slave_pending_status_finish_build(slave)) return false;
    if (step->crc_budget && step->remaining) step->remaining = step->crc_budget;
    step->progressed = true;
    return true;
}

static void append_crc(dxl_slave_t *slave, dxl_status_step_t *step)
{
    uint8_t *packet = dxl_slave_pending_status_packet(slave);
    const uint16_t at = slave->pending_status_crc_index;
    const uint16_t end = slave->pending_status_pre_crc_len;
    const uint16_t remaining = end - at;
    const uint16_t n = step->crc_budget ?
        (remaining < step->remaining ? remaining : step->remaining) :
        dxl_slave_pending_status_chunk_limit(remaining, step->remaining, step->limit);
    if (n) {
        slave->pending_status_crc = dxl_crc16_calc(slave->pending_status_crc, packet + at, n);
        slave->pending_status_crc_index += n;
        step->remaining -= n;
    }
    if (slave->pending_status_crc_index >= end) {
        packet[end] = DXL_LOBYTE(slave->pending_status_crc);
        packet[end + 1u] = DXL_HIBYTE(slave->pending_status_crc);
        slave->pending_status_packet_len = end + 2u;
        slave->pending_status_phase = DXL_PENDING_STATUS_SEND;
    }
    step->progressed = true;
}

bool dxl_slave_process_pending_status_budgeted(dxl_slave_t *slave,
                                               dxl_status_build_budget_t *build_budget)
{
    if (slave == NULL || dxl_slave_async_tx_busy(slave)) return false;
    if (dxl_slave_process_delayed_tx(slave)) return true;
    if (slave->delayed_tx_active || !slave->pending_status_active) return false;

    if (build_budget != NULL) {
        build_budget->byte_budget_exhausted = 0u;
        build_budget->cycle_budget_exhausted = 0u;
    }
    dxl_status_step_t step = {
        .limit = build_budget,
        .remaining = dxl_slave_pending_status_resolve_byte_budget(slave, build_budget),
        .crc_budget = build_budget != NULL ? build_budget->crc_byte_budget : 0u
    };
    if (step.crc_budget && slave->pending_status_phase == DXL_PENDING_STATUS_CRC) {
        step.remaining = step.crc_budget;
    }

    while (step.remaining && slave->pending_status_active) {
        if (dxl_slave_pending_status_cycle_expired(slave, build_budget)) break;
        uint32_t start;
        switch ((dxl_pending_status_phase_t)slave->pending_status_phase) {
            case DXL_PENDING_STATUS_PREPARE_UNICAST_READ:
            case DXL_PENDING_STATUS_PREPARE_READ_VIEW:
                start = dxl_normal_profile_cycle_now(slave);
                if (!dxl_slave_pending_status_prepare_read_view(slave, build_budget)) goto cancel;
                step.progressed = true;
                dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_CAPTURE_LAST,
                                              DXL_NORMAL_PROFILE_CAPTURE_MAX, start);
                break;
            case DXL_PENDING_STATUS_CAPTURE_PARAMS:
                start = dxl_normal_profile_cycle_now(slave);
                if (!capture_params(slave, &step)) goto cancel;
                dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_CAPTURE_LAST,
                                              DXL_NORMAL_PROFILE_CAPTURE_MAX, start);
                break;
            case DXL_PENDING_STATUS_BUILD_PACKET:
                start = dxl_normal_profile_cycle_now(slave);
                if (!build_payload(slave, &step)) goto cancel;
                dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_BUILD_LAST,
                                              DXL_NORMAL_PROFILE_BUILD_MAX, start);
                break;
            case DXL_PENDING_STATUS_CRC:
                start = dxl_normal_profile_cycle_now(slave);
                append_crc(slave, &step);
                dxl_normal_profile_add_elapsed(slave, DXL_NORMAL_PROFILE_CRC_LAST,
                                              DXL_NORMAL_PROFILE_CRC_MAX, start);
                break;
            case DXL_PENDING_STATUS_SEND:
                step.progressed = dxl_slave_pending_status_start_tx(slave) || step.progressed;
                step.remaining = 0u;
                break;
            default:
                goto cancel;
        }
    }
    if (step.progressed) slave->pending_status_step_count++;
    if (!step.remaining && slave->pending_status_active) {
        dxl_slave_pending_status_note_byte_exhausted(slave, build_budget);
    }
#if DXL_NORMAL_PROFILE_DETAIL
    dxl_normal_profile_probe[DXL_NORMAL_PROFILE_LAST_BUDGET_REMAIN] = step.remaining;
#endif
    dxl_normal_profile_refresh_stats(slave);
    return step.progressed;

cancel:
    slave->pending_status_cancel_count++;
    dxl_slave_cancel_pending_status(slave);
    return step.progressed;
}

bool dxl_slave_process_pending_status(dxl_slave_t *slave, uint16_t byte_budget)
{
    dxl_status_build_budget_t budget;

    memset(&budget, 0, sizeof(budget));
    budget.byte_budget = byte_budget;
    return dxl_slave_process_pending_status_budgeted(slave, &budget);
}

void dxl_slave_set_normal_status_build_budget(dxl_slave_t *slave,
                                              uint16_t byte_budget)
{
    if (slave != NULL) {
        slave->normal_status_build_budget = byte_budget;
    }
}

static bool dxl_status_build_packet_into(uint8_t *packet,
                                         uint8_t id,
                                         uint8_t status_error,
                                         const uint8_t *params,
                                         uint16_t param_length,
                                         bool params_known_unstuffed,
                                         uint16_t *packet_len)
{
    if (packet == NULL || packet_len == NULL || (param_length && params == NULL) ||
        !dxl_status_length_fits(param_length)) {
        return false;
    }

    uint16_t tx_index = DXL_PKT_STATUS_PARAM0;
    dxl_build_packet_header(packet, id, param_length + 4u, DXL_INST_STATUS);
    packet[DXL_PKT_ERROR] = status_error;
    while (param_length) {
        const uint16_t fd = params_known_unstuffed ? param_length :
            dxl_status_marker(packet[tx_index - 2u], packet[tx_index - 1u], params, param_length);
        const uint16_t span = fd < param_length ? fd + 1u : param_length;
        /* Reserve the rest of the payload and CRC before expanding a marker. */
        if (fd < param_length && (uint32_t)tx_index + param_length + 3u > DXL_TX_BUFFER_SIZE) {
            return false;
        }
        memcpy(packet + tx_index, params, span);
        tx_index += span;
        if (fd < param_length) packet[tx_index++] = 0xfdu;
        params += span;
        param_length -= span;
    }

    const uint16_t field = tx_index - DXL_PKT_INSTRUCTION + 2u;
    packet[DXL_PKT_LENGTH_L] = DXL_LOBYTE(field);
    packet[DXL_PKT_LENGTH_H] = DXL_HIBYTE(field);
    const uint16_t crc = dxl_crc16_calc(DXL_PACKET_PREFIX_CRC, packet + DXL_PKT_ID,
                                       (uint16_t)(tx_index - DXL_PKT_ID));
    packet[tx_index++] = DXL_LOBYTE(crc);
    packet[tx_index++] = DXL_HIBYTE(crc);
    *packet_len = tx_index;
    return true;
}

static bool dxl_slave_send_status_prepared(dxl_slave_t *slave,
                                           uint8_t status_error,
                                           const uint8_t *params,
                                           uint16_t param_length,
                                           bool params_known_unstuffed)
{
    if (dxl_slave_tx_storage_owned(slave)) {
        return false;
    }

    uint16_t packet_len;

    if (slave == NULL || slave->hal == NULL) {
        return false;
    }

    if (!dxl_status_build_packet_into(slave->tx_buffer,
                                      slave->id,
                                      status_error,
                                      params,
                                      param_length,
                                      params_known_unstuffed,
                                      &packet_len)) {
        return false;
    }

    return dxl_slave_send_or_delay_tx_buffer(slave, packet_len);
}

static bool dxl_slave_send_or_queue_status_prepared(dxl_slave_t *slave,
                                                    uint8_t status_error,
                                                    const uint8_t *params,
                                                    uint16_t param_length,
                                                    bool params_known_unstuffed)
{
    if (dxl_slave_should_defer_normal_status(slave)) {
        return dxl_slave_start_pending_status_prepared(slave,
                                                       status_error,
                                                       params,
                                                       param_length,
                                                       params_known_unstuffed, false, 0u);
    }

    return dxl_slave_send_status_prepared(slave,
                                          status_error,
                                          params,
                                          param_length,
                                          params_known_unstuffed);
}

bool dxl_slave_send_status(dxl_slave_t *slave, uint8_t error,
                           const uint8_t *params, uint16_t param_length)
{
    if (slave == NULL || slave->hal == NULL) {
        return false;
    }
    return dxl_slave_send_status_prepared(slave,
                                          dxl_slave_status_error_byte(slave, error),
                                          params,
                                          param_length,
                                          false);
}

/* Deferred Response Helpers (internal)                                       */
/*============================================================================*/

/**
 * @brief Internal: Prepare a deferred status response (normal format)
 */
static bool dxl_slave_defer_status(dxl_slave_t *slave, uint8_t error,
                                   const uint8_t *params, uint16_t param_length,
                                   uint8_t position, bool params_known_unstuffed)
{
    if (dxl_slave_tx_storage_owned(slave)) {
        return false;
    }

    uint16_t packet_len;

    if (slave == NULL || dxl_slave_has_pending_status(slave)) {
        return false;
    }
    if (param_length > 0u && params == NULL) {
        return false;
    }

    if (dxl_slave_should_defer_normal_status(slave)) {
        return dxl_slave_start_pending_status_prepared(slave, dxl_slave_status_error_byte(slave, error),
                                                       params, param_length, params_known_unstuffed,
                                                       true, position);
    }

    if (!dxl_status_build_packet_into(slave->deferred_response,
                                      slave->id,
                                      dxl_slave_status_error_byte(slave, error),
                                      params,
                                      param_length,
                                      params_known_unstuffed,
                                      &packet_len)) {
        return false;
    }
    slave->deferred_response_len = packet_len;

    slave->deferred_responses_before = position;
    slave->deferred_responses_seen = 0;
    slave->deferred_pending = true;
    slave->deferred_is_fast = false;
    slave->deferred_fast_bytes_before = 0;
    slave->deferred_fast_bytes_seen = 0;
    slave->deferred_fast_bytes_after = 0;
#if DXL_ENABLE_TIMED_SLOT
    slave->deferred_due_time_us = 0u;
    if (slave->deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT &&
        slave->hal != NULL &&
        slave->hal->get_time_us != NULL &&
        slave->deferred_slot_us > 0u) {
        slave->deferred_due_time_us =
            slave->hal->get_time_us(slave->hal) +
            ((uint32_t)position * slave->deferred_slot_us);
    }
#endif
    dxl_slave_arm_normal_snoop_timeout(slave);

    return true;
}

static bool dxl_slave_finish_status(dxl_slave_t *slave, uint16_t length)
{
    const uint16_t offset = DXL_PKT_STATUS_PARAM0 + length;
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_PAYLOAD_PATCHED, length, offset);
    const uint16_t size = dxl_slave_append_tx_crc(slave, offset);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_DIR_TX, length, 0u);
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_TX_START_BEGIN, size, length);
    if (!dxl_slave_send_or_delay_tx_buffer(slave, size)) return false;
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_TX_STARTED, size, length);
    return true;
}

bool dxl_slave_send_ping_response(dxl_slave_t *slave)
{
    if (slave == NULL || slave->hal == NULL || dxl_slave_tx_storage_owned(slave)) return false;

    /* Ping has exactly three data bytes. Neither the status instruction nor
     * the optional alert bit can prefix a stuffing marker. */
    const bool stuff = slave->model_number == 0xffffu && slave->firmware_version == 0xfdu;
    const uint16_t length = stuff ? 4u : 3u;
    if ((uint32_t)length + DXL_MIN_STATUS_PACKET_SIZE > DXL_TX_BUFFER_SIZE) return false;
    dxl_build_packet_header(slave->tx_buffer, slave->id, length + 4u, DXL_INST_STATUS);
    slave->tx_buffer[DXL_PKT_ERROR] = dxl_slave_status_error_byte(slave, DXL_ERR_NONE);
    uint8_t *data = slave->tx_buffer + DXL_PKT_STATUS_PARAM0;
    data[0] = DXL_LOBYTE(slave->model_number);
    data[1] = DXL_HIBYTE(slave->model_number);
    data[2] = slave->firmware_version;
    if (stuff) data[3] = 0xfdu;
    return dxl_slave_finish_status(slave, length);
}

/* The caller keeps any read view alive until this function returns.
 * Header, payload and CRC are assembled once, directly in TX storage. */
static bool dxl_slave_send_plain_status(dxl_slave_t *slave, uint8_t status_error,
                                        const uint8_t *params, uint16_t length,
                                        bool known_unstuffed)
{
    if (slave == NULL || slave->hal == NULL || dxl_slave_tx_storage_owned(slave) ||
        (length && params == NULL) || !dxl_status_length_fits(length)) {
        return false;
    }
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_BEGIN, length, known_unstuffed ? 1u : 0u);
    if (!known_unstuffed && length >= 2u && dxl_status_needs_stuffing(status_error, params, length)) return false;

    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_STUFFING_READY, status_error, length);
    uint8_t *packet = slave->tx_buffer;
    dxl_build_packet_header(packet, slave->id, length + 4u, DXL_INST_STATUS);
    packet[DXL_PKT_ERROR] = status_error;
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_STATUS_HEADER_READY, length + 4u, length);
    if (length) memcpy(packet + DXL_PKT_STATUS_PARAM0, params, length);
    return dxl_slave_finish_status(slave, length);
}

bool dxl_slave_fast_ack(dxl_slave_t *slave, uint8_t error)
{
    return dxl_slave_send_plain_status(slave, dxl_slave_status_error_byte(slave, error),
                                        NULL, 0u, true);
}

/* Only a normal follower can outlive a non-borrowable provider before
 * its status is assembled. Combined packets already own the final slot. */
static bool stabilize_follower(uint8_t *storage, dxl_fast_read_view_t *view)
{
    if (view->length > DXL_MAX_PARAM_SIZE) return false;
    if (dxl_slave_fast_read_view_borrowable(view)) return true;
    if (!dxl_copy_read_view(storage, view)) return false;
    dxl_slave_release_fast_read_view(view);
    view->data = storage;
    view->copy_cb = NULL;
    view->copy_user_data = NULL;
    view->flags &= ~DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE;
    view->flags |= DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX;
    return true;
}

static bool dxl_slave_open_normal_read(dxl_slave_t *slave, uint16_t address, uint16_t length,
                                       uint8_t status_error, dxl_fast_read_view_t *view,
                                       dxl_read_use_t use, bool *fast_supported)
{
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_READ_VIEW_BEGIN, length, address);
    bool ok = dxl_slave_open_read_view(slave, address, length, status_error, view,
                                      fast_supported, false);
    if (ok) {
        if (use == DXL_READ_FOLLOWER) {
            ok = stabilize_follower(slave->fast_response_snapshot, view);
        } else {
            ok = view->length == length && length <= DXL_MAX_PARAM_SIZE &&
                 (!length || view->data != NULL ||
                  (use == DXL_READ_CAPTURE && dxl_slave_fast_read_view_capture_borrowable(view)));
        }
        if (!ok) dxl_slave_release_fast_read_view(view);
    }
    dxl_fast_profile_detail(slave, DXL_FAST_PROFILE_READ_VIEW_READY, length,
                            ok ? (1u | ((view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) ? 2u : 0u)) : 0u);
    return ok;
}

static bool dxl_slave_queue_read(dxl_slave_t *slave, uint16_t address, uint16_t length,
                                 uint8_t status_error, uint16_t position)
{
    if (length != 0u && length <= DXL_MAX_PARAM_SIZE) {
        return dxl_slave_start_pending_status_read_request(slave, status_error, address, length,
                                                           position != 0, (uint8_t)position);
    }
    uint8_t error = dxl_slave_status_error_byte(slave, DXL_ERR_ACCESS);
    return dxl_slave_start_pending_status_prepared(slave, error, NULL, 0u, true,
                                                   position != 0u, (uint8_t)position);
}

/* A read callback may change the dispatch policy while preparing the data. */
static bool dxl_slave_finish_first_read(dxl_slave_t *slave, uint8_t status_error,
                                        bool can_read, dxl_fast_read_view_t *view)
{
    if (dxl_slave_should_defer_normal_status(slave)) {
        if (can_read) {
            bool started = dxl_slave_start_pending_view(slave, status_error, view,
                                                        dxl_slave_pending_view_source(view), false, 0u);
            dxl_slave_release_fast_read_view(view);
            return started;
        }
        uint8_t error = dxl_slave_status_error_byte(slave, DXL_ERR_ACCESS);
        return dxl_slave_start_pending_status_prepared(slave, error, NULL, 0u, true, false, 0u);
    }
    if (can_read) {
        bool sent = dxl_slave_send_plain_status(slave, status_error, view->data,
                                                 view->length, (view->flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
        dxl_slave_release_fast_read_view(view);
        return sent;
    }
    return dxl_slave_fast_ack(slave, DXL_ERR_ACCESS);
}

static bool dxl_slave_reply_fast_read(dxl_slave_t *slave, uint16_t address,
                                      uint16_t length, uint32_t handler_start)
{
    dxl_fast_read_view_t view;
    uint32_t read_view_start;
    bool can_read;
    bool fast_supported = true;
    uint8_t status_error = dxl_slave_status_error_byte(slave, DXL_ERR_NONE);

    if (dxl_slave_should_defer_normal_status(slave)) {
        if (!dxl_slave_queue_read(slave, address, length, status_error, 0)) {
            return false;
        }
        if (slave->pending_status_phase == DXL_PENDING_STATUS_PREPARE_READ_VIEW) {
            slave->pending_status_phase = DXL_PENDING_STATUS_PREPARE_UNICAST_READ;
        }
        dxl_normal_profile_observe_elapsed(slave,
                                           DXL_NORMAL_PROFILE_READ_HANDLER_LAST,
                                           DXL_NORMAL_PROFILE_READ_HANDLER_MAX,
                                           handler_start);
        return true;
    }

    read_view_start = dxl_normal_profile_cycle_now(slave);
    can_read = dxl_slave_open_normal_read(slave, address, length, status_error, &view,
                                           DXL_READ_IMMEDIATE, &fast_supported);
    dxl_normal_profile_observe_elapsed(slave,
                                       DXL_NORMAL_PROFILE_READ_VIEW_LAST,
                                       DXL_NORMAL_PROFILE_READ_VIEW_MAX,
                                       read_view_start);
    if (!fast_supported) {
        dxl_normal_profile_observe_elapsed(slave,
                                           DXL_NORMAL_PROFILE_READ_HANDLER_LAST,
                                           DXL_NORMAL_PROFILE_READ_HANDLER_MAX,
                                           handler_start);
        return false;
    }

    if (!dxl_slave_finish_first_read(slave, status_error, can_read, &view)) {
        return false;
    }
    dxl_normal_profile_observe_elapsed(slave,
                                       DXL_NORMAL_PROFILE_READ_HANDLER_LAST,
                                       DXL_NORMAL_PROFILE_READ_HANDLER_MAX,
                                       handler_start);
    return true;
}

/* A CT callback requires contiguous output. Use the inactive packet buffer
 * already reserved for capture. The other buffer holds the stuffed packet.
 * Never borrow the IMU deadline snapshot or a buffer still in use. */
static uint8_t read_callback_status(dxl_slave_t *slave, uint16_t address, uint16_t length,
                                    uint8_t position, bool ordered)
{
    if (slave->deferred_pending || dxl_slave_status_storage_busy(slave)) return DXL_ERR_RESULT_FAIL;

    uint8_t *params = dxl_slave_pending_status_owned_params(slave, position != 0u);
    int16_t count = -1;
    if (length && dxl_status_length_fits(length)) {
        count = dxl_ct_read(slave->control_table, address, params, length);
    }
    const bool valid = count >= 0 && (uint16_t)count <= length;
    const uint8_t error = valid ? DXL_ERR_NONE : DXL_ERR_ACCESS;
    if (!valid) {
        params = NULL;
        count = 0;
    }
    const bool sent = position == 0u ?
        dxl_slave_send_or_queue_status_prepared(slave, dxl_slave_status_error_byte(slave, error),
                                                 params, (uint16_t)count, !valid) :
        dxl_slave_defer_status(slave, error, params, (uint16_t)count, position, !valid);
    /* The unicast packet API historically reports an invalid CT range
     * even when the associated error status could not be sent. */
    if (!sent && (ordered || valid || length > DXL_MAX_PARAM_SIZE)) return DXL_ERR_RESULT_FAIL;
    return error;
}

static uint8_t dxl_slave_reply_read(dxl_slave_t *slave, uint16_t address, uint16_t length)
{
    dxl_fast_read_view_t view;
    if (length && dxl_slave_open_read_view(slave, address, length, DXL_ERR_NONE, &view, NULL, false)) {
        uint8_t error = dxl_slave_status_error_byte(slave, DXL_ERR_NONE);
        return dxl_slave_send_or_queue_status_read_view(slave, error, &view) ?
               DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
    }
    return read_callback_status(slave, address, length, 0u, false);
}

/* A packet object is supplied by the general dispatcher for board callbacks.
 * Direct RX already checked the exact wire length and callback eligibility. */
uint8_t dxl_slave_execute_read(dxl_slave_t *slave, const uint8_t *data,
                               uint16_t param_length, const dxl_packet_t *packet)
{
    if (slave->control_table == NULL) {
        return DXL_ERR_ACCESS;
    }
    if (param_length < 4u) {
        return DXL_ERR_DATA_LENGTH;
    }

    uint32_t start = packet == NULL ? dxl_normal_profile_cycle_now(slave) : 0u;
    const uint8_t *params = &data[DXL_PKT_PARAMETER0];
    uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    uint16_t length = DXL_MAKEWORD(params[2], params[3]);
    if (packet != NULL && slave->event_cb != NULL) {
        slave->event_cb(slave, DXL_EVENT_READ_REQUEST, packet);
    }
    if (!dxl_slave_should_respond(slave, data[DXL_PKT_ID], DXL_INST_READ)) {
        return DXL_ERR_NONE;
    }
    if (packet != NULL) {
        return dxl_slave_reply_read(slave, address, length);
    }
    return dxl_slave_reply_fast_read(slave, address, length, start)
               ? DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
}

static bool dxl_slave_reply_ordered_read(dxl_slave_t *slave, uint16_t address,
                                         uint16_t length, uint16_t position, uint8_t device_count)
{
    dxl_fast_read_view_t view;
    uint8_t status_error;
    bool can_read;
    bool fast_supported = true;

    slave->sync_position = (uint8_t)position;
    slave->sync_total = device_count;
    status_error = dxl_slave_status_error_byte(slave, DXL_ERR_NONE);
    if (dxl_slave_should_defer_normal_status(slave)) {
        return dxl_slave_queue_read(slave, address, length, status_error, position);
    }

    can_read = dxl_slave_open_normal_read(slave, address, length, status_error, &view,
                                           position ? DXL_READ_FOLLOWER : DXL_READ_IMMEDIATE,
                                           &fast_supported);
    if (!fast_supported) {
        return false;
    }

    if (position == 0) {
        return dxl_slave_finish_first_read(slave, status_error, can_read, &view);
    }
    if (can_read) {
        return dxl_slave_defer_status_read_view(slave, DXL_ERR_NONE, &view, (uint8_t)position);
    }
    return dxl_slave_defer_status(slave, DXL_ERR_ACCESS, NULL, 0u, (uint8_t)position, true);
}

bool dxl_slave_fast_handle_sync_read(dxl_slave_t *slave,
                                     const uint8_t *packet)
{
    if (slave == NULL || packet == NULL || slave->control_table == NULL ||
        dxl_get_packet_length(packet) < 8u) {
        return false;
    }

    const uint8_t *params = &packet[DXL_PKT_PARAMETER0];
    uint16_t id_count = (uint16_t)(dxl_get_packet_length(packet) - 7u);
    for (uint16_t position = 0u; position < id_count; ++position) {
        if (params[4u + position] == slave->id) {
            uint16_t address = DXL_MAKEWORD(params[0], params[1]);
            uint16_t length = DXL_MAKEWORD(params[2], params[3]);
            return dxl_slave_reply_ordered_read(slave, address, length, position, (uint8_t)id_count);
        }
    }
    dxl_slave_clear_response_due(slave);
    return true;
}

bool dxl_slave_fast_handle_bulk_read(dxl_slave_t *slave,
                                     const uint8_t *packet,
                                     uint16_t packet_length)
{
    if (slave == NULL || packet == NULL || slave->control_table == NULL ||
        packet_length < 8u) {
        return false;
    }

    uint16_t param_length = (uint16_t)(packet_length - 3u);
    if (param_length % 5u != 0u) {
        return false;
    }
    uint16_t device_count = param_length / 5u;
    const uint8_t *entry = &packet[DXL_PKT_PARAMETER0];
    for (uint16_t position = 0u; position < device_count; ++position, entry += 5u) {
        if (entry[0] == slave->id) {
            uint16_t address = DXL_MAKEWORD(entry[1], entry[2]);
            uint16_t length = DXL_MAKEWORD(entry[3], entry[4]);
            return dxl_slave_reply_ordered_read(slave, address, length, position, (uint8_t)device_count);
        }
    }
    dxl_slave_clear_response_due(slave);
    return true;
}

uint8_t dxl_handle_ping(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    (void)packet;  /* Ping has no parameters */

    if (slave->event_cb != NULL) {
        slave->event_cb(slave, DXL_EVENT_PING_REQUEST, packet);
    }

    /* Always respond to ping */
    dxl_slave_send_ping_response(slave);

    return DXL_ERR_NONE;
}

uint8_t dxl_handle_read(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    return dxl_slave_execute_read(slave, packet->data, packet->param_length, packet);
}

static uint8_t dxl_slave_send_ordered_read_status(dxl_slave_t *slave, uint16_t address,
                                                  uint16_t length, uint8_t position)
{
    if (slave == NULL || slave->control_table == NULL) return DXL_ERR_ACCESS;
    if (!length || length > DXL_MAX_PARAM_SIZE) {
        return read_callback_status(slave, address, length, position, true);
    }

    const uint8_t status_error = dxl_slave_status_error_byte(slave, DXL_ERR_NONE);
    if (dxl_slave_should_defer_normal_status(slave)) {
        return dxl_slave_start_pending_status_read_request(slave, status_error, address, length,
                                                           position != 0u, position) ?
               DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
    }
    dxl_fast_read_view_t view;
    if (!dxl_slave_open_read_view(slave, address, length, status_error, &view, NULL, false)) {
        return read_callback_status(slave, address, length, position, true);
    }
    const bool sent = position == 0u ?
        dxl_slave_send_or_queue_status_read_view(slave, status_error, &view) :
        dxl_slave_defer_status_read_view(slave, DXL_ERR_NONE, &view, position);
    return sent ? DXL_ERR_NONE : DXL_ERR_RESULT_FAIL;
}

/*============================================================================*/
/* Sync/Bulk Instruction Handlers                                             */
/*============================================================================*/

uint8_t dxl_handle_sync_read(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (slave->control_table == NULL) {
        return DXL_ERR_ACCESS;
    }

    /* Sync Read parameters: Address(2) + Length(2) + ID1, ID2, ... */
    const uint8_t *params = &packet->data[DXL_PKT_PARAMETER0];
    if (packet->param_length < 5) {  /* At least addr(2) + len(2) + 1 ID */
        return DXL_ERR_DATA_LENGTH;
    }

    uint16_t address = DXL_MAKEWORD(params[0], params[1]);
    uint16_t length = DXL_MAKEWORD(params[2], params[3]);
    uint16_t id_count = packet->param_length - 4;
    const uint8_t *id_list = &params[4];

    /* Find our position in the ID list */
    int my_position = -1;
    for (uint16_t i = 0; i < id_count; i++) {
        if (id_list[i] == slave->id) {
            my_position = (int)i;
            break;
        }
    }

    /* Not in the list - ignore */
    if (my_position < 0) {
        dxl_slave_clear_response_due(slave);
        return DXL_ERR_NONE;
    }

    /* Fire event */
    if (slave->event_cb != NULL) {
        slave->event_cb(slave, DXL_EVENT_SYNC_READ_REQUEST, packet);
    }

    /* Store position info */
    slave->sync_position = (uint8_t)my_position;
    slave->sync_total = (uint8_t)id_count;

    return dxl_slave_send_ordered_read_status(slave,
                                              address,
                                              length,
                                              (uint8_t)my_position);
}

uint8_t dxl_handle_bulk_read(dxl_slave_t *slave, const dxl_packet_t *packet)
{
    if (slave->control_table == NULL) {
        return DXL_ERR_ACCESS;
    }

    /* Bulk Read parameters: [ID + Address(2) + Length(2)]... */
    const uint8_t *params = &packet->data[DXL_PKT_PARAMETER0];

    /* Count total devices and find our entry */
    uint16_t offset = 0;
    int my_position = -1;
    int position = 0;
    uint16_t my_address = 0;
    uint16_t my_length = 0;
    uint8_t total_devices = 0;

    /* First pass: count total devices */
    while (offset + 5 <= packet->param_length) {
        total_devices++;
        offset += 5;
    }

    /* Second pass: find our entry */
    offset = 0;
    while (offset + 5 <= packet->param_length) {
        uint8_t target_id = params[offset];

        if (target_id == slave->id) {
            my_position = position;
            my_address = DXL_MAKEWORD(params[offset + 1], params[offset + 2]);
            my_length = DXL_MAKEWORD(params[offset + 3], params[offset + 4]);
            break;
        }

        offset += 5;
        position++;
    }

    /* Not in the list - ignore */
    if (my_position < 0) {
        dxl_slave_clear_response_due(slave);
        return DXL_ERR_NONE;
    }

    /* Fire event */
    if (slave->event_cb != NULL) {
        slave->event_cb(slave, DXL_EVENT_BULK_READ_REQUEST, packet);
    }

    /* Store position info */
    slave->sync_position = (uint8_t)my_position;
    slave->sync_total = total_devices;

    return dxl_slave_send_ordered_read_status(slave,
                                              my_address,
                                              my_length,
                                              (uint8_t)my_position);
}
