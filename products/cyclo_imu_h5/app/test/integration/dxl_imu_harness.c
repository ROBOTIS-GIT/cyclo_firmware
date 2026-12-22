/* SPDX-License-Identifier: Apache-2.0
 * Deterministic foreground/IRQ simulator. No board or host serial I/O.
 */
#include "dxl_slave.h"
#include "icm_dxl_ct.h"
#include "cyclo_ct_snapshot.h"
#include "imu_pipeline_coordinator.h"
#include "imu_service_policy.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Production builders are exported by dxl_protocol.c. */
extern void dxl_build_packet_header(uint8_t *, uint8_t, uint16_t, uint8_t);
extern uint16_t dxl_finalize_packet(uint8_t *, uint16_t);

#define NODES 16u
#define ALL_NODES UINT16_MAX
#define RING_SIZE 512u
#define EVENT_LIMIT 32768u
#define CALL_BUDGET 4096u
#define SNAP_ADDR 128u
#define SNAP_SIZE 52u
#define INDIRECT_ADDR 384u
#define INDIRECT_DATA 512u
#define CT_SIZE 640u
#define SAMPLE_QUEUE 32u
#define AGE_LIMIT_US 4000u

typedef struct {
    uint32_t at, order;
    uint16_t mask;
    uint8_t byte, kind, node;
} event_t;
enum { RX_BYTE, TX_DONE };
typedef struct {
    dxl_slave_t slave;
    dxl_hal_t hal;
    dxl_control_table_t ct;
    uint8_t data[CT_SIZE], access[CT_SIZE], ring[RING_SIZE];
    dxl_ct_indirect_map_entry_t map[SNAP_SIZE];
    uint16_t head, tail, count;
    unsigned id, writes, tx_count, overflow, wraps;
    unsigned tx_fail, tx_delay, tx_drop, tx_corrupt, tx_truncate;
    bool busy;
    const uint8_t *borrowed;
    uint8_t tx_copy[DXL_MAX_PACKET_SIZE];
    uint16_t tx_length;
} node_t;
typedef struct {
    uint32_t at, a, b;
    const char *what;
} log_entry_t;
static node_t nodes[NODES];
static event_t events[EVENT_LIMIT];
static unsigned event_count, event_order;
static uint32_t now_us, next_sample_us, calls, max_calls;
static uint32_t in_call_arrivals, hal_cost_us;
static bool in_call;
static const char *scenario;
static FILE *trace;
static log_entry_t history[256];
static unsigned log_count;
static cyclo_ct_snapshot_bank_t bank;
static cyclo_ct_publish_gate_t gate;
static uint8_t snapshots[3][SNAP_SIZE];
static cyclo_ct_snapshot_segment_t segments[1];
static cyclo_ct_snapshot_struct_segment_provider_t segment_provider;
static cyclo_ct_snapshot_fast_view_config_t view_config;
static uint8_t scratch[SNAP_SIZE], indirect_scratch[SNAP_SIZE];
static imu_pipeline_t pipeline;
static imu_pipeline_coordinator_t coordinator;
static imu_pipeline_coordinator_transaction_t transaction;
static imu_pipeline_calibration_meaning_t meaning, original_meaning;
static imu_quatf_t mount, original_mount;
static imu_pipeline_input_t samples[SAMPLE_QUEUE], active_input;
static unsigned sample_head, sample_tail, sample_count, source_sequence;
static unsigned discarded, resyncs, published, responses;
static bool job_active, gap_pending, use_fast, preload, batch_three;
static uint32_t last_publication_us, last_published_sequence, stall_start, stall_end;
static imu_pipeline_output_t output;

static void note(const char *what, uint32_t a, uint32_t b)
{
    history[log_count++ % 256u] = (log_entry_t){now_us, a, b, what};
    if (trace) fprintf(trace, "{\"scenario\":\"%s\",\"us\":%u,\"event\":\"%s\",\"a\":%u,\"b\":%u}\n",
                       scenario, now_us, what, a, b);
}
static _Noreturn void fail(const char *condition, int line)
{
    fprintf(stderr, "FAIL %s at virtual_us=%u line=%d: %s\n", scenario, now_us, line, condition);
    unsigned start = log_count > 256u ? log_count - 256u : 0u;
    for (unsigned i = start; i < log_count; ++i) {
        log_entry_t *e = &history[i % 256u];
        fprintf(stderr, "%9u %-20s %u %u\n", e->at, e->what, e->a, e->b);
    }
    exit(1);
}
#define CHECK(x) do { if (!(x)) fail(#x, __LINE__); } while (0)
static bool earlier(event_t a, event_t b)
{ return a.at < b.at || (a.at == b.at && a.order < b.order); }
static void enqueue(event_t e)
{
    CHECK(event_count < EVENT_LIMIT);
    e.order = event_order++;
    unsigned i = event_count++;
    while (i && earlier(e, events[(i - 1u) / 2u])) {
        events[i] = events[(i - 1u) / 2u]; i = (i - 1u) / 2u;
    }
    events[i] = e;
}
static event_t dequeue(void)
{
    event_t result = events[0], e = events[--event_count];
    unsigned i = 0u;
    while (2u * i + 1u < event_count) {
        unsigned child = 2u * i + 1u;
        if (child + 1u < event_count && earlier(events[child + 1u], events[child])) ++child;
        if (!earlier(events[child], e)) break;
        events[i] = events[child]; i = child;
    }
    if (event_count) events[i] = e;
    return result;
}
static void put_byte(node_t *n, uint8_t byte)
{
    if (n->count == RING_SIZE) { ++n->overflow; return; } /* drop newest */
    n->ring[n->head] = byte;
    n->head = (n->head + 1u) % RING_SIZE;
    if (!n->head) ++n->wraps;
    ++n->count;
}
static void generate_sample(void)
{
    unsigned count = batch_three ? 3u : 1u;
    for (unsigned index = 0; index < count; ++index) {
        imu_pipeline_input_t input = {0};
        unsigned seq = source_sequence++;
        input.sequence = seq;
        input.sensor_timestamp_us = now_us - (count - 1u - index) * 1000u;
        input.irq_timestamp_us = now_us;
        input.dma_complete_timestamp_us = now_us;
        input.irq_timestamp_valid = input.dma_complete_timestamp_valid = true;
        input.fifo_batch_count = batch_three ? 3u : 1u;
        input.fifo_batch_index = (uint8_t)(seq % input.fifo_batch_count);
        input.fifo_batch_sequence = seq / input.fifo_batch_count;
        input.flags = IMU_PIPELINE_INPUT_ONLINE | IMU_PIPELINE_INPUT_GYRO_CALIBRATED |
                      IMU_PIPELINE_INPUT_ACCEL_CALIBRATED | IMU_PIPELINE_INPUT_TEMPERATURE_VALID |
                      IMU_PIPELINE_INPUT_SELF_TEST_STARTED | IMU_PIPELINE_INPUT_SELF_TEST_COMPLETE |
                      IMU_PIPELINE_INPUT_SELF_TEST_PASSED;
        CHECK(imu_quatf_rotate(&mount, &(imu_vec3f_t){0.0f, 0.0f, 0.2f}, &input.gyro_flu_rad_s));
        CHECK(imu_quatf_rotate(&mount, &(imu_vec3f_t){0.0f, 0.0f, IMU_CORE_STANDARD_GRAVITY_M_S2},
                              &input.specific_force_flu_m_s2));
        input.temperature_c = 25.0f;
        if (sample_count == SAMPLE_QUEUE) {
            ++discarded; gap_pending = true; note("sample-overflow", seq, sample_count); continue;
        }
        samples[sample_head] = input;
        sample_head = (sample_head + 1u) % SAMPLE_QUEUE;
        ++sample_count;
    }
}
/* IRQ work only: never recursively execute a foreground parser or estimator. */
static void advance(uint32_t target)
{
    while ((event_count && events[0].at <= target) || next_sample_us <= target) {
        if (next_sample_us <= target && (!event_count || next_sample_us <= events[0].at)) {
            now_us = next_sample_us; next_sample_us += batch_three ? 3000u : 1000u; generate_sample(); continue;
        }
        event_t e = dequeue(); now_us = e.at;
        if (e.kind == RX_BYTE) {
            for (unsigned i = 0; i < NODES; ++i) if (e.mask & (1u << i)) put_byte(&nodes[i], e.byte);
            if (in_call) ++in_call_arrivals;
            note("rx", e.byte, e.mask);
        } else {
            node_t *n = &nodes[e.node];
            if (n->borrowed) CHECK(memcmp(n->borrowed, n->tx_copy, n->tx_length) == 0);
            n->borrowed = NULL; n->busy = false; note("tx-complete", n->id, n->tx_length);
        }
    }
    now_us = target;
}
static void charge(void)
{
    if (in_call) { CHECK(++calls <= CALL_BUDGET); if (calls > max_calls) max_calls = calls; }
    if (hal_cost_us) advance(now_us + hal_cost_us);
}
static node_t *node(dxl_hal_t *h) { return h->user_data; }
static uint16_t pending(dxl_hal_t *h) { charge(); return node(h)->count; }
static uint16_t peek(dxl_hal_t *h, uint16_t offset, uint8_t *out, uint16_t len)
{
    charge(); node_t *n = node(h);
    if (offset >= n->count) return 0u;
    if (len > n->count - offset) len = n->count - offset;
    for (unsigned i = 0; i < len; ++i) out[i] = n->ring[(n->tail + offset + i) % RING_SIZE];
    return len;
}
static uint16_t view(dxl_hal_t *h, uint16_t offset, const uint8_t **out, uint16_t len)
{
    charge(); node_t *n = node(h); *out = NULL;
    if (offset >= n->count) return 0u;
    unsigned start = (n->tail + offset) % RING_SIZE;
    if (len > n->count - offset) len = n->count - offset;
    if (len > RING_SIZE - start) len = RING_SIZE - start;
    *out = n->ring + start; return len;
}
static bool consume(dxl_hal_t *h, uint16_t len)
{
    charge(); node_t *n = node(h); CHECK(len <= n->count);
    n->tail = (n->tail + len) % RING_SIZE; n->count -= len;
    return true;
}
static uint16_t read_bytes(dxl_hal_t *h, uint8_t *out, uint16_t len)
{ len = peek(h, 0u, out, len); consume(h, len); return len; }
static uint32_t time_us(dxl_hal_t *h) { (void)h; charge(); return now_us; }
static bool busy(dxl_hal_t *h) { charge(); return node(h)->busy; }
static void direction(dxl_hal_t *h, dxl_dir_t dir) { (void)h; (void)dir; charge(); }
static bool start_tx(dxl_hal_t *h, const uint8_t *data, uint16_t len)
{
    charge(); node_t *n = node(h); CHECK(!n->busy); CHECK(len <= sizeof(n->tx_copy));
    if (n->tx_fail) { --n->tx_fail; note("tx-failed", n->id, len); return false; }
    /* A controller payload repeats its publication token across all words.
     * Any mixed snapshot or buffer mutation is observable independently of
     * the producer's state. Fast chain framing is emitted by production nodes.
     */
    if (n->id == 1u && (len == SNAP_SIZE + 11u || len == SNAP_SIZE + 12u || len == SNAP_SIZE + 4u)) {
        unsigned offset = len == SNAP_SIZE + 11u ? 9u : (len == SNAP_SIZE + 12u ? 10u : 2u);
        uint32_t token; memcpy(&token, data + offset, sizeof(token));
        CHECK(token <= pipeline.output_sequence);
        for (unsigned i = 4u; i < SNAP_SIZE; i += 4u) CHECK(memcmp(data + offset, data + offset + i, 4u) == 0);
        ++responses; note("snapshot-response", token, offset);
    }
    memcpy(n->tx_copy, data, len); n->tx_length = len; ++n->tx_count; n->busy = true;
    uint32_t start = now_us + n->tx_delay;
    note("tx-start", n->id, len);
    if (!n->tx_drop) {
        for (unsigned i = 0; i < len - n->tx_truncate; ++i) {
            uint8_t byte = data[i];
            if (n->tx_corrupt && i + 1u == len) byte ^= 0x80u;
            enqueue((event_t){.at = start + (i + 1u) * 5u,
                .mask = (uint16_t)(ALL_NODES ^ (1u << (n->id - 1u))), .byte = byte, .kind = RX_BYTE});
        }
    }
    enqueue((event_t){.at = start + len * 5u + 1u, .kind = TX_DONE, .node = (uint8_t)(n->id - 1u)});
    return true;
}
static bool start_view(dxl_hal_t *h, const uint8_t *data, uint16_t len)
{ bool ok = start_tx(h, data, len); if (ok) node(h)->borrowed = data; return ok; }
static uint16_t write_bytes(dxl_hal_t *h, const uint8_t *data, uint16_t len)
{ return start_tx(h, data, len) ? len : 0u; }
static int16_t write_ct(uint16_t address, const uint8_t *data, uint16_t len, void *user)
{
    node_t *n = user; CHECK((unsigned)address + len <= CT_SIZE);
    memcpy(n->data + address, data, len); ++n->writes; note("write", n->id, address); return (int16_t)len;
}
static bool snapshot_view(dxl_slave_t *s, uint16_t address, uint16_t len,
                          uint8_t error, dxl_fast_read_view_t *v, void *user)
{
    (void)s; (void)error; (void)user;
    return cyclo_ct_snapshot_prepare_banked_fast_read_view(&view_config, address, len, false, v, NULL);
}
static uint16_t request(uint8_t *out, uint8_t id, uint8_t inst, const uint8_t *params, uint16_t len)
{
    dxl_build_packet_header(out, id, len + 3u, inst);
    if (len) memcpy(out + DXL_PKT_PARAMETER0, params, len);
    /* Stuffing and CRC use the same implementation as firmware TX. */
    uint16_t total = dxl_add_stuffing(out, len + 10u);
    return dxl_finalize_packet(out, total - 2u);
}
static void send_bytes(uint32_t at, uint16_t mask, const uint8_t *data, unsigned len, unsigned spacing)
{
    note("schedule", at, len);
    for (unsigned i = 0; i < len; ++i)
        enqueue((event_t){.at = at + i * spacing, .mask = mask, .byte = data[i], .kind = RX_BYTE});
}
static void publish(void)
{
    if (published) {
        uint32_t delta = output.sequence - last_published_sequence;
        CHECK(delta != 0u && delta < UINT32_C(0x80000000));
    }
    last_published_sequence = output.sequence;
    ++published; last_publication_us = now_us;
    uint8_t index = cyclo_ct_snapshot_bank_next_write(&bank);
    for (unsigned i = 0; i < SNAP_SIZE; i += 4u)
        memcpy(snapshots[index] + i, &output.sequence, 4u);
    CHECK(cyclo_ct_snapshot_struct_segments(&segment_provider, index, segments, 1u) == 1u);
    (void)cyclo_ct_snapshot_publish_segments_to_ct(&bank, index, &gate, &nodes[0].ct, segments, 1u);
    note("publication", output.sequence, output.active_faults);
}
static void imu_step(void)
{
    if (now_us >= stall_start && now_us < stall_end) return;
    if (!job_active) {
        if (!sample_count) return;
        active_input = samples[sample_tail]; sample_tail = (sample_tail + 1u) % SAMPLE_QUEUE; --sample_count;
        imu_service_fifo_gap_action_t action = imu_service_fifo_gap_action(gap_pending,
            active_input.fifo_batch_index, active_input.fifo_batch_count);
        if (action == IMU_SERVICE_FIFO_DISCARD_REMAINDER) { ++discarded; return; }
        if (action == IMU_SERVICE_FIFO_RESYNC_AT_START) active_input.flags |= IMU_PIPELINE_INPUT_FIFO_GAP;
        CHECK(imu_pipeline_coordinator_transaction_begin(&transaction, &coordinator, &meaning, &active_input));
        job_active = true;
    }
    /* Same policy as main.c: age is rechecked at each preemption boundary. */
    if (imu_service_classify_sample_freshness(now_us, active_input.irq_timestamp_us, true,
            active_input.fifo_batch_index, active_input.fifo_batch_count, 1000u, AGE_LIMIT_US, NULL)
            != IMU_SERVICE_SAMPLE_FRESHNESS_FRESH) {
        imu_pipeline_coordinator_transaction_cancel(&transaction); job_active = false;
        gap_pending = true; ++discarded;
        imu_pipeline_fault_event_t fault = {.mcu_time_us = now_us,
            .faults = IMU_FAULT_FIFO_GAP | IMU_FAULT_TIMESTAMP | IMU_FAULT_DATA_INVALID};
        CHECK(imu_pipeline_report_fault_event(&pipeline, &fault));
        CHECK(imu_pipeline_take_output(&pipeline, &output)); publish(); note("stale-drop", active_input.sequence, 0u); return;
    }
    imu_pipeline_transaction_step_result_t step = imu_pipeline_coordinator_transaction_step(&transaction);
    CHECK(step != IMU_PIPELINE_TRANSACTION_STEP_INVALID);
    if (step != IMU_PIPELINE_TRANSACTION_STEP_READY) return;
    imu_pipeline_coordinator_result_t result = imu_pipeline_coordinator_transaction_commit(&transaction, &coordinator, &output);
    CHECK(result != IMU_PIPELINE_COORDINATOR_INVALID && result != IMU_PIPELINE_COORDINATOR_PIPELINE_ERROR);
    job_active = false;
    if (gap_pending && (active_input.flags & IMU_PIPELINE_INPUT_FIFO_GAP) &&
        pipeline.last_input_sequence == active_input.sequence && imu_fifo_batch_result_is_accepted(pipeline.last_fifo_result)) {
        gap_pending = false; ++resyncs; note("fifo-resync", active_input.sequence, resyncs);
    }
    if (imu_pipeline_coordinator_result_has_output(result)) publish();
}
static void service(node_t *n)
{
    calls = 0u; in_call = true;
    if (imu_service_new_rx_fenced(dxl_slave_has_pending_status(&n->slave) || n->slave.deferred_pending, n->busy, false)) {
        (void)dxl_slave_process_deferred_response_streaming(&n->slave, 64u);
        (void)dxl_slave_process_pending_status(&n->slave, 32u);
    } else if (preload) {
        dxl_fast_result_t result = dxl_slave_process_fast(&n->slave, DXL_MAX_PACKET_SIZE);
        if (result == DXL_FAST_RESULT_FALLBACK) (void)dxl_slave_process_streaming(&n->slave, 64u);
    } else {
        (void)dxl_slave_process_streaming(&n->slave, 64u);
    }
    in_call = false;
}
static void run_until(uint32_t end)
{
    unsigned turns = 0;
    while (now_us < end) {
        CHECK(++turns < 1000000u);
        advance(now_us + 25u);
        for (unsigned i = 0; i < NODES; ++i) service(&nodes[i]);
        imu_step();
        if (now_us > stall_end + 20000u && now_us > 20000u)
            CHECK(now_us - last_publication_us < 20000u);
    }
}
static void setup(void)
{
    memset(nodes, 0, sizeof(nodes)); memset(&pipeline, 0, sizeof(pipeline));
    memset(&coordinator, 0, sizeof(coordinator)); memset(&meaning, 0, sizeof(meaning));
    event_count = event_order = now_us = log_count = calls = max_calls = 0;
    next_sample_us = 1000u; sample_head = sample_tail = sample_count = source_sequence = 0u;
    discarded = resyncs = published = responses = in_call_arrivals = 0u;
    job_active = gap_pending = in_call = false; hal_cost_us = 0u; last_publication_us = last_published_sequence = 0u;
    stall_start = stall_end = 0u; batch_three = false;
    meaning.gyro_valid = meaning.accel_valid = true;
    meaning.gyro_bias_body_rad_s[0] = 0.012f;
    meaning.accel_bias_g[1] = 0.003f;
    for (unsigned i = 0; i < 3u; ++i) meaning.accel_scale[i] = 1.0f;
    original_meaning = meaning;
    CHECK(imu_quatf_enu_from_flu_rpy(0.0f, 0.0f, 0.25f, &mount)); original_mount = mount;
    imu_pipeline_config_t config; imu_pipeline_default_config(&config, 1000u, 1u);
    CHECK(imu_pipeline_init(&pipeline, &config));
    CHECK(imu_pipeline_coordinator_init(&coordinator, &pipeline, &meaning, 7u));
    for (unsigned i = 0; i < NODES; ++i) {
        node_t *n = &nodes[i]; n->id = i + 1u;
        dxl_hal_init_struct(&n->hal); n->hal.user_data = n; n->hal.baudrate = 2000000u;
        n->hal.set_direction = direction; n->hal.read = read_bytes; n->hal.write = write_bytes;
        n->hal.available = n->hal.rx_pending = pending; n->hal.rx_peek = peek;
        n->hal.rx_view = view; n->hal.rx_consume = consume; n->hal.get_time_us = time_us;
        n->hal.tx_start_copy = start_tx; n->hal.tx_start_view = start_view;
        n->hal.tx_start_async = true; n->hal.tx_busy = busy;
        memset(n->access, DXL_ACCESS_RW, sizeof(n->access));
        CHECK(dxl_ct_init(&n->ct, n->data, CT_SIZE)); dxl_ct_set_access_map(&n->ct, n->access);
        dxl_ct_configure_indirect(&n->ct, INDIRECT_ADDR, SNAP_SIZE, INDIRECT_DATA, SNAP_SIZE);
        dxl_ct_configure_indirect_map_cache(&n->ct, n->map, SNAP_SIZE);
        dxl_ct_set_write_callback(&n->ct, write_ct, n);
        const uint16_t model = i == 0u ? ICM_MODEL_NUMBER : 0x4267u;
        const uint8_t firmware = i == 0u ? ICM_FIRMWARE_VERSION : 1u;
        if (i == 0u) {
            dxl_ct_write16(&n->ct, ICM_CT_MODEL_NUMBER, model);
            dxl_ct_write8(&n->ct, ICM_CT_FIRMWARE_VERSION, firmware);
        }
        CHECK(dxl_slave_init(&n->slave, (uint8_t)n->id, model, firmware));
        CHECK(dxl_slave_attach_hal(&n->slave, &n->hal)); CHECK(dxl_slave_attach_control_table(&n->slave, &n->ct));
        dxl_slave_set_return_delay(&n->slave, 0u);
        dxl_slave_set_status_return_level(&n->slave, DXL_STATUS_RETURN_ALL);
        memset(n->data + SNAP_ADDR, (int)n->id, SNAP_SIZE);
    }
    CHECK(cyclo_ct_snapshot_bank_init(&bank, 3u)); cyclo_ct_publish_gate_init(&gate);
    memset(snapshots, 0, sizeof(snapshots));
    memset(nodes[0].data + SNAP_ADDR, 0, SNAP_SIZE);
    static const cyclo_ct_snapshot_segment_layout_t layout = {SNAP_ADDR, SNAP_SIZE, 0u};
    cyclo_ct_snapshot_struct_segment_provider_init(&segment_provider, snapshots, SNAP_SIZE, 3u, &layout, 1u);
    cyclo_ct_snapshot_fast_view_config_init(&view_config, &nodes[0].ct, &bank,
        cyclo_ct_snapshot_struct_segment_provider_cb, &segment_provider, segments, 1u,
        scratch, SNAP_SIZE, indirect_scratch, SNAP_SIZE);
    dxl_slave_set_fast_read_view_callback(&nodes[0].slave, snapshot_view, NULL);
    dxl_slave_set_fast_unstuffed_read_view_callback(&nodes[0].slave, snapshot_view, NULL);
    note("setup", 2000000u, 1000u);
}
static void finish(void)
{
    run_until(now_us + 30000u);
    CHECK(memcmp(&meaning, &original_meaning, sizeof(meaning)) == 0);
    CHECK(memcmp(&coordinator.calibration_meaning, &original_meaning, sizeof(meaning)) == 0);
    CHECK(coordinator.calibration_generation == 7u);
    CHECK(memcmp(&mount, &original_mount, sizeof(mount)) == 0);
    for (unsigned i = 0; i < NODES; ++i) { CHECK(!nodes[i].busy); dxl_slave_deinit(&nodes[i].slave); }
    CHECK(bank.hold_count == 0u); CHECK(bank.acquire_count == bank.release_count);
    CHECK(bank.invalid_release_count == 0u); CHECK(gate.hold_count == 0u);
    printf("PASS %-28s virtual_us=%u publications=%u drops=%u resyncs=%u max_hal_calls=%u during_call_rx=%u\n",
           scenario, now_us, published, discarded, resyncs, max_calls, in_call_arrivals);
}
static void bulk(uint32_t at, unsigned position, bool indirect)
{
    uint8_t params[NODES * 5u], packet[128]; unsigned motor = 2u;
    for (unsigned i = 0; i < NODES; ++i) {
        unsigned id = i == position ? 1u : motor++;
        unsigned address = indirect ? INDIRECT_DATA : SNAP_ADDR;
        params[5u*i] = (uint8_t)id; params[5u*i+1u] = DXL_LOBYTE(address);
        params[5u*i+2u] = DXL_HIBYTE(address); params[5u*i+3u] = SNAP_SIZE; params[5u*i+4u] = 0u;
    }
    unsigned len = request(packet, DXL_BROADCAST_ID, use_fast ? DXL_INST_FAST_BULK_READ : DXL_INST_BULK_READ,
                           params, sizeof(params));
    send_bytes(at, ALL_NODES, packet, len, preload ? 0u : 5u);
}
static void write_request(uint32_t at, unsigned id, unsigned address, uint8_t value, unsigned spacing)
{
    uint8_t packet[32], params[] = {DXL_LOBYTE(address), DXL_HIBYTE(address), value};
    unsigned len = request(packet, (uint8_t)id, DXL_INST_WRITE, params, sizeof(params));
    send_bytes(at, ALL_NODES, packet, len, spacing);
}
static void imu_identity(void)
{
    setup(); use_fast = preload = false;
    uint8_t packet[32], expected[32];
    const uint8_t status[] = {DXL_ERR_NONE, DXL_LOBYTE(6040u), DXL_HIBYTE(6040u), 1u};
    const uint8_t read_model[] = {0u, 0u, 2u, 0u};
    node_t *imu = &nodes[0];
    unsigned len = request(packet, 1u, DXL_INST_PING, NULL, 0u);
    send_bytes(100u, ALL_NODES, packet, len, 5u);
    run_until(2000u);
    len = request(expected, 1u, DXL_INST_STATUS, status, sizeof(status));
    CHECK(imu->tx_count == 1u && imu->tx_length == len);
    CHECK(memcmp(imu->tx_copy, expected, len) == 0);
    len = request(packet, 1u, DXL_INST_READ, read_model, sizeof(read_model));
    send_bytes(now_us + 100u, ALL_NODES, packet, len, 5u);
    run_until(now_us + 2000u);
    len = request(expected, 1u, DXL_INST_STATUS, status, sizeof(status) - 1u);
    CHECK(imu->tx_count == 2u && imu->tx_length == len);
    CHECK(memcmp(imu->tx_copy, expected, len) == 0 && imu->writes == 0u);
    finish();
}
static void minimal(void)
{
    setup(); use_fast = preload = true;
    /* Missing followers must neither busy-wait nor eat an already queued write. */
    bulk(100u, 0u, false); write_request(100u, 1u, 100u, 0x5au, 0u);
    run_until(10000u); CHECK(nodes[0].writes == 1u); CHECK(nodes[0].data[100] == 0x5au); finish();
}
/* All indirect mappings are configured through real UART instruction writes.
 * Motor mappings deliberately precede the IMU mapping, matching host setup.
 */
static void configure_indirect(void)
{
    uint8_t packet[128], params[2u + SNAP_SIZE * 2u];
    params[0] = DXL_LOBYTE(INDIRECT_ADDR); params[1] = DXL_HIBYTE(INDIRECT_ADDR);
    for (unsigned i = 0; i < SNAP_SIZE; ++i) {
        params[2u + i*2u] = DXL_LOBYTE(SNAP_ADDR + i);
        params[3u + i*2u] = DXL_HIBYTE(SNAP_ADDR + i);
    }
    for (unsigned order = 0; order < NODES; ++order) {
        unsigned id = order == NODES - 1u ? 1u : order + 2u;
        unsigned len = request(packet, (uint8_t)id, DXL_INST_WRITE, params, sizeof(params));
        send_bytes(now_us + 100u, ALL_NODES, packet, len, preload ? 0u : 5u);
        run_until(now_us + 1500u);
        CHECK(nodes[id - 1u].writes == 1u);
        CHECK(nodes[id - 1u].map[SNAP_SIZE - 1u].target == SNAP_ADDR + SNAP_SIZE - 1u);
    }
}
static void load_matrix(unsigned position, bool fast, bool preloaded)
{
    setup(); use_fast = fast; preload = preloaded;
    configure_indirect();
    unsigned before = responses;
    for (unsigned frame = 0; frame < 25u; ++frame) {
        bulk(now_us + 100u, position, true);
        run_until(now_us + 20000u);
        CHECK(responses == before + frame + 1u);
        CHECK(now_us - last_publication_us < 4000u);
    }
    CHECK(nodes[0].wraps > 0u); CHECK(discarded == 0u);
    CHECK(bank.acquire_count > 0u);
    finish();
}
static void next_partial(void)
{
    setup(); use_fast = preload = true;
    uint8_t packet[32], params[] = {100u, 0u, 0x33u};
    unsigned len = request(packet, 1u, DXL_INST_WRITE, params, sizeof(params));
    bulk(100u, 0u, false);
    send_bytes(100u, ALL_NODES, packet, 1u, 0u);
    send_bytes(1300u, ALL_NODES, packet + 1u, len - 1u, 5u);
    run_until(12000u); CHECK(nodes[0].writes == 1u); CHECK(nodes[0].data[100] == 0x33u); finish();
}
static void during_call(void)
{
    setup(); use_fast = preload = true;
    uint8_t packet[32], params[] = {100u, 0u, 0x44u};
    unsigned len = request(packet, 1u, DXL_INST_WRITE, params, sizeof(params));
    send_bytes(100u, 1u, packet, len, 5u);
    advance(134u); hal_cost_us = 1u;
    service(&nodes[0]); hal_cost_us = 0u;
    CHECK(in_call_arrivals > 0u);
    run_until(10000u); CHECK(nodes[0].writes == 1u); finish();
}
static void corrupt_requests(void)
{
    setup(); use_fast = preload = false;
    uint8_t packet[32], params[] = {100u, 0u, 0x66u};
    unsigned len = request(packet, 1u, DXL_INST_WRITE, params, sizeof(params));
    CHECK(len >= 10u && len <= sizeof(packet));
    packet[len - 1u] ^= 1u; send_bytes(100u, ALL_NODES, packet, len, 5u);
    packet[len - 1u] ^= 1u;
    send_bytes(2000u, ALL_NODES, packet, len - 3u, 5u);
    run_until(30000u); CHECK(nodes[0].writes == 0u);
    write_request(now_us + 100u, 1u, 100u, 0x77u, 5u);
    run_until(now_us + 5000u); CHECK(nodes[0].writes == 1u); CHECK(nodes[0].data[100] == 0x77u); finish();
}
static void ring_overflow(void)
{
    setup(); use_fast = preload = false;
    uint8_t noise[700]; memset(noise, 0x55, sizeof(noise));
    send_bytes(100u, ALL_NODES, noise, sizeof(noise), 0u);
    run_until(5000u); CHECK(nodes[0].overflow == sizeof(noise) - RING_SIZE);
    CHECK(nodes[0].wraps > 0u);
    write_request(6000u, 1u, 100u, 0x88u, 5u);
    run_until(12000u); CHECK(nodes[0].writes == 1u); finish();
}
static void tx_faults(void)
{
    setup(); use_fast = preload = true;
    nodes[0].busy = true;
    enqueue((event_t){.at = 1000u, .kind = TX_DONE, .node = 0u});
    write_request(100u, 1u, 100u, 0x12u, 5u);
    run_until(500u); CHECK(nodes[0].writes == 0u);
    nodes[0].tx_fail = 1u;
    run_until(4000u); CHECK(nodes[0].writes == 1u); CHECK(nodes[0].tx_fail == 0u);
    write_request(5000u, 1u, 101u, 0x13u, 0u);
    run_until(10000u); CHECK(nodes[0].writes == 2u); CHECK(nodes[0].data[101] == 0x13u); finish();
}
static void response_faults(unsigned kind, bool fast)
{
    setup(); use_fast = fast; preload = false;
    if (kind == 0u) nodes[1].tx_delay = 1000u;
    if (kind == 1u) nodes[1].tx_drop = 1u;
    if (kind == 2u) nodes[1].tx_corrupt = 1u;
    if (kind == 3u) nodes[1].tx_truncate = 3u;
    bulk(100u, 7u, false); run_until(30000u);
    /* Missing/corrupted preceding responders may suppress this response. A
     * later healthy request must nevertheless be parsed after the timeout.
     */
    nodes[1].tx_delay = nodes[1].tx_drop = nodes[1].tx_corrupt = nodes[1].tx_truncate = 0u;
    unsigned before = responses;
    bulk(now_us + 100u, 7u, false); run_until(now_us + 20000u);
    CHECK(responses == before + 1u);
    write_request(now_us + 100u, 1u, 100u, 0x99u, 5u);
    run_until(now_us + 5000u); CHECK(nodes[0].writes == 1u); finish();
}
static void snapshot_tx_failure(void)
{
    setup(); use_fast = true; preload = false;
    run_until(10000u); nodes[0].tx_fail = 1u;
    bulk(now_us + 100u, 7u, false); run_until(now_us + 30000u);
    CHECK(nodes[0].tx_fail == 0u); CHECK(bank.hold_count == 0u);
    unsigned before = responses;
    bulk(now_us + 100u, 7u, false); run_until(now_us + 20000u);
    CHECK(responses == before + 1u); finish();
}
static void sliced_bulk(void)
{
    setup(); use_fast = false; preload = false;
    for (unsigned i = 0; i < NODES; ++i) {
        dxl_slave_set_dispatch_context(&nodes[i].slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
        dxl_slave_set_normal_status_build_budget(&nodes[i].slave, 16u);
    }
    configure_indirect();
    unsigned before = responses;
    bulk(now_us + 100u, 7u, true); run_until(now_us + 20000u);
    CHECK(responses == before + 1u); CHECK(bank.acquire_count > 0u);
    CHECK(nodes[0].slave.pending_status_step_count > 0u); finish();
}
static void sample_recovery(bool terminal, unsigned stall_us)
{
    setup(); use_fast = true; preload = false; batch_three = true; next_sample_us = 3000u;
    run_until(20000u);
    if (terminal) {
        imu_pipeline_fault_event_t event = {.mcu_time_us = now_us, .faults = IMU_FAULT_SELF_TEST};
        CHECK(imu_pipeline_report_fault_event(&pipeline, &event));
        CHECK(imu_pipeline_take_output(&pipeline, &output)); publish();
        CHECK(pipeline.health.state == IMU_HEALTH_FAILED);
    }
    /* Explicit synthetic foreground starvation while UART IRQs and 1 kHz
     * sensor events continue on the SAME clock. This is not MCU profiling.
     */
    stall_start = now_us; stall_end = now_us + stall_us;
    for (unsigned frame = 0; frame < 5u; ++frame) bulk(now_us + frame * 20000u + 100u, frame % 3u * 7u, false);
    run_until(stall_end + 10000u);
    CHECK(discarded > 0u);
    unsigned before = output.sequence;
    run_until(now_us + 90000u); CHECK(output.sequence > before + 20u);
    CHECK(resyncs > 0u); CHECK(!gap_pending);
    CHECK((output.latched_faults & IMU_FAULT_FIFO_GAP) != 0u);
    CHECK((output.active_faults & IMU_FAULT_FIFO_GAP) == 0u);
    if (terminal) { CHECK(pipeline.health.state == IMU_HEALTH_FAILED); CHECK(output.validity == 0u); }
    finish();
}
typedef void (*scenario_fn)(void);
static void fast_first(void) { load_matrix(0u, true, false); }
static void fast_middle(void) { load_matrix(7u, true, false); }
static void fast_last(void) { load_matrix(15u, true, false); }
static void bulk_first(void) { load_matrix(0u, false, false); }
static void bulk_middle(void) { load_matrix(7u, false, false); }
static void bulk_last(void) { load_matrix(15u, false, false); }
static void preloaded_fast(void) { load_matrix(7u, true, true); }
static void preloaded_bulk(void) { load_matrix(7u, false, true); }
static void fast_delayed(void) { response_faults(0u, true); }
static void fast_missing(void) { response_faults(1u, true); }
static void fast_corrupt(void) { response_faults(2u, true); }
static void fast_truncated(void) { response_faults(3u, true); }
static void bulk_delayed(void) { response_faults(0u, false); }
static void bulk_missing(void) { response_faults(1u, false); }
static void bulk_corrupt(void) { response_faults(2u, false); }
static void bulk_truncated(void) { response_faults(3u, false); }
static void recovery(void) { sample_recovery(false, 12000u); }
static void queue_recovery(void) { sample_recovery(false, 45000u); }
static void terminal(void) { sample_recovery(true, 12000u); }
static const struct { const char *name; scenario_fn run; } cases[] = {
    {"imu-identity", imu_identity},
    {"minimal", minimal}, {"next-partial", next_partial}, {"during-call", during_call},
    {"fast-first", fast_first}, {"fast-middle", fast_middle}, {"fast-last", fast_last},
    {"bulk-first", bulk_first}, {"bulk-middle", bulk_middle}, {"bulk-last", bulk_last},
    {"preloaded-fast", preloaded_fast}, {"preloaded-bulk", preloaded_bulk},
    {"sliced-bulk", sliced_bulk}, {"snapshot-tx-failure", snapshot_tx_failure},
    {"corrupt-requests", corrupt_requests}, {"ring-overflow", ring_overflow}, {"tx-faults", tx_faults},
    {"fast-delayed", fast_delayed}, {"fast-missing", fast_missing}, {"fast-corrupt", fast_corrupt},
    {"bulk-delayed", bulk_delayed}, {"bulk-missing", bulk_missing}, {"bulk-corrupt", bulk_corrupt},
    {"fast-truncated", fast_truncated}, {"bulk-truncated", bulk_truncated},
    {"sample-recovery", recovery}, {"queue-recovery", queue_recovery}, {"terminal-health", terminal},
};
int main(int argc, char **argv)
{
    const char *selected = "all"; scenario = "startup";
    setvbuf(stdout, NULL, _IOLBF, 0);
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--scenario") && i + 1 < argc) selected = argv[++i];
        else if (!strcmp(argv[i], "--trace") && i + 1 < argc) { trace = fopen(argv[++i], "w"); CHECK(trace != NULL); setvbuf(trace, NULL, _IOLBF, 0); }
        else { fprintf(stderr, "usage: %s [--scenario NAME|all] [--trace file.jsonl]\n", argv[0]); return 2; }
    }
    bool found = false;
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        if (strcmp(selected, "all") && strcmp(selected, cases[i].name)) continue;
        found = true; scenario = cases[i].name; cases[i].run();
    }
    if (!found) { fprintf(stderr, "unknown scenario: %s\n", selected); return 2; }
    if (trace) fclose(trace);
    return 0;
}
