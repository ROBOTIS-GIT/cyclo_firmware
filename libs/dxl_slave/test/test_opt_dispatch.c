/* Exercise the lifetime of a validated Optimized request on the real parser.
 * The DMA simulation overwrites its bytes the moment the consumer releases them. */
#include "dxl_slave.h"
#include "test_utils.h"
#include "unity.h"
#include <string.h>

enum { ID = 7, ADDR = 64, WIDTH = 4, RING = 64 };
static dxl_slave_t slave;
static dxl_control_table_t ct;
static dxl_hal_t hal;
static uint8_t table[128], ring[RING], tx[32];
static uint16_t head, count, sent, sends, events, writes;
static uint32_t now, rx_end;
static const uint8_t plain[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 1, 2, 3, 4, 100, 0};
static const uint8_t stuffed[] = {DXL_FAST_SYNC_OPT_READ_WRITE, 0xff, 0xff, 0xfd, 5, 100, 0};
static const uint8_t *expected_params;

static unsigned marks, reads, arrivals;
static uint8_t last_id, last_instruction;
static uint16_t read_limit;

static void arrived(dxl_slave_t *s, uint8_t id, uint8_t instruction)
{
    (void)s;
    ++arrivals;
    last_id = id;
    last_instruction = instruction;
}

static void observe(dxl_hal_t *h, uint16_t event, uint16_t value, uint32_t aux)
{
    (void)h;
    (void)value;
    (void)aux;
    if (event == DXL_FAST_PROFILE_ENTER) ++marks;
}

static void direction(dxl_hal_t *h, dxl_dir_t dir) { (void)h; (void)dir; }
static uint16_t pending(dxl_hal_t *h) { (void)h; return count; }
static uint32_t clock_us(dxl_hal_t *h) { (void)h; return now; }
static bool timestamp(dxl_hal_t *h, uint32_t *end)
{
    (void)h;
    *end = rx_end;
    return true;
}

static uint16_t view(dxl_hal_t *h, uint16_t offset, const uint8_t **data, uint16_t n)
{
    (void)h;
    if (offset >= count) return 0;
    unsigned index = (head + offset) % RING;
    *data = ring + index;
    if (n > count - offset) n = count - offset;
    return n > RING - index ? RING - index : n;
}

static uint16_t peek(dxl_hal_t *h, uint16_t offset, uint8_t *data, uint16_t n)
{
    (void)h;
    if (offset >= count) return 0;
    if (n > count - offset) n = count - offset;
    for (unsigned i = 0; i < n; ++i) data[i] = ring[(head + offset + i) % RING];
    return n;
}

static bool consume(dxl_hal_t *h, uint16_t n)
{
    (void)h;
    if (n > count) return false;
    count -= n;
    while (n--) {
        ring[head] = 0xa5;
        head = (head + 1u) % RING;
    }
    return true;
}

static uint16_t read_rx(dxl_hal_t *h, uint8_t *data, uint16_t n)
{
    ++reads;
    if (n > read_limit) n = read_limit;
    n = peek(h, 0, data, n);
    return consume(h, n) ? n : 0u;
}

static uint16_t write_tx(dxl_hal_t *h, const uint8_t *data, uint16_t n)
{
    (void)h;
    if (n > sizeof(tx)) return 0;
    ++sends;
    memcpy(tx, data, n);
    sent = n;
    return n;
}

static void receive_event(dxl_slave_t *s, dxl_event_t event, const dxl_packet_t *packet)
{
    TEST_ASSERT_TRUE(packet == &s->rx_packet);
    TEST_ASSERT_EQUAL(DXL_EVENT_PACKET_BROADCAST, event);
    TEST_ASSERT_EQUAL(0u, writes);
    TEST_ASSERT_EQUAL(sizeof(plain), packet->param_length);
    TEST_ASSERT_EQUAL_MEMORY(expected_params, packet->data + DXL_PKT_PARAMETER0, sizeof(plain));
    ++events;
}

static void written(dxl_slave_t *s, uint16_t address, uint16_t length, void *user)
{
    (void)user;
    TEST_ASSERT_EQUAL(s->event_cb ? 1u : 0u, events);
    TEST_ASSERT_EQUAL(ADDR, address);
    TEST_ASSERT_EQUAL(WIDTH, length);
    TEST_ASSERT_EQUAL_MEMORY(expected_params + 1, table + ADDR, WIDTH);
    ++writes;
}

static dxl_dispatch_decision_t defer(dxl_slave_t *s, dxl_dispatch_context_t ctx,
                                     uint8_t id, uint8_t inst, const uint8_t *p,
                                     uint16_t len, uint16_t total, void *user)
{
    (void)s; (void)ctx; (void)id; (void)inst; (void)p; (void)len; (void)total; (void)user;
    return DXL_DISPATCH_DECISION_DEFER;
}

static void enqueue(const uint8_t *data, uint16_t n)
{
    TEST_ASSERT_TRUE(count + n <= RING);
    for (unsigned i = 0; i < n; ++i) ring[(head + count++) % RING] = data[i];
}

static uint16_t request(uint8_t *out, const uint8_t *params, uint16_t size)
{
    uint16_t n = test_build_instruction_packet(out, DXL_BROADCAST_ID,
                                               DXL_INST_FAST_SYNC_OPT, params, size);
    n = dxl_add_stuffing(out, n);
    uint16_t crc = dxl_crc16_calc(0, out, n - 2u);
    out[n - 2] = DXL_LOBYTE(crc);
    out[n - 1] = DXL_HIBYTE(crc);
    return n;
}

void setUp(void)
{
    memset(table, 0, sizeof(table));
    head = count = sends = sent = events = writes = 0;
    rx_end = now = 0;
    dxl_hal_init_struct(&hal);
    marks = reads = arrivals = 0;
    read_limit = RING;
    hal.profile_mark = observe;
    hal.set_direction = direction;
    hal.get_time_us = clock_us;
    hal.rx_end_time_us = timestamp;
    hal.available = hal.rx_pending = pending;
    hal.read = read_rx;
    hal.write = hal.write_stream = write_tx;
    hal.rx_view = view;
    hal.rx_peek = peek;
    hal.rx_consume = consume;
    TEST_ASSERT_TRUE(dxl_slave_init(&slave, ID, 1, 1));
    TEST_ASSERT_TRUE(dxl_ct_init(&ct, table, sizeof(table)));
    TEST_ASSERT_TRUE(dxl_slave_attach_hal(&slave, &hal));
    TEST_ASSERT_TRUE(dxl_slave_attach_control_table(&slave, &ct));
    uint8_t setup[] = {DXL_FAST_SYNC_OPT_CONFIG_READ, ADDR, 0, WIDTH, 0, ID};
    uint8_t packet[32];
    for (unsigned i = 0; i < 2; ++i) {
        if (i) setup[0] = DXL_FAST_SYNC_OPT_CONFIG_WRITE;
        enqueue(packet, request(packet, setup, sizeof(setup)));
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, RING));
        TEST_ASSERT_EQUAL(12u, sent);
        sent = 0;
    }
    TEST_ASSERT_TRUE(slave.opt_read_configured && slave.opt_write_configured);
#if defined(DXL_ENABLE_PROFILE_MARKS) && !DXL_ENABLE_PROFILE_MARKS
    TEST_ASSERT_EQUAL(0, marks);
#else
    TEST_ASSERT_EQUAL(2, marks);
#endif
    sends = 0;
    slave.request_cb = arrived;
    dxl_slave_set_fast_callbacks(&slave, NULL, written, NULL);
}

void tearDown(void) { dxl_slave_deinit(&slave); }

static void exercise(const uint8_t *params, uint16_t split, bool with_event,
                     bool replay, bool stream)
{
    uint8_t packet[32];
    uint16_t n = request(packet, params, sizeof(plain));
    expected_params = params;
    if (with_event) dxl_slave_set_event_callback(&slave, receive_event, NULL);
    if (replay) {
        dxl_slave_set_dispatch_policy(&slave, defer, NULL);
        dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
    }
    rx_end = UINT32_MAX - 49u; /* 100 us return delay wraps to 50 */
    now = 3;
    if (stream) {
        for (uint16_t i = 0; i < n; ++i) {
            enqueue(packet + i, 1);
            TEST_ASSERT_EQUAL(1, dxl_slave_process_streaming(&slave, 1));
        }
    } else {
        head = split ? RING - split : 0;
        enqueue(packet, n);
        uint16_t used = 0;
        dxl_fast_result_t result = dxl_slave_process_fast_counted(&slave, RING, &used);
        if (params == stuffed) {
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_FALLBACK, result);
            TEST_ASSERT_EQUAL(0, used);
            TEST_ASSERT_EQUAL(n, dxl_slave_process_streaming(&slave, n));
        } else {
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, result);
            TEST_ASSERT_EQUAL(n, used);
        }
    }
    TEST_ASSERT_EQUAL(0, count);
    TEST_ASSERT_EQUAL(1, arrivals);
    TEST_ASSERT_EQUAL(DXL_BROADCAST_ID, last_id);
    TEST_ASSERT_EQUAL(DXL_INST_FAST_SYNC_OPT, last_instruction);
    if (replay) {
        TEST_ASSERT_TRUE(dxl_slave_has_deferred_instruction(&slave));
        TEST_ASSERT_EQUAL(0, events + writes + sends);
        memset(slave.rx_packet.data, 0xcc, sizeof(slave.rx_packet.data));
        rx_end = now = 30;
        TEST_ASSERT_TRUE(dxl_slave_process_deferred_instruction(&slave));
        TEST_ASSERT_FALSE(dxl_slave_has_deferred_instruction(&slave));
    }
    TEST_ASSERT_EQUAL(1, arrivals);
    TEST_ASSERT_EQUAL(1, writes);
    TEST_ASSERT_EQUAL(with_event ? 1 : 0, events);
    memset(slave.rx_packet.data, 0xee, sizeof(slave.rx_packet.data));
    memset(slave.deferred_instruction, 0xdd, sizeof(slave.deferred_instruction));
    now = 49;
    dxl_slave_process_deferred_response_streaming(&slave, 0);
    TEST_ASSERT_EQUAL(0, sends);
    table[ADDR + 3] = 0x42;
    now = 50;
    dxl_slave_process_deferred_response_streaming(&slave, 0);
    uint8_t expected[] = {0xff, 0xff, 0xfd, 0, DXL_BROADCAST_ID, 9, 0,
                          DXL_INST_STATUS, 0, ID, params[1], params[2], params[3], 0x42, 0, 0};
    uint16_t crc = dxl_crc16_calc(0, expected, sizeof(expected) - 2u);
    expected[14] = DXL_LOBYTE(crc);
    expected[15] = DXL_HIBYTE(crc);
    TEST_ASSERT_EQUAL(1, sends);
    TEST_ASSERT_EQUAL(sizeof(expected), sent);
    TEST_ASSERT_EQUAL_MEMORY(expected, tx, sizeof(expected));
}

static void dispatch_matrix(void)
{
    for (unsigned mode = 0; mode < 4; ++mode) {
        for (unsigned encoding = 0; encoding < 2; ++encoding) {
            const uint8_t *params = encoding ? stuffed : plain;
            uint8_t packet[32];
            uint16_t n = request(packet, params, sizeof(plain));
            for (uint16_t i = 0; i <= n; ++i) {
                tearDown();
                setUp();
                exercise(params, i, mode & 1u, mode & 2u, i == n);
                if (Unity.test_failed) {
                    printf("mode=%u stuffed=%u split=%u\n", mode, encoding, i);
                    return;
                }
            }
        }
    }
}

static bool invalidate_window(dxl_hal_t *h, uint16_t n)
{
    (void)h;
    (void)n;
    /* Another DMA lap left a different stream at the same ring position. */
    memset(ring, 0, sizeof(ring));
    count = 0;
    return false;
}

static void expired_window_never_dispatches(void)
{
    uint8_t packet[32];
    const uint32_t packets = slave.rx_packet_count;
    hal.rx_consume = invalidate_window;
    for (unsigned kind = 0; kind < 4; ++kind) {
        uint16_t n = kind < 2 ? request(packet, plain, sizeof(plain)) :
            test_build_instruction_packet(packet, kind == 2 ? ID : ID + 1,
                                          DXL_INST_PING, NULL, 0u);
        if (kind == 2) packet[n - 1] ^= 1u; /* No spurious CRC response. */
        head = kind == 1 ? RING - 9 : 0;
        enqueue(packet, n);
        uint16_t used = UINT16_MAX;
        TEST_ASSERT_EQUAL(DXL_FAST_RESULT_WAITING,
                          dxl_slave_process_fast_counted(&slave, RING, &used));
        TEST_ASSERT_EQUAL(0, used);
        TEST_ASSERT_EQUAL(0, arrivals + writes + sends + count);
        TEST_ASSERT_EQUAL(packets, slave.rx_packet_count);
        TEST_ASSERT_FALSE(dxl_slave_has_pending_status(&slave));
    }
    hal.rx_consume = consume;
    exercise(plain, 0, true, false, false);
}

static void bad_crc_then_valid(void)
{
    uint8_t packet[32];
    uint16_t n = request(packet, plain, sizeof(plain));
    packet[n - 1] ^= 1;
    enqueue(packet, n);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_ERROR, dxl_slave_process_fast(&slave, RING));
    TEST_ASSERT_EQUAL(0, count + writes + sends);
    TEST_ASSERT_EQUAL(DXL_RX_ERROR_FAST_CRC, slave.last_rx_error_reason);
    /* consume() has already replaced the frame with 0xa5. */
    TEST_ASSERT_EQUAL_UINT32(0x00fdffffu, slave.last_rx_error_detail2);
    TEST_ASSERT_EQUAL_UINT32(DXL_MAKEDWORD(DXL_MAKEWORD(packet[4], packet[5]),
                                          DXL_MAKEWORD(packet[6], packet[7])),
                             slave.last_rx_error_detail3);
    exercise(plain, 0, true, false, false);
}

static void ping_event(dxl_slave_t *s, dxl_event_t e, const dxl_packet_t *p)
{
    TEST_ASSERT_TRUE(p == &s->rx_packet);
    TEST_ASSERT_EQUAL(DXL_INST_PING, p->data[DXL_PKT_INSTRUCTION]);
    TEST_ASSERT_EQUAL(events ? DXL_EVENT_PING_REQUEST : DXL_EVENT_PACKET_RECEIVED, e);
    ++events;
}

static void ping_arrival_and_event_order(void)
{
    uint8_t packet[32];
    uint16_t n = test_build_instruction_packet(packet, ID, DXL_INST_PING, NULL, 0u);
    dxl_slave_set_event_callback(&slave, ping_event, NULL);
    for (unsigned i = 0; i < 3; ++i) {
        events = 0;
        enqueue(packet, n);
        if (i == 0u) {
            TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, RING));
        } else {
            if (i == 2u) hal.rx_peek = NULL;
            TEST_ASSERT_EQUAL(n, dxl_slave_process_streaming(&slave, 0));
        }
        TEST_ASSERT_EQUAL(i + 1, arrivals);
        TEST_ASSERT_EQUAL(i + 1, sends);
        TEST_ASSERT_EQUAL(ID, last_id);
        TEST_ASSERT_EQUAL(DXL_INST_PING, last_instruction);
        TEST_ASSERT_EQUAL(2, events);
    }
}

static void only_valid_requests_mark_master_activity(void)
{
    uint8_t packet[32];
    uint16_t n = test_build_instruction_packet(packet, ID + 1, DXL_INST_PING, NULL, 0);
    enqueue(packet, n);
    n = test_build_instruction_packet(packet, ID, DXL_INST_STATUS, NULL, 0);
    enqueue(packet, n);
    n = test_build_instruction_packet(packet, ID, DXL_INST_PING, NULL, 0);
    packet[n-1] ^= 1u;
    enqueue(packet, n);
    TEST_ASSERT_EQUAL(3u * n, dxl_slave_process_streaming(&slave, 0));
    TEST_ASSERT_EQUAL(0, arrivals);

    /* A valid broadcast is master activity even when this ID has no slot. */
    uint8_t params[] = {ADDR, 0, WIDTH, 0, ID + 1};
    n = test_build_instruction_packet(packet, DXL_BROADCAST_ID, DXL_INST_SYNC_READ,
                                      params, sizeof(params));
    enqueue(packet, n);
    TEST_ASSERT_EQUAL(DXL_FAST_RESULT_HANDLED, dxl_slave_process_fast(&slave, RING));
    TEST_ASSERT_EQUAL(1, arrivals);
    TEST_ASSERT_EQUAL(DXL_BROADCAST_ID, last_id);
    TEST_ASSERT_EQUAL(DXL_INST_SYNC_READ, last_instruction);
}

static void stream_never_reads_past_frame_or_budget(void)
{
    uint8_t packet[32];
    uint16_t n = test_build_instruction_packet(packet, ID, DXL_INST_PING, NULL, 0);
    hal.rx_view = NULL;
    hal.rx_peek = NULL;
    hal.rx_consume = NULL;
    head = RING - 3;
    enqueue(packet, n);
    enqueue(packet, n);
    read_limit = 0;  /* HAL lost availability between snapshot and read. */
    TEST_ASSERT_EQUAL(0, dxl_slave_process_streaming(&slave, 0));
    TEST_ASSERT_EQUAL(1, reads);
    TEST_ASSERT_EQUAL(2u * n, count);
    read_limit = RING;
    reads = 0;
    TEST_ASSERT_EQUAL(n, dxl_slave_process_streaming(&slave, n));
    TEST_ASSERT_EQUAL(2, reads);
    TEST_ASSERT_EQUAL(n, count);
    TEST_ASSERT_EQUAL(1, arrivals);
    TEST_ASSERT_EQUAL(1, sends);
    read_limit = 3;
    TEST_ASSERT_EQUAL(n - 1, dxl_slave_process_streaming(&slave, n - 1));
    TEST_ASSERT_EQUAL(1, count);
    TEST_ASSERT_EQUAL(1, arrivals);
    TEST_ASSERT_EQUAL(1, dxl_slave_process_streaming(&slave, 0));
    TEST_ASSERT_EQUAL(2, arrivals);
    TEST_ASSERT_EQUAL(2, sends);
}

static void stream_resync_all_splits(void)
{
    uint8_t packet[32];
    uint16_t n = test_build_instruction_packet(packet, ID, DXL_INST_PING, NULL, 0);
    const uint8_t junk[] = {0xff, 0xff, 0xfd, 0, ID, 0xff, 0xff, 8, 0xff, 0xff, 0xff};
    for (uint16_t split = 1; split < n; ++split) {
        enqueue(junk, sizeof(junk));
        enqueue(packet, n);
        TEST_ASSERT_EQUAL(sizeof(junk) + split, dxl_slave_process_streaming(&slave, sizeof(junk) + split));
        TEST_ASSERT_EQUAL(n - split, dxl_slave_process_streaming(&slave, 0));
        TEST_ASSERT_EQUAL(split, arrivals);
        TEST_ASSERT_EQUAL(split, sends);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(dispatch_matrix);
    RUN_TEST(expired_window_never_dispatches);
    RUN_TEST(bad_crc_then_valid);
    RUN_TEST(ping_arrival_and_event_order);
    RUN_TEST(only_valid_requests_mark_master_activity);
    RUN_TEST(stream_never_reads_past_frame_or_budget);
    RUN_TEST(stream_resync_all_splits);
    return UNITY_END();
}
