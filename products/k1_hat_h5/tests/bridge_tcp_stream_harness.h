static int uart_busy;
#define LL_USART_IsActiveFlag_BUSY(x) uart_busy
/* Deterministic byte-level backends for the production bridge functions.
 * These model ownership and event ordering, not MCU or W5300 timing. */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "cyclo_dma_ring.h"

#define BRIDGE_NUM_CHANNELS 1
#define BRIDGE_RX_RING_SIZE 4096u
#define BRIDGE_RX_RING_MASK 4095u
#define BRIDGE_TX_CHUNK 8192u
#define BRIDGE_TCP_SERVICE_BYTES 1024u
#define BRIDGE_TCP_RESPONSE_WINDOW_MS 250u
#define BRIDGE_ASYNC_TX_PROGRESS_BUDGET 4
#define BRIDGE_PROTO_TCP 0
#define BRIDGE_PROTO_UDP 1
#define BRIDGE_TX_IDLE 0
#define BRIDGE_TX_DMA_ACTIVE 1
#define BRIDGE_TX_WAIT_TC 2
#define LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR 0
#define LL_DCACHE_COMMAND_CLEAN_BY_ADDR 1
#define SOCK_CLOSED 0
#define SOCK_INIT 1
#define SOCK_LISTEN 2
#define SOCK_SYNSENT 3
#define SOCK_SYNRECV 4
#define SOCK_ESTABLISHED 5
#define SOCK_CLOSE_WAIT 6
#define SOCK_FIN_WAIT 7
#define SOCK_CLOSING 8
#define SOCK_TIME_WAIT 9
#define SOCK_LAST_ACK 10
#define SOCK_UDP 11
#define Sn_MR_TCP 0
#define Sn_MR_UDP 1
#define SF_IO_NONBLOCK 0
#define SF_TCP_NODELAY 0
#define WIZNET_ASYNC_TX_WAIT_COMMAND 1
#define WIZNET_ASYNC_TX_WAIT_RESULT 2
#define WIZNET_ASYNC_TX_AMBIGUOUS 3
#define WIZNET_ASYNC_TX_POLL_PENDING 0
#define WIZNET_ASYNC_TX_POLL_COMPLETE 1
#define WIZNET_ASYNC_TX_POLL_AMBIGUOUS 2
#define WIZNET_ASYNC_TX_TCP 0
#define WIZNET_ASYNC_TX_UDP 1

typedef int wiznet_async_tx_protocol_t;
typedef int wiznet_async_tx_poll_result_t;
typedef int wiznet_async_tx_state_t;
typedef struct { int state; uint32_t backpressure_count; } core_t;
typedef struct { core_t core; } net_t;
typedef struct {
    uint32_t rx_produced_total, rx_consumed_total, rx_overflow;
    uint32_t rx_snapshot_recoveries, rx_dma_rearms, rs485_to_eth;
    uint32_t prof_wrapped_tx_busy, prof_udp_no_peer, prof_send_fail;
    uint32_t net_tx_backpressure, net_tx_success, net_tx_ambiguous;
    uint32_t tx_busy_skips, prof_recv_fail, eth_to_485, tx_deadline_ms;
    uint32_t udp_peer_conflicts;
    uint16_t rx_rd, udp_peer_port, port;
    uint8_t ch_idx, prof_active, proto, udp_peer_valid, sock, prev_sr;
    uint8_t tx_dma_busy, dma_tx_chan;
    int dma_tx, uart;
    uint8_t udp_peer_ip[4], rx_ring[BRIDGE_RX_RING_SIZE];
    uint8_t tx_buf[BRIDGE_TX_CHUNK];
} bridge_channel_t;
static bridge_channel_t bridge;
static cyclo_dma_ring_observer_t observer;
static net_t s_net_tx[1];
static uint8_t s_rx_snapshot_valid[1];
static uint8_t s_tcp_response_started[1], s_tcp_handoff_pending[1];
static uint8_t s_tcp_handoff_started[1];
static uint32_t s_tcp_response_start_ms[1], s_tcp_handoff_start_ms[1];
static uint16_t s_net_tx_staged_len[1];
static uint32_t s_net_tx_reported_backpressure[1], s_net_tx_start_cycle[1];
static uint8_t staging[BRIDGE_RX_RING_SIZE], *s_net_tx_bufs[1] = {staging};

#define STREAM_CAPACITY 32768u
typedef struct { uint8_t bytes[STREAM_CAPACITY]; uint32_t len; } stream_t;
static stream_t socket_input, uart_wire, peer_output[2];
static uint32_t socket_cursor, produced, now, dropped_rx;
static uint32_t uart_starts, sends, closes, recoveries;
static uint16_t recv_limit; /* A short recv need not match the RX count. */
static int state, dma_tc, usart_tc, poll_result, submit_ok, rx_stable;
static unsigned peer, pending_peer;
static uint8_t *pending_send, pending_snapshot[BRIDGE_RX_RING_SIZE];
static uint32_t pending_send_len, active_dma_len;
static uint8_t active_dma_snapshot[BRIDGE_TX_CHUNK];

static void append(stream_t *out, const uint8_t *bytes, uint32_t n)
{
    assert(out->len + n <= sizeof(out->bytes));
    memcpy(out->bytes + out->len, bytes, n);
    out->len += n;
}

static void check_ownership(void)
{
    if (active_dma_len) {
        assert(bridge.tx_dma_busy != BRIDGE_TX_IDLE);
        assert(memcmp(bridge.tx_buf, active_dma_snapshot, active_dma_len) == 0);
    }
    if (pending_send_len) {
        assert(pending_send == staging);
        assert(memcmp(pending_send, pending_snapshot, pending_send_len) == 0);
    }
}

static uint32_t HAL_GetTick(void) { return now; }
static uint32_t prof_now(void) { return now; }
static void prof_note_rx_first(bridge_channel_t *b) { (void)b; }
static void prof_begin(bridge_channel_t *b, uint32_t a, uint32_t c)
{ (void)b; (void)a; (void)c; }
static void prof_finish(bridge_channel_t *b, uint32_t a, uint32_t c)
{ (void)b; (void)a; (void)c; }
static uint32_t network_send_timeout_cycles(void) { return 1000u; }
static void wizsock_note_send_fail(uint8_t sock) { (void)sock; }
static void wizsock_note_recv_fail(uint8_t sock) { (void)sock; }
static void dcache_op_range(int command, void *p, uint32_t n)
{ (void)command; (void)p; (void)n; }

static cyclo_dma_ring_poll_result_t rx_dma_snapshot(bridge_channel_t *b,
    uint32_t *count, uint32_t *pending)
{
    return cyclo_dma_ring_poll(&observer, produced / BRIDGE_RX_RING_SIZE,
        (uint16_t)(produced & BRIDGE_RX_RING_MASK), BRIDGE_RX_RING_SIZE,
        b->rx_consumed_total, count, pending);
}

static void rx_dma_reset_and_drop(bridge_channel_t *b, uint8_t rearm)
{
    dropped_rx += produced - b->rx_consumed_total;
    produced = b->rx_produced_total = b->rx_consumed_total = b->rx_rd = 0;
    b->rx_dma_rearms += rearm;
    observer = (cyclo_dma_ring_observer_t){.initialized = true};
    s_rx_snapshot_valid[0] = 0;
}

static int tx_dma_has_error(bridge_channel_t *b) { (void)b; return 0; }
static void tx_dma_recover(bridge_channel_t *b, uint8_t timeout)
{
    (void)timeout;
    ++recoveries;
    b->tx_dma_busy = BRIDGE_TX_IDLE;
    active_dma_len = 0;
}
static int LL_DMA_IsActiveFlag_TC(int d, int c) { (void)d; (void)c; return dma_tc; }
static void LL_DMA_ClearFlag_TC(int d, int c) { (void)d; (void)c; dma_tc = 0; }
static void LL_DMA_DisableChannel(int d, int c) { (void)d; (void)c; }
static int LL_USART_IsActiveFlag_TC(int u) { (void)u; return usart_tc; }
static void LL_USART_ClearFlag_TC(int u) { (void)u; usart_tc = 0; }

static void prof_note_tx_done(bridge_channel_t *b)
{
    assert(active_dma_len > 0);
    assert(memcmp(b->tx_buf, active_dma_snapshot, active_dma_len) == 0);
    append(&uart_wire, b->tx_buf, active_dma_len);
    active_dma_len = 0;
}

static void tx_dma_start(bridge_channel_t *b, uint32_t n)
{
    assert(!active_dma_len && b->tx_dma_busy == BRIDGE_TX_IDLE);
    assert(n > 0 && n <= sizeof(b->tx_buf));
    memcpy(active_dma_snapshot, b->tx_buf, n);
    active_dma_len = n;
    b->tx_dma_busy = BRIDGE_TX_DMA_ACTIVE;
    /* Hardware completion/deadline are injected, not performance estimates. */
    b->tx_deadline_ms = now + 10000u;
    dma_tc = usart_tc = 0;
    ++uart_starts;
}

static int wiznet_async_tx_submit(core_t *c, int protocol, uint8_t *data,
    uint16_t n, const uint8_t *address, uint16_t port, uint32_t timeout)
{
    (void)timeout;
    assert(!pending_send_len);
    if (bridge.proto == BRIDGE_PROTO_UDP) {
        assert(protocol == WIZNET_ASYNC_TX_UDP);
        assert(address && memcmp(address, bridge.udp_peer_ip, 4) == 0);
        assert(port == bridge.udp_peer_port);
    } else {
        assert(protocol == WIZNET_ASYNC_TX_TCP && !address && !port);
    }
    if (!submit_ok) return 0;
    pending_send = data;
    pending_send_len = n;
    pending_peer = peer;
    memcpy(pending_snapshot, data, n);
    c->state = WIZNET_ASYNC_TX_WAIT_RESULT;
    ++sends;
    return 1;
}

static int wiznet_async_tx_poll_progress(core_t *c, int budget)
{
    (void)c;
    assert(budget == BRIDGE_ASYNC_TX_PROGRESS_BUDGET);
    check_ownership();
    if (poll_result == WIZNET_ASYNC_TX_POLL_COMPLETE) {
        append(&peer_output[pending_peer], pending_send, pending_send_len);
    }
    return poll_result;
}

static void wiznet_async_tx_reset(core_t *c)
{
    memset(c, 0, sizeof(*c));
    pending_send = NULL;
    pending_send_len = 0;
}

static int getSn_RX_RSR_bounded(uint8_t sock, uint32_t *n)
{ (void)sock; *n = socket_input.len - socket_cursor; return rx_stable; }
static uint32_t w5300_poll_rx_size(uint8_t sock)
{ uint32_t n; return getSn_RX_RSR_bounded(sock, &n) ? n : 0; }
static int32_t recv(uint8_t sock, uint8_t *buf, uint16_t n)
{
    (void)sock;
    assert(!active_dma_len);
    if (recv_limit && n > recv_limit) n = recv_limit;
    assert(n <= socket_input.len - socket_cursor);
    memcpy(buf, socket_input.bytes + socket_cursor, n);
    socket_cursor += n;
    return n;
}
static uint8_t getSn_SR(uint8_t sock) { (void)sock; return (uint8_t)state; }
static int socket(uint8_t sock, int mode, uint16_t port, int flags)
{ (void)mode; (void)port; (void)flags; state = SOCK_INIT; return sock; }
static int listen(uint8_t sock) { (void)sock; state = SOCK_LISTEN; return 0; }
static int close(uint8_t sock) { (void)sock; state = SOCK_CLOSED; ++closes; return 0; }
static int channel_apply_pending_socket_config(bridge_channel_t *b) { (void)b; return 0; }
static void channel_apply_pending_baud(bridge_channel_t *b) { (void)b; }
static int32_t recvfrom(uint8_t sock, uint8_t *buf, uint16_t len,
                        uint8_t *ip, uint16_t *port)
{
    ip[0] = 192; ip[1] = 168; ip[2] = 1; ip[3] = 9;
    *port = 12345;
    return recv(sock, buf, len);
}
