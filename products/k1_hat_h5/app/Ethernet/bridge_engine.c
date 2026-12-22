/* Six W5300 sockets share one UART/DMA forwarding engine. */
#include "bridge_engine.h"
#include "net_app.h"
#include "gpdma.h"
/* Capture only software observation points; never claim physical wire edges. */
#if K1_HAT_DETAILED_PROFILING
#define TRACE_NOTE(bc, event, value, pos) do { \
    if (bridge_timing_trace_active) { \
        bridge_timing_trace_note(DWT->CYCCNT, HAL_GetTick(), \
            (bc)->ch_idx, (event), (value), (pos)); \
    } \
} while (0)
#define TRACE_POLL() do { \
    if (bridge_timing_trace_active) { \
        bridge_timing_trace_poll(DWT->CYCCNT, HAL_GetTick()); \
    } \
} while (0)
#define TRACE_CONTEXT() do { \
    if (bridge_timing_trace_active) { \
        bridge_timing_trace_stop(DWT->CYCCNT, HAL_GetTick(), BT_CONTEXT); \
    } \
} while (0)
#else
#define TRACE_NOTE(bc, event, value, pos) ((void)0)
#define TRACE_POLL() ((void)0)
#define TRACE_CONTEXT() ((void)0)
#endif
#include "cyclo_dma_ring.h"
#include "hub_settings.h"
#include "cyclo_dxl_baud.h"
#include "dcache.h"
#include "wiznet_async_tx_w5300.h"
#include "hat_transport_timing.h"

#include "main.h"
#include "wizchip_conf.h"
#include "w5300.h"
#include "socket.h"

#include "stm32h5xx_ll_bus.h"
#include "stm32h5xx_ll_dcache.h"
#include "stm32h5xx_ll_dma.h"
#include "stm32h5xx_ll_usart.h"

#include <string.h>
#include <stdint.h>


#define BRIDGE_RX_RING_MASK     (BRIDGE_RX_RING_SIZE - 1u)

/* DCACHE1 cache-line size on STM32H5 is 32 bytes. Both DMA buffers
 * MUST be aligned to one cache line so per-address invalidate/clean
 * only touches our own data and never half-flushes adjacent variables. */
#define DCACHE_LINE_SIZE        32u

/* Single drain budget per channel per main-loop tick. Must remain
 * <= BRIDGE_TX_BUF_SIZE so the W5300 -> UART copy fits in one TX buf. */
#define BRIDGE_TX_CHUNK         BRIDGE_TX_BUF_SIZE
/* Cap UART -> TCP staging work; request DMA chunks and UDP stay unchanged. */
#define BRIDGE_TCP_SERVICE_BYTES 1024u
_Static_assert(BRIDGE_TCP_SERVICE_BYTES <= BRIDGE_TX_BUF_SIZE &&
               BRIDGE_TCP_SERVICE_BYTES <= BRIDGE_RX_RING_SIZE,
               "TCP service slice exceeds staging capacity");
#define BRIDGE_NET_TX_BUF_SIZE  BRIDGE_RX_RING_SIZE
#define BRIDGE_ASYNC_TX_GUARD_US 1000u
#define BRIDGE_ASYNC_TX_PROGRESS_BUDGET 4u
/* Raw streams have no response framing. This is a fixed response window,
 * not an idle detector; applications needing longer responses must tune it. */
#define BRIDGE_TCP_RESPONSE_WINDOW_MS 250u

#define BRIDGE_TX_IDLE          0u
#define BRIDGE_TX_DMA_ACTIVE    1u
#define BRIDGE_TX_WAIT_TC       2u

_Static_assert(BRIDGE_PROFILE_BASE_ADDR + BRIDGE_PROFILE_SIZE <= 640u,
               "bridge profile overlaps H5 fault-log control table");
#define BRIDGE_TX_GUARD_MS      2u


/* ------------------------------------------------------------------ */
/* Per-channel static buffers                                          */
/* ------------------------------------------------------------------ */
/* GPDMA RX writes one byte at a time into the ring; CPU reads via the
 * D-Cache and invalidates per consumed range. The TX buffer is the
 * inverse: CPU writes via the cache, GPDMA reads from RAM, so we
 * clean the buffer before each TX kickoff. */
#define BRIDGE_BUF_DEFINE(idx)                                                  \
    static uint8_t  s_rx_ring_##idx[BRIDGE_RX_RING_SIZE]                        \
                    __attribute__((aligned(DCACHE_LINE_SIZE)));                 \
    static uint8_t  s_tx_buf_##idx [BRIDGE_TX_BUF_SIZE]                         \
                    __attribute__((aligned(DCACHE_LINE_SIZE)));                 \
    static uint8_t  s_net_tx_buf_##idx[BRIDGE_NET_TX_BUF_SIZE]                  \
                    __attribute__((aligned(DCACHE_LINE_SIZE)));                 \
    static LL_DMA_LinkNodeTypeDef s_rx_node_##idx;

BRIDGE_BUF_DEFINE(0)
BRIDGE_BUF_DEFINE(1)
BRIDGE_BUF_DEFINE(2)
BRIDGE_BUF_DEFINE(3)
BRIDGE_BUF_DEFINE(4)
BRIDGE_BUF_DEFINE(5)

static uint8_t *const s_net_tx_bufs[BRIDGE_NUM_CHANNELS] = {
    s_net_tx_buf_0, s_net_tx_buf_1, s_net_tx_buf_2,
    s_net_tx_buf_3, s_net_tx_buf_4, s_net_tx_buf_5,
};
static cyclo_dma_ring_observer_t s_rx_observers[BRIDGE_NUM_CHANNELS];
static uint8_t s_rx_snapshot_valid[BRIDGE_NUM_CHANNELS];
static wiznet_async_tx_w5300_t s_net_tx[BRIDGE_NUM_CHANNELS];
static uint16_t s_net_tx_staged_len[BRIDGE_NUM_CHANNELS];
static uint32_t s_net_tx_reported_backpressure[BRIDGE_NUM_CHANNELS];
static uint32_t s_net_tx_start_cycle[BRIDGE_NUM_CHANNELS];
static uint8_t s_tcp_response_started[BRIDGE_NUM_CHANNELS];
static uint32_t s_tcp_response_start_ms[BRIDGE_NUM_CHANNELS];
static uint8_t s_tcp_handoff_pending[BRIDGE_NUM_CHANNELS];
static uint8_t s_tcp_handoff_started[BRIDGE_NUM_CHANNELS];
static uint32_t s_tcp_handoff_start_ms[BRIDGE_NUM_CHANNELS];
/* ------------------------------------------------------------------ */
/* Channel descriptor table                                            */
/* ------------------------------------------------------------------
 * Mapping (BCM20_A03_E001_REV03 sheet 7):
 *   ch0 / sock0 / UART9  / GPDMA1 ch2 RX / ch3 TX
 *   ch1 / sock1 / USART3 / GPDMA1 ch4 RX / ch5 TX
 *   ch2 / sock2 / UART4  / GPDMA2 ch4 RX / ch5 TX
 *   ch3 / sock3 / UART5  / GPDMA2 ch0 RX / ch1 TX
 *   ch4 / sock4 / USART6 / GPDMA2 ch2 RX / ch3 TX  (IMU/RS4855)
 *
 *   ch5 / sock5 / UART7 / GPDMA1 ch1 RX / ch6 TX (direct UART, no DE)
 *
 * GPDMA channel choices match what CubeMX already programs in
 * Core/Src/usart.c::MX_*_Init for each UART, so the only engine-side
 * work at init is to (a) overwrite the stack-local link node CubeMX
 * leaves dangling and (b) re-arm the channel with our static node.
 */
bridge_channel_t g_bridges[BRIDGE_NUM_CHANNELS] = {
    /* ch0 - DXL1 - UART9 - sock0 */
    {
        .ch_idx           = 0,
        .sock             = 0,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 0u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 0u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 0u,
        .uart             = UART9,
        .dma_rx           = GPDMA1,
        .dma_rx_chan      = LL_DMA_CHANNEL_2,
        .dma_rx_request   = LL_GPDMA1_REQUEST_UART9_RX,
        .dma_tx           = GPDMA1,
        .dma_tx_chan      = LL_DMA_CHANNEL_3,
        .dma_tx_request   = LL_GPDMA1_REQUEST_UART9_TX,
        .rx_ring          = s_rx_ring_0,
        .rx_node          = &s_rx_node_0,
        .tx_buf           = s_tx_buf_0,
    },
    /* ch1 - DXL2 - USART3 - sock1 */
    {
        .ch_idx           = 1,
        .sock             = 1,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 1u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 2u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 1u,
        .uart             = USART3,
        .dma_rx           = GPDMA1,
        .dma_rx_chan      = LL_DMA_CHANNEL_4,
        .dma_rx_request   = LL_GPDMA1_REQUEST_USART3_RX,
        .dma_tx           = GPDMA1,
        .dma_tx_chan      = LL_DMA_CHANNEL_5,
        .dma_tx_request   = LL_GPDMA1_REQUEST_USART3_TX,
        .rx_ring          = s_rx_ring_1,
        .rx_node          = &s_rx_node_1,
        .tx_buf           = s_tx_buf_1,
    },
    /* ch2 - DXL3 - UART4 - sock2 */
    {
        .ch_idx           = 2,
        .sock             = 2,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 2u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 4u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 2u,
        .uart             = UART4,
        .dma_rx           = GPDMA2,
        .dma_rx_chan      = LL_DMA_CHANNEL_4,
        .dma_rx_request   = LL_GPDMA2_REQUEST_UART4_RX,
        .dma_tx           = GPDMA2,
        .dma_tx_chan      = LL_DMA_CHANNEL_5,
        .dma_tx_request   = LL_GPDMA2_REQUEST_UART4_TX,
        .rx_ring          = s_rx_ring_2,
        .rx_node          = &s_rx_node_2,
        .tx_buf           = s_tx_buf_2,
    },
    /* ch3 - DXL4 - UART5 - sock3 */
    {
        .ch_idx           = 3,
        .sock             = 3,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 3u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 6u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 3u,
        .uart             = UART5,
        .dma_rx           = GPDMA2,
        .dma_rx_chan      = LL_DMA_CHANNEL_0,
        .dma_rx_request   = LL_GPDMA2_REQUEST_UART5_RX,
        .dma_tx           = GPDMA2,
        .dma_tx_chan      = LL_DMA_CHANNEL_1,
        .dma_tx_request   = LL_GPDMA2_REQUEST_UART5_TX,
        .rx_ring          = s_rx_ring_3,
        .rx_node          = &s_rx_node_3,
        .tx_buf           = s_tx_buf_3,
    },
    /* ch4 - RS485/IMU5 - USART6 - sock4 */
    {
        .ch_idx           = 4,
        .sock             = 4,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 4u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 8u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 4u,
        .uart             = USART6,
        .dma_rx           = GPDMA2,
        .dma_rx_chan      = LL_DMA_CHANNEL_2,
        .dma_rx_request   = LL_GPDMA2_REQUEST_USART6_RX,
        .dma_tx           = GPDMA2,
        .dma_tx_chan      = LL_DMA_CHANNEL_3,
        .dma_tx_request   = LL_GPDMA2_REQUEST_USART6_TX,
        .rx_ring          = s_rx_ring_4,
        .rx_node          = &s_rx_node_4,
        .tx_buf           = s_tx_buf_4,
    },
    /* ch5 - UART7 - sock5 */
    {
        .ch_idx           = 5,
        .sock             = 5,
        .ctbl_proto_addr  = BRIDGE_CTBL_PROTO_BASE + 5u,
        .ctbl_port_addr   = BRIDGE_CTBL_PORT_BASE  + 10u,
        .ctbl_baud_addr   = BRIDGE_CTBL_BAUD_BASE  + 5u,
        .uart             = UART7,
        .dma_rx           = GPDMA1,
        .dma_rx_chan      = LL_DMA_CHANNEL_1,
        .dma_rx_request   = LL_GPDMA1_REQUEST_UART7_RX,
        .dma_tx           = GPDMA1,
        .dma_tx_chan      = LL_DMA_CHANNEL_6,
        .dma_tx_request   = LL_GPDMA1_REQUEST_UART7_TX,
        .rx_ring          = s_rx_ring_5,
        .rx_node          = &s_rx_node_5,
        .tx_buf           = s_tx_buf_5,
    },
};

static uint8_t g_service_start;
static uint8_t g_initialised;
static uint8_t g_usb_debug_active;
/* RX cursors index the compact selection, not the physical UART array. */
static bridge_channel_t *usb_channels[BRIDGE_NUM_CHANNELS];
static uint8_t usb_count;
static uint8_t usb_mask;
static int8_t g_broadcast_rx_source = -1;
static uint8_t g_broadcast_rx_round_robin;
static uint8_t g_broadcast_quiet_started;
static uint32_t g_broadcast_quiet_since;
static uint32_t g_broadcast_tx_error;

static bridge_diag_progress_t s_diag[BRIDGE_NUM_CHANNELS];
static bridge_diag_snapshot_t s_diag_first[BRIDGE_NUM_CHANNELS];
static bridge_diag_snapshot_t s_diag_view[BRIDGE_NUM_CHANNELS * 2u];
static uint32_t s_diag_boot_id, s_diag_sequence, s_diag_generation, s_diag_view_ms, s_diag_cookie;
static void diag_capture(bridge_channel_t *bc, uint32_t reason);
static void diag_note(bridge_channel_t *bc, uint8_t stage, uint32_t bytes)
{
    bridge_diag_stage_t *value = &s_diag[bc->ch_idx].stage[stage];
    value->count++;
    value->bytes += bytes;
    value->last_ms = HAL_GetTick();
    TRACE_NOTE(bc, (uint8_t)(stage + 1u), bytes,
        (stage == BD_RX) ? bc->rx_produced_total + bytes :
        (stage == BD_NET_SUBMIT) ? bc->rx_consumed_total + bytes :
        (stage == BD_NET_DONE) ? bc->rx_consumed_total : bc->rx_produced_total);
}


/* ------------------------------------------------------------------ */
/* Lightweight profiler                                                */
/* ------------------------------------------------------------------ */
static inline uint32_t prof_now(void)
{
    return K1_HAT_DETAILED_PROFILING ? DWT->CYCCNT : 0u;
}

static inline uint16_t prof_cycles_to_us_sat(uint32_t cycles)
{
    uint32_t us = cycles / HAT_CYCLES_PER_US;
    return (us > 0xFFFFu) ? 0xFFFFu : (uint16_t)us;
}

static inline uint16_t prof_avg_us_sat(uint64_t sum, uint32_t count)
{
    if (count == 0u) {
        return 0u;
    }
    uint64_t cycles = sum / count;
    uint64_t us = cycles / HAT_CYCLES_PER_US;
    return (us > 0xFFFFu) ? 0xFFFFu : (uint16_t)us;
}

static inline void prof_accum(uint64_t *sum, uint32_t *max, uint32_t value)
{
    *sum += value;
    if (value > *max) {
        *max = value;
    }
}

static inline uint16_t rx_wr_idx(const bridge_channel_t *bc);
static void rx_dma_clear_flags(bridge_channel_t *bc);
static uint32_t rx_ring_poll(bridge_channel_t *bc);
static void rx_dma_reset_and_drop(bridge_channel_t *bc, uint8_t count_rearm);
static uint32_t socket_rx_pending(const bridge_channel_t *bc);
static uint8_t socket_rx_is_stably_empty(const bridge_channel_t *bc);

static void prof_begin(bridge_channel_t *bc, uint32_t eth_rx_cycle,
                       uint32_t recv_cycles)
{
    if (!K1_HAT_DETAILED_PROFILING) {
        return;
    }
    if (bc->prof_active) {
        bc->prof_active_overwrite++;
    }
    bc->prof_active = 1u;
    bc->prof_eth_rx_cycle = eth_rx_cycle;
    bc->prof_tx_start_cycle = 0u;
    bc->prof_tx_done_cycle = 0u;
    bc->prof_rx_first_cycle = 0u;
    bc->prof_recv_cycles = recv_cycles;
}

static void prof_note_tx_start(bridge_channel_t *bc)
{
    if (!K1_HAT_DETAILED_PROFILING) {
        return;
    }
    if (bc->prof_active && bc->prof_tx_start_cycle == 0u) {
        bc->prof_tx_start_cycle = prof_now();
    }
}

static void prof_note_tx_done(bridge_channel_t *bc)
{
    if (!K1_HAT_DETAILED_PROFILING) {
        return;
    }
    if (bc->prof_active && bc->prof_tx_done_cycle == 0u) {
        bc->prof_tx_done_cycle = prof_now();
    }
}

static void prof_note_rx_first(bridge_channel_t *bc)
{
    if (!K1_HAT_DETAILED_PROFILING) {
        return;
    }
    if (bc->prof_active && bc->prof_rx_first_cycle == 0u) {
        bc->prof_rx_first_cycle = prof_now();
    }
}

static void prof_finish(bridge_channel_t *bc, uint32_t eth_tx_cycle,
                        uint32_t send_cycles)
{
    if (!K1_HAT_DETAILED_PROFILING) {
        return;
    }
    if (!bc->prof_active) {
        return;
    }

    uint32_t eth_to_tx = 0u;
    uint32_t tx_wire = 0u;
    uint32_t wait_resp = 0u;
    uint32_t rx_to_eth = 0u;
    uint32_t total = eth_tx_cycle - bc->prof_eth_rx_cycle;

    if (bc->prof_tx_start_cycle != 0u) {
        eth_to_tx = bc->prof_tx_start_cycle - bc->prof_eth_rx_cycle;
    }
    if (bc->prof_tx_start_cycle != 0u && bc->prof_tx_done_cycle != 0u) {
        tx_wire = bc->prof_tx_done_cycle - bc->prof_tx_start_cycle;
    }
    if (bc->prof_tx_done_cycle != 0u && bc->prof_rx_first_cycle != 0u) {
        wait_resp = bc->prof_rx_first_cycle - bc->prof_tx_done_cycle;
    } else if (bc->prof_tx_start_cycle != 0u && bc->prof_rx_first_cycle != 0u) {
        wait_resp = bc->prof_rx_first_cycle - bc->prof_tx_start_cycle;
    }
    if (bc->prof_rx_first_cycle != 0u) {
        rx_to_eth = eth_tx_cycle - bc->prof_rx_first_cycle;
    }

    bc->prof_count++;
    prof_accum(&bc->prof_total_sum, &bc->prof_total_max, total);
    prof_accum(&bc->prof_eth_to_tx_sum, &bc->prof_eth_to_tx_max, eth_to_tx);
    prof_accum(&bc->prof_tx_wire_sum, &bc->prof_tx_wire_max, tx_wire);
    prof_accum(&bc->prof_wait_resp_sum, &bc->prof_wait_resp_max, wait_resp);
    prof_accum(&bc->prof_rx_to_eth_sum, &bc->prof_rx_to_eth_max, rx_to_eth);
    prof_accum(&bc->prof_recv_sum, &bc->prof_recv_max, bc->prof_recv_cycles);
    prof_accum(&bc->prof_send_sum, &bc->prof_send_max, send_cycles);

    bc->prof_active = 0u;
}

static void prof_reset_channel(bridge_channel_t *bc)
{
    bc->prof_active = 0u;
    bc->prof_eth_rx_cycle = 0u;
    bc->prof_tx_start_cycle = 0u;
    bc->prof_tx_done_cycle = 0u;
    bc->prof_rx_first_cycle = 0u;
    bc->prof_recv_cycles = 0u;
    bc->prof_count = 0u;
    bc->prof_total_sum = 0u;
    bc->prof_eth_to_tx_sum = 0u;
    bc->prof_tx_wire_sum = 0u;
    bc->prof_wait_resp_sum = 0u;
    bc->prof_rx_to_eth_sum = 0u;
    bc->prof_recv_sum = 0u;
    bc->prof_send_sum = 0u;
    bc->prof_total_max = 0u;
    bc->prof_eth_to_tx_max = 0u;
    bc->prof_tx_wire_max = 0u;
    bc->prof_wait_resp_max = 0u;
    bc->prof_rx_to_eth_max = 0u;
    bc->prof_recv_max = 0u;
    bc->prof_send_max = 0u;
    bc->prof_recv_fail = 0u;
    bc->prof_send_fail = 0u;
    bc->prof_active_overwrite = 0u;
    bc->prof_udp_no_peer = 0u;
    bc->prof_wrapped_tx_busy = 0u;
}

static void put_u16_le(uint8_t *buf, uint16_t offset, uint16_t value)
{
    buf[offset + 0u] = (uint8_t)(value & 0xFFu);
    buf[offset + 1u] = (uint8_t)((value >> 8) & 0xFFu);
}

static void put_u32_le(uint8_t *buf, uint16_t offset, uint32_t value)
{
    buf[offset + 0u] = (uint8_t)(value & 0xFFu);
    buf[offset + 1u] = (uint8_t)((value >> 8) & 0xFFu);
    buf[offset + 2u] = (uint8_t)((value >> 16) & 0xFFu);
    buf[offset + 3u] = (uint8_t)((value >> 24) & 0xFFu);
}

static void profile_encode_header(uint8_t *out)
{
    out[0] = 'B';
    out[1] = 'P';
    out[2] = 'R';
    out[3] = 'F';
    put_u16_le(out, 4u, 1u);
    put_u16_le(out, 6u, (uint16_t)HAT_CYCLES_PER_US);
    out[8] = (uint8_t)BRIDGE_NUM_CHANNELS;
    out[9] = (uint8_t)BRIDGE_PROFILE_SLOT_SIZE;
    put_u16_le(out, 10u, (uint16_t)(BRIDGE_PROFILE_BASE_ADDR +
                                    BRIDGE_PROFILE_HEADER_SIZE));
    put_u16_le(out, 12u, BRIDGE_PROFILE_RESET_ADDR);
    put_u16_le(out, 14u, (g_broadcast_tx_error > 0xFFFFU)
                             ? 0xFFFFU
                             : (uint16_t)g_broadcast_tx_error);
}

static void profile_encode_slot(uint8_t *out, const bridge_channel_t *bc,
                                uint16_t start, uint16_t end)
{
    if (start < 32u) {
        uint32_t count = bc->prof_count;

        put_u32_le(out, 0u, count);
        put_u16_le(out, 4u,
                   prof_avg_us_sat(bc->prof_total_sum, count));
        put_u16_le(out, 6u,
                   prof_cycles_to_us_sat(bc->prof_total_max));
        put_u16_le(out, 8u,
                   prof_avg_us_sat(bc->prof_eth_to_tx_sum, count));
        put_u16_le(out, 10u,
                   prof_cycles_to_us_sat(bc->prof_eth_to_tx_max));
        put_u16_le(out, 12u,
                   prof_avg_us_sat(bc->prof_tx_wire_sum, count));
        put_u16_le(out, 14u,
                   prof_cycles_to_us_sat(bc->prof_tx_wire_max));
        put_u16_le(out, 16u,
                   prof_avg_us_sat(bc->prof_wait_resp_sum, count));
        put_u16_le(out, 18u,
                   prof_cycles_to_us_sat(bc->prof_wait_resp_max));
        put_u16_le(out, 20u,
                   prof_avg_us_sat(bc->prof_rx_to_eth_sum, count));
        put_u16_le(out, 22u,
                   prof_cycles_to_us_sat(bc->prof_rx_to_eth_max));
        put_u16_le(out, 24u,
                   prof_avg_us_sat(bc->prof_recv_sum, count));
        put_u16_le(out, 26u,
                   prof_cycles_to_us_sat(bc->prof_recv_max));
        put_u16_le(out, 28u,
                   prof_avg_us_sat(bc->prof_send_sum, count));
        put_u16_le(out, 30u,
                   prof_cycles_to_us_sat(bc->prof_send_max));
    }
    if (end <= 32u) {
        return;
    }
    put_u32_le(out, 32u, bc->tx_busy_skips);
    put_u32_le(out, 36u, bc->rx_overflow);
    put_u32_le(out, 40u, bc->uart_err);
    put_u32_le(out, 44u, bc->rx_dma_rearms);
    put_u32_le(out, 48u, bc->eth_to_485);
    put_u32_le(out, 52u, bc->rs485_to_eth);
    put_u32_le(out, 56u, bc->prof_recv_fail);
    put_u32_le(out, 60u, bc->prof_send_fail);
    put_u32_le(out, 64u, bc->tx_dma_errors);
    put_u32_le(out, 68u, bc->tx_timeouts);
    put_u32_le(out, 72u, bc->net_tx_ambiguous);
    put_u32_le(out, 76u, bc->baud_hz);
    out[80] = bc->proto;
    out[81] = bc->tx_dma_busy;
    put_u16_le(out, 82u, bc->port);
}

/* ------------------------------------------------------------------ */
/* D-Cache maintenance                                               */
/* ------------------------------------------------------------------ */
static void dcache_op_range(uint32_t cmd, void *base, uint32_t len)
{
    DYNAMIXEL_HUB_DCache_OpRangeOrReset(cmd, base, len);
}

/* ------------------------------------------------------------------ */
/* GPDMA helpers                                                       */
/* ------------------------------------------------------------------ */
static inline uint32_t rx_chan_csr(const bridge_channel_t *bc)
{
    uint32_t base = (uint32_t)bc->dma_rx;
    return ((DMA_Channel_TypeDef *)
            (base + LL_DMA_CH_OFFSET_TAB[bc->dma_rx_chan]))->CSR;
}

/* Current GPDMA write index into the per-channel RX ring derived from
 * the channel's remaining-byte counter (CBR1.BNDT). When BNDT reaches
 * 0 the linked-list reload restores it to RING_SIZE and CDAR back to
 * ring base, so the math wraps cleanly. */
static inline uint16_t rx_wr_idx(const bridge_channel_t *bc)
{
    uint32_t remaining = LL_DMA_GetBlkDataLength(bc->dma_rx, bc->dma_rx_chan);
    return (uint16_t)((BRIDGE_RX_RING_SIZE - remaining) & BRIDGE_RX_RING_MASK);
}

/* Sample wrap/head in one IRQ-masked section and account a pending TC.
 * GPDMA continues running: this is not an atomic hardware snapshot. The shared
 * poll policy suppresses reads on ambiguous geometry and bounds recovery. */
static cyclo_dma_ring_poll_result_t rx_dma_snapshot(bridge_channel_t *bc,
                                                      uint32_t *produced,
                                                      uint32_t *pending)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t wraps;
    uint16_t head;

    __disable_irq();
    wraps = bc->rx_dma_wraps;
    head = rx_wr_idx(bc);
    if (LL_DMA_IsActiveFlag_TC(bc->dma_rx, bc->dma_rx_chan)) {
        LL_DMA_ClearFlag_TC(bc->dma_rx, bc->dma_rx_chan);
        wraps++;
        bc->rx_dma_wraps = wraps;
        head = rx_wr_idx(bc);
    }
    if (primask == 0u) {
        __enable_irq();
    }

    return cyclo_dma_ring_poll(&s_rx_observers[bc->ch_idx], wraps, head,
                               BRIDGE_RX_RING_SIZE, bc->rx_consumed_total,
                               produced, pending);
}

static void rx_ring_consume(bridge_channel_t *bc, uint32_t count)
{
    bc->rx_consumed_total += count;
    bc->rx_rd = (uint16_t)(bc->rx_consumed_total & BRIDGE_RX_RING_MASK);
}

/* Once DMA has lapped the consumer, the first valid byte boundary is
 * unknowable to this byte-transparent bridge. Discard that ambiguous burst
 * so the host times out and retries instead of receiving mixed old/new data. */
static uint32_t rx_ring_poll(bridge_channel_t *bc)
{
    uint32_t produced = bc->rx_produced_total;
    uint32_t pending = 0u;
    cyclo_dma_ring_poll_result_t result = rx_dma_snapshot(bc, &produced, &pending);
    s_rx_snapshot_valid[bc->ch_idx] = (result == CYCLO_DMA_RING_READY);
    if (result == CYCLO_DMA_RING_RETRY) {
        return 0u;
    }
    if (result == CYCLO_DMA_RING_RECOVER) {
        /* Full-lap progress and a torn reload can have identical geometry.
         * Never publish the old count as current, nor wait forever for the
         * stopped producer to move. Start a fresh hardware epoch. The stable
         * network staging buffer has already released its ring ownership. */
        diag_capture(bc, BD_RX_GEOMETRY);
        bc->rx_snapshot_recoveries++;
        rx_dma_reset_and_drop(bc, 1u);
        return 0u;
    }
    if (produced != bc->rx_produced_total) {
        diag_note(bc, BD_RX, produced - bc->rx_produced_total);
    }
    bc->rx_produced_total = produced;
    if (result == CYCLO_DMA_RING_OVERFLOW) {
        diag_capture(bc, BD_RX_OVERFLOW);
        bc->rx_overflow++;
        bc->rx_consumed_total = produced;
        bc->rx_rd = (uint16_t)(produced & BRIDGE_RX_RING_MASK);
        bc->prof_active = 0u;
        return 0u;
    }
    return pending;
}

/* Configure (or reconfigure) the channel's RX DMA as a self-linked
 * circular peripheral-to-memory transfer from UART->RDR into rx_ring.
 *
 * The first block runs from
 * the channel's own CTR/CBR/CSAR/CDAR registers (NOT from the link
 * node), and CLLR=0 after Init would disable the channel after one
 * block. Seeding CLLR with our self-pointing node makes steady-state
 * reloads a no-op. */
static void rx_dma_arm(bridge_channel_t *bc)
{
    LL_DMA_InitTypeDef           d    = {0};
    LL_DMA_InitNodeTypeDef       node = {0};
    LL_DMA_InitLinkedListTypeDef ll   = {0};

    LL_DMA_DisableIT_TC(bc->dma_rx, bc->dma_rx_chan);
    LL_DMA_DisableChannel(bc->dma_rx, bc->dma_rx_chan);
    rx_dma_clear_flags(bc);
    bc->rx_dma_wraps = 0u;
    TRACE_NOTE(bc, BT_RX_RESET, 0u, bc->rx_produced_total);
    bc->rx_produced_total = 0u;
    bc->rx_consumed_total = 0u;
    bc->rx_rd = 0u;
    s_rx_snapshot_valid[bc->ch_idx] = 0u;
    s_rx_observers[bc->ch_idx] = (cyclo_dma_ring_observer_t){
        .produced_count = 0u,
        .completed_wraps = 0u,
        .head = 0u,
        .initialized = true,
    };

    d.SrcAddress             = (uint32_t)&bc->uart->RDR;
    d.DestAddress            = (uint32_t)bc->rx_ring;
    d.Direction              = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    d.BlkHWRequest           = LL_DMA_HWREQUEST_SINGLEBURST;
    d.DataAlignment          = LL_DMA_DATA_ALIGN_ZEROPADD;
    d.SrcBurstLength         = 1;
    d.DestBurstLength        = 1;
    d.SrcDataWidth           = LL_DMA_SRC_DATAWIDTH_BYTE;
    d.DestDataWidth          = LL_DMA_DEST_DATAWIDTH_BYTE;
    d.SrcIncMode             = LL_DMA_SRC_FIXED;
    d.DestIncMode            = LL_DMA_DEST_INCREMENT;
    d.Priority               = LL_DMA_LOW_PRIORITY_LOW_WEIGHT;
    d.BlkDataLength          = BRIDGE_RX_RING_SIZE;
    d.TriggerMode            = LL_DMA_TRIGM_BLK_TRANSFER;
    d.TriggerPolarity        = LL_DMA_TRIG_POLARITY_MASKED;
    d.TriggerSelection       = 0u;
    d.Request                = bc->dma_rx_request;
    d.TransferEventMode      = LL_DMA_TCEM_BLK_TRANSFER;
    d.Mode                   = LL_DMA_NORMAL;
    d.SrcAllocatedPort       = LL_DMA_SRC_ALLOCATED_PORT0;
    d.DestAllocatedPort      = LL_DMA_DEST_ALLOCATED_PORT1;
    d.LinkAllocatedPort      = LL_DMA_LINK_ALLOCATED_PORT1;
    d.LinkStepMode           = LL_DMA_LSM_FULL_EXECUTION;
    d.LinkedListBaseAddr     = 0u;
    d.LinkedListAddrOffset   = 0u;
    (void)LL_DMA_Init(bc->dma_rx, bc->dma_rx_chan, &d);

    node.DestAllocatedPort   = LL_DMA_DEST_ALLOCATED_PORT1;
    node.DestHWordExchange   = LL_DMA_DEST_HALFWORD_PRESERVE;
    node.DestByteExchange    = LL_DMA_DEST_BYTE_PRESERVE;
    node.DestBurstLength     = 1;
    node.DestIncMode         = LL_DMA_DEST_INCREMENT;
    node.DestDataWidth       = LL_DMA_DEST_DATAWIDTH_BYTE;
    node.SrcAllocatedPort    = LL_DMA_SRC_ALLOCATED_PORT0;
    node.SrcByteExchange     = LL_DMA_SRC_BYTE_PRESERVE;
    node.DataAlignment       = LL_DMA_DATA_ALIGN_ZEROPADD;
    node.SrcBurstLength      = 1;
    node.SrcIncMode          = LL_DMA_SRC_FIXED;
    node.SrcDataWidth        = LL_DMA_SRC_DATAWIDTH_BYTE;
    node.TransferEventMode   = LL_DMA_TCEM_BLK_TRANSFER;
    node.Mode                = LL_DMA_NORMAL;
    node.TriggerPolarity     = LL_DMA_TRIG_POLARITY_MASKED;
    node.BlkHWRequest        = LL_DMA_HWREQUEST_SINGLEBURST;
    node.Direction           = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    node.Request             = bc->dma_rx_request;
    node.SrcAddress          = (uint32_t)&bc->uart->RDR;
    node.DestAddress         = (uint32_t)bc->rx_ring;
    node.BlkDataLength       = BRIDGE_RX_RING_SIZE;
    node.UpdateRegisters     = (LL_DMA_UPDATE_CTR1 | LL_DMA_UPDATE_CTR2 |
                                LL_DMA_UPDATE_CBR1 | LL_DMA_UPDATE_CSAR |
                                LL_DMA_UPDATE_CDAR | LL_DMA_UPDATE_CTR3 |
                                LL_DMA_UPDATE_CBR2 | LL_DMA_UPDATE_CLLR);
    node.NodeType            = LL_DMA_GPDMA_LINEAR_NODE;
    (void)LL_DMA_CreateLinkNode(&node, bc->rx_node);

    LL_DMA_ConnectLinkNode(bc->rx_node, LL_DMA_CLLR_OFFSET5,
                           bc->rx_node, LL_DMA_CLLR_OFFSET5);
    LL_DMA_SetLinkedListBaseAddr(bc->dma_rx, bc->dma_rx_chan,
                                 (uint32_t)bc->rx_node);

    ll.Priority           = LL_DMA_LOW_PRIORITY_LOW_WEIGHT;
    ll.LinkStepMode       = LL_DMA_LSM_FULL_EXECUTION;
    ll.LinkAllocatedPort  = LL_DMA_LINK_ALLOCATED_PORT1;
    ll.TransferEventMode  = LL_DMA_TCEM_BLK_TRANSFER;
    (void)LL_DMA_List_Init(bc->dma_rx, bc->dma_rx_chan, &ll);

    /* Seed CLLR so the very first TC reaches the self-pointing node;
     * otherwise the channel disables itself after one ring fill. The
     * mask must match node.UpdateRegisters bit-for-bit. */
    LL_DMA_ConfigLinkUpdate(bc->dma_rx, bc->dma_rx_chan,
                            (LL_DMA_UPDATE_CTR1 | LL_DMA_UPDATE_CTR2 |
                             LL_DMA_UPDATE_CBR1 | LL_DMA_UPDATE_CSAR |
                             LL_DMA_UPDATE_CDAR | LL_DMA_UPDATE_CTR3 |
                             LL_DMA_UPDATE_CBR2 | LL_DMA_UPDATE_CLLR),
                            (uint32_t)bc->rx_node & 0xFFFCu);

    LL_DMA_EnableIT_TC(bc->dma_rx, bc->dma_rx_chan);
    LL_DMA_EnableChannel(bc->dma_rx, bc->dma_rx_chan);
}

static void rx_dma_clear_flags(bridge_channel_t *bc)
{
    uint32_t base = (uint32_t)bc->dma_rx;
    DMA_Channel_TypeDef *ch =
        (DMA_Channel_TypeDef *)(base + LL_DMA_CH_OFFSET_TAB[bc->dma_rx_chan]);

    ch->CFCR = (DMA_CFCR_DTEF | DMA_CFCR_USEF | DMA_CFCR_ULEF |
                DMA_CFCR_HTF  | DMA_CFCR_TCF  | DMA_CFCR_SUSPF |
                DMA_CFCR_TOF);
}

void bridge_engine_rx_dma_irq(uint8_t ch_idx)
{
    if (ch_idx >= BRIDGE_NUM_CHANNELS) {
        return;
    }

    bridge_channel_t *bc = &g_bridges[ch_idx];
    if (LL_DMA_IsActiveFlag_TC(bc->dma_rx, bc->dma_rx_chan)) {
        LL_DMA_ClearFlag_TC(bc->dma_rx, bc->dma_rx_chan);
        bc->rx_dma_wraps++;
    }
}

static void uart_clear_error_flags(USART_TypeDef *uart)
{
    uart->ICR = (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
                 USART_ICR_PECF | USART_ICR_IDLECF | USART_ICR_RTOCF);
}

static void uart_drain_rx_fifo(USART_TypeDef *uart)
{
    /* Bound recovery even if a peer keeps transmitting during the drain. */
    for (uint32_t n = 0u; n < 16u &&
         LL_USART_IsActiveFlag_RXNE_RXFNE(uart); ++n) {
        (void)LL_USART_ReceiveData8(uart);
    }
}

static void rx_dma_reset_and_drop(bridge_channel_t *bc, uint8_t count_rearm)
{
    LL_DMA_DisableChannel(bc->dma_rx, bc->dma_rx_chan);
    rx_dma_clear_flags(bc);
    uart_clear_error_flags(bc->uart);
    uart_drain_rx_fifo(bc->uart);
    rx_dma_arm(bc);
    s_diag[bc->ch_idx].rx_epoch++;
    bc->prof_active = 0u;
    if (count_rearm) {
        bc->rx_dma_rearms++;
    }
}

/* Configure the per-channel TX DMA invariants. Per-transfer code only
 * has to update SrcAddress and BlkDataLength then re-enable. */
static void tx_dma_setup(bridge_channel_t *bc)
{
    LL_DMA_InitTypeDef d = {0};

    LL_DMA_DisableChannel(bc->dma_tx, bc->dma_tx_chan);

    d.SrcAddress             = (uint32_t)bc->tx_buf;
    d.DestAddress            = (uint32_t)&bc->uart->TDR;
    d.Direction              = LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
    d.BlkHWRequest           = LL_DMA_HWREQUEST_SINGLEBURST;
    d.DataAlignment          = LL_DMA_DATA_ALIGN_ZEROPADD;
    d.SrcBurstLength         = 1;
    d.DestBurstLength        = 1;
    d.SrcDataWidth           = LL_DMA_SRC_DATAWIDTH_BYTE;
    d.DestDataWidth          = LL_DMA_DEST_DATAWIDTH_BYTE;
    d.SrcIncMode             = LL_DMA_SRC_INCREMENT;
    d.DestIncMode            = LL_DMA_DEST_FIXED;
    d.Priority               = LL_DMA_LOW_PRIORITY_LOW_WEIGHT;
    d.BlkDataLength          = 0u;
    d.TriggerMode            = LL_DMA_TRIGM_BLK_TRANSFER;
    d.TriggerPolarity        = LL_DMA_TRIG_POLARITY_MASKED;
    d.TriggerSelection       = 0u;
    d.Request                = bc->dma_tx_request;
    d.TransferEventMode      = LL_DMA_TCEM_BLK_TRANSFER;
    d.Mode                   = LL_DMA_NORMAL;
    d.SrcAllocatedPort       = LL_DMA_SRC_ALLOCATED_PORT0;
    d.DestAllocatedPort      = LL_DMA_DEST_ALLOCATED_PORT0;
    d.LinkAllocatedPort      = LL_DMA_LINK_ALLOCATED_PORT1;
    d.LinkStepMode           = LL_DMA_LSM_FULL_EXECUTION;
    d.LinkedListBaseAddr     = 0u;
    d.LinkedListAddrOffset   = 0u;

    (void)LL_DMA_Init(bc->dma_tx, bc->dma_tx_chan, &d);
}

static void tx_dma_start_from(bridge_channel_t *bc, const uint8_t *source,
                              uint32_t len)
{
    uint32_t baud_hz = (bc->baud_hz != 0u) ? bc->baud_hz : 1u;
    _Static_assert(BRIDGE_TX_BUF_SIZE <= UINT32_MAX / 10000u, "wire time numerator fits");
    uint32_t bit_ms = len * 10000u;
    uint32_t wire_ms = bit_ms / baud_hz + (bit_ms % baud_hz != 0u);

    prof_note_tx_start(bc);
    LL_DMA_DisableChannel(bc->dma_tx, bc->dma_tx_chan);
    hat_dma_channel(bc->dma_tx, bc->dma_tx_chan)->CFCR =
        HAT_DMA_CLEAR_ERRORS | DMA_CFCR_TCF;
    LL_USART_ClearFlag_TC(bc->uart);
    LL_DMA_SetSrcAddress (bc->dma_tx, bc->dma_tx_chan, (uint32_t)source);
    LL_DMA_SetDestAddress(bc->dma_tx, bc->dma_tx_chan, (uint32_t)&bc->uart->TDR);
    LL_DMA_SetBlkDataLength(bc->dma_tx, bc->dma_tx_chan, len);
    LL_DMA_EnableChannel(bc->dma_tx, bc->dma_tx_chan);
    diag_note(bc, BD_TX_START, len);
    s_diag[bc->ch_idx].tx_length = len;
    bc->tx_dma_busy = BRIDGE_TX_DMA_ACTIVE;
    bc->tx_deadline_ms = HAL_GetTick() + wire_ms + BRIDGE_TX_GUARD_MS;
}

static void tx_dma_start(bridge_channel_t *bc, uint32_t len)
{
    tx_dma_start_from(bc, bc->tx_buf, len);
}

static void tx_dma_abort(bridge_channel_t *bc)
{
    LL_DMA_DisableChannel(bc->dma_tx, bc->dma_tx_chan);
    hat_dma_channel(bc->dma_tx, bc->dma_tx_chan)->CFCR =
        HAT_DMA_CLEAR_ERRORS | DMA_CFCR_TCF;
    LL_USART_RequestTxDataFlush(bc->uart);
    LL_USART_ClearFlag_TC(bc->uart);
    bc->tx_dma_busy = BRIDGE_TX_IDLE;
    bc->tx_deadline_ms = 0u;
}

static uint8_t tx_dma_has_error(const bridge_channel_t *bc)
{
    return (hat_dma_channel(bc->dma_tx, bc->dma_tx_chan)->CSR &
            HAT_DMA_ERROR_STATUS) != 0U;
}

static void tx_dma_recover(bridge_channel_t *bc, uint8_t timed_out)
{
    diag_capture(bc, timed_out ? BD_TX_TIMEOUT : BD_TX_ERROR);
    if (timed_out) {
        bc->tx_timeouts++;
    } else {
        bc->tx_dma_errors++;
    }

    tx_dma_abort(bc);
    bridge_uart_apply_baud(bc->uart, bc->baud_hz);
    tx_dma_setup(bc);
    rx_dma_reset_and_drop(bc, 1u);
    bc->prof_active = 0u;
}

/* DMA TC only means the last byte was accepted by the USART data path.
 * Keep the channel busy until USART TC says the frame actually left the
 * transmitter; this preserves RS485 turnaround at 6 Mbps saturation. */
static uint8_t tx_dma_poll_done(bridge_channel_t *bc)
{
    if (bc->tx_dma_busy == BRIDGE_TX_IDLE) {
        return 1;
    }

    if (tx_dma_has_error(bc)) {
        tx_dma_recover(bc, 0u);
        return 1;
    }

    if ((bc->tx_dma_busy == BRIDGE_TX_DMA_ACTIVE) &&
        LL_DMA_IsActiveFlag_TC(bc->dma_tx, bc->dma_tx_chan)) {
        diag_note(bc, BD_DMA_TC, s_diag[bc->ch_idx].tx_length);
        LL_DMA_ClearFlag_TC(bc->dma_tx, bc->dma_tx_chan);
        LL_DMA_DisableChannel(bc->dma_tx, bc->dma_tx_chan);
        bc->tx_dma_busy = BRIDGE_TX_WAIT_TC;
    }

    if ((bc->tx_dma_busy == BRIDGE_TX_WAIT_TC) &&
        LL_USART_IsActiveFlag_TC(bc->uart)) {
        diag_note(bc, BD_UART_TC, s_diag[bc->ch_idx].tx_length);
        LL_USART_ClearFlag_TC(bc->uart);
        bc->tx_dma_busy = BRIDGE_TX_IDLE;
        bc->tx_deadline_ms = 0u;
        prof_note_tx_done(bc);
        return 1;
    }

    /* A delayed foreground poll may observe the deadline after hardware has
     * already completed. Only time out after consuming both completion
     * stages so a scheduling delay cannot turn a successful transfer into a
     * false recovery event. */
    if ((int32_t)(HAL_GetTick() - bc->tx_deadline_ms) >= 0) {
        tx_dma_recover(bc, 1u);
        return 1;
    }

    return 0;
}

/* ------------------------------------------------------------------ */
/* UART baudrate / DE timing helper                                    */
/* ------------------------------------------------------------------ */
void bridge_uart_apply_baud(USART_TypeDef *uart, uint32_t baud_hz)
{
    if (uart == NULL || baud_hz == 0u) {
        return;
    }

    LL_USART_Disable(uart);
    LL_USART_SetBaudRate(uart, BRIDGE_UART_CLOCK_HZ,
                         LL_USART_PRESCALER_DIV1,
                         LL_USART_OVERSAMPLING_8, baud_hz);

    /* DE assertion/deassertion are in 1/8 bit-time units when OVER8=1
     * (max 31 = ~3.875 bit-times). Tight settings that work at 115200
     * (5/4 from CubeMX) leave too little turnaround at 1 Mbps+. The
     * 24/24 figure was hand-tuned at 4 Mbps for the original USART3
     * Dynamixel bridge; reuse the same threshold here. */
    if ((uart->CR3 & USART_CR3_DEM) != 0U) {
        LL_USART_SetDEAssertionTime(uart, baud_hz >= 1000000U ? 24U : 5U);
        LL_USART_SetDEDeassertionTime(uart, baud_hz >= 1000000U ? 24U : 4U);
    }

    LL_USART_Enable(uart);
    /* CubeMX init does NOT enable DMAR/DMAT (CR3) by default. We do. */
    LL_USART_EnableDMAReq_RX(uart);
    LL_USART_EnableDMAReq_TX(uart);
}

/* ------------------------------------------------------------------ */
/* CTBL helpers                                                        */
/* ------------------------------------------------------------------ */
static uint8_t ctbl_proto(const bridge_channel_t *bc)
{
    uint8_t v = hub_settings[bc->ctbl_proto_addr];
    return (v == BRIDGE_PROTO_UDP) ? BRIDGE_PROTO_UDP : BRIDGE_PROTO_TCP;
}

static uint16_t ctbl_port(const bridge_channel_t *bc)
{
    uint16_t lo = hub_settings[bc->ctbl_port_addr + 0];
    uint16_t hi = hub_settings[bc->ctbl_port_addr + 1];
    return (uint16_t)(lo | (hi << 8));
}

static uint32_t ctbl_baud_hz(const bridge_channel_t *bc)
{
    uint8_t idx = hub_settings[bc->ctbl_baud_addr];
    return cyclo_dxl_baudrate_from_index(idx, 57600u);
}

uint8_t bridge_baud_supported(uint32_t baud_hz)
{
    if (baud_hz < 1200U || baud_hz > 6000000U) {
        return 0U;
    }
    uint32_t divisor = ((BRIDGE_UART_CLOCK_HZ * 2U) + (baud_hz / 2U)) / baud_hz;
    if (divisor < 16U || divisor > 0xFFFFU) {
        return 0U;
    }
    uint32_t actual = (BRIDGE_UART_CLOCK_HZ * 2U) / divisor;
    uint32_t error = (actual > baud_hz) ? (actual - baud_hz) : (baud_hz - actual);
    return ((uint64_t)error * 100U <= (uint64_t)baud_hz) ? 1U : 0U;
}

static uint8_t channel_baud_apply_ready(bridge_channel_t *bc)
{
    if (!tx_dma_poll_done(bc)) {
        return 0u;
    }

    if (s_net_tx_staged_len[bc->ch_idx] != 0u ||
        (!g_usb_debug_active && !socket_rx_is_stably_empty(bc)) ||
        LL_USART_IsActiveFlag_BUSY(bc->uart) || LL_USART_IsActiveFlag_RXNE_RXFNE(bc->uart)) {
        return 0u;
    }

    return (rx_ring_poll(bc) == 0u &&
            s_rx_snapshot_valid[bc->ch_idx]) ? 1u : 0u;
}

static void channel_apply_pending_baud(bridge_channel_t *bc)
{
    if (bc->baud_apply_pending == 0u) {
        return;
    }
    if (!channel_baud_apply_ready(bc)) {
        return;
    }

    uint32_t desired = ctbl_baud_hz(bc);
    if (desired != bc->baud_hz) {
        bridge_uart_apply_baud(bc->uart, desired);
        bc->baud_hz = desired;
    }
    bc->baud_apply_pending = 0u;
}

/* ------------------------------------------------------------------ */
/* Socket / forwarding                                                 */
/* ------------------------------------------------------------------ */
static uint32_t network_send_timeout_cycles(void)
{
    return hat_send_timeout_cycles(getRTR(), getRCR(), BRIDGE_ASYNC_TX_GUARD_US);
}

static uint32_t socket_rx_pending(const bridge_channel_t *bc)
{

    return w5300_poll_rx_size(bc->sock);
}

static uint8_t socket_rx_is_stably_empty(const bridge_channel_t *bc)
{
    uint32_t received_size = 0u;
    return (getSn_RX_RSR_bounded(bc->sock, &received_size) != 0u &&
            received_size == 0u) ? 1u : 0u;
}

static void reset_net_tx_state(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    wiznet_async_tx_reset(&s_net_tx[index].core);
    s_net_tx_staged_len[index] = 0u;
    s_net_tx_reported_backpressure[index] = 0u;
    s_net_tx_start_cycle[index] = 0u;
}

static void abort_net_tx(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    if (s_net_tx_staged_len[index] == 0u) {
        return;
    }

    diag_capture(bc, BD_NET_ABORT);
    diag_note(bc, BD_NET_FAIL, s_net_tx_staged_len[index]);
    wiznet_async_tx_state_t state = s_net_tx[index].core.state;
    if (state == WIZNET_ASYNC_TX_WAIT_COMMAND ||
        state == WIZNET_ASYNC_TX_WAIT_RESULT ||
        state == WIZNET_ASYNC_TX_AMBIGUOUS) {
        bc->net_tx_ambiguous++;
    }
    bc->prof_send_fail++;
    bc->prof_active = 0u;
    reset_net_tx_state(bc);
}

static uint8_t poll_net_tx(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    if (s_net_tx_staged_len[index] == 0u) {
        return 1u;
    }

    wiznet_async_tx_poll_result_t result =
        wiznet_async_tx_poll_progress(&s_net_tx[index].core,
                                      BRIDGE_ASYNC_TX_PROGRESS_BUDGET);
    if (s_net_tx[index].core.backpressure_count >
        s_net_tx_reported_backpressure[index]) {
        bc->net_tx_backpressure +=
            s_net_tx[index].core.backpressure_count -
            s_net_tx_reported_backpressure[index];
        s_net_tx_reported_backpressure[index] =
            s_net_tx[index].core.backpressure_count;
    }

    if (result == WIZNET_ASYNC_TX_POLL_PENDING) {
        return 0u;
    }
    if (result == WIZNET_ASYNC_TX_POLL_COMPLETE) {
        uint16_t sent = s_net_tx_staged_len[index];
        uint32_t now = prof_now();
        bc->rs485_to_eth += sent;
        bc->net_tx_success++;
        diag_note(bc, BD_NET_DONE, sent);
        prof_finish(bc, now, now - s_net_tx_start_cycle[index]);
        reset_net_tx_state(bc);
        return 1u;
    }

    /* A terminal failure before SEND is safe to abandon. A failure after SEND
     * is ambiguous and must never be replayed because that could duplicate raw
     * DXL bytes at the host. In both cases the host retries the full request. */
    diag_capture(bc, BD_NET_ERROR);
    diag_note(bc, BD_NET_FAIL, s_net_tx_staged_len[index]);
    bc->prof_send_fail++;
    if (result == WIZNET_ASYNC_TX_POLL_AMBIGUOUS) {
        bc->net_tx_ambiguous++;
    }
    bc->prof_active = 0u;
    reset_net_tx_state(bc);
    bc->udp_peer_valid = 0u;
    s_tcp_response_started[index] = 0u;
    s_tcp_handoff_pending[index] = 1u;
    s_tcp_handoff_started[index] = 0u;
    wizsock_note_send_fail(bc->sock);
    (void)close(bc->sock);
    bc->prev_sr = SOCK_CLOSED;
    return 1u;
}

static void on_session_open(bridge_channel_t *bc)
{
    /* LISTEN -> CLOSE_WAIT can be the first observation of a short stream. */
    s_tcp_response_started[bc->ch_idx] = 0u;
    /* A new peer starts with an empty UART transaction boundary. */
    abort_net_tx(bc);
    rx_dma_reset_and_drop(bc, 0u);
}

static void on_session_close(bridge_channel_t *bc)
{
    s_tcp_response_started[bc->ch_idx] = 0u;
    s_tcp_handoff_pending[bc->ch_idx] = 1u;
    s_tcp_handoff_started[bc->ch_idx] = 0u;
    abort_net_tx(bc);
    rx_dma_reset_and_drop(bc, 0u);
}

/* Quarantine the previous UART epoch before giving a new TCP peer ownership.
 * An abrupt close can leave UART TX active. Its baud-aware DMA/USART completion
 * (or foreground fault recovery) precedes the quarantine window. Late bytes
 * inside that window are dropped, never transmitted to the new peer. */
static uint8_t tcp_session_ready(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    if (!s_tcp_handoff_pending[index]) {
        return 1u;
    }
    if (!tx_dma_poll_done(bc)) {
        return 0u;
    }
    rx_dma_reset_and_drop(bc, 0u);
    if (!s_tcp_handoff_started[index]) {
        s_tcp_handoff_started[index] = 1u;
        s_tcp_handoff_start_ms[index] = HAL_GetTick();
    }
    if ((uint32_t)(HAL_GetTick() - s_tcp_handoff_start_ms[index]) <
        BRIDGE_TCP_RESPONSE_WINDOW_MS) {
        return 0u;
    }
    s_tcp_handoff_pending[index] = 0u;
    return 1u;
}

static uint8_t tcp_half_close_expired(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    if (!s_tcp_response_started[index]) {
        /* Never apply the network timeout to an accepted slow UART request.
         * tx_dma_poll_done retains DMA ownership through physical USART TC. */
        if (!socket_rx_is_stably_empty(bc) || !tx_dma_poll_done(bc)) {
            return 0u;
        }
        s_tcp_response_started[index] = 1u;
        s_tcp_response_start_ms[index] = HAL_GetTick();
    }
    return ((uint32_t)(HAL_GetTick() - s_tcp_response_start_ms[index]) >=
            BRIDGE_TCP_RESPONSE_WINDOW_MS) ? 1u : 0u;
}

static uint8_t channel_socket_config_apply_ready(bridge_channel_t *bc)
{
    if (!tx_dma_poll_done(bc)) {
        return 0u;
    }
    if (s_net_tx_staged_len[bc->ch_idx] != 0u ||
        !socket_rx_is_stably_empty(bc)) {
        return 0u;
    }
    return (rx_ring_poll(bc) == 0u &&
            s_rx_snapshot_valid[bc->ch_idx]) ? 1u : 0u;
}

static uint8_t channel_apply_pending_socket_config(bridge_channel_t *bc)
{
    uint8_t desired_proto = ctbl_proto(bc);
    uint16_t desired_port = ctbl_port(bc);

    if (desired_proto == bc->proto && desired_port == bc->port) {
        return 0u;
    }
    if (!channel_socket_config_apply_ready(bc)) {
        return 0u;
    }

    /* Protocol and port changes are explicit transport boundaries. Do not
     * carry a peer, a UART fragment, or an in-flight W5300 SEND across them. */
    on_session_close(bc);
    (void)close(bc->sock);
    bc->proto = desired_proto;
    bc->port = desired_port;
    bc->udp_peer_valid = 0u;
    bc->prev_sr = SOCK_CLOSED;

    if (bc->proto == BRIDGE_PROTO_UDP) {
        (void)socket(bc->sock, Sn_MR_UDP, bc->port, SF_IO_NONBLOCK);
    } else if (socket(bc->sock, Sn_MR_TCP, bc->port, SF_TCP_NODELAY) >= 0) {
        (void)listen(bc->sock);
    }
    return 1u;
}

/* Both protocols submit the same DMA buffer. Retain the previous UDP peer
 * until recvfrom has delivered a nonempty request. */
static void receive_to_dma(bridge_channel_t *bc, uint8_t udp, uint32_t avail)
{
    if (avail > BRIDGE_TX_CHUNK) {
        avail = BRIDGE_TX_CHUNK;
    }

    uint8_t peer_ip[4] = {0};
    uint16_t peer_port = 0;
    TRACE_NOTE(bc, BT_RX_READY, avail, bc->rx_produced_total);
    TRACE_NOTE(bc, BT_RX_BEGIN, avail, bc->rx_produced_total);
    uint32_t recv_start = prof_now();
    int32_t r = udp
        ? recvfrom(bc->sock, bc->tx_buf, (uint16_t)avail, peer_ip, &peer_port)
        : recv(bc->sock, bc->tx_buf, (uint16_t)avail);
    uint32_t recv_done = prof_now();
    TRACE_NOTE(bc, BT_RX_END, (uint32_t)r, bc->rx_produced_total);
    if (r <= 0) {
        s_diag[bc->ch_idx].recv_failures++;
        s_diag[bc->ch_idx].last_recv_failure_ms = HAL_GetTick();
        if (r < 0) { diag_capture(bc, BD_REQUEST_ERROR); }
        wizsock_note_recv_fail(bc->sock);
        bc->prof_recv_fail++;
        return;
    }

    if (udp) {
        /* A new source must not inherit a reply still on the UART. */
        if (bc->udp_peer_valid &&
            (bc->udp_peer_port != peer_port || memcmp(bc->udp_peer_ip, peer_ip, sizeof(peer_ip))) &&
            (rx_ring_poll(bc) || !s_rx_snapshot_valid[bc->ch_idx] ||
             LL_USART_IsActiveFlag_BUSY(bc->uart))) {
            bc->udp_peer_conflicts++;
            return;
        }
        memcpy(bc->udp_peer_ip, peer_ip, sizeof(peer_ip));
        bc->udp_peer_port = peer_port;
        bc->udp_peer_valid = 1u;
    }

    /* Publish the filled buffer before handing it to GPDMA. */
    dcache_op_range(LL_DCACHE_COMMAND_CLEAN_BY_ADDR, bc->tx_buf, (uint32_t)r);

    diag_note(bc, BD_REQUEST, (uint32_t)r);
    bc->eth_to_485 += (uint32_t)r;
    prof_begin(bc, recv_start, recv_done - recv_start);
    tx_dma_start(bc, (uint32_t)r);
}

static void forward_eth_to_rs485(bridge_channel_t *bc, uint8_t udp)
{
    if (!tx_dma_poll_done(bc)) {
        bc->tx_busy_skips++;
        return;
    }

    uint32_t avail = socket_rx_pending(bc);
    if (avail == 0u) {
        return;
    }
    receive_to_dma(bc, udp, avail);
}

/* The RX ring can wrap before an asynchronous SEND accepts the bytes.
 * Validate the copy before transferring ownership to the socket. */
static uint16_t stage_rs485_rx(bridge_channel_t *bc, uint32_t pending)
{
    uint32_t consumer_before = bc->rx_consumed_total;
    uint16_t rd = bc->rx_rd;
    uint8_t *staging = s_net_tx_bufs[bc->ch_idx];

    if (!tx_dma_poll_done(bc)) {
        bc->prof_wrapped_tx_busy++;
        return 0u;
    }

    uint16_t first_len = (uint16_t)(BRIDGE_RX_RING_SIZE - rd);
    if ((uint32_t)first_len > pending) {
        first_len = (uint16_t)pending;
    }
    uint16_t second_len = (uint16_t)(pending - first_len);
    dcache_op_range(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                    &bc->rx_ring[rd], first_len);
    memcpy(staging, &bc->rx_ring[rd], first_len);
    if (second_len != 0u) {
        dcache_op_range(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                        &bc->rx_ring[0], second_len);
        memcpy(&staging[first_len], &bc->rx_ring[0], second_len);
    }

    /* If DMA lapped us during the copy, rx_ring_poll() drops the ambiguous
     * burst and advances the consumer. Do not transmit the staged snapshot. */
    (void)rx_ring_poll(bc);
    if (!s_rx_snapshot_valid[bc->ch_idx] ||
        bc->rx_consumed_total != consumer_before) {
        return 0u;
    }

    return (uint16_t)pending;
}

static void forward_rs485_to_eth(bridge_channel_t *bc)
{
    uint8_t index = bc->ch_idx;
    if (s_net_tx_staged_len[index] != 0u) {
        (void)poll_net_tx(bc);
        return;
    }

    uint32_t pending = rx_ring_poll(bc);
    if (pending == 0u) {
        return;
    }

    if (bc->proto == BRIDGE_PROTO_TCP && pending > BRIDGE_TCP_SERVICE_BYTES) {
        pending = BRIDGE_TCP_SERVICE_BYTES;
    }
    uint16_t staged = stage_rs485_rx(bc, pending);
    if (staged == 0u) {
        return;
    }

    if (bc->proto == BRIDGE_PROTO_UDP && !bc->udp_peer_valid) {
        bc->prof_udp_no_peer++;
        rx_ring_consume(bc, staged);
        return;
    }

    wiznet_async_tx_protocol_t protocol =
        (bc->proto == BRIDGE_PROTO_UDP) ? WIZNET_ASYNC_TX_UDP
                                       : WIZNET_ASYNC_TX_TCP;
    const uint8_t *peer =
        (protocol == WIZNET_ASYNC_TX_UDP) ? bc->udp_peer_ip : NULL;
    uint16_t peer_port =
        (protocol == WIZNET_ASYNC_TX_UDP) ? bc->udp_peer_port : 0u;

    if (!wiznet_async_tx_submit(&s_net_tx[index].core, protocol,
                                s_net_tx_bufs[index], staged,
                                peer, peer_port,
                                network_send_timeout_cycles())) {
        diag_capture(bc, BD_NET_ERROR);
        diag_note(bc, BD_NET_FAIL, staged);
        bc->prof_send_fail++;
        return;
    }

    diag_note(bc, BD_NET_SUBMIT, staged);
    prof_note_rx_first(bc);
    s_net_tx_staged_len[index] = staged;
    /* The validated copy is now owned by async TX until its terminal result.
     * Free ring space immediately; SENDOK/abort must never consume again. */
    rx_ring_consume(bc, staged);
    s_net_tx_reported_backpressure[index] = 0u;
    s_net_tx_start_cycle[index] = prof_now();
    (void)poll_net_tx(bc);
}

static void service_udp_channel(bridge_channel_t *bc, uint8_t sr)
{
    if (sr != bc->prev_sr) {
        if (sr == SOCK_UDP) {
            on_session_open(bc);
        }
        bc->prev_sr = sr;
    }
    if (sr == SOCK_CLOSED) {
        (void)socket(bc->sock, Sn_MR_UDP, bc->port, SF_IO_NONBLOCK);
    } else if (sr == SOCK_UDP) {
        /* Do not replace the peer while its reply owns the socket. */
        forward_rs485_to_eth(bc);
        if (s_net_tx_staged_len[bc->ch_idx] == 0u) {
            forward_eth_to_rs485(bc, 1u);
        }
        (void)tx_dma_poll_done(bc);
    }
}

static void service_tcp_stream(bridge_channel_t *bc)
{
    forward_rs485_to_eth(bc);
    if (s_net_tx_staged_len[bc->ch_idx] == 0u &&
        rx_ring_poll(bc) == 0u && s_rx_snapshot_valid[bc->ch_idx]) {
        forward_eth_to_rs485(bc, 0u);
    }
}

static void service_tcp_channel(bridge_channel_t *bc, uint8_t sr)
{
    if (sr != bc->prev_sr) {
        uint8_t was_connected = (bc->prev_sr == SOCK_ESTABLISHED ||
                                 bc->prev_sr == SOCK_CLOSE_WAIT) ? 1u : 0u;
        uint8_t is_connected = (sr == SOCK_ESTABLISHED ||
                                sr == SOCK_CLOSE_WAIT) ? 1u : 0u;
        if (was_connected && !is_connected) {
            on_session_close(bc);
        }
        if (is_connected && !was_connected) {
            on_session_open(bc);
        }
        bc->prev_sr = sr;
    }

    switch (sr) {
    case SOCK_ESTABLISHED:
        if (tcp_session_ready(bc)) {
            service_tcp_stream(bc);
            (void)tx_dma_poll_done(bc);
        }
        break;

    case SOCK_CLOSE_WAIT:
        if (!tcp_session_ready(bc)) {
            break;
        }
        if (!tcp_half_close_expired(bc)) {
            service_tcp_stream(bc);
            /* Arm only after the last accepted byte has left the USART. */
            (void)tcp_half_close_expired(bc);
            break;
        }
        /* Peer has already closed. Avoid graceful disconnect(), which spin-
         * waits inside ioLibrary and can stall the realtime service socket. */
        on_session_close(bc);
        (void)close(bc->sock);
        /* Fall through and relisten immediately so rapid SDK reopen loops do
         * not see a transient closed/refused window. */
        /* fallthrough */

    case SOCK_CLOSED:
        /* SF_TCP_NODELAY only -- SF_TCP_ALIGN combined with this DMA
         * data path produced fixed-garbage on recv() during early
         * bring-up. Re-introduce ALIGN later if profiling justifies it. */
        if (socket(bc->sock, Sn_MR_TCP, bc->port, SF_TCP_NODELAY) < 0) {
            break;
        }
        /* Fall through; socket() leaves the W5300 in SOCK_INIT. */
        /* fallthrough */

    case SOCK_INIT:
        (void)listen(bc->sock);
        break;

    case SOCK_LISTEN:
    case SOCK_SYNSENT:
    case SOCK_SYNRECV:
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSING:
    case SOCK_TIME_WAIT:
    case SOCK_LAST_ACK:
        on_session_close(bc);
        (void)close(bc->sock);
        (void)socket(bc->sock, Sn_MR_TCP, bc->port, SF_TCP_NODELAY);
        (void)listen(bc->sock);
        break;

    default:
        break;
    }
}

static void channel_run(bridge_channel_t *bc)
{
    s_diag[bc->ch_idx].last_run_ms = HAL_GetTick();
    if (s_net_tx_staged_len[bc->ch_idx] != 0u && !poll_net_tx(bc)) {
        return;
    }
    if (channel_apply_pending_socket_config(bc)) {
        return;
    }
    uint8_t sr = getSn_SR(bc->sock);
    channel_apply_pending_baud(bc);

    if (bc->proto == BRIDGE_PROTO_UDP) {
        service_udp_channel(bc, sr);
    } else {
        service_tcp_channel(bc, sr);
    }
}

/* Per-channel 1 ms tick: exact ring overrun accounting, USART error sweep,
 * RX DMA watchdog. */
static void channel_1ms(bridge_channel_t *bc)
{
    /* Progress completion and recover faults even while the socket is closed. */
    (void)tx_dma_poll_done(bc);

    (void)rx_ring_poll(bc);

    /* USART error edges (ORE/FE/NE/PE). On STM32H5 the USART gates
     * its RX DMA request line while ORE is latched; clearing ORECF
     * re-arms it so the channel resumes filling the ring. */
    uint32_t isr = bc->uart->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        diag_capture(bc, BD_UART_ERROR);
        bc->uart_err++;
        bc->uart->ICR = (USART_ICR_ORECF | USART_ICR_FECF |
                         USART_ICR_NECF  | USART_ICR_PECF);
    }

    /* Clear errors and rearm RX if DMA stopped after a block or faulted. */
    bc->last_rx_csr = rx_chan_csr(bc);
    uint32_t csr_err = bc->last_rx_csr &
                       (DMA_CSR_DTEF | DMA_CSR_USEF | DMA_CSR_ULEF);
    uint8_t  rx_en   = LL_DMA_IsEnabledChannel(bc->dma_rx, bc->dma_rx_chan);
    if (csr_err != 0u || !rx_en) {
        diag_capture(bc, BD_RX_ERROR);
        rx_dma_reset_and_drop(bc, 1u);
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
void bridge_engine_init(void)
{
    TRACE_CONTEXT();
#if K1_HAT_DETAILED_PROFILING
    bridge_timing_trace_configure(SystemCoreClock, s_diag_boot_id);
#endif
    for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; i++) {
        bridge_channel_t *bc = &g_bridges[i];

        /* Load persisted CTBL parameters at boot. Runtime baud writes are
         * applied later through the pending-baud path without reinitializing
         * the bridge or inspecting its payload. */
        bc->proto   = ctbl_proto(bc);
        bc->port    = ctbl_port(bc);
        bc->baud_hz = ctbl_baud_hz(bc);

        /* Apply baudrate + DE timing to the UART. CubeMX initialised
         * everything at 115200 with DE 5/4; rewrite from CTBL. */
        bridge_uart_apply_baud(bc->uart, bc->baud_hz);

        /* Reset per-channel runtime state. */
        bc->rx_rd          = 0;
        bc->rx_dma_wraps   = 0u;
        bc->rx_produced_total = 0u;
        bc->rx_consumed_total = 0u;
        bc->tx_dma_busy    = 0;
        bc->tx_deadline_ms = 0u;
        bc->baud_apply_pending = 0u;
        bc->prev_sr        = 0xFFu;
        bc->udp_peer_valid = 0;
        bc->udp_peer_port  = 0;
        bc->udp_peer_ip[0] = 0; bc->udp_peer_ip[1] = 0;
        bc->udp_peer_ip[2] = 0; bc->udp_peer_ip[3] = 0;
        bc->eth_to_485     = 0;
        bc->rs485_to_eth   = 0;
        bc->rx_overflow    = 0;
        bc->rx_snapshot_recoveries = 0u;
        bc->tx_busy_skips  = 0;
        bc->uart_err       = 0;
        bc->rx_dma_rearms  = 0;
        bc->tx_dma_errors  = 0;
        bc->tx_timeouts    = 0;
        bc->net_tx_backpressure = 0u;
        bc->net_tx_success = 0u;
        bc->net_tx_ambiguous = 0u;
        bc->last_rx_csr    = 0;
        prof_reset_channel(bc);
        wiznet_async_tx_w5300_init(&s_net_tx[i], bc->sock);
        reset_net_tx_state(bc);
        socket_set_bounded_rx_counter(bc->sock, 1u);

        /* Pre-invalidate the whole RX ring once so the very first
         * reads don't pull stale BSS-zero / boot cache lines. */
        dcache_op_range(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                        bc->rx_ring, BRIDGE_RX_RING_SIZE);

        /* Re-arm both DMA channels from scratch. The CubeMX init
         * already enabled the channels and parked stack-local link
         * nodes at CLLR; we overwrite both with our static node so
         * the channels actually keep filling/draining the ring. */
        tx_dma_setup(bc);
        rx_dma_arm  (bc);
        s_diag[i].rx_epoch++;

        /* Open the W5300 socket. UDP is opened immediately; TCP is
         * left to the per-tick state machine (CLOSED -> open -> INIT
         * -> listen) so the same code path also recovers from any
         * later force-close. */
        if (net_app_hardware_ready() && !g_usb_debug_active &&
            bc->proto == BRIDGE_PROTO_UDP) {
            (void)socket(bc->sock, Sn_MR_UDP, bc->port, SF_IO_NONBLOCK);
        }
    }

    g_initialised = 1;
}

void bridge_engine_run(void)
{
    TRACE_POLL();
    if (!g_initialised) {
        return;
    }
    if (g_usb_debug_active) {
        /* Control-port edits can target unselected channels too. */
        for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; i++) {
            if (!g_bridges[i].baud_apply_pending) continue;
            (void)tx_dma_poll_done(&g_bridges[i]);
            channel_apply_pending_baud(&g_bridges[i]);
        }
        return;
    }
    /* Every channel still gets one visit; rotate who pays the least queueing
     * behind the shared CPU/FMC work. Same-channel TX remains serialized. */
    uint8_t index = g_service_start;
    g_service_start = (uint8_t)((index + 1u) % BRIDGE_NUM_CHANNELS);
    for (uint8_t visited = 0; visited < BRIDGE_NUM_CHANNELS; ++visited) {
        channel_run(&g_bridges[index]);
        if (++index == BRIDGE_NUM_CHANNELS) {
            index = 0u;
        }
    }
}

void bridge_engine_set_usb_debug_active(uint8_t active)
{
    uint8_t next = active ? 1u : 0u;
    if (g_usb_debug_active == next) {
        return;
    }

    TRACE_CONTEXT();
    g_usb_debug_active = next;
    if (!g_initialised) {
        return;
    }

    for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; i++) {
        bridge_channel_t *bc = &g_bridges[i];
        abort_net_tx(bc);
        tx_dma_abort(bc);
        if (!next) {
            /* USB line coding is temporary. Restore the current CT, including
             * explicit control-port edits, before Ethernet can accept data. */
            LL_DMA_DisableChannel(bc->dma_rx, bc->dma_rx_chan);
            bc->baud_hz = ctbl_baud_hz(bc);
            bridge_uart_apply_baud(bc->uart, bc->baud_hz);
            bc->baud_apply_pending = 0u;
        }
        rx_dma_reset_and_drop(bc, 0u);
        bc->udp_peer_valid = 0u;
        bc->prof_active = 0u;
    }
    g_broadcast_rx_source = -1;
    g_broadcast_rx_round_robin = 0u;
}

uint8_t bridge_engine_usb_debug_active(void)
{
    return g_usb_debug_active;
}

uint8_t bridge_engine_broadcast_tx_ready(void)
{
    if (!g_initialised || !g_usb_debug_active) {
        return 0U;
    }

    uint8_t failed = 0U;
    uint8_t ready = 1U;
    for (uint8_t index = 0U; index < usb_count; index++) {
        bridge_channel_t *channel = usb_channels[index];
        if (tx_dma_has_error(channel)) {
            failed = 1U;
        }
        if (!tx_dma_poll_done(channel)) {
            ready = 0U;
        }
    }
    if (failed) {
        g_broadcast_tx_error++;
        for (uint8_t index = 0U; index < usb_count; index++) {
            abort_net_tx(usb_channels[index]);
            tx_dma_abort(usb_channels[index]);
            rx_dma_reset_and_drop(usb_channels[index], 1U);
        }
        return 1U;
    }
    return ready;
}

uint8_t bridge_engine_broadcast_rx_busy(void)
{
    if (!g_initialised || !g_usb_debug_active) {
        return 0U;
    }

    for (uint8_t index = 0U; index < BRIDGE_NUM_CHANNELS; index++) {
        bridge_channel_t *channel = &g_bridges[index];
        const uint32_t pending = rx_ring_poll(channel);
        if (((usb_mask & (1u << index)) && pending != 0u) || !s_rx_snapshot_valid[channel->ch_idx] ||
            LL_USART_IsActiveFlag_BUSY(channel->uart) ||
            LL_USART_IsActiveFlag_RXNE_RXFNE(channel->uart)) {
            return 1U;
        }
    }
    return 0U;
}

uint8_t bridge_engine_broadcast_write(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || len > BRIDGE_TX_BUF_SIZE ||
        !bridge_engine_broadcast_tx_ready()) {
        return 0U;
    }

    dcache_op_range(LL_DCACHE_COMMAND_CLEAN_BY_ADDR, (void *)data, len);
    for (uint8_t index = 0; index < usb_count; index++) {
        bridge_channel_t *channel = usb_channels[index];
        channel->eth_to_485 += len;
        tx_dma_start_from(channel, data, len);
    }
    return 1U;
}

uint16_t bridge_engine_broadcast_read(uint8_t *out, uint16_t max_len)
{
    if (!g_initialised || !g_usb_debug_active || out == NULL || max_len == 0U) {
        return 0U;
    }

    if (g_broadcast_rx_source < 0) {
        for (uint8_t offset = 0U; offset < usb_count; offset++) {
            uint8_t index = (uint8_t)(g_broadcast_rx_round_robin + offset);
            if (index >= usb_count) index -= usb_count;
            if (rx_ring_poll(usb_channels[index]) != 0u) {
                g_broadcast_rx_source = (int8_t)index;
                g_broadcast_quiet_started = 0U;
                break;
            }
        }
    }
    if (g_broadcast_rx_source < 0) {
        return 0U;
    }

    uint8_t source = (uint8_t)g_broadcast_rx_source;
    bridge_channel_t *channel = usb_channels[source];
    uint16_t length = bridge_engine_host_read(channel->ch_idx, out, max_len);
    if (rx_ring_poll(channel) != 0u || !s_rx_snapshot_valid[channel->ch_idx] ||
        LL_USART_IsActiveFlag_RXNE_RXFNE(channel->uart)) {
        g_broadcast_quiet_started = 0U;
        return length;
    }
    if (LL_USART_IsActiveFlag_IDLE(channel->uart)) {
        LL_USART_ClearFlag_IDLE(channel->uart);
    } else {
        /* RX DMA recovery clears IDLE. An empty recovered channel may never
         * see another edge, while replies queue on the other ports.
         * Release only after two quiet 8N1 frames at the actual line rate. */
        uint32_t now = HAL_GetTick();
        if (length != 0U || !g_broadcast_quiet_started) {
            g_broadcast_quiet_since = now;
            g_broadcast_quiet_started = 1U;
            return length;
        }
        uint32_t elapsed = now - g_broadcast_quiet_since;
        /* A tick can advance immediately after the first observation. */
        if (elapsed <= 1U || elapsed <= (20000U + channel->baud_hz - 1U) / channel->baud_hz) {
            return length;
        }
    }
    g_broadcast_rx_round_robin = source + 1U < usb_count ? source + 1U : 0U;
    g_broadcast_rx_source = -1;
    return length;
}

uint8_t bridge_engine_broadcast_set_baud(uint32_t baud_hz)
{
    if (!g_initialised || !g_usb_debug_active || !bridge_baud_supported(baud_hz) ||
        !bridge_engine_broadcast_tx_ready()) {
        return 0U;
    }
    for (uint8_t index = 0; index < usb_count; index++) {
        bridge_channel_t *channel = usb_channels[index];
        if (rx_ring_poll(channel) != 0u ||
            !s_rx_snapshot_valid[channel->ch_idx] ||
            LL_USART_IsActiveFlag_BUSY(channel->uart) ||
            LL_USART_IsActiveFlag_RXNE_RXFNE(channel->uart)) {
            return 0U;
        }
    }
    for (uint8_t index = 0; index < usb_count; index++) {
        bridge_channel_t *channel = usb_channels[index];
        bridge_uart_apply_baud(channel->uart, baud_hz);
        rx_dma_reset_and_drop(channel, 0U);
        channel->baud_hz = baud_hz;
        channel->baud_apply_pending = 0U;
    }
    g_broadcast_rx_source = -1;
    return 1U;
}

void bridge_engine_broadcast_reset(void)
{
    if (!g_initialised) {
        return;
    }
    for (uint8_t index = 0U; index < BRIDGE_NUM_CHANNELS; index++) {
        abort_net_tx(&g_bridges[index]);
        tx_dma_abort(&g_bridges[index]);
        rx_dma_reset_and_drop(&g_bridges[index], 0U);
    }
    g_broadcast_rx_source = -1;
    g_broadcast_rx_round_robin = 0u;
}

void bridge_usb_select(uint8_t mask)
{
    uint8_t count = 0u;
    for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; ++i) {
        if (mask & (1u << i)) usb_channels[count++] = &g_bridges[i];
    }
    usb_count = count;
    usb_mask = mask;
    bridge_engine_broadcast_reset();
}

uint32_t bridge_usb_slowest_baud(void)
{
    uint32_t rate = usb_count ? usb_channels[0]->baud_hz : 0u;
    for (uint8_t i = 1u; i < usb_count; ++i) {
        if (usb_channels[i]->baud_hz < rate) rate = usb_channels[i]->baud_hz;
    }
    return rate;
}

uint16_t bridge_engine_host_read(uint8_t ch_idx, uint8_t *out,
                                 uint16_t max_len)
{
    if (!g_initialised || ch_idx >= BRIDGE_NUM_CHANNELS ||
        out == NULL || max_len == 0u) {
        return 0u;
    }

    bridge_channel_t *bc = &g_bridges[ch_idx];
    uint32_t pending = rx_ring_poll(bc);
    uint16_t rd = bc->rx_rd;
    if (pending == 0u) {
        return 0u;
    }

    uint16_t first_len = (uint16_t)(BRIDGE_RX_RING_SIZE - rd);
    if ((uint32_t)first_len > pending) {
        first_len = (uint16_t)pending;
    }
    if (first_len > max_len) {
        first_len = max_len;
    }

    dcache_op_range(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                    &bc->rx_ring[rd], first_len);
    uint32_t consumer_before = bc->rx_consumed_total;
    memcpy(out, &bc->rx_ring[rd], first_len);
    (void)rx_ring_poll(bc);
    if (!s_rx_snapshot_valid[bc->ch_idx] ||
        bc->rx_consumed_total != consumer_before) {
        return 0u;
    }
    rx_ring_consume(bc, first_len);
    bc->rs485_to_eth += first_len;
    prof_note_rx_first(bc);
    prof_finish(bc, prof_now(), 0u);
    return first_len;
}

void bridge_engine_request_baud_apply(uint8_t ch_idx)
{
    if (ch_idx < BRIDGE_NUM_CHANNELS) {
        g_bridges[ch_idx].baud_apply_pending = 1u;
    }
}

void bridge_engine_request_baud_apply_for_ctbl_write(uint16_t address,
                                                     uint16_t length)
{
    if (length == 0u) {
        return;
    }

    uint16_t end = (uint16_t)(address + length);
    for (uint8_t i = 0u; i < BRIDGE_NUM_CHANNELS; i++) {
        uint16_t baud_addr = (uint16_t)(BRIDGE_CTBL_BAUD_BASE + i);
        if (address <= baud_addr && baud_addr < end) {
            bridge_engine_request_baud_apply(i);
        }
    }
}

void bridge_engine_1ms_tick(void)
{
    if (!g_initialised) {
        return;
    }
    for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; i++) {
        channel_1ms(&g_bridges[i]);
    }
}

uint8_t bridge_engine_profile_read(uint16_t address, uint8_t *data,
                                   uint16_t length)
{
    if (data == NULL || length == 0u) {
        return 0u;
    }
    if (address < BRIDGE_PROFILE_BASE_ADDR) {
        return 0u;
    }
    uint16_t rel = (uint16_t)(address - BRIDGE_PROFILE_BASE_ADDR);
    if ((uint32_t)rel + (uint32_t)length > (uint32_t)BRIDGE_PROFILE_SIZE) {
        return 0u;
    }

    uint8_t block[BRIDGE_PROFILE_SLOT_SIZE];
    if (rel < BRIDGE_PROFILE_HEADER_SIZE) {
        uint16_t take = BRIDGE_PROFILE_HEADER_SIZE - rel;
        if (take > length) {
            take = length;
        }
        profile_encode_header(block);
        memcpy(data, block + rel, take);
        data += take;
        length -= take;
        rel += take;
    }
    while (length != 0u) {
        uint16_t pos = rel - BRIDGE_PROFILE_HEADER_SIZE;
        uint16_t start = pos % BRIDGE_PROFILE_SLOT_SIZE;
        uint16_t take = BRIDGE_PROFILE_SLOT_SIZE - start;
        if (take > length) {
            take = length;
        }
        profile_encode_slot(block, &g_bridges[pos / BRIDGE_PROFILE_SLOT_SIZE],
                            start, start + take);
        memcpy(data, block + start, take);
        data += take;
        length -= take;
        rel += take;
    }
    return 1u;
}

/* CT 60..67: applied baud indices, pending mask and transport owner.
 * CT 768..799: layout version, busy, UDP and configuration-pending masks,
 * then one 32-bit rejected-peer count per socket. Bit zero is channel 1. */
uint8_t bridge_status_read(uint16_t address, uint8_t *out, uint16_t length)
{
    uint8_t data[BRIDGE_STATUS_SIZE] = {0};
    const uint8_t baud = address < BRIDGE_STATUS_BASE;
    const uint16_t offset = address - (baud ? BRIDGE_BAUD_STATUS_BASE : BRIDGE_STATUS_BASE);
    if ((uint32_t)offset + length > (baud ? 8u : sizeof(data))) return 0u;
    if (baud) data[7] = g_usb_debug_active;
    else data[0] = 1u;
    for (unsigned i = 0; i < BRIDGE_NUM_CHANNELS; ++i) {
        const bridge_channel_t *bc = &g_bridges[i];
        if (baud) {
            uint8_t idx = 0;
            while (idx < CYCLO_DXL_BAUD_INDEX_COUNT && cyclo_dxl_baudrate_from_index(idx, 0u) != bc->baud_hz) ++idx;
            data[i] = idx == 9u ? 255u : idx;
            data[6] |= bc->baud_apply_pending << i;
        } else {
            if (bc->tx_dma_busy || s_net_tx_staged_len[i] ||
                bc->rx_produced_total != bc->rx_consumed_total) data[1] |= 1u << i;
            if (bc->proto == BRIDGE_PROTO_UDP) data[2] |= 1u << i;
            if (bc->proto != ctbl_proto(bc) || bc->port != ctbl_port(bc)) data[3] |= 1u << i;
            put_u32_le(data, 4u + 4u * i, bc->udp_peer_conflicts);
        }
    }
    memcpy(out, data + offset, length);
    return 1u;
}

void bridge_engine_profile_reset(void)
{
    g_broadcast_tx_error = 0U;
    for (uint8_t i = 0u; i < BRIDGE_NUM_CHANNELS; i++) {
        bridge_channel_t *bc = &g_bridges[i];
        prof_reset_channel(bc);
        bc->eth_to_485 = 0u;
        bc->rs485_to_eth = 0u;
        bc->udp_peer_conflicts = 0u;
        bc->rx_overflow = 0u;
        bc->rx_snapshot_recoveries = 0u;
        bc->tx_busy_skips = 0u;
        bc->uart_err = 0u;
        bc->rx_dma_rearms = 0u;
        bc->tx_dma_errors = 0u;
        bc->tx_timeouts = 0u;
        bc->net_tx_backpressure = 0u;
        bc->net_tx_success = 0u;
        bc->net_tx_ambiguous = 0u;
        bc->last_rx_csr = 0u;
    }
}

uint8_t bridge_engine_flash_idle(void)
{
    if (!g_initialised) {
        return 1u;
    }
    for (uint8_t index = 0u; index < BRIDGE_NUM_CHANNELS; index++) {
        bridge_channel_t *channel = &g_bridges[index];
        if (channel->tx_dma_busy != BRIDGE_TX_IDLE ||
            s_net_tx_staged_len[index] != 0u ||
            channel->baud_apply_pending != 0u ||
            ctbl_proto(channel) != channel->proto ||
            ctbl_port(channel) != channel->port ||
            rx_ring_poll(channel) != 0u ||
            !s_rx_snapshot_valid[channel->ch_idx] ||
            (net_app_hardware_ready() && !socket_rx_is_stably_empty(channel))) {
            return 0u;
        }
    }
    return 1u;
}


/* These snapshots are software coherent, not simultaneous hardware samples.
 * GPDMA keeps running under PRIMASK. The two CSR/remaining observations and
 * pending TC allow a reader to detect a reload boundary without clearing it.
 * No RDR access, DMA poll/recovery, printf, allocation or Flash here. */
static void diag_build(bridge_channel_t *bc, bridge_diag_snapshot_t *out,
                       uint32_t reason, uint32_t sequence)
{
    uint32_t *w = out->word;
    const bridge_diag_progress_t *d = &s_diag[bc->ch_idx];
    memset(out, 0, sizeof(*out));
    w[0] = sequence; w[1] = s_diag_boot_id; w[2] = HAL_GetTick();
    w[3] = reason; w[4] = bc->ch_idx; w[5] = bc->port;
    w[6] = bc->baud_hz; w[7] = bc->proto | ((uint32_t)bc->sock << 8);
    w[8] = bc->tx_dma_busy; w[9] = bc->tx_deadline_ms;
    w[10] = d->tx_length; w[11] = d->last_run_ms;
    w[12] = bc->uart->ISR; w[13] = bc->uart->CR1; w[14] = bc->uart->CR3;
    DMA_Channel_TypeDef *tx = (DMA_Channel_TypeDef *)
        ((uintptr_t)bc->dma_tx + LL_DMA_CH_OFFSET_TAB[bc->dma_tx_chan]);
    w[15] = tx->CSR; w[16] = tx->CBR1; w[17] = tx->CCR;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    w[18] = bc->rx_dma_wraps;
    w[19] = rx_chan_csr(bc);
    w[20] = LL_DMA_GetBlkDataLength(bc->dma_rx, bc->dma_rx_chan);
    w[21] = rx_chan_csr(bc);
    w[22] = LL_DMA_GetBlkDataLength(bc->dma_rx, bc->dma_rx_chan);
    if (primask == 0u) { __enable_irq(); }
    w[23] = bc->rx_produced_total; w[24] = bc->rx_consumed_total;
    w[25] = d->rx_epoch;
    /* Explicit capture/fault only: no additional W5300 reads per packet. */
    if (net_app_hardware_ready() && !g_usb_debug_active) {
        w[26] = getSn_SR(bc->sock); w[27] = getSn_IR(bc->sock) |
            ((uint32_t)s_net_tx[bc->ch_idx].core.last_send_irqs << 16);
    } else { w[26] = 0xffffffffu; w[27] = 0xffffffffu; }
    w[28] = (uint32_t)bc->udp_peer_ip[0] |
        ((uint32_t)bc->udp_peer_ip[1] << 8) |
        ((uint32_t)bc->udp_peer_ip[2] << 16) |
        ((uint32_t)bc->udp_peer_ip[3] << 24);
    w[29] = bc->udp_peer_port | ((uint32_t)bc->udp_peer_valid << 16);
    w[30] = s_net_tx[bc->ch_idx].core.state;
    w[31] = s_net_tx_staged_len[bc->ch_idx];
    for (uint8_t i = 0; i < BD_STAGE_COUNT; ++i) {
        w[32u + i * 3u] = d->stage[i].count;
        w[33u + i * 3u] = d->stage[i].bytes;
        w[34u + i * 3u] = d->stage[i].last_ms;
    }
    w[56] = d->occurrences; w[57] = d->reasons;
    w[58] = d->last_fault_ms; w[59] = d->recv_failures;
    w[60] = bc->net_tx_ambiguous; w[61] = bc->tx_busy_skips;
    w[62] = g_usb_debug_active; w[63] = d->last_recv_failure_ms;
}

static void diag_capture(bridge_channel_t *bc, uint32_t reason)
{
    TRACE_NOTE(bc, BT_FAULT, reason, bc->rx_produced_total);
    if (!g_initialised) { return; }
    bridge_diag_progress_t *d = &s_diag[bc->ch_idx];
    if (d->occurrences != UINT32_MAX) { d->occurrences++; }
    d->reasons |= 1u << reason;
    d->last_fault_ms = HAL_GetTick();
    if (s_diag_first[bc->ch_idx].word[0] != 0u) { return; }
    diag_build(bc, &s_diag_first[bc->ch_idx], reason, ++s_diag_sequence);
}

void bridge_diagnostics_set_boot_id(uint32_t boot_id) { s_diag_boot_id = boot_id; }
const bridge_diag_snapshot_t *bridge_diagnostics_first(uint8_t channel)
{ return channel < BRIDGE_NUM_CHANNELS ? &s_diag_first[channel] : NULL; }
const bridge_diag_progress_t *bridge_diagnostics_progress(uint8_t channel)
{ return channel < BRIDGE_NUM_CHANNELS ? &s_diag[channel] : NULL; }

uint8_t bridge_diagnostics_write(uint16_t address, const uint8_t *data,
                                 uint16_t length)
{
    /* [0xb1, operation: 0=freeze view / 1=host read failure, mask, 0, cookie LE32].
     * Captures only RAM. Does not clear/rearm/reset/configure hardware.
     * Single foreground service owner; generation detects interleaved clients. */
    if (!g_initialised || address != BRIDGE_DIAG_COMMAND || length != 8u ||
        data == NULL || data[0] != 0xb1u || data[1] > 1u ||
        (data[2] & ~0x1fu) != 0u || data[3] != 0u ||
        (data[1] == 1u && data[2] == 0u)) { return 0u; }
    for (uint8_t i = 0; i < BRIDGE_NUM_CHANNELS; ++i) {
        if (data[1] == 1u && (data[2] & (1u << i))) {
            diag_capture(&g_bridges[i], BD_HOST_READ_FAILURE);
        }
        diag_build(&g_bridges[i], &s_diag_view[i], 0u, s_diag_sequence);
        s_diag_view[BRIDGE_NUM_CHANNELS + i] = s_diag_first[i];
    }
    s_diag_cookie = (uint32_t)data[4] | ((uint32_t)data[5] << 8) |
        ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
    s_diag_view_ms = HAL_GetTick();
    s_diag_generation++;
    return 1u;
}

uint8_t bridge_diagnostics_read(uint16_t address, uint8_t *data, uint16_t length)
{
    if (!data || !length || address < BRIDGE_DIAG_BASE ||
        (uint32_t)address + length > BRIDGE_DIAG_BASE + BRIDGE_DIAG_SIZE) {
        return 0u;
    }
    /* This foreground-owned diagnostic view is frozen until the next
     * explicit capture. Its little-endian words are already in wire order. */
    _Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "H5 word order");
    _Static_assert(sizeof(s_diag_view) == BRIDGE_DIAG_SIZE - BRIDGE_DIAG_HEADER_SIZE,
                   "diagnostic slot layout");
    uint32_t offset = address - BRIDGE_DIAG_BASE;
    if (offset < BRIDGE_DIAG_HEADER_SIZE) {
        const uint32_t header[] = {
            0x47444942u, 1u, BRIDGE_DIAG_SLOT_SIZE, BRIDGE_NUM_CHANNELS,
            s_diag_cookie, s_diag_generation, s_diag_boot_id, s_diag_view_ms
        };
        _Static_assert(sizeof(header) == BRIDGE_DIAG_HEADER_SIZE, "diagnostic header layout");
        uint16_t n = (uint16_t)(BRIDGE_DIAG_HEADER_SIZE - offset);
        if (n > length) n = length;
        memcpy(data, (const uint8_t *)&header + offset, n);
        if (n == length) return 1u;
        data += n;
        length -= n;
        offset += n;
    }
    memcpy(data, (const uint8_t *)&s_diag_view + (offset - BRIDGE_DIAG_HEADER_SIZE), length);
    return 1u;
}

#if K1_HAT_DETAILED_PROFILING
/* Exact RAM-only trace commands, processed in foreground like the CT view. */
uint8_t bridge_engine_timing_trace_write(uint16_t address, const uint8_t *data,
                                        uint16_t length)
{
    bridge_timing_trace_configure(
        (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ? SystemCoreClock : 0u,
        s_diag_boot_id);
    return bridge_timing_trace_write(address, data, length, DWT->CYCCNT, HAL_GetTick());
}
#endif
