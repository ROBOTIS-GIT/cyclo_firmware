/**
 * bridge_engine.h - Multi-channel Ethernet <-> UART transparent bridge.
 *
 * Each channel pairs a W5300 socket with one UART.
 *
 *   PC <--TCP/UDP:portN--> W5300 sockN <--FMC--> bridge_engine_run()
 *      <--copy--> per-ch TX buf --GPDMA M2P--> UARTn->TDR --> UART line
 *
 *   UART line --> UARTn->RDR --GPDMA P2M circular--> per-ch RX ring
 *      <--copy-- bridge_engine_run() --send/sendto--> W5300 sockN
 *
 * bridge_engine_init() sets up each channel's baud rate, protocol, port,
 * static GPDMA nodes and buffers. Socket access is gated on verified
 * W5300 startup and ownership of the UARTs. The shared foreground loop
 * services one channel at a time.
 */
#ifndef ETHERNET_BRIDGE_ENGINE_H_
#define ETHERNET_BRIDGE_ENGINE_H_

#ifndef K1_HAT_DETAILED_PROFILING
#define K1_HAT_DETAILED_PROFILING 0
#endif

#include <stdint.h>
#include "bridge_diagnostics.h"
#include "bridge_timing_trace.h"


#include "stm32h5xx.h"
#include "stm32h5xx_ll_dma.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BRIDGE_NUM_CHANNELS BRIDGE_CHANNEL_COUNT
#define BRIDGE_BAUD_STATUS_BASE 60u
#define BRIDGE_STATUS_BASE 768u
#define BRIDGE_STATUS_SIZE 32u

#include "hub_settings.h"
#define BRIDGE_CTBL_PROTO_BASE HUB_PROTOCOL
#define BRIDGE_CTBL_PORT_BASE HUB_PORT
#define BRIDGE_CTBL_BAUD_BASE HUB_CHANNEL_BAUD

/* Protocol values stored in CTBL. Match Dynamixel Wizard 2.0 enum order:
 * 0 = TCP, 1 = UDP. Anything else falls back to TCP. */
#define BRIDGE_PROTO_TCP            0u
#define BRIDGE_PROTO_UDP            1u

/* Per-channel ring/buffer sizes. Powers of two so the RX wraparound
 * is a bitmask, and >= 64 B (one cache line on STM32H5). 4 KB RX is
 * ~290 ms of buffered line traffic at 115200 and ~8 ms at 4 Mbps,
 * comfortably above one main-loop polling interval. */
#define BRIDGE_RX_RING_SIZE         4096u
/* Staging buffer for W5300 recv() -> UART DMA. Larger pulls amortise the
 * per-segment FMC recv/SEND overhead (matches socket.c send cap of 8 KB). */
#define BRIDGE_TX_BUF_SIZE          8192u

/* UART kernel clock. All bridge UARTs are clocked from PLL2Q (216 MHz)
 * per the CubeMX setup in Core/Src/usart.c. */
#define BRIDGE_UART_CLOCK_HZ        216000000U

/* Volatile profiling window exposed through the H5 DXL control-table view.
 * Reads are served by dxl_ctbl_bridge.c; these addresses are not persisted.
 *
 *  80..95    header
 *  96..599   six 84-byte per-channel slots
 */
#define BRIDGE_PROFILE_BASE_ADDR    80u
#define BRIDGE_PROFILE_HEADER_SIZE  16u
#define BRIDGE_PROFILE_SLOT_SIZE    84u
#define BRIDGE_PROFILE_SIZE         (BRIDGE_PROFILE_HEADER_SIZE + \
                                     (BRIDGE_NUM_CHANNELS * BRIDGE_PROFILE_SLOT_SIZE))
#define BRIDGE_PROFILE_RESET_ADDR   94u

/* ------------------------------------------------------------------
 * Per-channel record. Static storage; populated entirely at compile
 * time except for the runtime state at the bottom.
 * ------------------------------------------------------------------ */
typedef struct {
    /* --- identity (compile-time) --------------------------------- */
    uint8_t          ch_idx;            /* 0..BRIDGE_NUM_CHANNELS-1 */
    uint8_t          sock;              /* W5300 socket index 0..7 */

    /* --- CTBL field addresses (compile-time) --------------------- */
    uint16_t         ctbl_proto_addr;   /* one byte */
    uint16_t         ctbl_port_addr;    /* two bytes LE */
    uint16_t         ctbl_baud_addr;    /* one byte, DXL baud index */

    /* --- UART (compile-time) ------------------------------------- */
    USART_TypeDef   *uart;

    /* --- GPDMA (compile-time) ------------------------------------ */
    DMA_TypeDef     *dma_rx;
    uint32_t         dma_rx_chan;       /* LL_DMA_CHANNEL_x */
    uint32_t         dma_rx_request;    /* LL_GPDMAx_REQUEST_y_RX */
    DMA_TypeDef     *dma_tx;
    uint32_t         dma_tx_chan;
    uint32_t         dma_tx_request;

    /* --- buffers (compile-time pointers to static cache-aligned
     *     storage; see bridge_engine.c) --------------------------- */
    uint8_t                     *rx_ring;     /* BRIDGE_RX_RING_SIZE bytes */
    LL_DMA_LinkNodeTypeDef      *rx_node;
    uint8_t                     *tx_buf;      /* BRIDGE_TX_BUF_SIZE bytes */

    /* --- runtime state (zero-init; populated by bridge_engine_init) - */
    uint16_t         rx_rd;             /* app read index 0..RX_RING_SIZE-1 */
    volatile uint32_t rx_dma_wraps;      /* completed DMA ring blocks */
    uint32_t         rx_produced_total; /* absolute producer byte count */
    uint32_t         rx_consumed_total; /* absolute consumer byte count */
    uint8_t          tx_dma_busy;
    uint32_t         tx_deadline_ms;
    uint8_t          proto;             /* applied at init from CTBL */
    uint16_t         port;              /* applied at init from CTBL */
    uint32_t         baud_hz;           /* applied at init from CTBL idx */
    uint8_t          baud_apply_pending;
    uint8_t          prev_sr;
    /* UDP transport: most recent peer that sent us a datagram */
    uint8_t          udp_peer_ip[4];
    uint16_t         udp_peer_port;
    uint8_t          udp_peer_valid;
    uint32_t         udp_peer_conflicts;

    /* --- counters and UART diagnostics --------------------------- */
    uint32_t         eth_to_485;        /* bytes forwarded ETH -> UART */
    uint32_t         rs485_to_eth;      /* bytes forwarded UART -> ETH */
    uint32_t         rx_overflow;
    uint32_t         rx_snapshot_recoveries; /* ambiguous snapshot epoch drops */
    uint32_t         tx_busy_skips;
    uint32_t         uart_err;
    uint32_t         rx_dma_rearms;
    uint32_t         tx_dma_errors;
    uint32_t         tx_timeouts;
    uint32_t         net_tx_backpressure;
    uint32_t         net_tx_success;
    uint32_t         net_tx_ambiguous;
    uint32_t         last_rx_csr;       /* last GPDMA RX CSR snapshot */

    /* --- lightweight transaction profiler ------------------------ */
    uint8_t          prof_active;
    uint32_t         prof_eth_rx_cycle;
    uint32_t         prof_tx_start_cycle;
    uint32_t         prof_tx_done_cycle;
    uint32_t         prof_rx_first_cycle;
    uint32_t         prof_recv_cycles;

    uint32_t         prof_count;
    uint64_t         prof_total_sum;
    uint64_t         prof_eth_to_tx_sum;
    uint64_t         prof_tx_wire_sum;
    uint64_t         prof_wait_resp_sum;
    uint64_t         prof_rx_to_eth_sum;
    uint64_t         prof_recv_sum;
    uint64_t         prof_send_sum;
    uint32_t         prof_total_max;
    uint32_t         prof_eth_to_tx_max;
    uint32_t         prof_tx_wire_max;
    uint32_t         prof_wait_resp_max;
    uint32_t         prof_rx_to_eth_max;
    uint32_t         prof_recv_max;
    uint32_t         prof_send_max;
    uint32_t         prof_recv_fail;
    uint32_t         prof_send_fail;
    uint32_t         prof_active_overwrite;
    uint32_t         prof_udp_no_peer;
    uint32_t         prof_wrapped_tx_busy;
} bridge_channel_t;

extern bridge_channel_t g_bridges[BRIDGE_NUM_CHANNELS];

/* ------------------------------------------------------------------
 * Public API. Called by net_app.c.
 * ------------------------------------------------------------------ */

/**
 * @brief Initialise all bridge channels.
 *
 * Reads the CTBL (Socket Protocol/Port @34..51, DXL baudrate @54..59)
 * to pick per-channel parameters, applies the baudrates to the UARTs,
 * arms each channel's GPDMA RX (circular ring) and TX (one-shot), and
 * opens the W5300 sockets for the chosen protocol. Idempotent: a
 * second call reinitialises everything from the current CTBL.
 *
 * Must be called AFTER wizchip_init() (so the W5300 socket buffers are
 * sized) and AFTER hub_settings_init() (so the parameter values are valid).
 */
void bridge_engine_init(void);

/**
 * @brief Drive all channels' state machines for one main-loop tick.
 *
 * Non-blocking. Iterates the bridge channels in order, advancing each one's
 * TCP listen/accept/disconnect lifecycle and forwarding any pending
 * bytes in either direction.
 */
void bridge_engine_run(void);

/**
 * @brief Route DXL bridge UARTs through the USB broadcast CDC instead of W5300.
 *
 * This keeps the UART/DMA backend alive but stops the normal Ethernet
 * socket state machines from consuming RX bytes while USB Debug Mode owns
 * all six channels. Passing 0 returns ownership to TCP/UDP sockets.
 */
void bridge_engine_set_usb_debug_active(uint8_t active);
uint8_t bridge_engine_usb_debug_active(void);

uint8_t bridge_engine_broadcast_write(const uint8_t *data, uint16_t len);
uint16_t bridge_engine_broadcast_read(uint8_t *out, uint16_t max_len);
uint8_t bridge_baud_supported(uint32_t baud_hz);
uint8_t bridge_engine_broadcast_set_baud(uint32_t baud_hz);
uint8_t bridge_engine_broadcast_tx_ready(void);
uint8_t bridge_engine_broadcast_rx_busy(void);
void bridge_usb_select(uint8_t mask);
uint32_t bridge_usb_slowest_baud(void);
uint8_t bridge_status_read(uint16_t address, uint8_t *out, uint16_t length);
void bridge_engine_broadcast_reset(void);

/**
 * @brief Read pending UART RX bytes from one bridge channel.
 *
 * Returns the number of bytes copied into out. The caller may call repeatedly
 * until 0 is returned.
 */
uint16_t bridge_engine_host_read(uint8_t ch_idx, uint8_t *out,
                                 uint16_t max_len);

/**
 * @brief 1 ms tick callback for stats / overflow detection.
 *
 * Called by net_app_run() in foreground after SysTick marks the work due.
 * Polls every channel's TX/RX DMA watchdog and USART error flags, increments
 * per-channel counters, and recovers halted channels. It must not run in an
 * interrupt because it reconfigures UART and DMA registers.
 */
void bridge_engine_1ms_tick(void);

/**
 * @brief Account one RX DMA block completion from the channel ISR.
 *
 * ch_idx uses the bridge channel numbering 0..5. The handler is intentionally
 * tiny: it clears TC and advances the absolute producer generation.
 */
void bridge_engine_rx_dma_irq(uint8_t ch_idx);

/**
 * @brief Read the volatile bridge profiling window.
 *
 * The returned bytes use little-endian fields. Returns 1 when the whole
 * requested range belongs to the profiling window, otherwise 0.
 */
uint8_t bridge_engine_profile_read(uint16_t address, uint8_t *data,
                                   uint16_t length);

/**
 * @brief Reset all accumulated bridge profiler counters.
 */
void bridge_engine_profile_reset(void);

uint8_t bridge_engine_timing_trace_write(uint16_t address, const uint8_t *data,
                                        uint16_t length);

/* True only when no bridge UART transfer or deferred baud change is active.
 * The persistent logger uses this as an idle-time Flash programming gate. */
uint8_t bridge_engine_flash_idle(void);

/**
 * @brief Request a live baud-rate reconfiguration for one bridge channel.
 *
 * The request is applied later from bridge_engine_run() when the channel
 * is idle enough to retune without truncating in-flight Ethernet/UART
 * traffic. ch_idx is 0..5 for channels 1..6.
 */
void bridge_engine_request_baud_apply(uint8_t ch_idx);

/**
 * @brief Mark all DXL channels touched by a CTBL write for live baud apply.
 *
 * CTBL addresses @54..59 hold the six channel baud indices.
 */
void bridge_engine_request_baud_apply_for_ctbl_write(uint16_t address,
                                                     uint16_t length);

/**
 * @brief Apply baudrate + DE timing to a single UART.
 *
 * Disables the USART, programs BRR via LL_USART_SetBaudRate(), picks
 * a sane DE assertion/deassertion time for the new bit time, then
 * re-enables and re-arms its DMA request lines. Used internally by
 * bridge_engine_init(); exposed for callers that want to retune
 * one channel without touching the others.
 */
void bridge_uart_apply_baud(USART_TypeDef *uart, uint32_t baud_hz);

#ifdef __cplusplus
}
#endif

#endif /* ETHERNET_BRIDGE_ENGINE_H_ */
