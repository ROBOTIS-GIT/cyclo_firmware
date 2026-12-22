/**
 * net_app.c - W5300 Ethernet application stack on STM32H5.
 *
 * Sequence at boot:
 *   1) Initialize UART/USB backends once without W5300 socket I/O.
 *   2) Progress bounded W5300 reset/self-test/configuration attempts in
 *      foreground. Readiness and failure details are exposed in the CT.
 *   3) Only after verified initialization, enable the six bridge sockets
 *      on 5001..5006 and the UDP configuration service on 5008.
 */

#include "net_app.h"
#include "hat_mac.h"

#include "main.h"
#include "hub_settings.h"
#include "bridge_engine.h"
#include "service_sock.h"
#include "w5300_startup.h"
#include "h5_fault_log.h"

#include "wizchip_conf.h"
#include "w5300.h"
#include "socket.h"
#include "dhcp.h"

#include "stm32h5xx_hal.h"

#include <string.h>
#include <stdint.h>

/* W5300 allocation, 8 KiB per socket in each direction. Sockets 0..5
 * serve the six UARTs, 6 DHCP and 7 management.
 * The configured MTYPER split allows 64 KiB each for TX and RX. */
#define DHCP_SOCK              6u
#define SOCK_KB_BRIDGE         8u     /* per channel */
#define SOCK_KB_DHCP           8u     /* DHCP packet fits comfortably */
#define SOCK_KB_SERVICE        8u     /* UDP service packets are small */

/* DHCP scratch buffer must be large enough for one RIP_MSG (~548 B). */
#define DHCP_BUF_SIZE          1024u

static uint8_t g_mac[6];
static _Alignas(4) uint8_t g_dhcp_buf[DHCP_BUF_SIZE];
static uint8_t g_dhcp_active;

void net_app_capture_mac(void)
{
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE;
    const uint32_t words[] = {uid[0], uid[1], uid[2]};
    hat_mac_from_uid(g_mac, (const uint8_t *)words);
}

static volatile uint32_t g_ms_tick      = 0;   /* ticks since boot */
static volatile uint32_t g_dhcp_acc_ms  = 0;   /* 0..999, drives DHCP_time_handler */

static uint8_t g_ip_leased   = 0;
static uint8_t g_net_ready   = 0;   /* Verified chip configuration; socket I/O is now safe. */
static uint8_t g_net_startup_started;
static uint8_t g_net_backends_initialized;
static w5300_startup_t g_net_startup;
static uint8_t g_usb_debug_mode = 0;

/* ------------------------------------------------------------------ */
/* DWT cycle counter helpers (HCLK = 250 MHz -> 1 cycle = 4 ns)        */
/* ------------------------------------------------------------------ */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ------------------------------------------------------------------ */
/* DHCP callbacks                                                     */
/* ------------------------------------------------------------------ */
/* Registering our callbacks replaces the library's default assignment.
 * Both a new lease and a renewed lease must reconfigure the W5300. */
static void apply_dhcp_lease(void)
{
    uint8_t ip[4], sn[4], gw[4];

    getIPfromDHCP(ip);
    getGWfromDHCP(gw);
    getSNfromDHCP(sn);

    setSIPR(ip);
    setSUBR(sn);
    setGAR(gw);
    setSHAR(g_mac);

    g_ip_leased = 1;
}

/* Apply a static IP/Mask/Gateway out of the CTBL fields @20..31. These
 * fields are stored as network-order octets, so CTBL[20..23] is exactly
 * 192.168.200.200 for the default IP address. W5300 setSIPR/setSUBR/setGAR
 * helpers expect that same byte order, so the buffer can be passed directly. */
static void apply_static_ip_from_ctbl(void)
{
    uint8_t *ip   = &hub_settings[HUB_IP];
    uint8_t *mask = &hub_settings[HUB_MASK];
    uint8_t *gw   = &hub_settings[HUB_GATEWAY];

    setSHAR(g_mac);
    setSIPR(ip);
    setSUBR(mask);
    setGAR (gw);

    g_ip_leased = 1;
}

static void on_ip_conflict(void)
{
    g_ip_leased = 0;
}

/* ------------------------------------------------------------------ */
/* Public API                                                         */
/* ------------------------------------------------------------------ */
static bool network_readback(const uint8_t *actual, const uint8_t *expected,
                              uint8_t count, uint16_t reg,
                              w5300_startup_failure_t *failure)
{
    for (uint8_t i = 0u; i < count; ++i) {
        if (actual[i] != expected[i]) {
            *failure = (w5300_startup_failure_t){
                W5300_STARTUP_ERROR_NETWORK_READBACK, (uint16_t)(reg + i),
                actual[i], expected[i]};
            return false;
        }
    }
    return true;
}

static bool network_initialize(void *context, w5300_startup_failure_t *failure)
{
    (void)context;
    uint8_t actual[6];
    /* All fallible chip checks precede Ethernet activation. UART/USB
     * backends already exist and are never restarted by these attempts. */
    setSHAR(g_mac);
    getSHAR(actual);
    if (!network_readback(actual, g_mac, 6u, W5300_STARTUP_REG_MAC0, failure)) return false;
    if (hub_settings[HUB_DHCP] == 0u) {
        setSIPR(&hub_settings[HUB_IP]);
        getSIPR(actual);
        if (!network_readback(actual, &hub_settings[HUB_IP], 4u,
                              W5300_STARTUP_REG_IP0, failure)) return false;
        setSUBR(&hub_settings[HUB_MASK]);
        getSUBR(actual);
        if (!network_readback(actual, &hub_settings[HUB_MASK], 4u,
                              W5300_STARTUP_REG_MASK0, failure)) return false;
        setGAR(&hub_settings[HUB_GATEWAY]);
        getGAR(actual);
        if (!network_readback(actual, &hub_settings[HUB_GATEWAY], 4u,
                              W5300_STARTUP_REG_GATEWAY0, failure)) return false;
    }

    g_dhcp_active = hub_settings[HUB_DHCP];
    /* CTBL@19 selects DHCP (1) vs static IP (0). Static path skips
     * the DHCP socket entirely; DHCP uses socket 6. */
    if (hub_settings[HUB_DHCP] == 0u) {
        /* Addresses were verified above; USB owns UARTs independently. */
        g_ip_leased = g_usb_debug_mode == 0u ? 1u : 0u;
        g_net_ready = 1;
        return true;
    }

    DHCP_init(DHCP_SOCK, g_dhcp_buf);

    g_net_ready = 1;
    return true;
}

#include "w5300_startup_bus.h"

static bool startup_can_initialize(void *context)
{
    (void)context;
    /* No Ethernet transfer exists before READY; live USB UART traffic is
     * independent of W5300 register setup and must not be reinitialized. */
    return g_net_ready == 0u && g_net_backends_initialized != 0u;
}

static void startup_event(void *context, w5300_startup_event_t event,
                           const w5300_startup_failure_t *failure,
                           uint8_t attempt, uint8_t state, uint32_t now)
{
    (void)context;
    H5_FaultLog_RecordNetworkStartup(event, failure, attempt, state, now);
}

void net_app_init(void)
{
    if (g_net_startup_started != 0u) return;
    g_net_startup_started = 1u;
    dwt_init();
    reg_dhcp_cbfunc(apply_dhcp_lease, apply_dhcp_lease, on_ip_conflict);
    /* Initialize UART/USB backends once, with all socket I/O gated off. */
    bridge_engine_init();
    ServiceSock_Init();
    g_net_backends_initialized = 1u;
    const w5300_startup_config_t config = {
        .read = startup_read_register, .write = startup_write_register,
        .reset = startup_reset, .can_initialize = startup_can_initialize,
        .initialize = network_initialize, .event = startup_event,
        .boot_report = H5_FaultLog_RecordFmcSelfTest,
        .tx_kb = {SOCK_KB_BRIDGE, SOCK_KB_BRIDGE, SOCK_KB_BRIDGE,
                  SOCK_KB_BRIDGE, SOCK_KB_BRIDGE, SOCK_KB_BRIDGE,
                  SOCK_KB_DHCP, SOCK_KB_SERVICE},
        .rx_kb = {SOCK_KB_BRIDGE, SOCK_KB_BRIDGE, SOCK_KB_BRIDGE,
                  SOCK_KB_BRIDGE, SOCK_KB_BRIDGE, SOCK_KB_BRIDGE,
                  SOCK_KB_DHCP, SOCK_KB_SERVICE},
        .max_attempts = 3u, .reset_low_ms = 10u, .reset_release_ms = 100u,
        .soft_reset_settle_ms = 2u, .soft_reset_timeout_ms = 100u,
        .retry_backoff_ms = 100u, .max_wait_polls = 5000000u,
    };
    if (!w5300_startup_init(&g_net_startup, &config)) {
        const w5300_startup_failure_t failure = {W5300_STARTUP_ERROR_LAYOUT, 0u, 0u, 0u};
        g_net_startup.last_failure = failure;
        H5_FaultLog_RecordNetworkStartup(W5300_STARTUP_EVENT_EXHAUSTED,
                                         &failure, 0u, g_net_startup.state, HAL_GetTick());
    }
}

bool net_app_startup_read(uint16_t address, uint8_t *data, uint16_t length)
{
    return w5300_startup_read(&g_net_startup, address, data, length);
}

bool net_app_hardware_ready(void)
{
    return g_net_ready != 0u;
}

static void force_close_all_sockets(void);

void net_app_run(void)
{
    static uint32_t last_bridge_tick;

    /* SysTick owns only time accounting. Transfer completion, UART/DMA fault
     * recovery, and register reinitialisation stay in one foreground owner so
     * they cannot race bridge_engine_run() or the USB broadcast path. */
    uint32_t tick = g_ms_tick;
    if (tick != last_bridge_tick) {
        last_bridge_tick = tick;
        bridge_engine_1ms_tick();
    }

    if (!g_net_ready) {
        /* FMC-only builds deliberately never register the startup callbacks. */
        if (g_net_startup_started) {
            w5300_startup_process(&g_net_startup, HAL_GetTick());
        }
        return;
    }

    if (g_usb_debug_mode) {
        return;
    }

    /* Poll only the active DHCP socket, at most once per millisecond.
     * Keep servicing the bridge while a valid lease is being renewed. */
    static uint32_t last_dhcp_tick = UINT32_MAX;
    if (g_dhcp_active && tick != last_dhcp_tick) {
        last_dhcp_tick = tick;
        if (DHCP_run() == DHCP_FAILED && g_ip_leased) {
            g_ip_leased = 0;
            force_close_all_sockets();
            ServiceSock_Init();
            DHCP_init(DHCP_SOCK, g_dhcp_buf);
        }
    }
    if (!g_ip_leased) return;

    /* Keep the configuration/control service ahead of bridge housekeeping.
     * Run it again after the bridge pass so packets that arrive during UART/
     * socket forwarding are answered in the same main-loop turn. */
    ServiceSock_Process();
    bridge_engine_run();
    ServiceSock_Process();
}

static void force_close_all_sockets(void)
{
    for (uint8_t socket_index = 0U; socket_index < 8U; socket_index++) {
        setSn_CR(socket_index, Sn_CR_CLOSE);
        for (uint32_t wait = 0U; wait < 100000U; wait++) {
            if (getSn_CR(socket_index) == 0U) {
                break;
            }
        }
        setSn_IR(socket_index, 0xFFU);
    }
}

void net_app_set_usb_debug_mode(uint8_t active)
{
    uint8_t next = active ? 1U : 0U;
    if (next == g_usb_debug_mode) {
        return;
    }

    g_usb_debug_mode = next;
    bridge_engine_set_usb_debug_active(next);
    if (!g_net_ready) {
        return;
    }

    if (next) {
        force_close_all_sockets();
        g_ip_leased = 0U;
        return;
    }

    force_close_all_sockets();
    ServiceSock_Init();
    g_dhcp_active = hub_settings[HUB_DHCP];
    if (hub_settings[HUB_DHCP] == 0U) {
        apply_static_ip_from_ctbl();
    } else {
        DHCP_init(DHCP_SOCK, g_dhcp_buf);
        g_ip_leased = 0U;
    }
}

uint8_t net_app_usb_debug_mode(void)
{
    return g_usb_debug_mode;
}

void net_app_1ms_tick(void)
{
    g_ms_tick++;

    if (!g_usb_debug_mode && ++g_dhcp_acc_ms >= 1000u) {
        g_dhcp_acc_ms = 0;
        DHCP_time_handler();
    }
}
