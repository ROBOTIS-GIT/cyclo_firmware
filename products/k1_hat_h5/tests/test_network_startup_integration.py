"""Compile the shared H5 startup glue against a fake chip; no hardware access."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
ETHERNET = HERE.parent / 'app/Ethernet'


def function_source(path, signature):
    source = path.read_text()
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def compile_and_run(source):
    with tempfile.TemporaryDirectory(prefix='h5-startup-gates-') as folder:
        root = Path(folder)
        fixture = root / 'test.c'
        fixture.write_text(source)
        binary = root / 'test'
        flags = shlex.split(os.environ.get('CFLAGS', '-std=c11 -O2 -Wall -Wextra -Werror'))
        subprocess.run([os.environ.get('CC', 'cc'), *flags, '-I', str(ETHERNET),
                        str(fixture), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


class NetworkStartupIntegration(unittest.TestCase):
    def test_uart_tick_remains_live_before_ready_and_after_exhaustion(self):
        callback = '\n'.join(function_source(ETHERNET / 'net_app.c', signature)
                             for signature in ['void net_app_run(void)', 'void net_app_1ms_tick(void)'])
        compile_and_run(r'''
#include <assert.h>
#include <stdint.h>
#include "w5300_startup.h"
static uint8_t g_net_ready, g_usb_debug_mode, g_ip_leased, g_net_startup_started;
static uint32_t g_ms_tick, g_dhcp_acc_ms, dhcp_seconds;
static void DHCP_time_handler(void) { dhcp_seconds++; }
static w5300_startup_t g_net_startup;
static unsigned ticks, startup_polls, socket_order, dhcp_calls;
static uint32_t HAL_GetTick(void) { return 123; }
static void bridge_engine_1ms_tick(void) { ticks++; }
void w5300_startup_process(w5300_startup_t *s, uint32_t time) {
    assert(s == &g_net_startup && time == 123); startup_polls++;
}
#define DHCP_FAILED 5
#define DHCP_SOCK 6
static uint8_t g_dhcp_active = 1, g_dhcp_buf[1024], dhcp_status;
static unsigned restarts;
static void force_close_all_sockets(void) { restarts++; }
static void ServiceSock_Init(void) {}
static void DHCP_init(uint8_t s, uint8_t *buf) { assert(s == 6 && buf == g_dhcp_buf); }
static uint8_t DHCP_run(void) { dhcp_calls++; return dhcp_status; }
static void ServiceSock_Process(void) { assert(g_net_ready && !g_usb_debug_mode); socket_order = 10 * socket_order + 1; }
static void bridge_engine_run(void) { assert(g_net_ready && !g_usb_debug_mode); socket_order = 10 * socket_order + 3; }
''' + callback + r'''
int main(void) {
    g_usb_debug_mode = 1;
    net_app_run();
    assert(!startup_polls && !socket_order);
    g_net_startup_started = 1;
    net_app_1ms_tick();
    net_app_run();
    assert(ticks == 1 && startup_polls == 1 && !socket_order);
    g_net_startup.state = W5300_STARTUP_EXHAUSTED;
    net_app_1ms_tick();
    net_app_run();
    assert(ticks == 2 && startup_polls == 2 && !socket_order);
    g_net_ready = 1;
    net_app_run();
    assert(startup_polls == 2 && !socket_order && !dhcp_calls);
    g_usb_debug_mode = 0;
    net_app_run();
    assert(dhcp_calls == 1 && !socket_order);
    g_ip_leased = 1;
    net_app_run();
    assert(socket_order == 131 && ticks == 2);
    for (unsigned i = 0; i < 999; ++i) net_app_1ms_tick();
    assert(!dhcp_seconds && g_dhcp_acc_ms == 999);
    g_usb_debug_mode = 1;
    for (unsigned i = 0; i < 1500; ++i) net_app_1ms_tick();
    assert(!dhcp_seconds && g_dhcp_acc_ms == 999);
    g_usb_debug_mode = 0;
    net_app_1ms_tick();
    assert(dhcp_seconds == 1 && !g_dhcp_acc_ms && g_ms_tick == 2502);
    socket_order = 0;
    net_app_run();
    assert(dhcp_calls == 2 && socket_order == 131);
    dhcp_status = DHCP_FAILED;
    net_app_1ms_tick(); net_app_run();
    assert(restarts == 1 && !g_ip_leased && socket_order == 131);
    g_dhcp_active = 0; g_ip_leased = 1;
    net_app_1ms_tick(); net_app_run();
    assert(dhcp_calls == 3 && socket_order == 131131);
}
''')

    def test_usb_and_flash_idle_never_probe_unready_socket(self):
        callbacks = function_source(ETHERNET / 'bridge_engine.c',
                                     'uint8_t bridge_engine_flash_idle(void)')
        callbacks += '\n#undef s_net_tx_staged_len\n'
        compile_and_run(r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#define BRIDGE_NUM_CHANNELS 6u
#define BRIDGE_TX_IDLE 0u
static bool ready, rx_pending, socket_empty=true;
static unsigned socket_checks;
static bool net_app_hardware_ready(void) { return ready; }
typedef struct { uint8_t tx_dma_busy, baud_apply_pending, proto, ch_idx; uint16_t port; } bridge_channel_t;
static uint8_t g_initialised=1;
static bridge_channel_t g_bridges[6];
static uint16_t s_net_tx_staged_len[6];
static uint8_t s_rx_snapshot_valid[6]={1,1,1,1,1,1};
static uint8_t ctbl_proto(const bridge_channel_t *c) { return c->proto; }
static uint16_t ctbl_port(const bridge_channel_t *c) { return c->port; }
static uint16_t rx_ring_poll(const bridge_channel_t *c) { (void)c; return rx_pending; }
static uint8_t socket_rx_is_stably_empty(const bridge_channel_t *c) {
    (void)c; assert(ready); socket_checks++; return socket_empty;
}
''' + callbacks + r'''
int main(void) {
    for (unsigned i=0; i<6; ++i) g_bridges[i].ch_idx = (uint8_t)i;
    assert(bridge_engine_flash_idle() && !socket_checks);
    g_bridges[5].tx_dma_busy=1;
    assert(!bridge_engine_flash_idle());
    g_bridges[5].tx_dma_busy=0;
    rx_pending=true;
    assert(!bridge_engine_flash_idle());
    rx_pending=false; ready=true;
    assert(bridge_engine_flash_idle() && socket_checks==6);
    socket_empty=false;
    assert(!bridge_engine_flash_idle());
    ready=false; g_bridges[2].tx_dma_busy=1;
    assert(!bridge_engine_flash_idle());
}
''')

    def test_persistent_event_contains_exact_failure_and_attempt(self):
        file = HERE.parent / 'app/Core/Src/h5_fault_log.c'
        source = file.read_text()
        callback = source[source.index('void H5_FaultLog_RecordNetworkStartup('):
                          source.index('static void capture(')]
        library = HERE.parents[2] / 'libs/persistent_fault_log/include'
        with tempfile.TemporaryDirectory(prefix='h5-startup-event-') as folder:
            root = Path(folder)
            fixture = root / 'event.c'
            fixture.write_text(r'''
#include <assert.h>
#include <string.h>
#include "persistent_fault_log.h"
#include "persistent_fault_log_events.h"
#include "w5300_startup.h"
#define FW_VER 30
static unsigned count;
static uint8_t s_initialized;
static persistent_fault_log_t s_log;
static persistent_fault_log_event_t records[3];
bool persistent_fault_log_enqueue(persistent_fault_log_t *log,
    const persistent_fault_log_event_t *event) {
    assert(log == &s_log && count < 3); records[count++] = *event; return true;
}
''' + callback + r'''
int main(void) {
    w5300_startup_failure_t f = {W5300_STARTUP_ERROR_RTR, W5300_STARTUP_REG_RTR, 0xABCE, 0xABCD};
    H5_FaultLog_RecordNetworkStartup(W5300_STARTUP_EVENT_FAILURE, &f, 1, 3, 111);
    assert(count == 0);
    s_initialized = 1;
    H5_FaultLog_RecordNetworkStartup(W5300_STARTUP_EVENT_FAILURE, NULL, 1, 3, 111);
    assert(count == 0);
    for (unsigned i=0; i<3; ++i)
        H5_FaultLog_RecordNetworkStartup((w5300_startup_event_t)i, &f, 2, 3, 456);
    assert(count == 3);
    for (unsigned i=0; i<3; ++i) {
        assert(records[i].event_code == 100+i && records[i].uptime_ms == 456);
        assert(records[i].source == PERSISTENT_FAULT_LOG_SOURCE_ETHERNET);
        assert(records[i].firmware_version == 30);
        assert(records[i].detail[0] == 3 && records[i].detail[1] == 2);
        assert(records[i].detail[2] == 0xABCE && records[i].detail[3] == 0xABCD);
        assert(records[i].detail[4] == 2 && records[i].detail[5] == 3);
        assert(records[i].severity == (i==2 ? PERSISTENT_FAULT_LOG_SEVERITY_INFO : PERSISTENT_FAULT_LOG_SEVERITY_ERROR));
    }
}
''')
            binary = root / 'event'
            flags = shlex.split(os.environ.get('CFLAGS', '-std=c11 -O2 -Wall -Wextra -Werror'))
            subprocess.run([os.environ.get('CC', 'cc'), *flags, '-I', str(ETHERNET),
                            '-I', str(library), str(fixture), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_usb_gate_configuration_retention_and_single_backend_initialization(self):
        source = (ETHERNET / 'net_app.c').read_text()
        lease = source[source.index('static void apply_dhcp_lease('):
                       source.index('static bool network_readback(')]
        glue = source[source.index('static bool network_readback('):
                      source.index('static void force_close_all_sockets(void);')]
        with tempfile.TemporaryDirectory(prefix='h5-startup-glue-') as folder:
            root = Path(folder)
            fixture = root / 'test.c'
            fixture.write_text(r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "w5300_startup.h"
#define SOCK_KB_BRIDGE 8u
#define SOCK_KB_DHCP 8u
#define SOCK_KB_SERVICE 8u
#define DHCP_SOCK 6u
#define FMC_RST_GPIO_Port 1u
#define FMC_RST_Pin 1u
#define __DSB() ((void)0)
static uint8_t g_net_ready, g_net_startup_started, g_net_backends_initialized;
static uint8_t g_usb_debug_mode, g_ip_leased, g_dhcp_active;
static w5300_startup_t g_net_startup;
static uint8_t g_mac[6] = {0, 8, 0xDC, 0xAB, 0xCD, 0xEF};
static uint8_t g_dhcp_buf[2048];
enum { HUB_DHCP = 19, HUB_IP = 20, HUB_MASK = 24, HUB_GATEWAY = 28 };
static uint8_t hub_settings[84];
static uint16_t chip[20];
static uint8_t mac[6], ip[4], mask[4], gateway[4];
static unsigned backend_starts, service_starts, dhcp_starts;
static unsigned reset_asserts, failures, exhaustions, recoveries;
static uint32_t now;
static bool bad_ip;
static uint16_t bad_reg = W5300_STARTUP_REG_IP0;
static void corrupt_octet(uint8_t *v, uint16_t base, uint16_t count) {
    if (bad_ip && bad_reg>=base && bad_reg<base+count) v[bad_reg-base] ^= 1u;
}
static uint32_t HAL_GetTick(void) { return now; }
static void dwt_init(void) { }
static uint16_t getIDR(void) { return chip[0]; }
static uint16_t getMR(void) { return chip[1]; }
static uint16_t getRTR(void) { return chip[2]; }
static uint16_t getMTYPER(void) { return chip[3]; }
static uint8_t getSn_TXBUF_SIZE(uint8_t n) { assert(n < 8); return (uint8_t)chip[4+n]; }
static uint8_t getSn_RXBUF_SIZE(uint8_t n) { assert(n < 8); return (uint8_t)chip[12+n]; }
static void setMR(uint16_t v) { assert(v == 0x80); chip[1] = 0x8000; }
static void setRTR(uint16_t v) { chip[2] = v; }
static void setMTYPER(uint16_t v) { chip[3] = v; }
static void setSn_TXBUF_SIZE(uint8_t n, uint8_t v) { chip[4+n] = v; }
static void setSn_RXBUF_SIZE(uint8_t n, uint8_t v) { chip[12+n] = v; }
static void setSHAR(const uint8_t *v) { memcpy(mac, v, 6); }
static void getSHAR(uint8_t *v) { memcpy(v, mac, 6); corrupt_octet(v, W5300_STARTUP_REG_MAC0, 6); }
static void setSIPR(const uint8_t *v) { memcpy(ip, v, 4); }
static void getSIPR(uint8_t *v) { memcpy(v, ip, 4); corrupt_octet(v, W5300_STARTUP_REG_IP0, 4); }
static void setSUBR(const uint8_t *v) { memcpy(mask, v, 4); }
static void getSUBR(uint8_t *v) { memcpy(v, mask, 4); corrupt_octet(v, W5300_STARTUP_REG_MASK0, 4); }
static void setGAR(const uint8_t *v) { memcpy(gateway, v, 4); }
static void getGAR(uint8_t *v) { memcpy(v, gateway, 4); corrupt_octet(v, W5300_STARTUP_REG_GATEWAY0, 4); }
static void LL_GPIO_ResetOutputPin(unsigned p, unsigned b) {
    (void)p; (void)b;
    assert(!g_net_ready);
    reset_asserts++;
    memset(chip, 0, sizeof(chip)); chip[0] = 0x5300; chip[1] = 0x8000; chip[2] = 2000;
}
static void LL_GPIO_SetOutputPin(unsigned p, unsigned b) { (void)p; (void)b; }
static void bridge_engine_init(void) { backend_starts++; }
static void ServiceSock_Init(void) { service_starts++; }
static uint8_t lease_ip[] = {10, 1, 2, 3};
static uint8_t lease_mask[] = {255, 255, 255, 0};
static uint8_t lease_gw[] = {10, 1, 2, 1};
static void getIPfromDHCP(uint8_t *v) { memcpy(v, lease_ip, 4); }
static void getSNfromDHCP(uint8_t *v) { memcpy(v, lease_mask, 4); }
static void getGWfromDHCP(uint8_t *v) { memcpy(v, lease_gw, 4); }
''' + lease + r'''
static void (*assigned)(void), (*renewed)(void), (*conflict)(void);
static void reg_dhcp_cbfunc(void (*a)(void), void (*b)(void), void (*c)(void)) {
    assert(a && b && c);
    assigned = a;
    renewed = b;
    conflict = c;
}
static void DHCP_init(uint8_t socket, uint8_t *buffer) {
    assert(socket == 6 && buffer == g_dhcp_buf); dhcp_starts++;
}
static unsigned reports;
static void H5_FaultLog_RecordFmcSelfTest(const w5300_fmc_test_report_t *r) {
    assert(r->result == 0 && r->stage == 4 && r->initial_idr == 0x5300);
    assert(r->actual == r->expected && r->actual == 0x5300 && r->mr & 0x8000);
    reports++;
}
static void H5_FaultLog_RecordNetworkStartup(w5300_startup_event_t event,
    const w5300_startup_failure_t *f, uint8_t attempt, uint8_t state, uint32_t time) {
    (void)state; (void)time; assert(attempt <= 3);
    if (event == W5300_STARTUP_EVENT_FAILURE) {
        failures++; assert(f->code == W5300_STARTUP_ERROR_NETWORK_READBACK);
        assert(f->reg == bad_reg && f->actual == (f->expected ^ 1u));
    } else if (event == W5300_STARTUP_EVENT_EXHAUSTED) exhaustions++;
    else recoveries++;
}
''' + glue + r'''
static void drive(unsigned ticks) {
    for (unsigned i=0; i<ticks; ++i) { w5300_startup_process(&g_net_startup, now++); }
}
int main(void) {
    for (unsigned i=0; i<84; ++i) hub_settings[i] = (uint8_t)i;
    hub_settings[HUB_DHCP] = 0;
    hub_settings[HUB_IP] = 192;
    uint8_t saved[84]; memcpy(saved, hub_settings, sizeof(saved));
    g_usb_debug_mode = 1;
    net_app_init();
    assert(backend_starts == 1 && service_starts == 1);
    assert(g_net_backends_initialized && !g_net_ready);
    /* Explicit CT edits while USB owns the board must become the network config. */
    hub_settings[23] = 123; saved[23] = 123;
    hub_settings[7] = 200; saved[7] = 200;
    bad_ip = true; drive(140);
    assert(failures == 1 && backend_starts == 1 && g_net_backends_initialized);
    assert(!g_net_ready);
    bad_ip = false; drive(500);
    assert(g_net_ready && g_net_startup.state == W5300_STARTUP_READY);
    assert(reports == 1);
    assert(recoveries == 1 && exhaustions == 0 && reset_asserts == 2);
    assert(backend_starts == 1 && service_starts == 1);
    assert(g_usb_debug_mode == 1 && g_ip_leased == 0);
    assert(memcmp(saved, hub_settings, sizeof(saved)) == 0);
    assert(memcmp(ip, &saved[20], 4) == 0 && memcmp(mask, &saved[24], 4) == 0);
    assert(memcmp(gateway, &saved[28], 4) == 0);
    net_app_init(); drive(500);
    assert(reset_asserts == 2 && backend_starts == 1);
    uint8_t diag[32]; assert(net_app_startup_read(832, diag, 32));
    assert(diag[2] == 1 && diag[3] == 2 && diag[4] == W5300_STARTUP_ERROR_NETWORK_READBACK);
    /* A new boot with DHCP keeps its mode and never resets it to static. */
    g_net_ready = g_net_startup_started = g_net_backends_initialized = 0;
    hub_settings[HUB_DHCP] = 1;
    memcpy(saved, hub_settings, sizeof(saved));
    net_app_init(); drive(300);
    assert(g_net_ready && dhcp_starts == 1);
    assert(memcmp(saved, hub_settings, sizeof(saved)) == 0);
    assert(backend_starts == 2 && service_starts == 2);
    assert(assigned && renewed && conflict);
    g_usb_debug_mode = 0;
    assigned();
    assert(g_ip_leased && !memcmp(ip, lease_ip, 4));
    assert(!memcmp(gateway, lease_gw, 4) && !memcmp(mask, lease_mask, 4));
    assert(!memcmp(mac, g_mac, 6));
    lease_ip[3]++;
    renewed();
    assert(g_ip_leased && !memcmp(ip, lease_ip, 4));
    conflict();
    assert(!g_ip_leased);
    apply_static_ip_from_ctbl();
    assert(g_ip_leased && !memcmp(ip, &saved[20], 4));
    assert(!memcmp(mask, &saved[24], 4) && !memcmp(gateway, &saved[28], 4));
    assert(!memcmp(saved, hub_settings, sizeof(saved)));
    /* Inject every network octet, not only the IP's first byte. */
    hub_settings[HUB_DHCP] = 0;
    memcpy(saved, hub_settings, sizeof(saved));
    for (uint16_t reg=W5300_STARTUP_REG_MAC0; reg<W5300_STARTUP_REG_GATEWAY0+4u; ++reg) {
        unsigned before=failures, starts=backend_starts;
        g_net_ready = g_net_startup_started = g_net_backends_initialized = 0;
        bad_reg=reg; bad_ip=true;
        net_app_init(); drive(140);
        assert(failures==before+1 && !g_net_ready && backend_starts==starts+1);
        bad_ip=false; drive(500);
        assert(g_net_ready && backend_starts==starts+1);
        assert(memcmp(saved, hub_settings, sizeof(saved))==0);
    }
    /* Permanent platform failure still leaves the USB UART backend alive. */
    g_net_ready = g_net_startup_started = g_net_backends_initialized = 0;
    bad_reg=W5300_STARTUP_REG_IP0; bad_ip=true;
    unsigned before=failures, starts=backend_starts, resets=reset_asserts;
    net_app_init(); drive(1200);
    assert(!g_net_ready && g_net_startup.state==W5300_STARTUP_EXHAUSTED);
    assert(failures==before+3 && exhaustions==1 && reset_asserts==resets+3);
    assert(backend_starts==starts+1 && g_net_backends_initialized);
    net_app_init(); drive(500);
    assert(reset_asserts==resets+3 && backend_starts==starts+1);
    puts("PASS: real network glue USB coexistence, latest CT edits, single UART init, DHCP, idempotent init");
}
''')
            binary = root / 'test'
            flags = shlex.split(os.environ.get('CFLAGS', '-std=c11 -O2 -Wall -Wextra -Werror'))
            subprocess.run([os.environ.get('CC', 'cc'), *flags, '-I', str(ETHERNET),
                            str(fixture), str(ETHERNET / 'w5300_startup.c'),
                            '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
