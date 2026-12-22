"""Execute production ring consumers with deterministic DMA/socket backends.

The function bodies are extracted verbatim, not reimplementations. The shared
observer is linked from its production source. These tests do not emulate the
STM32 bus/reload timing, cache visibility, IRQ latency, or physical UART TC.
"""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ETH = ROOT / "products/k1_hat_h5/app/Ethernet"
RING = ROOT / "libs/cyclo_firmware_framework"


def functions(filename, names):
    source = (ETH / filename).read_text()
    result = []
    for name in names:
        match = re.search(r"^(?:static )?(?:void|uint8_t|uint16_t|uint32_t) " +
                          name + r"\([^)]*\)\s*\{.*?^\}", source, re.M | re.S)
        if match is None:
            raise AssertionError(f"Missing production function {name}")
        result.append(match.group())
    return "\n".join(result)


def run_c(source, *, real_diagnostics=False):
    # Existing transport tests isolate instrumentation; dedicated diagnostics
    # tests compile the actual capture/counter functions and register backend.
    if not real_diagnostics:
        source = ('#include "bridge_diagnostics.h"\n'
                  '#define diag_capture(...) ((void)0)\n'
                  '#define diag_note(...) ((void)0)\n'
                  'static bridge_diag_progress_t s_diag[6] __attribute__((unused));\n'
                  + source)
    source = ('#define TRACE_NOTE(...) ((void)0)\n'
              '#define TRACE_POLL() ((void)0)\n'
              '#define TRACE_CONTEXT() ((void)0)\n' + source)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "test.c"
        path.write_text(source)
        binary = str(Path(directory) / "test")
        subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=c11", "-Wall",
                        "-Wextra", "-Werror", *shlex.split(os.environ.get("CFLAGS", "")),
                        "-I" + str(RING / "include"), "-I" + str(ETH),
                        str(path), str(RING / "src/cyclo_dma_ring.c"),
                        "-o", binary], check=True)
        subprocess.run([binary], check=True)


BASE = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "cyclo_dma_ring.h"
'''
H5 = BASE + r'''
#define BRIDGE_NUM_CHANNELS 1
#define BRIDGE_RX_RING_SIZE 4096u
#define BRIDGE_RX_RING_MASK 4095u
#define LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR 0
#define BRIDGE_PROTO_TCP 0
#define BRIDGE_TCP_SERVICE_BYTES 1024u
#define BRIDGE_PROTO_UDP 1
#define SOCK_CLOSED 0
#define BRIDGE_TCP_RESPONSE_WINDOW_MS 250u
#define BRIDGE_ASYNC_TX_PROGRESS_BUDGET 4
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
    uint16_t rx_rd, udp_peer_port;
    uint8_t ch_idx, prof_active, proto, udp_peer_valid, sock, prev_sr;
    uint8_t udp_peer_ip[4], rx_ring[BRIDGE_RX_RING_SIZE];
} bridge_channel_t;
static bridge_channel_t g_bridges[1];
static uint8_t g_initialised=1, s_rx_snapshot_valid[1];
static cyclo_dma_ring_observer_t s_rx_observers[1];
static net_t s_net_tx[1];
static uint16_t s_net_tx_staged_len[1];
static uint8_t s_tcp_response_started[1], s_tcp_handoff_pending[1], s_tcp_handoff_started[1];
static uint32_t s_net_tx_reported_backpressure[1], s_net_tx_start_cycle[1];
static uint8_t staging[4096], *s_net_tx_bufs[1]={staging};
static uint8_t captured_payload[4096];
static uint32_t captured_len;
static uint16_t captured_chunks[8];
static uint32_t s_tcp_handoff_start_ms[1], now;
static uint32_t HAL_GetTick(void){return now;}
static uint32_t wraps, head, cache_calls;
static int mutate_on_copy, tx_ready=1, submit_ok=1, poll_result, sends, closes;
static cyclo_dma_ring_poll_result_t rx_dma_snapshot(bridge_channel_t *b,
    uint32_t *produced, uint32_t *pending) {
    return cyclo_dma_ring_poll(&s_rx_observers[0], wraps, (uint16_t)head,
        BRIDGE_RX_RING_SIZE, b->rx_consumed_total, produced, pending);
}
static void rx_dma_reset_and_drop(bridge_channel_t *b, uint8_t count) {
    b->rx_produced_total=b->rx_consumed_total=b->rx_rd=0;
    b->rx_dma_rearms+=count;
    wraps=head=0;
    s_rx_observers[0]=(cyclo_dma_ring_observer_t){.initialized=true};
    s_rx_snapshot_valid[0]=0;
}
static int tx_dma_poll_done(bridge_channel_t *b){(void)b;return tx_ready;}
static void dcache_op_range(int command,void *p,uint32_t n) {
    (void)command;(void)p;(void)n;++cache_calls;
    if(mutate_on_copy){wraps=1;head=200;}
}
static uint32_t prof_now(void){return 1;}
static void prof_note_rx_first(bridge_channel_t *b){(void)b;}
static void prof_finish(bridge_channel_t *b,uint32_t a,uint32_t c){(void)b;(void)a;(void)c;}
static uint32_t network_send_timeout_cycles(void){return 10;}
static int wiznet_async_tx_submit(core_t *c,int p,uint8_t *d,uint16_t n,
    const uint8_t *peer,uint16_t port,uint32_t timeout) {
    (void)c;(void)p;(void)d;(void)n;(void)peer;(void)port;(void)timeout;
    if(submit_ok){
        assert(captured_len+n<=sizeof(captured_payload) && sends<8);
        memcpy(captured_payload+captured_len,d,n);captured_len+=n;
        captured_chunks[sends]=n;++sends;
    }
    return submit_ok;
}
static int wiznet_async_tx_poll_progress(core_t *c,int budget){(void)c;(void)budget;return poll_result;}
static void wiznet_async_tx_reset(core_t *c){memset(c,0,sizeof(*c));}
static void wizsock_note_send_fail(uint8_t sock){(void)sock;}
static int close(uint8_t sock){(void)sock;++closes;return 0;}
'''
H5_FUNCTIONS = ["rx_ring_consume", "rx_ring_poll", "reset_net_tx_state",
                "abort_net_tx", "poll_net_tx", "stage_rs485_rx",
                "forward_rs485_to_eth", "bridge_engine_host_read",
                "on_session_open", "tcp_session_ready"]


class BridgeRxLifecycle(unittest.TestCase):
    def test_external_ring_copy_ownership_and_recovery(self):
        run_c(H5 + functions("bridge_engine.c", H5_FUNCTIONS) + r'''
static void reset(void){
    memset(g_bridges,0,sizeof(g_bridges));
    rx_dma_reset_and_drop(&g_bridges[0],0);
    reset_net_tx_state(&g_bridges[0]);
    memset(g_bridges[0].rx_ring,0x5a,4096);
    mutate_on_copy=0;cache_calls=0;tx_ready=1;submit_ok=1;poll_result=0;sends=0;closes=0;captured_len=0;
}
int main(void){
    uint8_t out[256];bridge_channel_t *b=&g_bridges[0];
    reset();head=100;assert(rx_ring_poll(b)==100);
    wraps=1;head=200;
    assert(bridge_engine_host_read(0,out,sizeof(out))==0);
    assert(cache_calls==0 && b->rx_snapshot_recoveries==0);
    assert(bridge_engine_host_read(0,out,sizeof(out))==0);
    assert(b->rx_snapshot_recoveries==1 && b->rx_dma_rearms==1);
    head=8;assert(bridge_engine_host_read(0,out,sizeof(out))==8);
    /* A lap during either USB or Ethernet staging never escapes. */
    reset();head=100;mutate_on_copy=1;
    assert(bridge_engine_host_read(0,out,sizeof(out))==0);
    assert(b->rx_consumed_total==0 && b->rs485_to_eth==0);
    reset();head=100;mutate_on_copy=1;
    forward_rs485_to_eth(b);assert(sends==0 && s_net_tx_staged_len[0]==0);
    /* Ownership moves only after successful submit, without awaiting SENDOK. */
    reset();head=100;submit_ok=0;forward_rs485_to_eth(b);
    assert(b->rx_consumed_total==0 && s_net_tx_staged_len[0]==0);
    submit_ok=1;forward_rs485_to_eth(b);
    assert(b->rx_consumed_total==100 && s_net_tx_staged_len[0]==100);
    memset(b->rx_ring,0xa5,4096);head=200;assert(rx_ring_poll(b)==100);
    assert(staging[0]==0x5a); /* Ring reuse cannot mutate the submitted copy. */
    poll_result=WIZNET_ASYNC_TX_POLL_COMPLETE;assert(poll_net_tx(b));
    assert(b->rx_consumed_total==100 && b->rs485_to_eth==100);
    /* Rearm while SEND is pending cannot terminal-consume a fresh epoch. */
    reset();head=100;forward_rs485_to_eth(b);
    wraps=1;head=200;assert(rx_ring_poll(b)==0);assert(rx_ring_poll(b)==0);
    head=9;assert(rx_ring_poll(b)==9);
    poll_result=WIZNET_ASYNC_TX_POLL_AMBIGUOUS;assert(poll_net_tx(b));
    assert(b->rx_consumed_total==0 && b->net_tx_ambiguous==1 && closes==1);
    assert(sends==1); /* No automatic replay after ambiguous SEND. */
    assert(s_tcp_handoff_pending[0] && !s_tcp_handoff_started[0]);
    on_session_open(b);now=100;assert(!tcp_session_ready(b));
    head=15;now=349;assert(!tcp_session_ready(b));
    assert(head==0 && sends==1); /* Old session RX is quarantined. */
    now=350;assert(tcp_session_ready(b));
    head=7;forward_rs485_to_eth(b);
    assert(staging[0]==0x5a && sends==2 && b->rx_consumed_total==7);
    reset();head=20;forward_rs485_to_eth(b);abort_net_tx(b);
    assert(b->rx_consumed_total==20 && s_net_tx_staged_len[0]==0);
    /* TCP service limits each validated immutable copy without dropping tail. */
    reset();
    head=3500;assert(rx_ring_poll(b)==3500);rx_ring_consume(b,3500);
    for(unsigned i=0;i<3000;i++)b->rx_ring[(3500+i)&4095]=(uint8_t)((i*37+11)^(i>>8));
    wraps=1;head=2404;forward_rs485_to_eth(b);
    assert(s_net_tx_staged_len[0]==1024 && b->rx_consumed_total==4524);
    forward_rs485_to_eth(b);assert(b->rx_consumed_total==4524 && sends==1);
    poll_result=WIZNET_ASYNC_TX_POLL_COMPLETE;assert(poll_net_tx(b));
    forward_rs485_to_eth(b);assert(b->rx_consumed_total==5548);
    forward_rs485_to_eth(b);assert(b->rx_consumed_total==6500);
    assert(b->rs485_to_eth==3000 && sends==3 && captured_len==3000);
    assert(captured_chunks[0]==1024 && captured_chunks[1]==1024 && captured_chunks[2]==952);
    for(unsigned i=0;i<3000;i++)assert(captured_payload[i]==(uint8_t)((i*37+11)^(i>>8)));
    /* UDP preserves its original snapshot/datagram behavior. */
    reset();b->proto=BRIDGE_PROTO_UDP;b->udp_peer_valid=1;head=3000;
    forward_rs485_to_eth(b);assert(s_net_tx_staged_len[0]==3000);
    /* USART TC remains a staging prerequisite, independent of DMA completion. */
    reset();head=20;tx_ready=0;forward_rs485_to_eth(b);
    assert(cache_calls==0 && sends==0);
    return 0;
}
''')
