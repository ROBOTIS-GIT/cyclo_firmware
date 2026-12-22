"""Compile production transition functions with fake UART/CT backends."""
from pathlib import Path
import os
import re
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1] / "app"
SHARED_CDC_BRIDGE = ROOT / "Core/Src/cdc_dxl_bridge.c"


def functions(path, names):
    source = path.read_text()
    definitions = []
    for name in names:
        match = re.search(
            r"^(?:static )?(?:void|uint8_t|uint16_t|uint32_t) " + name + r"\([^)]*\)\s*\{.*?^\}",
            source, re.M | re.S)
        if match is None:
            raise ValueError(f"{path}: missing definition of {name}")
        definitions.append(match.group())
    return "\n".join(definitions)


def run_c(source):
    # Transport ownership tests isolate optional timing instrumentation.
    source = '#define TRACE_CONTEXT() ((void)0)\n' + source
    with tempfile.TemporaryDirectory() as directory:
        binary = str(Path(directory) / "test")
        subprocess.run([*shlex.split(os.environ.get("CC", "cc")),
                        "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "Ethernet"),
                        *shlex.split(os.environ.get("CFLAGS", "")),
                        "-x", "c", "-", "-o", binary], input=source,
                       text=True, check=True)
        subprocess.run([binary], check=True)


class UsbBaudLifecycle(unittest.TestCase):
    def test_usb_routes_are_disjoint_and_share_dma_path(self):
        run_c(r"""
#include <stddef.h>
#include <stdint.h>
#include <assert.h>
#define BRIDGE_NUM_CHANNELS 6u
#define BRIDGE_TX_BUF_SIZE 8192u
#define dcache_op_range(...) ((void)0)
typedef struct { unsigned eth_to_485; } bridge_channel_t;
static bridge_channel_t g_bridges[6];
static bridge_channel_t *usb_channels[6];
static uint8_t usb_count, usb_mask;
static uint8_t sent, ready;
static uint8_t packet[1024];
static uint8_t bridge_engine_broadcast_tx_ready(void) { return ready; }
static void bridge_engine_broadcast_reset(void) { sent = 0; }
static void tx_dma_start_from(bridge_channel_t *ch, const uint8_t *data, uint16_t len) {
    assert(data == packet && len == sizeof(packet));
    sent |= 1u << (ch - g_bridges);
}
""" + functions(ROOT / "Ethernet/bridge_engine.c", [
            "bridge_usb_select", "bridge_engine_broadcast_write"]) + r"""
int main(void) {
    for (unsigned i = 1; i <= 63; ++i) {
        bridge_usb_select(i);
        ready = 0;
        assert(!bridge_engine_broadcast_write(packet, sizeof(packet)) && !sent);
        ready = 1;
        assert(bridge_engine_broadcast_write(packet, sizeof(packet)));
        assert(sent == i);
    }
    return 0;
}
""")

    def test_receive_wrap_and_backpressure_publish_complete_packet(self):
        run_c(r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#define CDC_DXL_RX_QUEUE_SIZE 16u
#define CDC_DXL_RX_QUEUE_MASK 15u
#define APP_RX_DATA_SIZE 4u
static uint8_t s_rx_queue[16], s_usb_out_needs_rearm;
static volatile uint16_t s_rx_head, s_rx_tail;
static unsigned commits;
#define __DMB() do { assert(s_rx_head == 14 && s_rx_queue[2] == 5); commits++; } while (0)
''' + functions(SHARED_CDC_BRIDGE, ["queue_free", "CDC_Dxl_Receive"]) + r'''
int main(void) {
    const uint8_t packet[] = {1,2,3,4,5};
    s_rx_head = 14;
    s_rx_tail = 7;
    assert(!CDC_Dxl_Receive(packet, sizeof(packet)) && s_usb_out_needs_rearm);
    assert(commits == 1 && s_rx_head == 3);
    assert(!memcmp(s_rx_queue+14, packet, 2) && !memcmp(s_rx_queue, packet+2, 3));
    assert(!CDC_Dxl_Receive(packet, sizeof(packet)));
    assert(s_rx_head == 3 && commits == 1);
}
''')

    def test_dxl_detach_restores_each_current_ct_value(self):
        run_c(r'''
#include <stdint.h>
#include <assert.h>
#define BRIDGE_NUM_CHANNELS 6
typedef struct {
    uint32_t *uart, baud_hz, desired;
    uint8_t dma_rx, dma_rx_chan, baud_apply_pending, udp_peer_valid, prof_active, ch_idx;
} bridge_channel_t;
static bridge_channel_t g_bridges[6];
static bridge_channel_t *usb_channels[6];
static uint8_t usb_count, usb_mask;
static uint8_t s_rx_snapshot_valid[6]={1,1,1,1,1,1};
static uint32_t hardware[6];
static void bridge_engine_broadcast_reset(void){}
static uint8_t g_initialised=1,g_usb_debug_active,g_broadcast_rx_round_robin;
static int g_broadcast_rx_source;
static void abort_net_tx(bridge_channel_t *b){(void)b;}
static void tx_dma_abort(bridge_channel_t *b){(void)b;}
static void rx_dma_reset_and_drop(bridge_channel_t *b,uint8_t x){(void)b;(void)x;}
static void LL_DMA_DisableChannel(uint8_t x,uint8_t y){(void)x;(void)y;}
static uint32_t ctbl_baud_hz(bridge_channel_t *b){return b->desired;}
static void bridge_uart_apply_baud(uint32_t *u,uint32_t baud){*u=baud;}
static uint8_t bridge_baud_supported(uint32_t b){return b!=0;}
static uint8_t bridge_engine_broadcast_tx_ready(void){return 1;}
static uint32_t rx_ring_poll(bridge_channel_t *b){(void)b;return 0;}
static uint8_t LL_USART_IsActiveFlag_BUSY(uint32_t *u){(void)u;return 0;}
static uint8_t LL_USART_IsActiveFlag_RXNE_RXFNE(uint32_t *u){(void)u;return 0;}
''' + functions(ROOT / "Ethernet/bridge_engine.c", [
            "bridge_usb_select", "bridge_usb_slowest_baud", "bridge_engine_set_usb_debug_active", "bridge_engine_broadcast_set_baud"
        ]) + r'''
int main(void){
    for(int i=0;i<6;i++){
        g_bridges[i].ch_idx=(uint8_t)i;
        g_bridges[i].uart=&hardware[i];
        hardware[i]=g_bridges[i].desired=6000000;
    }
    for(unsigned mask=1;mask<=63;mask++){
        bridge_usb_select(mask);
        bridge_engine_set_usb_debug_active(1);
        assert(bridge_engine_broadcast_set_baud(115200));
        assert(bridge_usb_slowest_baud()==115200);
        for(int i=0;i<6;i++) assert(hardware[i]==((mask & (1u<<i)) ? 115200 : g_bridges[i].desired));
        /* Explicit control-port edits must survive, not an entry snapshot. */
        g_bridges[2].desired=1000000;
        bridge_engine_set_usb_debug_active(0);
        for(int i=0;i<6;i++){
            assert(hardware[i]==g_bridges[i].desired);
            assert(g_bridges[i].baud_apply_pending==0);
        }
    }
}
''')

    def test_broadcast_releases_empty_source_even_if_idle_edge_was_cleared(self):
        path = ROOT / "Ethernet/bridge_engine.c"
        run_c(r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#define BRIDGE_NUM_CHANNELS 6
typedef struct { unsigned idle, fifo; } uart_t;
typedef struct { uint8_t ch_idx; uart_t *uart; uint32_t baud_hz; } bridge_channel_t;
static bridge_channel_t g_bridges[6];
static bridge_channel_t *usb_channels[6];
static uint8_t usb_count, usb_mask;
static uart_t uarts[6];
static void bridge_engine_broadcast_reset(void){}
static uint8_t g_initialised=1, g_usb_debug_active=1, g_broadcast_rx_round_robin;
static int8_t g_broadcast_rx_source=-1;
static uint8_t g_broadcast_quiet_started, s_rx_snapshot_valid[6]={1,1,1,1,1,1};
static uint32_t g_broadcast_quiet_since, tick, queued[6];
static unsigned HAL_GetTick(void){return tick;}
static unsigned LL_USART_IsActiveFlag_IDLE(uart_t *u){return u->idle;}
static unsigned LL_USART_IsActiveFlag_RXNE_RXFNE(uart_t *u){return u->fifo;}
static void LL_USART_ClearFlag_IDLE(uart_t *u){u->idle=0;}
static unsigned rx_ring_poll(bridge_channel_t *c){return queued[c->ch_idx];}
static uint16_t bridge_engine_host_read(unsigned i,uint8_t *out,uint16_t max){
    unsigned n=queued[i]>max?max:queued[i]; queued[i]-=n; *out=(uint8_t)i; return n;
}
''' + functions(path, ["bridge_usb_select", "bridge_engine_broadcast_read"]) + r'''
int main(void){
    uint8_t data;
    for(unsigned i=0;i<6;i++)g_bridges[i]=(bridge_channel_t){i,&uarts[i],6000000};
    bridge_usb_select(9);
    queued[1]=8;
    tick=UINT32_MAX;
    queued[0]=10; queued[3]=7;
    assert(bridge_engine_broadcast_read(&data,9)==9 && data==0);
    assert(bridge_engine_broadcast_read(&data,9)==1 && data==0);
    tick++;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==0);
    queued[0]=1;
    assert(bridge_engine_broadcast_read(&data,9)==1 && data==0);
    uarts[0].fifo=1; tick+=4;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==0);
    uarts[0].fifo=0;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==0);
    tick+=2;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==-1);
    uarts[3].idle=1;
    assert(bridge_engine_broadcast_read(&data,9)==7 && data==3 && g_broadcast_rx_source==-1);
    assert(queued[1]==8);
    g_bridges[0].baud_hz=9600; queued[0]=1;
    assert(bridge_engine_broadcast_read(&data,9)==1);
    tick+=2;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==0);
    tick+=2;
    assert(!bridge_engine_broadcast_read(&data,9) && g_broadcast_rx_source==-1);
}
''')

    def test_coalesced_usb_out_progresses_on_each_route_and_across_ring_wrap(self):
        run_c(r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#define CDC_DXL_RX_QUEUE_SIZE 4096
#define CDC_DXL_RX_QUEUE_MASK 4095
#define CDC_DXL_TX_CHUNK_SIZE 512
static uint8_t s_rx_queue[4096],s_uart_tx[512],s_applied_route,s_uart_tx_active;
static uint16_t s_rx_head,s_rx_tail,consumed,s_baud_tx_boundary;
static uint32_t s_requested_baud;
static int busy;
static int bridge_engine_broadcast_tx_ready(void){return !busy;}
static void check(const uint8_t *p,uint16_t n){
    for(unsigned i=0;i<n;i++)assert(p[i]==(uint8_t)(consumed+i));
    consumed+=n;
}
static unsigned bridge_engine_broadcast_write(const uint8_t *p,uint16_t n){
    if(busy || n>512)return 0;
    check(p,n);return 1;
}
''' + functions(SHARED_CDC_BRIDGE, ["process_uart_tx"]) + r'''
int main(void){
    for(unsigned route=0;route<2;route++){
        s_applied_route=route ? 32 : 31;consumed=0;s_rx_tail=3500;s_rx_head=(3500+800)&4095;
        for(unsigned i=0;i<800;i++)s_rx_queue[(3500+i)&4095]=(uint8_t)i;
        busy=1;process_uart_tx();assert(consumed==0);
        busy=0;process_uart_tx();assert(consumed==512);
        for(unsigned i=0;i<8;i++)process_uart_tx();
        assert(consumed==800 && s_rx_head==s_rx_tail);
    }
    s_rx_tail=4080;s_rx_head=30;s_baud_tx_boundary=8;s_requested_baud=57600;consumed=0;
    for(unsigned i=0;i<46;i++)s_rx_queue[(4080+i)&4095]=(uint8_t)i;
    for(unsigned i=0;i<6;i++)process_uart_tx();
    assert(consumed==24 && s_rx_tail==8);
    s_requested_baud=0;process_uart_tx();assert(consumed==46);
}
''')

    def test_deferred_baud_completion_and_superseded_setup(self):
        run_c(r'''
#include <assert.h>
#include <stdint.h>
#define USBD_OK 0
#define USBD_BUSY 1
#define USBD_FAIL 2
static uint8_t s_uart_tx_active, applied, acknowledgments;
static uint16_t s_rx_head, s_rx_tail, s_baud_tx_boundary;
static uint32_t s_baud_ticket,s_requested_baud,s_baud_deadline_ms,tick,masked;
static uint8_t ready, cancel_on_apply;
static unsigned HAL_GetTick(void){return tick;}
static int bridge_engine_usb_debug_active(void){return 1;}
static int bridge_baud_supported(unsigned b){return b==57600 || b==115200;}
#define CDC_DXL_RX_QUEUE_MASK 4095u
#define CDC_DXL_TX_CHUNK_SIZE 512u
static unsigned attempts;
static unsigned bridge_usb_slowest_baud(void){return 115200;}
static unsigned __get_PRIMASK(void){return masked;}
static void __disable_irq(void){masked=1;}
static void __set_PRIMASK(unsigned m){masked=m;}
static void CDC_CompleteLineCoding_FS(unsigned ok){assert(masked);applied=ok;acknowledgments++;}
''' + functions(SHARED_CDC_BRIDGE, ["CDC_Dxl_BaudTimeoutMs","CDC_Dxl_SetLineCoding","CDC_Dxl_CancelLineCoding"]) + r'''
static unsigned bridge_engine_broadcast_set_baud(unsigned b){
    assert(!masked && (b==57600 || b==115200));
    attempts++;
    if(cancel_on_apply)CDC_Dxl_CancelLineCoding();
    return ready;
}
''' + functions(SHARED_CDC_BRIDGE, ["service_line_coding"]) + r'''
int main(void){
    s_rx_head=13; s_rx_tail=10;
    assert(CDC_Dxl_SetLineCoding(0)==USBD_FAIL);
    assert(CDC_Dxl_SetLineCoding(57600)==USBD_BUSY);
    s_rx_head=15; assert(s_baud_tx_boundary==13);
    ready=1;service_line_coding();assert(!acknowledgments);
    s_rx_tail=13;s_uart_tx_active=1;service_line_coding();assert(!acknowledgments);
    ready=0;s_uart_tx_active=0;service_line_coding();assert(!acknowledgments);
    ready=1;service_line_coding();assert(applied && acknowledgments==1 && !s_requested_baud);
    tick=UINT32_MAX-12;
    assert(CDC_Dxl_SetLineCoding(57600)==USBD_BUSY);
    /* Two queued bytes plus 512 at 115200 take up to 45 ms, plus 30 ms. */
    assert(s_baud_deadline_ms-tick==75);
    tick+=30;service_line_coding();assert(acknowledgments==1 && s_requested_baud);
    tick+=45;service_line_coding();assert(!applied && acknowledgments==2 && !s_requested_baud);
    s_rx_tail=s_rx_head;cancel_on_apply=1;
    assert(CDC_Dxl_SetLineCoding(57600)==USBD_BUSY);
    service_line_coding();assert(acknowledgments==2 && !s_requested_baud);
    cancel_on_apply=0;attempts=0;s_rx_tail=4095;s_rx_head=1;
    assert(CDC_Dxl_SetLineCoding(115200)==USBD_BUSY);
    s_rx_head=2;tick+=35;service_line_coding();assert(!attempts);
    s_rx_tail=1;ready=0;service_line_coding();assert(attempts==1 && acknowledgments==2);
    CDC_Dxl_CancelLineCoding();service_line_coding();assert(attempts==1);
    s_rx_tail=2;
    assert(CDC_Dxl_SetLineCoding(115200)==USBD_BUSY);
    tick+=100;service_line_coding();assert(!applied && acknowledgments==3);
    ready=1;assert(CDC_Dxl_SetLineCoding(115200)==USBD_BUSY);
    service_line_coding();assert(applied && acknowledgments==4 && !s_requested_baud);
}
''')

    def test_usb_out_rearm_retains_reentrant_backpressure_and_retries_failure(self):
        run_c(r'''
#include <stdint.h>
#include <assert.h>
#define APP_RX_DATA_SIZE 64
#define K1_CDC_BROADCAST_PORT 1
#define USBD_OK 0
#define __DMB() ((void)0)
static volatile uint8_t s_usb_out_needs_rearm=1;
static unsigned attempts, space=64;
static int bridge_engine_usb_debug_active(void){return 1;}
static void bridge_engine_run(void){}
static void process_uart_tx(void){}
static void process_usb_tx(void){}
static void service_line_coding(void){}
static unsigned queue_free(void){return space;}
static int CDC_RearmRxPort_FS(unsigned port){
    assert(port==1); attempts++;
    if(attempts==1){s_usb_out_needs_rearm=1;space=0;}
    return attempts==2 ? 1 : USBD_OK;
}
''' + functions(SHARED_CDC_BRIDGE, ["CDC_Dxl_Process"]) + r'''
int main(void){
    CDC_Dxl_Process();assert(attempts==1 && s_usb_out_needs_rearm);
    CDC_Dxl_Process();assert(attempts==1);
    space=64;CDC_Dxl_Process();assert(attempts==2 && s_usb_out_needs_rearm);
    CDC_Dxl_Process();assert(attempts==3 && !s_usb_out_needs_rearm);
    CDC_Dxl_Process();assert(attempts==3);
}
''')

    def test_usb_in_early_completion_and_busy_retry(self):
        run_c(r'''
#include <assert.h>
#include <stdint.h>
#define USBD_OK 0
#define K1_CDC_BROADCAST_PORT 1
static uint8_t s_usb_tx[512];
static volatile uint8_t s_usb_tx_active;
static uint16_t s_usb_tx_length;
static int submitted, busy=1, ready=1, reads;
static int CDC_TransmitPortReady_FS(int port){assert(port==1);return ready;}
static int bridge_engine_broadcast_read(uint8_t *buf,unsigned n){
    assert(n==512); buf[0]=++reads; return 1;
}
''' + functions(SHARED_CDC_BRIDGE, ["CDC_Dxl_TransmitComplete"]) + r'''
static int CDC_TransmitPort_FS(int port,uint8_t *buf,unsigned n){
    assert(port==1 && n==1 && buf[0]==submitted+1);
    if(busy)return 1;
    submitted++; CDC_Dxl_TransmitComplete(); return USBD_OK;
}
''' + functions(SHARED_CDC_BRIDGE, ["process_usb_tx"]) + r'''
int main(void){
    process_usb_tx();
    assert(reads==1 && !submitted && s_usb_tx_length==1);
    ready=0;process_usb_tx();assert(reads==1 && !submitted);
    ready=1;busy=0;process_usb_tx();
    assert(!s_usb_tx_active && !s_usb_tx_length && reads==1 && submitted==1);
    process_usb_tx();assert(reads==2 && submitted==2);
}
''')

    def test_route_ownership_blocks_live_data_but_not_an_orphan_dma_byte(self):
        run_c(r'''
#include <assert.h>
#include <string.h>
#include "../Core/Inc/cdc_dxl_bridge.h"
#define BRIDGE_NUM_CHANNELS 6
typedef struct { uint8_t ch_idx, uart; unsigned pending; } bridge_channel_t;
static bridge_channel_t g_bridges[6];
static bridge_channel_t *usb_channels[6];
static uint8_t usb_count, usb_mask;
static uint8_t g_initialised=1,g_usb_debug_active=1;
static uint8_t s_rx_snapshot_valid[6]={1,1,1,1,1,1};
static uint8_t s_data_port_open,s_uart_tx_active,s_usb_tx_active,s_usb_out_needs_rearm;
static uint8_t s_route_state,s_route_last_error,s_requested_route,s_applied_route=32;
static uint32_t s_requested_baud,s_route_switch_count,s_route_reject_count;
static uint16_t s_rx_head,s_rx_tail,s_usb_tx_length;
static uint8_t busy[6],fifo[6],tx_ready=1;
static uint8_t LL_USART_IsActiveFlag_BUSY(unsigned u){ return busy[u]; }
static uint8_t LL_USART_IsActiveFlag_RXNE_RXFNE(unsigned u){ return fifo[u]; }
static unsigned rx_ring_poll(bridge_channel_t *b){ return b->pending; }
static uint8_t bridge_engine_broadcast_tx_ready(void){ return tx_ready; }
static void bridge_engine_broadcast_reset(void){
    for(unsigned i=0;i<6;i++) g_bridges[i].pending=0;
}
''' + functions(ROOT / 'Ethernet/bridge_engine.c', ['bridge_engine_broadcast_rx_busy','bridge_usb_select'])
    + functions(SHARED_CDC_BRIDGE, ['reject_route','CDC_Dxl_RequestRoute']) + r'''
int main(void) {
    for(unsigned i=0;i<6;i++) g_bridges[i].uart=g_bridges[i].ch_idx=i;
    bridge_usb_select(32); /* One old byte on DXL2 while channel 6 is selected. */
    for(unsigned m=0;m<256;m++){
        if(m && m<64) continue;
        assert(!CDC_Dxl_RequestRoute(m) && s_route_last_error==K1_VCP_ROUTE_ERROR_INVALID);
        assert(usb_mask==32 && s_applied_route==32);
    }
    g_bridges[1].pending=1;
    g_bridges[5].pending=1;
    assert(!CDC_Dxl_RequestRoute(31) && s_route_last_error==K1_VCP_ROUTE_ERROR_RX_PENDING);
    g_bridges[5].pending=0;
    for (unsigned u=0;u<6;u++) {
        busy[u]=1; assert(!CDC_Dxl_RequestRoute(31)); busy[u]=0;
        fifo[u]=1; assert(!CDC_Dxl_RequestRoute(31)); fifo[u]=0;
    }
    s_data_port_open=1; assert(!CDC_Dxl_RequestRoute(31)); s_data_port_open=0;
    s_requested_baud=1; assert(!CDC_Dxl_RequestRoute(31)); s_requested_baud=0;
    s_usb_tx_length=1; assert(!CDC_Dxl_RequestRoute(31)); s_usb_tx_length=0;
    s_rx_head=1; assert(!CDC_Dxl_RequestRoute(31)); s_rx_tail=1;
    tx_ready=0; assert(!CDC_Dxl_RequestRoute(31)); tx_ready=1;
    s_rx_snapshot_valid[1]=0; assert(!CDC_Dxl_RequestRoute(31)); s_rx_snapshot_valid[1]=1;
    assert(usb_mask==32 && !s_route_switch_count && g_bridges[1].pending==1);
    assert(CDC_Dxl_RequestRoute(31) && usb_mask==31 && !g_bridges[1].pending);
    g_bridges[1].pending=1;
    assert(!CDC_Dxl_RequestRoute(32) && g_bridges[1].pending==1);
    g_bridges[1].pending=0;
    g_bridges[5].pending++;
    s_rx_snapshot_valid[5]=0; assert(!CDC_Dxl_RequestRoute(32)); s_rx_snapshot_valid[5]=1;
    assert(CDC_Dxl_RequestRoute(32) && usb_mask==32 && !g_bridges[5].pending);
    assert(s_route_switch_count==2);
    for(unsigned m=1;m<=63;m++){
        assert(CDC_Dxl_RequestRoute(m));
        assert(s_applied_route==m && s_requested_route==m && usb_mask==m);
        assert(CDC_Dxl_RequestRoute(m));
    }
    assert(s_route_switch_count==65);
}
''')

    def test_usb_loop_services_uart_without_ethernet(self):
        process = functions(SHARED_CDC_BRIDGE, ["CDC_Dxl_Process"])
        self.assertLess(process.index("bridge_engine_run();"),
                        process.index("process_uart_tx();"))


if __name__ == "__main__":
    unittest.main()
