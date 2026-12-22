"""Production TCP state machine with deterministic socket/UART timing.

Mock time tests policy; they do not measure MCU latency or emulate W5300/USART.
"""
from test_bridge_rx_lifecycle import BASE, functions, run_c
import unittest

HARNESS = BASE + r'''
#define BRIDGE_NUM_CHANNELS 1
#define BRIDGE_TCP_RESPONSE_WINDOW_MS 250u
#define BRIDGE_PROTO_UDP 1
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
#define LL_USART_IsActiveFlag_BUSY(x) 0
#define BRIDGE_TX_CHUNK 8192u
#define BRIDGE_TCP_SERVICE_BYTES 1024u
#define LL_DCACHE_COMMAND_CLEAN_BY_ADDR 0
#define BRIDGE_RX_RING_SIZE 4096u
typedef struct {
    uint8_t ch_idx, sock, proto, prev_sr, udp_peer_valid;
    uint8_t udp_peer_ip[4];
    uint32_t udp_peer_conflicts;
    uint16_t port, udp_peer_port;
    uint32_t tx_busy_skips, prof_recv_fail, eth_to_485;
    uint8_t tx_buf[8192];
} bridge_channel_t;
static uint16_t s_net_tx_staged_len[1];
static uint8_t s_rx_snapshot_valid[1]={1};
static uint8_t s_tcp_response_started[1], s_tcp_handoff_pending[1];
static uint8_t s_tcp_handoff_started[1];
static uint32_t s_tcp_response_start_ms[1], s_tcp_handoff_start_ms[1];
static uint32_t now, accepted, uart_bytes, uart_rx, delivered, drops;
static int tx_ready=1, stable=1, net_ready=1, closes, state=SOCK_LISTEN;
static uint32_t HAL_GetTick(void){return now;}
static int tx_dma_poll_done(bridge_channel_t *b){(void)b;return tx_ready;}
static int socket_rx_is_stably_empty(bridge_channel_t *b){(void)b;return stable && !accepted;}
static uint32_t socket_rx_pending(bridge_channel_t *b){(void)b;return accepted;}
static void abort_net_tx(bridge_channel_t *b){(void)b;s_net_tx_staged_len[0]=0;}
static void rx_dma_reset_and_drop(bridge_channel_t *b,uint8_t n){(void)b;(void)n;drops+=uart_rx;uart_rx=0;}
static int poll_net_tx(bridge_channel_t *b){(void)b;if(net_ready)s_net_tx_staged_len[0]=0;return net_ready;}
static int channel_apply_pending_socket_config(bridge_channel_t *b){(void)b;return 0;}
static void channel_apply_pending_baud(bridge_channel_t *b){(void)b;}
static uint8_t getSn_SR(uint8_t sock){(void)sock;return state;}
static int socket(uint8_t sock,int mode,uint16_t port,int flags){(void)sock;(void)port;(void)flags;state=mode?SOCK_UDP:SOCK_INIT;return sock;}
static int listen(uint8_t sock){(void)sock;state=SOCK_LISTEN;return 0;}
static int close(uint8_t sock){(void)sock;state=SOCK_CLOSED;closes++;return 0;}
static uint32_t rx_ring_poll(bridge_channel_t *b){(void)b;return uart_rx;}
static void forward_rs485_to_eth(bridge_channel_t *b){
    (void)b;if(tx_ready){uint32_t n=uart_rx>1024?1024:uart_rx;delivered+=n;uart_rx-=n;}
}
static int32_t recvfrom(uint8_t s,uint8_t *p,uint16_t n,uint8_t *ip,uint16_t *port){
    (void)s;(void)p;(void)n;(void)ip;(void)port;assert(0);return -1;
}
static uint32_t prof_now(void){return now;}
static void prof_begin(bridge_channel_t *b,uint32_t a,uint32_t c){(void)b;(void)a;(void)c;}
static void wizsock_note_recv_fail(uint8_t sock){(void)sock;}
static int32_t recv(uint8_t sock,uint8_t *buf,uint16_t n){(void)sock;memset(buf,0x5a,n);accepted-=n;return n;}
static void dcache_op_range(int command,void *buf,uint32_t n){(void)command;(void)buf;(void)n;}
static void tx_dma_start(bridge_channel_t *b,uint32_t n){(void)b;uart_bytes+=n;tx_ready=0;}
'''

class TcpLifecycle(unittest.TestCase):
    def test_rotating_service_order_and_usb_exclusion(self):
        run_c(BASE + r'''
#define BRIDGE_NUM_CHANNELS 6u
typedef struct {uint8_t ch_idx, baud_apply_pending;} bridge_channel_t;
static bridge_channel_t g_bridges[6]={{0,0},{1,1},{2,0},{3,0},{4,0},{5,1}};
static uint8_t g_initialised=1,g_usb_debug_active,g_service_start;
static int visits[6],count,tx_polls,baud_polls;
static void channel_run(bridge_channel_t *b){visits[count++]=b->ch_idx;}
static uint8_t tx_dma_poll_done(bridge_channel_t *b){(void)b;tx_polls++;return 0;}
static void channel_apply_pending_baud(bridge_channel_t *b){(void)b;baud_polls++;}
''' + functions('bridge_engine.c', ['bridge_engine_run']) + r'''
int main(void){
    for(int pass=0;pass<18;pass++){
        count=0;bridge_engine_run();assert(count==6);
        for(int i=0;i<6;i++)assert(visits[i]==(pass+i)%6);
    }
    g_usb_debug_active=1;count=0;bridge_engine_run();
    assert(count==0 && tx_polls==2 && baud_polls==2 && g_service_start==0);
    g_initialised=0;bridge_engine_run();assert(count==0 && tx_polls==2);
    return 0;
}
''')

    def test_physical_tc_and_foreground_fault_recovery(self):
        run_c(BASE + r'''
#define BRIDGE_TX_IDLE 0
#define BRIDGE_TX_DMA_ACTIVE 1
#define BRIDGE_TX_WAIT_TC 2
typedef struct {uint8_t ch_idx, tx_dma_busy, dma_tx_chan;int dma_tx, uart;uint32_t tx_deadline_ms;} bridge_channel_t;
static uint32_t now;static int dma_tc, usart_tc, error, recoveries, completed;
static uint32_t HAL_GetTick(void){return now;}
static int tx_dma_has_error(bridge_channel_t *b){(void)b;return error;}
static void tx_dma_recover(bridge_channel_t *b,uint8_t timeout){(void)timeout;b->tx_dma_busy=0;recoveries++;}
static int LL_DMA_IsActiveFlag_TC(int d,int c){(void)d;(void)c;return dma_tc;}
static void LL_DMA_ClearFlag_TC(int d,int c){(void)d;(void)c;dma_tc=0;}
static void LL_DMA_DisableChannel(int d,int c){(void)d;(void)c;}
static int LL_USART_IsActiveFlag_TC(int u){(void)u;return usart_tc;}
static void LL_USART_ClearFlag_TC(int u){(void)u;usart_tc=0;}
static void prof_note_tx_done(bridge_channel_t *b){(void)b;completed++;}
''' + functions('bridge_engine.c', ['tx_dma_poll_done']) + r'''
int main(void){
    bridge_channel_t b={.tx_dma_busy=BRIDGE_TX_DMA_ACTIVE,.tx_deadline_ms=9000};
    now=8000;dma_tc=1;assert(!tx_dma_poll_done(&b));
    assert(b.tx_dma_busy==BRIDGE_TX_WAIT_TC && completed==0);
    now=8999;assert(!tx_dma_poll_done(&b));
    /* A delayed poll consumes actual TC before evaluating the deadline. */
    now=10000;usart_tc=1;assert(tx_dma_poll_done(&b));
    assert(completed==1 && recoveries==0);
    b.tx_dma_busy=BRIDGE_TX_DMA_ACTIVE;b.tx_deadline_ms=10001;
    now=10001;assert(tx_dma_poll_done(&b));assert(recoveries==1);
    b.tx_dma_busy=BRIDGE_TX_DMA_ACTIVE;error=1;
    assert(tx_dma_poll_done(&b));assert(recoveries==2 && completed==1);
    return 0;
}
''')

    def test_half_close_and_session_handoff(self):
        run_c(HARNESS + functions('bridge_engine.c', [
            'on_session_open', 'on_session_close', 'tcp_session_ready',
            'tcp_half_close_expired', 'receive_to_dma', 'forward_eth_to_rs485', 'service_udp_channel',
            'service_tcp_stream', 'service_tcp_channel', 'channel_run'
        ]) + r'''
static void reset(bridge_channel_t *b){
    memset(b,0,sizeof(*b));b->prev_sr=SOCK_LISTEN;
    memset(s_tcp_response_started,0,sizeof(s_tcp_response_started));
    memset(s_tcp_handoff_pending,0,sizeof(s_tcp_handoff_pending));
    memset(s_tcp_handoff_started,0,sizeof(s_tcp_handoff_started));
    s_net_tx_staged_len[0]=0;now=0;accepted=uart_bytes=uart_rx=delivered=drops=0;
    tx_ready=stable=net_ready=1;closes=0;state=SOCK_LISTEN;
}
int main(void){
    bridge_channel_t b;reset(&b);
    /* Request and FIN can arrive before ESTABLISHED is sampled. */
    state=SOCK_CLOSE_WAIT;accepted=9000;uart_rx=13;channel_run(&b);
    assert(drops==13 && uart_bytes==8192 && !s_tcp_response_started[0]);
    /* 8192 bytes at 9600 baud takes >8 s: network time never cuts TX. */
    now=8000;channel_run(&b);assert(!closes && accepted==808);
    now=8540;tx_ready=1;channel_run(&b);assert(uart_bytes==9000 && accepted==0);
    now=9370;channel_run(&b);assert(!closes && !s_tcp_response_started[0]);
    /* DMA TC alone is still tx_ready=0; only actual USART TC releases it. */
    now=9385;tx_ready=1;channel_run(&b);assert(s_tcp_response_started[0]);
    uint32_t response_start=now;
    now=response_start+200;channel_run(&b);assert(!closes);
    uart_rx=17;now=response_start+249;channel_run(&b);
    assert(delivered==17 && !closes);
    now=response_start+250;channel_run(&b);assert(closes==1 && state==SOCK_LISTEN);
    /* Fresh peer waits through old-epoch quarantine; no stale RX/replay. */
    state=SOCK_ESTABLISHED;accepted=9;uart_rx=27;channel_run(&b);
    assert(drops==40 && uart_bytes==9000);
    now=response_start+499;uart_rx=4;channel_run(&b);assert(uart_bytes==9000);
    now=response_start+500;channel_run(&b);assert(uart_bytes==9009 && delivered==17);
    /* A known response tail cannot be overtaken by next-channel input. */
    reset(&b);state=SOCK_ESTABLISHED;channel_run(&b);uart_rx=3000;accepted=3;
    channel_run(&b);assert(delivered==1024 && uart_bytes==0 && accepted==3);
    channel_run(&b);assert(delivered==2048 && uart_bytes==0);
    channel_run(&b);assert(delivered==3000 && uart_bytes==3);
    /* Continuous unsolicited response data may starve a queued request.
     * Bounded per-visit work is not a same-channel request fairness promise. */
    reset(&b);state=SOCK_ESTABLISHED;channel_run(&b);accepted=3;
    for(int i=0;i<10;i++){
        uart_rx=2048;channel_run(&b);assert(accepted==3 && uart_bytes==0);
    }
    uart_rx=0;channel_run(&b);assert(uart_bytes==3);
    /* Abrupt peer loss during UART TX: handoff starts only after TX ends. */
    reset(&b);state=SOCK_ESTABLISHED;accepted=8;channel_run(&b);
    state=SOCK_CLOSED;channel_run(&b);state=SOCK_CLOSE_WAIT;accepted=7;
    now=4000;channel_run(&b);assert(uart_bytes==8 && !closes);
    tx_ready=1;channel_run(&b);assert(s_tcp_handoff_start_ms[0]==4000);
    now=4249;uart_rx=16;channel_run(&b);assert(uart_bytes==8);
    now=4250;channel_run(&b);assert(uart_bytes==15 && delivered==0);
    /* Unstable RX counter cannot arm a response timer. */
    reset(&b);state=SOCK_CLOSE_WAIT;stable=0;channel_run(&b);
    now=10000;channel_run(&b);assert(!s_tcp_response_started[0] && !closes);
    stable=1;channel_run(&b);assert(s_tcp_response_started[0]);
    /* Pending immutable SEND keeps same-channel input serialized. */
    accepted=3;s_net_tx_staged_len[0]=5;net_ready=0;channel_run(&b);
    assert(accepted==3 && uart_bytes==0);
    /* Wrap-safe timer and bounded window even with continuous UART input. */
    reset(&b);now=UINT32_MAX-100;state=SOCK_CLOSE_WAIT;channel_run(&b);
    now+=249;uart_rx=1;channel_run(&b);assert(!closes && delivered==1);
    now++;uart_rx=1;channel_run(&b);assert(closes==1 && drops==1);
    return 0;
}
''')

if __name__ == '__main__':
    unittest.main()
