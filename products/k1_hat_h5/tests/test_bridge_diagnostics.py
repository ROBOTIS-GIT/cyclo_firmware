"""Execute production capture/transfer/watchdog/journal policy with fake registers.

This verifies ordering and bounds, not STM32 timing, Flash latency or 1 kHz.
"""
import re
import unittest
from test_bridge_rx_lifecycle import ETH, ROOT, functions, run_c

CHANNEL = re.search(r'typedef struct \{.*?\} bridge_channel_t;',
                    (ETH / 'bridge_engine.h').read_text(), re.S).group()
HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bridge_diagnostics.h"
#define BRIDGE_NUM_CHANNELS 6
#define FW_VER 28
#define BRIDGE_TX_IDLE 0
#define BRIDGE_TX_DMA_ACTIVE 1
#define BRIDGE_TX_WAIT_TC 2
#define USART_ISR_ORE 1u
#define USART_ISR_FE 2u
#define USART_ISR_NE 4u
#define USART_ISR_PE 8u
#define USART_ICR_ORECF 1u
#define USART_ICR_FECF 2u
#define USART_ICR_NECF 4u
#define USART_ICR_PECF 8u
#define DMA_CSR_DTEF 2u
#define DMA_CSR_USEF 4u
#define DMA_CSR_ULEF 8u
typedef struct { uint32_t ISR, CR1, CR3, ICR; } USART_TypeDef;
typedef struct { uint32_t CSR, CBR1, CCR; } DMA_Channel_TypeDef;
typedef DMA_Channel_TypeDef DMA_TypeDef;
typedef int LL_DMA_LinkNodeTypeDef;
''' + CHANNEL + r'''
static bridge_channel_t g_bridges[6];
static USART_TypeDef uart[6];
static DMA_TypeDef tx[6], rx[6];
static uint32_t LL_DMA_CH_OFFSET_TAB[1] = {0};
static bridge_diag_progress_t s_diag[6];
static bridge_diag_snapshot_t s_diag_first[6], s_diag_view[12];
static uint32_t s_diag_boot_id=168, s_diag_sequence, s_diag_generation, s_diag_view_ms, s_diag_cookie;
static uint32_t now=100, masked, mask_calls, enables, resets;
static uint8_t g_initialised=1, g_usb_debug_active;
static uint8_t net_ready = 1;
#define net_app_hardware_ready() net_ready
static struct {struct {uint32_t state; uint8_t last_send_irqs;} core;} s_net_tx[6];
static uint16_t s_net_tx_staged_len[6];
static uint32_t HAL_GetTick(void){return now;}
static uint32_t __get_PRIMASK(void){return masked;}
static void __disable_irq(void){masked=1;mask_calls++;}
static void __enable_irq(void){masked=0;enables++;}
static uint32_t rx_chan_csr(const bridge_channel_t *b){return b->dma_rx->CSR;}
static uint32_t LL_DMA_GetBlkDataLength(DMA_TypeDef *d,uint32_t c){(void)c;return d->CBR1;}
static uint32_t getSn_SR(uint8_t s){assert(!masked);return 0x22+s;}
static uint32_t getSn_IR(uint8_t s){assert(!masked);return 0x10+s;}
static void diag_capture(bridge_channel_t *b,uint32_t reason);
static void tx_dma_abort(bridge_channel_t *b){
 assert(s_diag_first[b->ch_idx].word[0]);
 b->dma_tx->CSR=0;b->uart->ISR=0;b->tx_dma_busy=0;
}
static void bridge_uart_apply_baud(USART_TypeDef *u,uint32_t baud){(void)u;(void)baud;}
static void tx_dma_setup(bridge_channel_t *b){(void)b;}
static void rx_dma_reset_and_drop(bridge_channel_t *b,uint8_t rearm){
 assert(s_diag_first[b->ch_idx].word[0]);
 b->dma_rx->CSR=0;b->rx_dma_rearms+=rearm;resets++;
}
static uint8_t tx_dma_has_error(const bridge_channel_t *b){return !!(b->dma_tx->CSR&2);}
static uint8_t LL_DMA_IsActiveFlag_TC(DMA_TypeDef *d,uint32_t c){(void)c;return !!(d->CSR&1);}
static void LL_DMA_ClearFlag_TC(DMA_TypeDef *d,uint32_t c){(void)c;d->CSR&=~1u;}
static void LL_DMA_DisableChannel(DMA_TypeDef *d,uint32_t c){(void)c;d->CCR=0;}
static uint8_t LL_DMA_IsEnabledChannel(DMA_TypeDef *d,uint32_t c){(void)c;return !!d->CCR;}
static uint8_t LL_USART_IsActiveFlag_TC(USART_TypeDef *u){return !!(u->ISR&16);}
static void LL_USART_ClearFlag_TC(USART_TypeDef *u){u->ISR&=~16u;}
static void prof_note_tx_done(bridge_channel_t *b){(void)b;}
static uint32_t rx_ring_poll(bridge_channel_t *b){(void)b;return 0;}
'''
PRODUCTION = functions('bridge_engine.c', [
    'diag_note', 'diag_build', 'diag_capture', 'tx_dma_recover',
    'tx_dma_poll_done', 'channel_1ms', 'bridge_diagnostics_write',
    'bridge_diagnostics_read'])
INIT = r'''
 for(uint8_t i=0;i<6;i++){
  g_bridges[i].ch_idx=i;g_bridges[i].port=5001+i;g_bridges[i].sock=i;
  g_bridges[i].uart=&uart[i];g_bridges[i].dma_tx=&tx[i];g_bridges[i].dma_rx=&rx[i];
  rx[i].CCR=1;g_bridges[i].baud_hz=6000000;
 }
'''

class Diagnostics(unittest.TestCase):
    def check(self, main):
        run_c(HARNESS + PRODUCTION + '\nint main(void){\n' + INIT + main + '\nreturn 0;}\n',
              real_diagnostics=True)

    def test_first_failure_before_recovery_and_independent_ports(self):
        self.check(r'''
 bridge_channel_t *a=&g_bridges[0],*b=&g_bridges[2];
 a->tx_dma_busy=1;a->tx_deadline_ms=123;tx[0].CSR=2;uart[0].ISR=9;rx[0].CSR=5;
 assert(tx_dma_poll_done(a));
 assert(s_diag_first[0].word[3]==BD_TX_ERROR);
 assert(s_diag_first[0].word[12]==9 && s_diag_first[0].word[15]==2);
 assert(s_diag_first[0].word[19]==5 && s_diag_first[0].word[9]==123);
 assert(tx[0].CSR==0 && rx[0].CSR==0 && resets==1);
 bridge_diag_snapshot_t first=s_diag_first[0];
 for(int i=0;i<10000;i++)diag_capture(a,BD_TX_TIMEOUT);
 assert(memcmp(&first,&s_diag_first[0],sizeof first)==0);
 assert(s_diag[0].occurrences==10001 && s_diag_sequence==1);
 b->tx_dma_busy=2;b->tx_deadline_ms=99;
 assert(tx_dma_poll_done(b));
 assert(s_diag_first[2].word[0]==2 && s_diag_first[2].word[3]==BD_TX_TIMEOUT);
 assert(s_diag_first[1].word[0]==0);
 diag_note(a,BD_NET_FAIL,42);channel_1ms(&g_bridges[4]);
 uint8_t command[8]={0xb1,0,0,0}, buffer[256];
 assert(bridge_diagnostics_write(1040,command,8));
 assert(bridge_diagnostics_read(1056,buffer,256));
 assert(!bridge_diagnostics_read(1023,buffer,1));
 assert(!bridge_diagnostics_read(4127,buffer,2));
''')

    def test_write_only_dma_vs_uart_tc_and_host_trigger(self):
        self.check(r'''
 bridge_channel_t *b=&g_bridges[1];
 diag_note(b,BD_REQUEST,20);diag_note(b,BD_TX_START,20);
 s_diag[1].tx_length=20;b->tx_dma_busy=1;b->tx_deadline_ms=102;tx[1].CSR=1;
 assert(!tx_dma_poll_done(b));
 assert(s_diag[1].stage[BD_DMA_TC].count==1 && s_diag[1].stage[BD_UART_TC].count==0);
 uart[1].ISR=16;assert(tx_dma_poll_done(b));now=1000000;channel_1ms(b);
 assert(s_diag_first[1].word[0]==0); /* Normal write-only never faults. */
 uint8_t command[8]={0xb1,1,2,0};
 assert(bridge_diagnostics_write(1040,command,8));
 assert(s_diag_first[1].word[3]==BD_HOST_READ_FAILURE);
 assert(s_diag_first[0].word[0]==0);
 bridge_diag_snapshot_t frozen=s_diag_view[1];
 diag_note(b,BD_RX,30);assert(memcmp(&frozen,&s_diag_view[1],sizeof frozen)==0);
 assert(s_diag_generation==1);command[1]=0;
 assert(bridge_diagnostics_write(1040,command,8));assert(s_diag_generation==2);
 command[0]=0;assert(!bridge_diagnostics_write(1040,command,8));
 tx[3].CSR=2;g_bridges[3].tx_dma_busy=1;tx_dma_poll_done(&g_bridges[3]);
 uint8_t buffer[32];assert(bridge_diagnostics_read(1024,buffer,32));
''')

    def test_uart_rx_flags_and_irq_mask_are_preserved(self):
        self.check(r'''
 uart[3].ISR=USART_ISR_ORE|USART_ISR_FE;rx[3].CSR=DMA_CSR_DTEF|1;
 channel_1ms(&g_bridges[3]);
 assert(s_diag_first[3].word[12]==3 && s_diag_first[3].word[19]==3);
 assert(uart[3].ICR==15 && resets==1);
 assert(masked==0 && mask_calls==1 && enables==1);
 g_usb_debug_active=1;masked=1;rx[4].CSR=1;
 diag_capture(&g_bridges[4],BD_HOST_READ_FAILURE);
 assert(masked==1 && enables==1 && rx[4].CSR==1);
 assert(s_diag_first[4].word[26]==UINT32_MAX);
 g_usb_debug_active=0;
 net_ready=0;
 diag_capture(&g_bridges[0],BD_UART_ERROR);
 assert(s_diag_first[0].word[26]==0xffffffffu && s_diag_first[0].word[27]==0xffffffffu);
 assert(masked==1 && enables==1);
 masked=0;uint8_t cmd[8]={0xb1,0,0,0},buf[4];
 assert(bridge_diagnostics_write(1040,cmd,8));assert(bridge_diagnostics_read(1024,buf,4));
 diag_note(&g_bridges[0],BD_REQUEST,1);tx_dma_poll_done(&g_bridges[0]);
''')

    def test_unaligned_diagnostic_slices_match_wire_word_order(self):
        run_c(r"""
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bridge_diagnostics.h"
#define BRIDGE_NUM_CHANNELS 6
static bridge_diag_snapshot_t s_diag_view[BRIDGE_NUM_CHANNELS * 2];
static uint32_t s_diag_cookie, s_diag_generation, s_diag_boot_id, s_diag_view_ms;
""" + functions("bridge_engine.c", ["bridge_diagnostics_read"]) + r"""
int main(void) {
 uint8_t bytes[BRIDGE_DIAG_SIZE+2];
 const uint32_t header[] = {
     0x47444942u, 1u, BRIDGE_DIAG_SLOT_SIZE, BRIDGE_NUM_CHANNELS,
     0x76543210u, 0x01020304u, 0x10203040u, 0xff00ff00u
 };
 s_diag_cookie=header[4];s_diag_generation=header[5];s_diag_boot_id=header[6];s_diag_view_ms=header[7];
 for (unsigned i=0;i<12;i++)
     for (unsigned j=0;j<BRIDGE_DIAG_WORDS;j++)
         s_diag_view[i].word[j]=(i*BRIDGE_DIAG_WORDS+j)*0x03020109u;
 const unsigned lengths[]={1,2,3,4,7,16,31,32,33,255,256,257,1013,BRIDGE_DIAG_SIZE};
 for(unsigned i=0;i<sizeof(lengths)/sizeof(lengths[0]);i++){
     unsigned n=lengths[i];
     for(unsigned base=0;base+n<=BRIDGE_DIAG_SIZE;base++){
         bytes[0]=0xac;bytes[n+1]=0x53;
         assert(bridge_diagnostics_read(BRIDGE_DIAG_BASE+base,bytes+1,n));
         assert(bytes[0]==0xac && bytes[n+1]==0x53);
         for(unsigned j=0;j<n;j++){
             unsigned w=(base+j)/4;
             uint32_t v=w<8?header[w]:(w-8)*0x03020109u;
             assert(bytes[j+1]==(uint8_t)(v>>(((base+j)%4)*8)));
         }
     }
 }
 return 0;
}
""", real_diagnostics=True)

    def test_status_providers_stop_at_legacy_boundaries(self):
        source = (ETH.parent / "Core/Src/dxl_ctbl_bridge.c").read_text()
        clip = source[source.index("static uint16_t clip_length"):source.index("/* Split at each")]
        status = source[source.index("static uint16_t read_status_chunk"):source.index("static uint16_t read_chunk")]
        run_c(r"""
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bridge_diagnostics.h"
#define K1_VCP_ROUTE_BASE_ADDR 68u
#define BRIDGE_PROFILE_BASE_ADDR 80u
#define H5_PROFILE_END 600u
#define H5_DXL_CDC_RX_DIAG_BASE_ADDR 620u
#define CDC_CONTROL_RX_DIAG_SIZE 20u
#define H5_FAULT_LOG_CT_BASE 640u
#define BRIDGE_STATUS_BASE 768u
#define SERVICE_SOCK_PROFILE_BASE_ADDR 800u
#define W5300_STARTUP_CT_BASE 832u
#define H5_STATUS_END 864u
static int fail;
#define PROVIDER(fn,lo,hi,id) \
    static uint8_t fn(uint16_t a, uint8_t *p, uint16_t n) { \
        assert(n && a >= lo && a + n <= hi); \
        if (fail) return 0; \
        memset(p,id,n); \
        return 1; \
    }
static uint8_t bridge_status_read(uint16_t a,uint8_t *p,uint16_t n) {
    assert((a>=60 && a+n<=68) || (a>=768 && a+n<=800));
    memset(p,a<68?1:5,n);return !fail;
}
PROVIDER(CDC_Dxl_ReadRouteStatus,68,80,2)
PROVIDER(bridge_engine_profile_read,80,600,3)
static void CDC_GetControlRxDiagnostics(uint8_t *p) {memset(p,9,20);}
PROVIDER(H5_FaultLog_Read,640,768,4)
PROVIDER(ServiceSock_ProfileRead,800,832,6)
PROVIDER(net_app_startup_read,832,864,7)
""" + clip + status + r"""
int main(void) {
    uint8_t out[1024];
    for (unsigned start=60; start<1024; ++start) {
        for (unsigned width=1; width<=1024; width*=2) {
            memset(out,0xa5,sizeof(out));
            unsigned n=read_status_chunk(start,out,width);
            assert(n && n<=width && start+n<=1024 && out[n]==0xa5);
            for (unsigned i=0; i<n; ++i) {
                unsigned a=start+i;
                int expected = a<68 ? 1 : a<80 ? 2 : a<600 ? 3 : a<620 ? 0 : a<640 ? 9 :
                               a<768 ? 4 : a<800 ? 5 : a<832 ? 6 : a<864 ? 7 : 0;
                assert(out[i]==expected);
            }
        }
    }
    fail=1;
    assert(!read_status_chunk(599,out,20));
    assert(!read_status_chunk(832,out,1));
    return 0;
}
""")

    def test_factory_data_and_port_records_are_independent_of_chunk_size(self):
        source = (ETH.parent / "Core/Src/dxl_ctbl_bridge.c").read_text()
        defines = source[source.index("#define H5_DIAG_TAIL_BASE"):source.index("/* Per-byte access map")]
        chunk = source[source.index("static uint16_t clip_length"):source.index("static uint16_t read_status_chunk")]
        factory = ROOT / "libs/retained_storage/include/factory_data.h"
        run_c(r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bridge_diagnostics.h"
''' + f'#include "{factory}"\n' + defines + r'''
static uint8_t s_factory_data[FACTORY_DATA_CT_SIZE];
static uint8_t slots[BRIDGE_DIAG_SIZE];
uint8_t bridge_diagnostics_read(uint16_t a, uint8_t *data, uint16_t n) {
    assert(a >= BRIDGE_DIAG_BASE && a + n <= BRIDGE_DIAG_BASE + BRIDGE_DIAG_SIZE);
    memcpy(data, slots + (a - BRIDGE_DIAG_BASE), n);
    return 1;
}
''' + chunk + r'''
int main(void) {
    assert(H5_DIAG_TAIL_BASE == 4128 && H5_DIAG_CT_END == 4288);
    for (unsigned i = 0; i < sizeof(slots); ++i) slots[i] = i % 251;
    memset(s_factory_data, 0xfe, sizeof(s_factory_data));
    uint8_t result[H5_DIAG_CT_END];
    for (unsigned step = 1; step <= 256; ++step) {
        for (unsigned a = BRIDGE_DIAG_BASE; a < H5_DIAG_CT_END;) {
            unsigned n = read_diag_chunk(a, result + a, step);
            assert(n && n <= step && a + n <= H5_DIAG_CT_END);
            a += n;
        }
        assert(!memcmp(result+1024, slots, 2816-1024));
        assert(!memcmp(result+2816, s_factory_data, 160));
        assert(!memcmp(result+2976, slots + (2976 - BRIDGE_DIAG_BASE), 4128-2976));
        assert(!memcmp(result+4128, slots + (2816 - BRIDGE_DIAG_BASE), 160));
    }
    assert(!read_diag_chunk(1023, result, 1));
    assert(!read_diag_chunk(4288, result, 1));
}
''', real_diagnostics=True)

    def test_journal_bound_and_progress_required(self):
        src=(ROOT/'products/k1_hat_h5/app/Core/Src/h5_fault_log.c').read_text()
        funcs='\n'.join(re.search(r'^static void '+name+r'\([^)]*\)\s*\{.*?^\}',
                       src,re.M|re.S).group() for name in ['port_event','track_bridge_fault'])
        declarations=r'''
#include "persistent_fault_log.h"
#include "persistent_fault_log_events.h"
#define H5_BRIDGE_RECOVERY_QUIET_MS 5000u
static persistent_fault_log_t s_log;
static uint32_t s_port_logged_reasons[6],s_port_occurrences[6],s_port_progress[6][3];
static uint8_t s_port_recovery_logged[6];
static uint32_t records,progress_records;
const bridge_diag_snapshot_t *bridge_diagnostics_first(uint8_t c){return &s_diag_first[c];}
const bridge_diag_progress_t *bridge_diagnostics_progress(uint8_t c){return &s_diag[c];}
bool persistent_fault_log_enqueue(persistent_fault_log_t *l,const persistent_fault_log_event_t *e){
 (void)l;records++;if(e->event_code==114)progress_records++;return false;
}
'''
        # Header-only journal ABI; enqueue fake deliberately rejects to test no retry flood.
        declarations=declarations.replace('#include "persistent_fault_log.h"',
            '#include "'+str(ROOT/'libs/persistent_fault_log/include/persistent_fault_log.h')+'"')
        declarations=declarations.replace('#include "persistent_fault_log_events.h"',
            '#include "'+str(ROOT/'libs/persistent_fault_log/include/persistent_fault_log_events.h')+'"')
        main=r'''
 for(int i=0;i<6;i++){
  diag_capture(&g_bridges[i],BD_TX_ERROR);
 }
 track_bridge_fault(100);assert(records==12);
 for(int n=0;n<10000;n++)track_bridge_fault(10000);
 assert(records==12 && progress_records==0); /* Quiet is not recovery. */
 for(int i=0;i<6;i++){
  diag_note(&g_bridges[i],BD_UART_TC,1);diag_note(&g_bridges[i],BD_RX,1);
 }
 track_bridge_fault(10000);assert(records==12);
 for(int i=0;i<6;i++)diag_note(&g_bridges[i],BD_NET_DONE,1);
 track_bridge_fault(10000);assert(records==18 && progress_records==6);
 for(int n=0;n<10000;n++){
  diag_capture(&g_bridges[0],BD_TX_ERROR);track_bridge_fault(10000);
 }
 assert(records==18);
 diag_capture(&g_bridges[0],BD_NET_ERROR);track_bridge_fault(10000);assert(records==19);
 uint8_t cmd[8]={0xb1,0,0,0},buf[4];bridge_diagnostics_write(1040,cmd,8);
 bridge_diagnostics_read(1024,buf,4);channel_1ms(&g_bridges[0]);
'''
        run_c(HARNESS + PRODUCTION + declarations + funcs + '\nint main(void){\n'+INIT+main+'return 0;}\n',
              real_diagnostics=True)

if __name__=='__main__': unittest.main()
