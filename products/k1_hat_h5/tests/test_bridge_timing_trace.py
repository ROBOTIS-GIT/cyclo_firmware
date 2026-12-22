"""Exercise the production RAM trace ABI; this is not a hardware timing test."""
from pathlib import Path
import os, shlex, subprocess, tempfile, unittest
ETH = Path(__file__).resolve().parents[1] / "app/Ethernet"
BASE = r'''#include "bridge_timing_trace.h"
#include <assert.h>
#include <stdint.h>
#include <string.h>
static uint32_t get32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static void put32(uint8_t *p,uint32_t x){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));}
static uint32_t h(unsigned i){uint8_t p[4];assert(bridge_timing_trace_read(BRIDGE_TRACE_BASE+4*i,p,4));return get32(p);}
static int cmd(unsigned op,unsigned mask,uint32_t cookie,uint32_t arg,uint32_t cycle,uint32_t ms){uint8_t p[16]={0x74,(uint8_t)op,(uint8_t)mask,0};put32(p+4,cookie);put32(p+8,arg);return bridge_timing_trace_write(BRIDGE_TRACE_COMMAND,p,16,cycle,ms);}
static void arm(uint32_t cycle,uint32_t ms,uint32_t duration,unsigned mask){bridge_timing_trace_configure(250000000,42);assert(cmd(BT_ARM,mask,123,duration,cycle,ms));}
'''

def run(source):
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)/"test.c";p.write_text(BASE+source);binary=Path(d)/"test"
        subprocess.run([*shlex.split(os.environ.get("CC","cc")),"-std=c11","-O2","-Wall","-Wextra","-Werror",*shlex.split(os.environ.get("CFLAGS","")),"-I"+str(ETH),str(p),str(ETH/"bridge_timing_trace.c"),"-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)

class TimingTrace(unittest.TestCase):
    def test_default_off_and_exact_commands(self):
        run(r'''int main(void){
 assert(h(0)==BRIDGE_TRACE_MAGIC && h(1)==1 && h(2)==BT_IDLE);
 bridge_timing_trace_note(1,1,0,BT_REQUEST,2,3);assert(h(6)==0);
 assert(!cmd(BT_ARM,31,123,1000,0,0)); /* clock unknown */
 bridge_timing_trace_configure(250000000,42);
 assert(!cmd(BT_ARM,0,123,1000,0,0));assert(!cmd(BT_ARM,64,123,1000,0,0));
 assert(!cmd(BT_ARM,31,0,1000,0,0));assert(!cmd(BT_ARM,31,123,0,0,0));
 assert(!cmd(BT_ARM,31,123,4001,0,0));
 uint8_t c[16]={0x74,1,31,0};put32(c+4,123);put32(c+8,10);
 assert(!bridge_timing_trace_write(BRIDGE_TRACE_COMMAND+1,c,16,0,0));
 assert(!bridge_timing_trace_write(BRIDGE_TRACE_COMMAND,c,15,0,0));
 c[12]=1;assert(!bridge_timing_trace_write(BRIDGE_TRACE_COMMAND,c,16,0,0));
 c[12]=0;c[3]=1;assert(!bridge_timing_trace_write(BRIDGE_TRACE_COMMAND,c,16,0,0));
 arm(5,10,100,1);assert(h(2)==BT_RECORDING && h(17)==42);
 assert(!cmd(BT_ARM,1,123,100,0,0));assert(!cmd(BT_FREEZE,0,124,0,0,0));
 assert(!cmd(BT_CLEAR,0,123,0,0,0));return 0;}
''')
    def test_mask_paging_and_frozen_evidence(self):
        run(r'''int main(void){arm(10,0,100,1);
 bridge_timing_trace_note(20,1,1,BT_RX_BEGIN,63,0);assert(h(6)==0);
 bridge_timing_trace_note(30,1,0,BT_NET_DONE,15,0); /* capture may begin mid-response */
 bridge_timing_trace_note(40,1,0,BT_RX_BEGIN,63,0);
 bridge_timing_trace_note(50,1,0,BT_REQUEST,63,0);
 bridge_timing_trace_note(60,1,0,BT_RX,14,14);
 uint8_t out[240];memset(out,0x5a,sizeof out);
 assert(!bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,out,240));assert(out[0]==0x5a);
 assert(cmd(BT_FREEZE,0,123,0,70,2));assert(h(6)==4 && h(16)==BT_MANUAL);
 bridge_timing_trace_note(80,3,0,BT_RX,99,113);assert(h(6)==4);
 assert(!cmd(BT_ARM,1,123,100,0,0));assert(!cmd(BT_SELECT,0,123,4,0,0));
 assert(cmd(BT_SELECT,0,123,0,0,0));assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,out,240));
 assert(get32(out+20)==0 && get32(out+24+20)==1);
 assert(get32(out+3*24+16)==14);for(unsigned i=4*24;i<240;i++)assert(out[i]==0);
 uint8_t partial[7];assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW+23,partial,7));assert(!memcmp(partial,out+23,7));
 uint32_t gen=h(7);assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,out,240));assert(h(7)==gen);
 bridge_timing_trace_configure(100,99);assert(h(3)==250000000 && h(17)==42);
 assert(!cmd(BT_CLEAR,0,999,0,0,0));assert(cmd(BT_CLEAR,0,123,0,0,0));
 assert(h(2)==BT_IDLE && h(6)==0 && h(8)==0);assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,out,240));for(unsigned i=0;i<240;i++)assert(out[i]==0);return 0;}
''')
    def test_full_freezes_without_overwrite(self):
        run(r'''int main(void){arm(0,0,1000,31);
 for(unsigned i=0;i<BRIDGE_TRACE_CAPACITY+100;i++)bridge_timing_trace_note(i,1,i%5,BT_RX,i,i);
 assert(!bridge_timing_trace_active && h(6)==BRIDGE_TRACE_CAPACITY && h(16)==BT_FULL);
 assert(cmd(BT_SELECT,0,123,BRIDGE_TRACE_CAPACITY-2,0,0));uint8_t b[240];assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,b,240));
 assert(get32(b)==BRIDGE_TRACE_CAPACITY-2 && get32(b+24)==BRIDGE_TRACE_CAPACITY-1);
 for(unsigned i=48;i<240;i++){assert(b[i]==0);}return 0;}
''')
    def test_cycle_and_millisecond_wrap_deadline(self):
        run(r'''int main(void){arm(0xffffff00u,0xffffffd0u,100,31);
 bridge_timing_trace_note(128,0xfffffff0u,0,BT_RX,1,1);
 assert(h(6)==1 && h(2)==BT_RECORDING);
 bridge_timing_trace_poll(200,60);assert(h(2)==BT_FROZEN && h(16)==BT_DURATION);
 assert(cmd(BT_SELECT,0,123,0,0,0));uint8_t b[24];assert(bridge_timing_trace_read(BRIDGE_TRACE_WINDOW,b,24));
 assert((uint32_t)(get32(b+4)-h(10))==384);return 0;}
''')
    def test_expiry_context_and_bad_ranges(self):
        run(r'''int main(void){arm(1,0,10,1);
 bridge_timing_trace_note(5,11,4,BT_RX,1,0);assert(!bridge_timing_trace_active && h(6)==0 && h(16)==BT_DURATION);
 assert(!cmd(BT_SELECT,0,123,0,0,0));assert(cmd(BT_CLEAR,0,123,0,0,0));
 arm(20,12,100,31);bridge_timing_trace_stop(22,13,BT_CONTEXT);assert(h(16)==BT_CONTEXT);
 uint8_t b[256];assert(!bridge_timing_trace_read(65530,b,20));assert(!bridge_timing_trace_read(BRIDGE_TRACE_BASE-1,b,1));
 assert(!bridge_timing_trace_read(BRIDGE_TRACE_END-1,b,2));assert(!bridge_timing_trace_read(BRIDGE_TRACE_BASE,0,4));return 0;}
''')

if __name__=="__main__":unittest.main()
