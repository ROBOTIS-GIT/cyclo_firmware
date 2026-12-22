#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "services/remote_crsf_input.h"
#include "services/k1_status_policy.h"
#include "dxl/k1_dxl_ct.h"

static void frame(uint8_t *out, const uint16_t *values)
{
  memset(out, 0, 26);
  out[0] = 0xc8; out[1] = 24; out[2] = 0x16;
  for (unsigned ch = 0; ch < 16; ++ch) {
    uint32_t raw = 172u + ((uint32_t)(values[ch] - 1000u) * 1639u + 999u) / 1000u;
    for (unsigned bit = 0; bit < 11; ++bit)
      if (raw & (1u << bit)) out[3 + (ch * 11 + bit) / 8] |= (uint8_t)(1u << ((ch * 11 + bit) % 8));
  }
  out[25] = remote_crsf_crc(&out[2], 23);
}
static void feed(remote_crsf_input_t *r, const uint8_t *data, unsigned size, uint32_t now)
{
  for (unsigned i = 0; i < size; ++i) remote_crsf_input_feed(r, data[i], now);
}
static void eligible(remote_crsf_input_t *r)
{
  remote_crsf_input_init(r);
  r->active = r->seen_rc = 1; r->rc_age_ms = 0; r->generation = 1;
  r->channels[5] = 1000; r->channels[7] = 1000; r->channels[8] = 1000;
  r->channels[10] = 1000; r->channels[11] = 1000;
}
static void test_streams(void)
{
  remote_crsf_input_t a,b; eligible(&a); eligible(&b);
  a.seen_rc = b.seen_rc = 0;
  uint16_t ca[16],cb[16]; uint8_t fa[26],fb[26];
  for (unsigned i=0;i<16;++i) {ca[i]=(uint16_t)(1000+i*60);cb[i]=(uint16_t)(2000-i*50);}
  frame(fa,ca); frame(fb,cb);
  for (unsigned i=0;i<26;++i) {
    remote_crsf_input_feed(&a,fa[i],10);
    remote_crsf_input_feed(&b,fb[i],10);
  }
  assert(a.frames==1 && b.frames==1);
  for (unsigned i=0;i<16;++i) {assert(a.channels[i]==ca[i]);assert(b.channels[i]==cb[i]);}
  fa[25]^=1; feed(&a,fa,26,20);
  assert(a.frames==1 && a.crc_errors==1 && b.crc_errors==0);
  remote_crsf_input_tick(&a,111); assert(!remote_crsf_input_valid(&a));
  feed(&b,fb,26,100); assert(remote_crsf_input_valid(&b));
  fa[25]^=1; feed(&a,fa,26,112); assert(remote_crsf_input_valid(&a));
  assert(a.generation>b.generation);
  /* A transport overrun invalidates only the affected stream and drops partial bytes. */
  feed(&a,fa,10,120); remote_crsf_input_invalidate(&a);
  assert(!remote_crsf_input_valid(&a) && remote_crsf_input_valid(&b));
  feed(&a,fa+10,16,120); assert(a.frames==2);
  feed(&a,fa,26,121); assert(a.frames==3);
  /* CRC-valid but wrong-size RC frames must not refresh liveness. */
  uint8_t bad[]={0xc8,3,0x16,0,0}; bad[4]=remote_crsf_crc(&bad[2],2);
  feed(&a,bad,5,200); assert(a.frames==3);
  /* Statistics never revive RC validity. */
  uint8_t stats[14]={0xc8,12,0x14,65,70,99,5,0,6,2,70,0,0,0};
  stats[13]=remote_crsf_crc(&stats[2],11);
  feed(&a,stats,14,250); remote_crsf_input_tick(&a,250);
  assert(a.seen_link && a.link[2]==99 && !remote_crsf_input_valid(&a));
  remote_crsf_input_tick(&a,2000);assert(a.link_age_ms>1000);
  /* Time wrap and saturated age do not revive an old input. */
  feed(&a,fa,26,UINT32_MAX-20); remote_crsf_input_tick(&a,30);
  assert(a.rc_age_ms==51 && remote_crsf_input_valid(&a));
  remote_crsf_input_tick(&a,100000);assert(a.rc_age_ms==UINT16_MAX);
  remote_crsf_input_tick(&a,5);assert(!remote_crsf_input_valid(&a));
  /* Scheduling gaps preserve bytes; explicit receive discontinuities reset. */
  feed(&b,fb,8,300); feed(&b,fb+8,18,310); assert(b.frames==3);
  feed(&b,fb,8,320); remote_crsf_input_reset_parser(&b);
  feed(&b,fb+8,18,330); assert(b.frames==3);
  const uint8_t noise[]={0xc8,255,0xc8,1}; feed(&b,noise,4,320);
  feed(&b,fb,26,331); assert(b.frames==4);
}
int main(void)
{
  test_streams();
  puts("Independent CRSF parsers, CRC, timeouts, recovery and wrap tests passed");
  return 0;
}
