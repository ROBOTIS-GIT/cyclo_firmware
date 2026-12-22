#include "bridge_diagnostics.h"
#include "bridge_timing_trace.h"
#include <string.h>

typedef struct { uint32_t sequence, cycle, channel_event, value, rx_position, ingress; } trace_row_t;
_Static_assert(sizeof(trace_row_t) == BRIDGE_TRACE_RECORD_SIZE, "trace ABI size");
static trace_row_t rows[BRIDGE_TRACE_CAPACITY];
static uint32_t state, clock_hz, boot_id, count, generation, cookie, channel_mask;
static uint32_t armed_cycle, frozen_cycle, armed_ms, frozen_ms, duration_ms;
static uint32_t window_first, stop_reason, ingress[BRIDGE_CHANNEL_COUNT];
uint8_t bridge_timing_trace_active;

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32(uint8_t *p, uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8);
    p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
void bridge_timing_trace_configure(uint32_t hz, uint32_t boot)
{
    /* A frozen capture keeps its original clock/boot metadata. */
    if (state == BT_IDLE) { clock_hz=hz; boot_id=boot; }
}
void bridge_timing_trace_stop(uint32_t cycle, uint32_t ms, uint32_t reason)
{
    if (!bridge_timing_trace_active) { return; }
    bridge_timing_trace_active=0u;
    state=BT_FROZEN; frozen_cycle=cycle; frozen_ms=ms;
    stop_reason=reason; ++generation;
}
void bridge_timing_trace_poll(uint32_t cycle, uint32_t ms)
{
    /* HAL-ms timeout also detects a foreground stall spanning a DWT wrap. */
    if (bridge_timing_trace_active && (uint32_t)(ms-armed_ms)>=duration_ms) {
        bridge_timing_trace_stop(cycle,ms,BT_DURATION);
    }
}
void bridge_timing_trace_note(uint32_t cycle, uint32_t ms, uint8_t channel,
                              uint8_t event, uint32_t value, uint32_t position)
{
    if (!bridge_timing_trace_active) { return; }
    bridge_timing_trace_poll(cycle,ms);
    if (!bridge_timing_trace_active || channel>=BRIDGE_CHANNEL_COUNT || event<BT_REQUEST ||
        event>BT_FAULT || !(channel_mask & (1u<<channel))) { return; }
    if (event==BT_RX_BEGIN) { ++ingress[channel]; }
    trace_row_t *r=&rows[count];
    r->sequence=count; r->cycle=cycle;
    r->channel_event=(uint32_t)channel | ((uint32_t)event<<8);
    r->value=value; r->rx_position=position; r->ingress=ingress[channel];
    ++count;
    if (count==BRIDGE_TRACE_CAPACITY) {
        bridge_timing_trace_stop(cycle,ms,BT_FULL);
    }
}
uint8_t bridge_timing_trace_write(uint16_t address, const uint8_t *data,
                                 uint16_t length, uint32_t cycle, uint32_t ms)
{
    if (address!=BRIDGE_TRACE_COMMAND || !data || length!=BRIDGE_TRACE_COMMAND_SIZE ||
        data[0]!=0x74u || data[3]!=0u || le32(data+12)!=0u) { return 0u; }
    uint32_t supplied=le32(data+4), arg=le32(data+8);
    if (data[1]==BT_ARM) {
        if (state!=BT_IDLE || !supplied || !clock_hz || clock_hz>1000000000u ||
            !data[2] || (data[2] >> BRIDGE_CHANNEL_COUNT) || arg<1u || arg>4000u ||
            ((uint64_t)clock_hz*arg/1000u)>=UINT32_MAX) { return 0u; }
        count=0u; cookie=supplied; channel_mask=data[2]; duration_ms=arg;
        armed_cycle=cycle; armed_ms=ms; frozen_cycle=frozen_ms=0u;
        window_first=stop_reason=0u; memset(ingress,0,sizeof(ingress));
        ++generation; state=BT_RECORDING; bridge_timing_trace_active=1u;
        return 1u;
    }
    if (!cookie || supplied!=cookie || data[2]!=0u) { return 0u; }
    if (data[1]==BT_FREEZE && state==BT_RECORDING && arg==0u) {
        bridge_timing_trace_stop(cycle,ms,BT_MANUAL); return 1u;
    }
    if (data[1]==BT_SELECT && state==BT_FROZEN && arg<count) {
        window_first=arg; ++generation; return 1u;
    }
    if (data[1]==BT_CLEAR && state==BT_FROZEN && arg==0u) {
        state=BT_IDLE; count=0u; cookie=0u; channel_mask=duration_ms=0u;
        armed_cycle=frozen_cycle=armed_ms=frozen_ms=window_first=stop_reason=0u;
        ++generation; return 1u;
    }
    return 0u;
}
uint8_t bridge_timing_trace_read(uint16_t address, uint8_t *data, uint16_t length)
{
    uint32_t end=(uint32_t)address+length;
    if (!data || !length || address<BRIDGE_TRACE_BASE || end>BRIDGE_TRACE_END) { return 0u; }
    /* No moving/partial record may escape while recording, even on a combined read. */
    if (state==BT_RECORDING && end>BRIDGE_TRACE_WINDOW) { return 0u; }
    uint32_t h[20]={BRIDGE_TRACE_MAGIC,BRIDGE_TRACE_ABI,state,clock_hz,
        BRIDGE_TRACE_RECORD_SIZE,BRIDGE_TRACE_CAPACITY,count,generation,cookie,
        channel_mask,armed_cycle,frozen_cycle,armed_ms,frozen_ms,duration_ms,
        window_first,stop_reason,boot_id,0u,0u};
    uint8_t header[BRIDGE_TRACE_HEADER_SIZE];
    for (uint32_t i=0u;i<20u;++i) { put32(header+4u*i,h[i]); }
    for (uint32_t i=0u;i<length;++i) {
        uint32_t at=(uint32_t)address+i;
        if (at<BRIDGE_TRACE_COMMAND) { data[i]=header[at-BRIDGE_TRACE_BASE]; }
        else if (at<BRIDGE_TRACE_WINDOW) { data[i]=0u; }
        else {
            uint32_t offset=at-BRIDGE_TRACE_WINDOW;
            uint32_t row=window_first+offset/BRIDGE_TRACE_RECORD_SIZE;
            if (state!=BT_FROZEN || row>=count) { data[i]=0u; continue; }
            const trace_row_t *r=&rows[row];
            uint32_t fields[6]={r->sequence,r->cycle,r->channel_event,r->value,r->rx_position,r->ingress};
            uint32_t byte=offset%BRIDGE_TRACE_RECORD_SIZE;
            data[i]=(uint8_t)(fields[byte/4u]>>(8u*(byte%4u)));
        }
    }
    return 1u;
}
