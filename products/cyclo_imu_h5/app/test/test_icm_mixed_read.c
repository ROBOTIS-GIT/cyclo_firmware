#include "icm_mixed_read.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static dxl_control_table_t ct;
static uint8_t data[ICM_CT_SIZE], access[ICM_CT_SIZE];
static dxl_ct_indirect_map_entry_t entries[ICM_CT_INDIRECT_DATA_COUNT];
static icm_realtime_snapshot_t samples[3];
static cyclo_ct_snapshot_slot_t slots[3];
static cyclo_ct_snapshot_segment_t segments[ICM_MIXED_READ_SEGMENTS];
static cyclo_ct_snapshot_bank_t bank;
static cyclo_ct_publish_gate_t gate;
static cyclo_ct_snapshot_dxl_capture_release_t release;
static cyclo_ct_snapshot_dxl_struct_read_view_provider_t provider;
static icm_mixed_read_t state;
static uint8_t direct_scratch[1024], indirect_scratch[64], direct_capture[1024], indirect_capture[64];

/* The board test exercises the provider. DXL dispatch selection is checked on the H5. */
bool dxl_slave_preparing_unicast_read(const dxl_slave_t *slave)
{
  (void)slave;
  return true;
}

static void write_map(unsigned index, uint16_t target)
{
  uint8_t bytes[] = { (uint8_t)target, (uint8_t)(target >> 8) };
  assert(dxl_ct_write(&ct, ICM_CT_INDIRECT_ADDRESS_BASE + 2 * index, bytes, 2) == 2);
}

static void publish(unsigned seed)
{
  uint8_t slot = cyclo_ct_snapshot_bank_next_write(&bank);
  assert(slot < 3 && !slots[slot].readers);
  uint8_t *dest = (uint8_t *)&samples[slot];
  for (size_t i = 0; i < sizeof(samples[slot]); ++i) dest[i] = (uint8_t)(seed * 31 + i);
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, slot));
}

static void check(unsigned address, unsigned length)
{
  uint8_t expected[1024], copied[1024];
  memcpy(expected, data, sizeof(expected));
  const uint8_t *sample = (const uint8_t *)&samples[cyclo_ct_snapshot_bank_active(&bank)];
  for (unsigned i = 0; i < ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT; ++i) {
    const cyclo_ct_snapshot_segment_layout_t *field = &realtime_snapshot_segment_layout[i];
    if (field->address != ICM_CT_HW_ERROR && field->address + field->length <= sizeof(expected)) {
      memcpy(expected + field->address, sample + field->data_offset, field->length);
    }
  }
  for (unsigned i = 0; i < ICM_CT_INDIRECT_DATA_COUNT; ++i) {
    unsigned pos = ICM_CT_INDIRECT_ADDRESS_BASE + 2 * i;
    unsigned target = expected[pos] | ((unsigned)expected[pos+1] << 8);
    expected[ICM_CT_INDIRECT_DATA_BASE+i] =
        target > 0 && target < ICM_CT_INDIRECT_ADDRESS_BASE && (access[target] & DXL_ACCESS_R) ?
        expected[target] : 0;
  }

  dxl_fast_read_view_t view = {0};
  assert(icm_mixed_read_view(address, length, false, DXL_DISPATCH_CONTEXT_BACKGROUND, &view, &state));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_SPANS) && view.span_cb && view.copy_cb && view.release_cb);
  for (unsigned i = 0; i < length;) {
    uint16_t available;
    const uint8_t *span = view.span_cb(view.copy_user_data, i, &available);
    assert(span && available && available <= length-i);
    unsigned n = available > 32 ? 32 : available;
    publish(i+31);
    /* These changes deliberately occur between pieces of an in-flight response. */
    ++data[ICM_CT_HW_ERROR];
    ++data[65];
    write_map(8, 260 + i%40);
    assert(!memcmp(span, expected + address + i, n));
    assert(view.copy_cb(i, copied+i, n, view.copy_user_data));
    assert(!memcmp(copied+i, expected + address + i, n));
    i += n;
  }
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0 && gate.hold_count == 0 && bank.invalid_release_count == 0);
}

int main(void)
{
  assert(dxl_ct_init(&ct, data, sizeof(data)));
  memset(access, DXL_ACCESS_RW, sizeof(access));
  dxl_ct_set_access_map(&ct, access);
  dxl_ct_configure_indirect(&ct, ICM_CT_INDIRECT_ADDRESS_BASE, 64, ICM_CT_INDIRECT_DATA_BASE, 64);
  dxl_ct_configure_indirect_map_cache(&ct, entries, 64);
  assert(cyclo_ct_snapshot_bank_init_slots(&bank, slots, 3));
  cyclo_ct_publish_gate_init(&gate);
  cyclo_ct_snapshot_dxl_struct_read_view_provider_init(&provider, &ct, &bank,
      samples, sizeof(samples[0]), 3, realtime_snapshot_segment_layout, ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT,
      segments, ICM_MIXED_READ_SEGMENTS, direct_scratch, sizeof(direct_scratch),
      indirect_scratch, sizeof(indirect_scratch), direct_capture, sizeof(direct_capture),
      indirect_capture, sizeof(indirect_capture), &gate, &release, NULL, NULL, NULL, NULL);
  for (unsigned i=0; i<64; ++i) write_map(i, 260 + i*19%40);
  write_map(1,65); write_map(2,70); write_map(3,0xffff); write_map(4,65);
  icm_mixed_read_init(&state, &provider, NULL);
  publish(7);
  check(0,664); check(0,513); check(508,20); check(575,32);
  assert(state.plan.ct_first == 65 && state.plan.ct_end == 66);
  /* A one-byte (odd-address) write invalidates only this entry, not its peers. */
  uint8_t high = 0xff;
  assert(dxl_ct_write(&ct, ICM_CT_INDIRECT_ADDRESS_BASE+3, &high, 1) == 1);
  assert(state.plan.ct_first == 65 && state.plan.ct_end == 66);
  check(0,664);
  access[65]=DXL_ACCESS_W;
  dxl_ct_refresh_access_cache(&ct);
  assert(state.plan.ct_end == 0);
  dxl_fast_read_view_t view = {0};
  assert(!icm_mixed_read_view(0,664,false,DXL_DISPATCH_CONTEXT_BACKGROUND,&view,&state));
  assert(!bank.hold_count && !gate.hold_count);
  puts("mixed spans, remap during capture, stale mirror, partial maps and access changes passed");
}
