#include "icm_mixed_read.h"
#include <string.h>

void icm_mixed_read_init(icm_mixed_read_t *state,
                         cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider,
                         const dxl_slave_t *slave)
{
  *state = (icm_mixed_read_t){ .provider = provider, .slave = slave };
  dxl_ct_observe_indirect_map(provider->read_view_provider.config.base.ct,
                              icm_indirect_plan_update, &state->plan);
}

/* Return disjoint spans for the part of the captured CT prefix not already
 * supplied by the pinned sensor slot. The fixed board layout may be unsorted. */
static uint8_t add_ct_gaps(cyclo_ct_snapshot_segment_t *segments, uint8_t sensor_count,
                           const uint8_t *prefix, uint16_t pos, uint16_t end)
{
  uint8_t count = sensor_count;
  while (pos < end) {
    uint16_t next = end;
    bool gap = true;
    for (unsigned i = 0; i < sensor_count; ++i) {
      uint16_t first = segments[i].address;
      uint32_t stop = (uint32_t)first + segments[i].length;
      if (first <= pos && pos < stop) {
        next = stop < end ? (uint16_t)stop : end;
        gap = false;
        break;
      }
      if (first > pos && first < next) next = first;
    }
    if (gap) {
      segments[count++] = (cyclo_ct_snapshot_segment_t){ pos, next - pos, prefix + pos };
    }
    pos = next;
  }
  return count;
}

static uint8_t prepare_segments(uint8_t slot, cyclo_ct_snapshot_segment_t *segments,
                                uint8_t count, uint8_t capacity, uint16_t address,
                                uint16_t length, void *user)
{
  icm_mixed_read_t *state = user;
  const cyclo_ct_snapshot_dxl_fast_view_config_t *cfg = &state->provider->read_view_provider.config;
  const dxl_control_table_t *ct = cfg->base.ct;
  const icm_realtime_snapshot_t *samples = state->provider->segment_provider.snapshots;
  if (count != ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT || capacity < ICM_MIXED_READ_SEGMENTS ||
      ct->indirect_map == NULL || ct->indirect_map_count < ICM_CT_INDIRECT_DATA_COUNT ||
      ct->indirect_data_count != ICM_CT_INDIRECT_DATA_COUNT ||
      ct->indirect_address_base != ICM_CT_INDIRECT_ADDRESS_BASE ||
      ct->indirect_data_base != ICM_CT_INDIRECT_DATA_BASE ||
      !cfg->indirect_capture_scratch || cfg->indirect_capture_scratch_size < ICM_CT_INDIRECT_DATA_COUNT ||
      !cfg->direct_capture_scratch || cfg->direct_capture_scratch_size < ICM_CT_INDIRECT_DATA_BASE) {
    return 0;
  }

  uint32_t end = (uint32_t)address + length;
  uint16_t first = address > ICM_CT_INDIRECT_DATA_BASE ? address : ICM_CT_INDIRECT_DATA_BASE;
  uint16_t stop = end < ICM_CT_INDIRECT_DATA_BASE + ICM_CT_INDIRECT_DATA_COUNT ?
                  (uint16_t)end : ICM_CT_INDIRECT_DATA_BASE + ICM_CT_INDIRECT_DATA_COUNT;
  uint8_t *shadow = cfg->direct_capture_scratch;
  const uint8_t *ct_source = ct->data;
  state->health = ct->data[ICM_CT_HW_ERROR];
  for (unsigned i = 0; i < count; ++i) {
    if (segments[i].address == ICM_CT_HW_ERROR) segments[i].data = &state->health;
  }
  if (state->plan.ct_end != 0u) {
    /* Ordinary mutable targets and their direct aliases use the same bytes,
     * even when another foreground service updates the CT between TX slices. */
    uint16_t low = state->plan.ct_first;
    uint16_t high = state->plan.ct_end;
    memcpy(shadow + low, ct->data + low, high - low);
    ct_source = shadow;
    uint16_t pos = address > low ? address : low;
    count = add_ct_gaps(segments, count, shadow, pos, high);
  }
  if (address < ICM_CT_INDIRECT_DATA_BASE) {
    uint16_t start = address > ICM_CT_INDIRECT_ADDRESS_BASE ? address : ICM_CT_INDIRECT_ADDRESS_BASE;
    uint16_t n = ICM_CT_INDIRECT_DATA_BASE - start;
    memcpy(shadow + start, ct->data + start, n);
    segments[count++] = (cyclo_ct_snapshot_segment_t){ start, n, shadow + start };
  }
  icm_indirect_plan_gather(&state->plan, &samples[slot], ct_source, state->health,
                           first - ICM_CT_INDIRECT_DATA_BASE, stop - first,
                           cfg->indirect_capture_scratch);
  segments[count++] = (cyclo_ct_snapshot_segment_t){ first, stop - first, cfg->indirect_capture_scratch };
  return count;
}

bool icm_mixed_read_view(uint16_t address, uint16_t length, bool force_unstuffed,
                         dxl_dispatch_context_t context, dxl_fast_read_view_t *view, void *user)
{
  icm_mixed_read_t *state = user;
  if (!force_unstuffed && dxl_slave_preparing_unicast_read(state->slave) &&
      cyclo_ct_snapshot_prepare_mixed_dxl_read_view(&state->provider->read_view_provider.config,
          context, address, length, prepare_segments, state, view)) {
    return true;
  }
  return cyclo_ct_snapshot_dxl_struct_read_view_provider_cb(address, length, force_unstuffed,
                                                            context, view, state->provider);
}
