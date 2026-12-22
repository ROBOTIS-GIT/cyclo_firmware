#ifndef ICM_INDIRECT_READ_PLAN_H
#define ICM_INDIRECT_READ_PLAN_H

#include "icm_realtime_snapshot.h"

enum { ICM_PLAN_OFFSET_BITS = 14, ICM_PLAN_OFFSET_MASK = (1u << ICM_PLAN_OFFSET_BITS) - 1u };
enum { ICM_PLAN_SAMPLE, ICM_PLAN_CT, ICM_PLAN_HEALTH, ICM_PLAN_ZERO };

typedef struct {
  uint16_t location[ICM_CT_INDIRECT_DATA_COUNT];
  uint16_t ct_first;
  uint16_t ct_end;
} icm_indirect_read_plan_t;

_Static_assert(sizeof(icm_realtime_snapshot_t) <= (1u << ICM_PLAN_OFFSET_BITS),
               "snapshot byte offsets must fit the indirect read plan");
_Static_assert(ICM_CT_SIZE <= (1u << ICM_PLAN_OFFSET_BITS),
               "control table offsets must fit the indirect read plan");

static inline uint16_t icm_indirect_byte_location(const dxl_ct_indirect_map_entry_t *entry)
{
  if (!entry->valid || !(entry->access & DXL_ACCESS_R)) {
    return ICM_PLAN_ZERO << ICM_PLAN_OFFSET_BITS;
  }
  uint16_t target = entry->target;
  if (target == ICM_CT_HW_ERROR) {
    return ICM_PLAN_HEALTH << ICM_PLAN_OFFSET_BITS;
  }
  for (unsigned i = 0; i < ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT; ++i) {
    const cyclo_ct_snapshot_segment_layout_t *field = &realtime_snapshot_segment_layout[i];
    if (target >= field->address && target - field->address < field->length) {
      return (uint16_t)(field->data_offset + target - field->address);
    }
  }
  return (ICM_PLAN_CT << ICM_PLAN_OFFSET_BITS) | target;
}

static inline void icm_indirect_plan_update(const dxl_ct_indirect_map_entry_t *map,
                                             uint16_t first, uint16_t count, void *user)
{
  icm_indirect_read_plan_t *plan = user;
  bool ct_targets_changed = false;
  for (unsigned i = first; i < (unsigned)first + count && i < ICM_CT_INDIRECT_DATA_COUNT; ++i) {
    uint16_t prev = plan->location[i];
    uint16_t next = icm_indirect_byte_location(&map[i]);
    if (prev != next && ((prev >> ICM_PLAN_OFFSET_BITS) == ICM_PLAN_CT ||
                         (next >> ICM_PLAN_OFFSET_BITS) == ICM_PLAN_CT)) {
      ct_targets_changed = true;
    }
    plan->location[i] = next;
  }
  if (ct_targets_changed) {
    plan->ct_first = ICM_CT_INDIRECT_ADDRESS_BASE;
    plan->ct_end = 0u;
    for (unsigned i = 0; i < ICM_CT_INDIRECT_DATA_COUNT; ++i) {
      uint16_t location = plan->location[i];
      if ((location >> ICM_PLAN_OFFSET_BITS) == ICM_PLAN_CT) {
        uint16_t target = location & ICM_PLAN_OFFSET_MASK;
        if (target < plan->ct_first) plan->ct_first = target;
        if (target >= plan->ct_end) plan->ct_end = target + 1u;
      }
    }
  }
}

/* The caller holds this particular sample slot and uses the same captured health
 * byte for its direct address. Only addresses are cached across requests. */
static inline void icm_indirect_plan_gather(const icm_indirect_read_plan_t *plan,
                                            const icm_realtime_snapshot_t *sample,
                                            const uint8_t *ct, uint8_t health,
                                            uint16_t first, uint16_t count, uint8_t *out)
{
  const uint8_t zero = 0;
  const uint8_t *const source[] = { (const uint8_t *)sample, ct, &health, &zero };
  for (unsigned i = 0; i < count; ++i) {
    uint16_t location = plan->location[first + i];
    out[i] = source[location >> ICM_PLAN_OFFSET_BITS][location & ICM_PLAN_OFFSET_MASK];
  }
}
#endif
