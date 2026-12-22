#ifndef ICM_MIXED_READ_H
#define ICM_MIXED_READ_H

#include "icm_indirect_read_plan.h"

/* At most one hole on either side of each sensor interval, plus the captured
 * address table and indirect bytes. Descriptors belong to the active Read. */
enum { ICM_MIXED_READ_SEGMENTS = 2 * ICM_REALTIME_SNAPSHOT_SEGMENT_COUNT + 3 };

typedef struct {
  cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider;
  const dxl_slave_t *slave;
  icm_indirect_read_plan_t plan;
  uint8_t health;
} icm_mixed_read_t;

void icm_mixed_read_init(icm_mixed_read_t *state,
                         cyclo_ct_snapshot_dxl_struct_read_view_provider_t *provider,
                         const dxl_slave_t *slave);

bool icm_mixed_read_view(uint16_t address, uint16_t length, bool force_unstuffed,
                         dxl_dispatch_context_t context, dxl_fast_read_view_t *view,
                         void *user);
#endif
