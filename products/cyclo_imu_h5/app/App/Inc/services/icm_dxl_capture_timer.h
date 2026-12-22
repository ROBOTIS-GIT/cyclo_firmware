#ifndef ICM_DXL_CAPTURE_TIMER_H
#define ICM_DXL_CAPTURE_TIMER_H

#include "icm_realtime_snapshot.h"

void icm_dxl_capture_timer_init(dxl_slave_t *slave,
                                const cyclo_ct_snapshot_bank_t *bank,
                                const icm_realtime_snapshot_t *samples);
bool icm_dxl_capture_timer_ready(void);
#endif
