#ifndef DXL_CT_INTERNAL_H
#define DXL_CT_INTERNAL_H

#include "dxl_control_table.h"

/* Only for a plain memory span immediately after dxl_ct_can_write() succeeds.
 * Indirect data and board write callbacks must go through dxl_ct_write().
 * False means the bytes already matched and no notification was issued. */
#if defined(__GNUC__)
__attribute__((visibility("hidden")))
#endif
bool dxl_ct_commit_bytes(dxl_control_table_t *ct, uint16_t address, const uint8_t *data,
                         uint16_t length, bool notify);

#endif
