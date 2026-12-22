/**
 * dxl_hal_vcp.h - dxl_slave HAL adapter that bridges the library's
 * UART interface to our USB-CDC virtual COM port (vcp.c).
 *
 * Notes on semantics:
 *   - USB CDC is full-duplex and packet-framed by USB, so the half-
 *     duplex direction control (set_direction) is a no-op.
 *   - Baud rate is meaningless on USB CDC; we keep a settable shadow
 *     value so the dxl_slave library's bookkeeping stays consistent.
 *   - Time base uses HAL_GetTick() * 1000 (ms granularity) which is
 *     plenty for USB-CDC packet boundaries.
 */

#ifndef INC_DXL_HAL_VCP_H_
#define INC_DXL_HAL_VCP_H_

#include "dxl_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Populate `hal` with function pointers that route through vcp.c.
 * Returns true on success. */
bool DXL_Hal_Vcp_Init(dxl_hal_t *hal);

/* Called by the USB CDC completion/deinit callbacks. Status packets use a
 * transport-owned buffer, so reset/reboot can wait for actual completion. */
void DXL_Hal_Vcp_TransmitComplete(void);
void DXL_Hal_Vcp_TransportReset(void);

#ifdef __cplusplus
}
#endif

#endif /* INC_DXL_HAL_VCP_H_ */
