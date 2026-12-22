#ifndef K1_HAT_C5_DXL_PROFILE_H
#define K1_HAT_C5_DXL_PROFILE_H

#include "dxl_stm32_uart_lpdma.h"

#include <stddef.h>
#include <stdint.h>

/* Debugger counters are independent of the control table and link health. */
#if DXL_ENABLE_PROFILE_MARKS
#include "cyclo_runtime.h"

void c5_dxl_profile_boot_request(void);
void c5_dxl_profile_request(uint8_t instruction);
void c5_dxl_profile_stream(dxl_dispatch_context_t context,
                           uint16_t processed,
                           const cyclo_runtime_dxl_fast_result_t *result,
                           void *user);
#define C5_DXL_STREAM_OBSERVER c5_dxl_profile_stream
void c5_dxl_profile_uart(const dxl_stm32_uart_lpdma_diagnostics_t *diag);
#else
static inline void c5_dxl_profile_boot_request(void) {}
static inline void c5_dxl_profile_request(uint8_t instruction) { (void)instruction; }
#define C5_DXL_STREAM_OBSERVER NULL
static inline void c5_dxl_profile_uart(const dxl_stm32_uart_lpdma_diagnostics_t *diag)
{
  (void)diag;
}
#endif

#endif
