#ifndef ICM_DXL_UART_H
#define ICM_DXL_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "dxl_hal.h"
#include "dxl_stm32_uart_lpdma.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef dxl_stm32_uart_lpdma_diagnostics_t icm_dxl_uart_diagnostics_t;
typedef dxl_stm32_uart_lpdma_profile_t icm_dxl_uart_profile_t;
typedef dxl_stm32_uart_lpdma_latency_diagnostics_t
    icm_dxl_uart_latency_diagnostics_t;

bool icm_dxl_uart_setup(dxl_hal_t *hal, uint32_t baudrate);
bool icm_dxl_uart_irq_handler(void);
void icm_dxl_uart_begin_process_budget(uint16_t byte_budget);
uint16_t icm_dxl_uart_rx_pending(void);
void icm_dxl_uart_get_diagnostics(icm_dxl_uart_diagnostics_t *diagnostics);
void icm_dxl_uart_get_profile(icm_dxl_uart_profile_t *profile);
void icm_dxl_uart_get_latency_diagnostics(
    icm_dxl_uart_latency_diagnostics_t *diagnostics);

#ifdef __cplusplus
}
#endif

#endif /* ICM_DXL_UART_H */
