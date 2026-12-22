#include "services/c5_dxl_profile.h"

#include "dxl_protocol.h"

volatile uint32_t g_c5_dxl_rx_bytes;
volatile uint32_t g_c5_dxl_ping_requests;
volatile uint32_t g_c5_dxl_read_requests;
volatile uint32_t g_c5_dxl_write_requests;
volatile uint32_t g_c5_dxl_boot_requests;
volatile uint32_t g_c5_dxl_sync_read_requests;
volatile uint32_t g_c5_dxl_fast_sync_read_requests;
volatile uint32_t g_c5_dxl_sync_write_requests;
volatile uint32_t g_c5_dxl_tx_timeouts;
volatile uint32_t g_c5_dxl_uart_errors;
volatile uint32_t g_c5_dxl_rx_overflows;
volatile uint32_t g_c5_dxl_rx_overflow_dropped_bytes;
volatile uint16_t g_c5_dxl_rx_overflow_last_available;
volatile uint16_t g_c5_dxl_rx_overflow_last_dropped;
volatile uint16_t g_c5_dxl_rx_overflow_last_head;
volatile uint16_t g_c5_dxl_rx_overflow_last_tail;

void c5_dxl_profile_boot_request(void)
{
  g_c5_dxl_boot_requests++;
}

void c5_dxl_profile_request(uint8_t instruction)
{
  switch (instruction) {
    case DXL_INST_PING:
      g_c5_dxl_ping_requests++;
      break;
    case DXL_INST_READ:
      g_c5_dxl_read_requests++;
      break;
    case DXL_INST_WRITE:
      g_c5_dxl_write_requests++;
      break;
    case DXL_INST_SYNC_READ:
      g_c5_dxl_sync_read_requests++;
      break;
    case DXL_INST_FAST_SYNC_READ:
      g_c5_dxl_fast_sync_read_requests++;
      break;
    case DXL_INST_SYNC_WRITE:
      g_c5_dxl_sync_write_requests++;
      break;
    default:
      break;
  }
}

void c5_dxl_profile_stream(
    dxl_dispatch_context_t context,
    uint16_t processed,
    const cyclo_runtime_dxl_fast_result_t *result,
    void *user)
{
  (void)context;
  (void)result;
  (void)user;
  g_c5_dxl_rx_bytes += processed;
}

void c5_dxl_profile_uart(const dxl_stm32_uart_lpdma_diagnostics_t *diag)
{
  g_c5_dxl_uart_errors = diag->rx_error_count;
  g_c5_dxl_tx_timeouts =
    diag->tx_timeout_count + diag->tx_busy_reject_count;
  g_c5_dxl_rx_overflows = diag->rx_overflow_count;
  g_c5_dxl_rx_overflow_dropped_bytes = diag->rx_overflow_dropped_bytes;
  g_c5_dxl_rx_overflow_last_available = diag->rx_overflow_last_available;
  g_c5_dxl_rx_overflow_last_dropped = diag->rx_overflow_last_dropped;
  g_c5_dxl_rx_overflow_last_head = diag->rx_overflow_last_head;
  g_c5_dxl_rx_overflow_last_tail = diag->rx_overflow_last_tail;
}
