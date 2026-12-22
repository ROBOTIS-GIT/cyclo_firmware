#include "icm_dxl_uart.h"

#include "main.h"
#include "rev07_platform.h"

#include "dxl_protocol.h"

static uint8_t icm_dxl_uart_rx_buffer[DXL_MAX_PACKET_SIZE] __attribute__((aligned(32)));
static uint8_t icm_dxl_uart_tx_buffer[DXL_TX_BUFFER_SIZE] __attribute__((aligned(32)));

static const dxl_stm32_uart_lpdma_config_t icm_dxl_uart_config = {
    .usart = UART5,
    .tx_channel = GPDMA1_Channel0,
    .rx_channel = GPDMA1_Channel1,
    .tx_irqn = GPDMA1_Channel0_IRQn,
    .rx_irqn = GPDMA1_Channel1_IRQn,
    .tx_request = LL_GPDMA1_REQUEST_UART5_TX,
    .rx_request = LL_GPDMA1_REQUEST_UART5_RX,
    .rx_lli_reg = rev07_uart_rx_node,
    .usart_clock_hz = 216000000u,
    .oversampling = LL_USART_OVERSAMPLING_8,
    .rx_buffer = icm_dxl_uart_rx_buffer,
    .rx_buffer_size = (uint16_t)sizeof(icm_dxl_uart_rx_buffer),
    .tx_buffer = icm_dxl_uart_tx_buffer,
    .tx_buffer_size = (uint16_t)sizeof(icm_dxl_uart_tx_buffer),
    .tx_stall_timeout_ms = 5u,
    .reack_timeout_iter = 10000u,
    .fast_response_min_len = 60u,
    .wait_reack_after_rx_unmute = false,
    .mute_rx_during_tx = true,
    .flush_rx_after_tx = true,
};

bool icm_dxl_uart_setup(dxl_hal_t *hal, uint32_t baudrate)
{
    return dxl_stm32_uart_lpdma_setup_with_config(hal, &icm_dxl_uart_config, baudrate) &&
           hal->init != NULL && hal->init(hal, NULL);
}

bool icm_dxl_uart_irq_handler(void)
{
    return dxl_stm32_uart_lpdma_irq_handler();
}

void icm_dxl_uart_begin_process_budget(uint16_t byte_budget)
{
    dxl_stm32_uart_lpdma_begin_process_budget(byte_budget);
}

uint16_t icm_dxl_uart_rx_pending(void)
{
    return dxl_stm32_uart_lpdma_rx_pending();
}

void icm_dxl_uart_get_diagnostics(icm_dxl_uart_diagnostics_t *diagnostics)
{
    dxl_stm32_uart_lpdma_get_diagnostics(diagnostics);
}

void icm_dxl_uart_get_profile(icm_dxl_uart_profile_t *profile)
{
    dxl_stm32_uart_lpdma_get_profile(profile);
}

void icm_dxl_uart_get_latency_diagnostics(
    icm_dxl_uart_latency_diagnostics_t *diagnostics)
{
    dxl_stm32_uart_lpdma_get_latency_diagnostics(diagnostics);
}
