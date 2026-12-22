#include "icm_boot_uart.h"

#include <stdbool.h>
#include <string.h>

#include "icm_boot_settings.h"
#include "main.h"
#include "rev07_platform.h"

#ifndef ICM_BOOTLOADER_UART_BAUD
#define ICM_BOOTLOADER_UART_BAUD ICM_BOOT_RECOVERY_UART_BAUD
#endif

#if ICM_BOOTLOADER_UART_BAUD != ICM_BOOT_RECOVERY_UART_BAUD
#error "ICM bootloader UART must remain at the invariant 115200 recovery baud"
#endif

#define ICM_BOOT_UART_RX_BUF_SIZE 2048u
#define ICM_BOOT_UART_TX_TIMEOUT  10000000u

static volatile uint16_t rx_tail;
static uint8_t rx_buf[ICM_BOOT_UART_RX_BUF_SIZE] __attribute__((aligned(32)));
static volatile bool rx_dma_active;

static uint16_t rx_dma_head(void)
{
    uint32_t remaining = LL_DMA_GetBlkDataLength(GPDMA1_Channel1);
    if (remaining > ICM_BOOT_UART_RX_BUF_SIZE) {
        return 0u;
    }
    return (uint16_t)((ICM_BOOT_UART_RX_BUF_SIZE - remaining) % ICM_BOOT_UART_RX_BUF_SIZE);
}

static uint16_t ring_pending(void)
{
    uint16_t head = rx_dma_head();
    uint16_t tail = rx_tail;
    return (head >= tail) ? (uint16_t)(head - tail)
                          : (uint16_t)(ICM_BOOT_UART_RX_BUF_SIZE - tail + head);
}

static void stop_rx_dma(void)
{
    LL_USART_DisableDMAReq_RX(UART5);
    if (LL_DMA_IsEnabledChannel(GPDMA1_Channel1) != 0u) {
        LL_DMA_DisableChannel(GPDMA1_Channel1);
    }
    LL_DMA_ClearFlag(GPDMA1_Channel1, LL_DMA_FLAG_ALL);
    rx_dma_active = false;
}

static void start_rx_dma(void)
{
    uint32_t *lli = rev07_uart_rx_node();

    stop_rx_dma();
    rx_tail = 0u;
    memset(rx_buf, 0, sizeof(rx_buf));

    LL_DMA_SetPeriphRequest(GPDMA1_Channel1, LL_GPDMA1_REQUEST_UART5_RX);
    LL_DMA_SetTransferEventMode(GPDMA1_Channel1, LL_DMA_LINKEDLIST_XFER_EVENT_Q);
    LL_DMA_ConfigTransfer(GPDMA1_Channel1,
                          LL_DMA_SRC_ADDR_FIXED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                          LL_DMA_DEST_ADDR_INCREMENTED | LL_DMA_DEST_DATA_WIDTH_BYTE);
    LL_DMA_SetBlkDataLength(GPDMA1_Channel1, ICM_BOOT_UART_RX_BUF_SIZE);
    LL_DMA_ConfigAddresses(GPDMA1_Channel1,
                           (uint32_t)&UART5->RDR,
                           (uint32_t)rx_buf);

    if (lli != NULL) {
        lli[LL_DMA_NODE_CTR1_REG_OFFSET] = LL_DMA_SRC_ADDR_FIXED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                                           LL_DMA_DEST_ADDR_INCREMENTED | LL_DMA_DEST_DATA_WIDTH_BYTE;
        lli[LL_DMA_NODE_CTR2_REG_OFFSET] = LL_GPDMA1_REQUEST_UART5_RX |
                                           LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
        lli[LL_DMA_NODE_CBR1_REG_OFFSET] = ICM_BOOT_UART_RX_BUF_SIZE;
        lli[LL_DMA_NODE_CSAR_REG_OFFSET] = (uint32_t)&UART5->RDR;
        lli[LL_DMA_NODE_CDAR_REG_OFFSET] = (uint32_t)rx_buf;
        lli[LL_DMA_NODE_CLLR_REG_OFFSET] = LL_DMA_UPDATE_ALL | ((uint32_t)lli & DMA_CLLR_LA);
        LL_DMA_SetLinkedListBaseAddr(GPDMA1_Channel1, (uint32_t)lli);
        LL_DMA_ConfigLinkUpdate(GPDMA1_Channel1, LL_DMA_UPDATE_ALL, (uint32_t)lli);
    }

    LL_USART_ClearFlag_FE(UART5);
    LL_USART_ClearFlag_NE(UART5);
    LL_USART_ClearFlag_ORE(UART5);
    LL_USART_EnableDMAReq_RX(UART5);
    LL_DMA_EnableChannel(GPDMA1_Channel1);
    rx_dma_active = true;
}

void icm_boot_uart_set_baud(uint32_t baudrate)
{
    bool restart_rx = rx_dma_active;
    if (restart_rx) {
        stop_rx_dma();
    }
    LL_USART_Disable(UART5);
    LL_USART_SetBaudRate(UART5,
                         216000000u,
                         LL_USART_PRESCALER_DIV1,
                         LL_USART_OVERSAMPLING_8,
                         baudrate);
    LL_USART_ClearFlag_TC(UART5);
    LL_USART_Enable(UART5);
    if (restart_rx) {
        start_rx_dma();
    }
}

void icm_boot_uart_init(void)
{
    rx_tail = 0u;
    rx_dma_active = false;

    LL_USART_DisableIT_RXNE_RXFNE(UART5);
    LL_USART_DisableIT_ERROR(UART5);
    LL_USART_DisableDMAReq_TX(UART5);
    NVIC_DisableIRQ(GPDMA1_Channel0_IRQn);
    NVIC_DisableIRQ(GPDMA1_Channel1_IRQn);
    LL_DMA_DisableIT(GPDMA1_Channel0, LL_DMA_IT_TC | LL_DMA_IT_DTE | LL_DMA_IT_ULE | LL_DMA_IT_USE);
    LL_DMA_DisableIT(GPDMA1_Channel1, LL_DMA_IT_TC | LL_DMA_IT_DTE | LL_DMA_IT_ULE | LL_DMA_IT_USE);

    icm_boot_uart_set_baud(ICM_BOOTLOADER_UART_BAUD);

    LL_USART_ClearFlag_FE(UART5);
    LL_USART_ClearFlag_NE(UART5);
    LL_USART_ClearFlag_ORE(UART5);
    LL_USART_ClearFlag_TC(UART5);
    start_rx_dma();
    LL_USART_EnableDirectionRx(UART5);
    LL_USART_EnableDirectionTx(UART5);

    NVIC_SetPriority(UART5_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 0u, 0u));
    NVIC_EnableIRQ(UART5_IRQn);
}

void icm_boot_uart_deinit(void)
{
    NVIC_DisableIRQ(UART5_IRQn);
    LL_USART_DisableIT_RXNE_RXFNE(UART5);
    LL_USART_DisableIT_ERROR(UART5);
    stop_rx_dma();
    LL_USART_DisableDMAReq_TX(UART5);
    LL_USART_Disable(UART5);
}

void icm_boot_uart_irq_handler(void)
{
    if (LL_USART_IsActiveFlag_ORE(UART5) != 0u) {
        LL_USART_ClearFlag_ORE(UART5);
    }
    if (LL_USART_IsActiveFlag_FE(UART5) != 0u) {
        LL_USART_ClearFlag_FE(UART5);
    }
    if (LL_USART_IsActiveFlag_NE(UART5) != 0u) {
        LL_USART_ClearFlag_NE(UART5);
    }

    while (LL_USART_IsActiveFlag_RXNE_RXFNE(UART5) != 0u) {
        (void)LL_USART_ReceiveData8(UART5);
    }
}

size_t icm_boot_uart_read(uint8_t *out, size_t max_len)
{
    size_t count = 0u;
    while (count < max_len && ring_pending() > 0u) {
        out[count++] = rx_buf[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) % ICM_BOOT_UART_RX_BUF_SIZE);
    }
    return count;
}

/* Match the proven legacy IMU synchronous UART TX at recovery baud.
 * RX remains DMA-backed; application streaming uses its own DMA driver. */
size_t icm_boot_uart_write(const uint8_t *data, size_t len)
{
    if (data == NULL) {
        return 0u;
    }

    LL_USART_DisableDirectionRx(UART5);
    for (size_t i = 0u; i < len; i++) {
        uint32_t timeout = ICM_BOOT_UART_TX_TIMEOUT;
        while (LL_USART_IsActiveFlag_TXE_TXFNF(UART5) == 0u && timeout-- > 0u) {
        }
        if (LL_USART_IsActiveFlag_TXE_TXFNF(UART5) == 0u) {
            LL_USART_EnableDirectionRx(UART5);
            return i;
        }
        LL_USART_TransmitData8(UART5, data[i]);
    }

    uint32_t timeout = ICM_BOOT_UART_TX_TIMEOUT;
    while (LL_USART_IsActiveFlag_TC(UART5) == 0u && timeout-- > 0u) {
    }
    const bool complete = LL_USART_IsActiveFlag_TC(UART5) != 0u;
    LL_USART_ClearFlag_TC(UART5);
    LL_USART_ClearFlag_ORE(UART5);
    LL_USART_EnableDirectionRx(UART5);
    timeout = ICM_BOOT_UART_TX_TIMEOUT;
    while (LL_USART_IsActiveFlag_REACK(UART5) == 0u && timeout-- > 0u) {
    }
    icm_boot_uart_flush_rx();
    return complete && LL_USART_IsActiveFlag_REACK(UART5) != 0u ? len : 0u;
}

void icm_boot_uart_flush_rx(void)
{
    rx_tail = rx_dma_head();
    while (LL_USART_IsActiveFlag_RXNE_RXFNE(UART5) != 0u) {
        (void)LL_USART_ReceiveData8(UART5);
    }
    LL_USART_ClearFlag_ORE(UART5);
}
