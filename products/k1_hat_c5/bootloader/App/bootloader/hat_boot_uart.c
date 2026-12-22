#include "hat_boot_uart.h"

#include <stdbool.h>

#include "main.h"

#ifndef HAT_BOOTLOADER_UART_BAUD
#define HAT_BOOTLOADER_UART_BAUD 115200u
#endif

#define HAT_BOOT_UART_TX_TIMEOUT 1000000u

static void configure_k1_hat_c5_usart2_pins(void)
{
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);

    /* K1 HAT C5: PA2 = USART2_TX to H562 RX, PB1 = USART2_RX from H562 TX. */
    LL_GPIO_SetPinMode(GPIOA, LL_GPIO_PIN_2, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetPinOutputType(GPIOA, LL_GPIO_PIN_2, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinPull(GPIOA, LL_GPIO_PIN_2, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinSpeed(GPIOA, LL_GPIO_PIN_2, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetAFPin_0_7(GPIOA, LL_GPIO_PIN_2, LL_GPIO_AF_7);

    LL_GPIO_SetPinMode(GPIOB, LL_GPIO_PIN_1, LL_GPIO_MODE_ALTERNATE);
    LL_GPIO_SetPinOutputType(GPIOB, LL_GPIO_PIN_1, LL_GPIO_OUTPUT_PUSHPULL);
    LL_GPIO_SetPinPull(GPIOB, LL_GPIO_PIN_1, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinSpeed(GPIOB, LL_GPIO_PIN_1, LL_GPIO_SPEED_FREQ_LOW);
    LL_GPIO_SetAFPin_0_7(GPIOB, LL_GPIO_PIN_1, LL_GPIO_AF_7);
}

void hat_boot_uart_set_baud(uint32_t baudrate)
{
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_USART2);

    LL_USART_Disable(USART2);
    LL_USART_DisableDMAReq_RX(USART2);
    LL_USART_DisableDMAReq_TX(USART2);
    LL_USART_DisableIT_RXNE_RXFNE(USART2);
    LL_USART_DisableIT_ERROR(USART2);

    LL_USART_ConfigAsyncMode(USART2);
    LL_USART_ConfigXfer(USART2,
                         LL_USART_DATAWIDTH_8_BIT |
                         LL_USART_PARITY_NONE |
                         LL_USART_DIRECTION_TX_RX |
                         LL_USART_OVERSAMPLING_16,
                         LL_USART_STOP_BIT_1);
    LL_USART_SetHWFlowCtrl(USART2, LL_USART_HWCONTROL_NONE);
    LL_USART_SetPrescaler(USART2, LL_USART_PRESCALER_DIV1);
    LL_USART_SetBaudRate(USART2,
                         SystemCoreClock,
                         LL_USART_PRESCALER_DIV1,
                         LL_USART_OVERSAMPLING_16,
                         baudrate);

    LL_USART_ClearFlag_FE(USART2);
    LL_USART_ClearFlag_NE(USART2);
    LL_USART_ClearFlag_ORE(USART2);
    LL_USART_ClearFlag_TC(USART2);
    LL_USART_Enable(USART2);
    LL_USART_EnableDirectionRx(USART2);
    LL_USART_EnableDirectionTx(USART2);
}

void hat_boot_uart_init(void)
{
    NVIC_DisableIRQ(LPDMA1_CH0_IRQn);
    NVIC_DisableIRQ(LPDMA1_CH1_IRQn);
    NVIC_DisableIRQ(USART2_IRQn);

    configure_k1_hat_c5_usart2_pins();
    hat_boot_uart_set_baud(HAT_BOOTLOADER_UART_BAUD);

    NVIC_SetPriority(USART2_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 0u, 0u));
    NVIC_EnableIRQ(USART2_IRQn);
}

void hat_boot_uart_deinit(void)
{
    NVIC_DisableIRQ(USART2_IRQn);
    LL_USART_DisableIT_RXNE_RXFNE(USART2);
    LL_USART_DisableIT_ERROR(USART2);
    LL_USART_DisableDMAReq_RX(USART2);
    LL_USART_DisableDMAReq_TX(USART2);
    LL_USART_Disable(USART2);
}

void hat_boot_uart_irq_handler(void)
{
    if (LL_USART_IsActiveFlag_ORE(USART2) != 0u) {
        LL_USART_ClearFlag_ORE(USART2);
    }
    if (LL_USART_IsActiveFlag_FE(USART2) != 0u) {
        LL_USART_ClearFlag_FE(USART2);
    }
    if (LL_USART_IsActiveFlag_NE(USART2) != 0u) {
        LL_USART_ClearFlag_NE(USART2);
    }
}

size_t hat_boot_uart_read(uint8_t *out, size_t max_len)
{
    size_t count = 0u;
    if (out == NULL) {
        return 0u;
    }

    while (count < max_len && LL_USART_IsActiveFlag_RXNE_RXFNE(USART2) != 0u) {
        out[count++] = LL_USART_ReceiveData8(USART2);
    }

    if (LL_USART_IsActiveFlag_ORE(USART2) != 0u) {
        LL_USART_ClearFlag_ORE(USART2);
    }
    return count;
}

size_t hat_boot_uart_write(const uint8_t *data, size_t len)
{
    if (data == NULL) {
        return 0u;
    }

    for (size_t i = 0u; i < len; i++) {
        uint32_t timeout = HAT_BOOT_UART_TX_TIMEOUT;
        while (LL_USART_IsActiveFlag_TXE_TXFNF(USART2) == 0u && timeout-- > 0u) {
        }
        if (LL_USART_IsActiveFlag_TXE_TXFNF(USART2) == 0u) {
            return i;
        }
        LL_USART_TransmitData8(USART2, data[i]);
    }

    uint32_t timeout = HAT_BOOT_UART_TX_TIMEOUT;
    while (LL_USART_IsActiveFlag_TC(USART2) == 0u && timeout-- > 0u) {
    }
    if (!LL_USART_IsActiveFlag_TC(USART2)) return 0u;
    LL_USART_ClearFlag_TC(USART2);
    return len;
}

void hat_boot_uart_flush_rx(void)
{
    while (LL_USART_IsActiveFlag_RXNE_RXFNE(USART2) != 0u) {
        (void)LL_USART_ReceiveData8(USART2);
    }
    LL_USART_ClearFlag_ORE(USART2);
}
