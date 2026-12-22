#ifndef REV07_PLATFORM_H
#define REV07_PLATFORM_H
#include <stdbool.h>
#include "stm32h5xx_hal.h"
#include "stm32h5xx_ll_bus.h"
#include "stm32h5xx_ll_rcc.h"
#include "stm32h5xx_ll_pwr.h"
#include "stm32h5xx_ll_system.h"
#include "stm32h5xx_ll_cortex.h"
#include "stm32h5xx_ll_gpio.h"
#include "stm32h5xx_ll_usart.h"
#include "stm32h5xx_ll_spi.h"
#include "stm32h5xx_ll_exti.h"
#include "stm32h5xx_ll_tim.h"
#include "stm32h5xx_ll_crc.h"
#include "stm32h5xx_ll_icache.h"
#include "stm32h5_dma_channel.h"
#define SYSTEM_OK 0
#define LL_SPI_DATA_WIDTH_8_BIT LL_SPI_DATAWIDTH_8BIT
#define LL_SPI_BAUD_RATE_PRESCALER_16 LL_SPI_BAUDRATEPRESCALER_DIV16
#define LL_SPI_BAUD_RATE_PRESCALER_8 LL_SPI_BAUDRATEPRESCALER_DIV8
#define LL_SPI_CLOCK_POLARITY_HIGH LL_SPI_POLARITY_HIGH
#define LL_SPI_CLOCK_PHASE_2_EDGE LL_SPI_PHASE_2EDGE
#define LL_SPI_NSS_PULSE_DISABLE 0u
#define LL_SPI_MSSI_DELAY_0_CYCLE 0u
#define LL_SPI_SetInternalSSLevel(spi, value) MODIFY_REG((spi)->CR1, SPI_CR1_SSI, (value))
int mx_system_init(void);
bool rev07_read_device_uid(uint8_t uid[12]);
uint32_t *rev07_uart_rx_node(void);
#endif
