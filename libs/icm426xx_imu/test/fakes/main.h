/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal STM32 surface for host-testing the ICM-42688 driver state machine.
 */

#ifndef ICM426XX_TEST_FAKE_MAIN_H
#define ICM426XX_TEST_FAKE_MAIN_H

#include <stdint.h>

typedef struct {
    uint32_t unused;
} SPI_TypeDef;

typedef struct {
    uint32_t unused;
} GPIO_TypeDef;

#define LL_SPI_BAUDRATEPRESCALER_DIV8  UINT32_C(8)
#define LL_SPI_BAUDRATEPRESCALER_DIV16 UINT32_C(16)

uint32_t HAL_GetTick(void);
uint32_t icm426xx_test_spi_rxne(SPI_TypeDef *spi);
void icm426xx_test_spi_transmit_data8(SPI_TypeDef *spi, uint8_t value);
uint8_t icm426xx_test_spi_receive_data8(SPI_TypeDef *spi);
void icm426xx_test_spi_cs_low(GPIO_TypeDef *port, uint32_t pin);
void icm426xx_test_spi_cs_high(GPIO_TypeDef *port, uint32_t pin);

static inline uint32_t LL_SPI_IsActiveFlag_RXNE(SPI_TypeDef *spi)
{
    return icm426xx_test_spi_rxne(spi);
}

static inline uint32_t LL_SPI_IsActiveFlag_OVR(SPI_TypeDef *spi)
{
    (void)spi;
    return 0u;
}

static inline uint32_t LL_SPI_IsActiveFlag_MODF(SPI_TypeDef *spi)
{
    (void)spi;
    return 0u;
}

static inline uint32_t LL_SPI_IsActiveFlag_CRCERR(SPI_TypeDef *spi)
{
    (void)spi;
    return 0u;
}

static inline uint32_t LL_SPI_IsActiveFlag_FRE(SPI_TypeDef *spi)
{
    (void)spi;
    return 0u;
}

static inline void LL_SPI_ClearFlag_OVR(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline void LL_SPI_ClearFlag_MODF(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline void LL_SPI_ClearFlag_CRCERR(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline void LL_SPI_ClearFlag_FRE(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline uint32_t LL_SPI_IsActiveFlag_BSY(SPI_TypeDef *spi)
{
    (void)spi;
    return 0u;
}

static inline uint32_t LL_SPI_IsActiveFlag_TXE(SPI_TypeDef *spi)
{
    (void)spi;
    return 1u;
}

static inline void LL_SPI_TransmitData8(SPI_TypeDef *spi, uint8_t value)
{
    icm426xx_test_spi_transmit_data8(spi, value);
}

static inline uint8_t LL_SPI_ReceiveData8(SPI_TypeDef *spi)
{
    return icm426xx_test_spi_receive_data8(spi);
}

static inline uint32_t LL_SPI_IsEnabled(SPI_TypeDef *spi)
{
    (void)spi;
    return 1u;
}

static inline void LL_SPI_Disable(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline void LL_SPI_Enable(SPI_TypeDef *spi)
{
    (void)spi;
}

static inline void LL_SPI_SetBaudRatePrescaler(SPI_TypeDef *spi,
                                               uint32_t prescaler)
{
    (void)spi;
    (void)prescaler;
}

static inline void LL_GPIO_ResetOutputPin(GPIO_TypeDef *port, uint32_t pin)
{
    icm426xx_test_spi_cs_low(port, pin);
}

static inline void LL_GPIO_SetOutputPin(GPIO_TypeDef *port, uint32_t pin)
{
    icm426xx_test_spi_cs_high(port, pin);
}

#endif
