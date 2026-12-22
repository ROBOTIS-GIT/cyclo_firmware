#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "rev07_platform.h"
#include "icm_board_profile.h"

__attribute__((cold, noinline)) __NO_RETURN void Error_Handler(void);

#define ICM1_NSS_Pin       ICM_BOARD_SPI1_CS_PIN
#define ICM1_NSS_GPIO_Port ICM_BOARD_SPI1_CS_GPIO_PORT
#if ICM_BOARD_HAS_SECOND_IMU_CS
#define ICM2_NSS_Pin       ICM_BOARD_SECOND_IMU_CS_PIN
#define ICM2_NSS_GPIO_Port ICM_BOARD_SECOND_IMU_CS_GPIO_PORT
#endif
#define ICM_INT1_Pin       ICM_BOARD_IMU_INT1_PIN
#define ICM_INT1_GPIO_Port ICM_BOARD_IMU_INT1_GPIO_PORT

#if ICM42688_ENABLE_INT2_FIFO_FULL
#define ICM_INT2_Pin       ICM_BOARD_IMU_INT2_PIN
#define ICM_INT2_GPIO_Port ICM_BOARD_IMU_INT2_GPIO_PORT
#endif

#define SPI_NSS_Pin        ICM1_NSS_Pin
#define SPI_NSS_GPIO_Port  ICM1_NSS_GPIO_Port

#define TX_EN_Pin          ICM_BOARD_USART2_DE_PIN
#define TX_EN_GPIO_Port    ICM_BOARD_USART2_DE_GPIO_PORT

#define LED_R_Pin          ICM_BOARD_LED_PIN
#define LED_R_GPIO_Port    ICM_BOARD_LED_GPIO_PORT

#define BOARD_ADC_Pin       ICM_BOARD_ADC_PIN
#define BOARD_ADC_GPIO_Port ICM_BOARD_ADC_GPIO_PORT

#ifndef LL_SPI_BAUDRATEPRESCALER_DIV8
#define LL_SPI_BAUDRATEPRESCALER_DIV8  LL_SPI_BAUD_RATE_PRESCALER_8
#endif
#ifndef LL_SPI_BAUDRATEPRESCALER_DIV16
#define LL_SPI_BAUDRATEPRESCALER_DIV16 LL_SPI_BAUD_RATE_PRESCALER_16
#endif
#ifndef LL_SPI_IsActiveFlag_TXE
#define LL_SPI_IsActiveFlag_TXE(spi)   LL_SPI_IsActiveFlag_TXP(spi)
#endif
#ifndef LL_SPI_IsActiveFlag_RXNE
#define LL_SPI_IsActiveFlag_RXNE(spi)  LL_SPI_IsActiveFlag_RXP(spi)
#endif
#ifndef LL_SPI_IsActiveFlag_BSY
#define LL_SPI_IsActiveFlag_BSY(spi)   (LL_SPI_IsActiveFlag_TXC(spi) == 0u)
#endif

#ifdef __cplusplus
}
#endif

#endif
