#ifndef ICM_SPI_DMA_H_
#define ICM_SPI_DMA_H_

#include <stdbool.h>
#include <stdint.h>

#include "icm42670p.h"
#include "main.h"
#include "stm32_spi_lpdma.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef stm32_spi_lpdma_profile_t icm_spi_dma_profile_t;

void icm_spi_dma_setup(void);
bool icm_spi_dma_start_read(void *user,
                            SPI_TypeDef *spi,
                            GPIO_TypeDef *cs_port,
                            uint32_t cs_pin,
                            uint8_t reg,
                            uint8_t *data,
                            uint16_t length);
bool icm_spi_dma_ready(void *user);
bool icm_spi_dma_complete(
    void *user,
    icm42670p_async_completion_t *completion);
void icm_spi_dma_abort(void *user);
void icm_spi_dma_tx_irq_handler(void);
void icm_spi_dma_rx_irq_handler(void);
void icm_spi_dma_get_profile(icm_spi_dma_profile_t *profile);
void icm_spi_dma_reset_profile(void);

#ifdef __cplusplus
}
#endif

#endif /* ICM_SPI_DMA_H_ */
