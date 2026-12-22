#ifndef STM32_SPI_LPDMA_H_
#define STM32_SPI_LPDMA_H_

#include <stdbool.h>
#include <stdint.h>

#include "stm32_spi_lpdma_profile.h"

#if defined(STM32H5xx)
#include "stm32h5xx.h"
#include "stm32h5_dma_channel.h"
#include "stm32h5xx_ll_gpio.h"
#include "stm32h5xx_ll_spi.h"
#else
#include "stm32c5xx.h"
#include "stm32c5xx_ll_dma.h"
#include "stm32c5xx_ll_gpio.h"
#include "stm32c5xx_ll_spi.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  SPI_TypeDef *spi;
  DMA_Channel_TypeDef *tx_channel;
  DMA_Channel_TypeDef *rx_channel;
  uint32_t tx_request;
  uint32_t rx_request;
  IRQn_Type tx_irqn;
  IRQn_Type rx_irqn;
  uint32_t irq_preempt_priority;
  uint32_t irq_sub_priority;
  uint32_t timeout_us;
  uint8_t read_command_mask;
} stm32_spi_lpdma_config_t;

typedef struct {
  bool transfer_ok;
  uint32_t rx_done_cycle;
  bool rx_done_cycle_valid;
} stm32_spi_lpdma_completion_t;

typedef struct {
  const stm32_spi_lpdma_config_t *config;
  uint8_t *tx_buffer;
  uint8_t *rx_buffer;
  uint16_t buffer_len;
  volatile bool active;
  volatile bool rx_done;
  volatile bool error;
  uint8_t *dst;
  uint16_t dst_len;
  uint16_t rx_copy_offset;
  uint16_t transfer_len;
  GPIO_TypeDef *cs_port;
  uint32_t cs_pin;
  uint32_t start_cycles;
  volatile uint32_t rx_done_cycle;
  volatile bool rx_done_cycle_valid;
  bool hold_cs_after_complete;
  bool eot_recovery_tried;
  stm32_spi_lpdma_profile_t profile;
} stm32_spi_lpdma_t;

void stm32_spi_lpdma_init(stm32_spi_lpdma_t *ctx,
                            const stm32_spi_lpdma_config_t *config,
                            uint8_t *tx_buffer,
                            uint8_t *rx_buffer,
                            uint16_t buffer_len);
bool stm32_spi_lpdma_start_transfer(stm32_spi_lpdma_t *ctx,
                                      GPIO_TypeDef *cs_port,
                                      uint32_t cs_pin,
                                      const uint8_t *tx_data,
                                      uint8_t *rx_data,
                                      uint16_t length);
bool stm32_spi_lpdma_start_transfer_ex(stm32_spi_lpdma_t *ctx,
                                         GPIO_TypeDef *cs_port,
                                         uint32_t cs_pin,
                                         const uint8_t *tx_data,
                                         uint8_t *rx_data,
                                         uint16_t length,
                                         bool hold_cs_after_complete);
bool stm32_spi_lpdma_start_read(stm32_spi_lpdma_t *ctx,
                                  GPIO_TypeDef *cs_port,
                                  uint32_t cs_pin,
                                  uint8_t reg,
                                  uint8_t *data,
                                  uint16_t length);
bool stm32_spi_lpdma_ready(stm32_spi_lpdma_t *ctx);
bool stm32_spi_lpdma_complete(stm32_spi_lpdma_t *ctx, bool *ok);
bool stm32_spi_lpdma_complete_ex(
    stm32_spi_lpdma_t *ctx,
    stm32_spi_lpdma_completion_t *completion);
void stm32_spi_lpdma_abort(stm32_spi_lpdma_t *ctx);
void stm32_spi_lpdma_release_cs(stm32_spi_lpdma_t *ctx);
void stm32_spi_lpdma_tx_irq_handler(stm32_spi_lpdma_t *ctx);
void stm32_spi_lpdma_rx_irq_handler(stm32_spi_lpdma_t *ctx);
void stm32_spi_lpdma_get_profile(const stm32_spi_lpdma_t *ctx,
                                   stm32_spi_lpdma_profile_t *profile);
void stm32_spi_lpdma_reset_profile(stm32_spi_lpdma_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* STM32_SPI_LPDMA_H_ */
