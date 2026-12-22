#include "icm_spi_dma.h"

#include <string.h>

#include "cyclo_stm32_timebase.h"
#include "icm42670p.h"

#define ICM_SPI_DMA_MAX_TRANSFER (ICM42670P_ASYNC_RAW_LEN + 1u)

static uint8_t icm_spi_dma_tx[ICM_SPI_DMA_MAX_TRANSFER] __attribute__((aligned(32)));
static uint8_t icm_spi_dma_rx[ICM_SPI_DMA_MAX_TRANSFER] __attribute__((aligned(32)));
static stm32_spi_lpdma_t icm_spi_dma_bus;

static const stm32_spi_lpdma_config_t icm_spi_dma_config = {
  .spi = SPI2,
  .tx_channel = GPDMA1_Channel2,
  .rx_channel = GPDMA1_Channel3,
  .tx_request = LL_GPDMA1_REQUEST_SPI2_TX,
  .rx_request = LL_GPDMA1_REQUEST_SPI2_RX,
  .tx_irqn = GPDMA1_Channel2_IRQn,
  .rx_irqn = GPDMA1_Channel3_IRQn,
  .irq_preempt_priority = 8u,
  .irq_sub_priority = 0u,
  .timeout_us = 1000u,
  .read_command_mask = 0x80u,
};

void icm_spi_dma_setup(void)
{
  stm32_spi_lpdma_init(&icm_spi_dma_bus,
                         &icm_spi_dma_config,
                         icm_spi_dma_tx,
                         icm_spi_dma_rx,
                         (uint16_t)sizeof(icm_spi_dma_tx));
}

bool icm_spi_dma_start_read(void *user,
                            SPI_TypeDef *spi,
                            GPIO_TypeDef *cs_port,
                            uint32_t cs_pin,
                            uint8_t reg,
                            uint8_t *data,
                            uint16_t length)
{
  (void)user;
  if (spi != icm_spi_dma_config.spi) {
    return false;
  }
  return stm32_spi_lpdma_start_read(&icm_spi_dma_bus,
                                      cs_port,
                                      cs_pin,
                                      reg,
                                      data,
                                      length);
}

bool icm_spi_dma_ready(void *user)
{
  (void)user;
  return stm32_spi_lpdma_ready(&icm_spi_dma_bus);
}

bool icm_spi_dma_complete(
    void *user,
    icm42670p_async_completion_t *completion)
{
  stm32_spi_lpdma_completion_t dma_completion;
  bool transfer_complete;

  (void)user;
  memset(&dma_completion, 0, sizeof(dma_completion));
  transfer_complete = stm32_spi_lpdma_complete_ex(
      &icm_spi_dma_bus, &dma_completion);
  if (!transfer_complete) {
    return false;
  }

  if (completion == NULL) {
    return true;
  }
  memset(completion, 0, sizeof(*completion));
  completion->transfer_ok = dma_completion.transfer_ok;
  if (!dma_completion.transfer_ok) {
    return true;
  }

  if (dma_completion.rx_done_cycle_valid) {
    completion->dma_complete_timestamp_valid =
        cyclo_stm32_timebase_micros_at_cycles(
            dma_completion.rx_done_cycle,
            &completion->dma_complete_timestamp_us);
  } else {
    completion->dma_complete_timestamp_us =
        cyclo_stm32_timebase_micros();
    completion->dma_complete_timestamp_valid = false;
  }
  return true;
}

void icm_spi_dma_abort(void *user)
{
  (void)user;
  stm32_spi_lpdma_abort(&icm_spi_dma_bus);
}

void icm_spi_dma_tx_irq_handler(void)
{
  stm32_spi_lpdma_tx_irq_handler(&icm_spi_dma_bus);
}

void icm_spi_dma_rx_irq_handler(void)
{
  stm32_spi_lpdma_rx_irq_handler(&icm_spi_dma_bus);
}

void icm_spi_dma_get_profile(icm_spi_dma_profile_t *profile)
{
  stm32_spi_lpdma_get_profile(&icm_spi_dma_bus, profile);
}

void icm_spi_dma_reset_profile(void)
{
  stm32_spi_lpdma_reset_profile(&icm_spi_dma_bus);
}
