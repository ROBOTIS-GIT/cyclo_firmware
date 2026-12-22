#include "stm32_spi_lpdma.h"

#include <string.h>

#include "cyclo_stm32_timebase.h"
#include "stm32_spi_lpdma_deadline_policy.h"

#define STM32_SPI_LPDMA_DONE_IT (LL_DMA_IT_TC | LL_DMA_IT_DTE | LL_DMA_IT_ULE | LL_DMA_IT_USE)
#define STM32_SPI_LPDMA_DEFAULT_TIMEOUT_US 1000u

#ifndef STM32_SPI_LPDMA_PROFILE
#define STM32_SPI_LPDMA_PROFILE 0
#endif

#if STM32_SPI_LPDMA_PROFILE
static uint32_t spi_lpdma_cycles_now(void)
{
  return cyclo_stm32_timebase_cycles_now();
}

static void spi_lpdma_profile_observe(uint32_t cycles,
                                      uint32_t *last_cycles,
                                      uint32_t *max_cycles)
{
  if (last_cycles != NULL) {
    *last_cycles = cycles;
  }
  if (max_cycles != NULL && cycles > *max_cycles) {
    *max_cycles = cycles;
  }
}

static void spi_lpdma_profile_observe_transfer(stm32_spi_lpdma_t *ctx,
                                               uint32_t transfer_len)
{
  ctx->profile.transfer_last_bytes = transfer_len;
  if (transfer_len > ctx->profile.transfer_max_bytes) {
    ctx->profile.transfer_max_bytes = transfer_len;
  }
  ctx->profile.transfer_count++;
  if (cyclo_stm32_timebase_has_cycle_counter()) {
    ctx->profile.flags |=
        STM32_SPI_LPDMA_PROFILE_FLAG_CYCLE_COUNTER;
  }
}
#else
#define spi_lpdma_profile_observe(cycles, last_cycles, max_cycles) \
  do {                                                            \
    (void)(last_cycles);                                         \
    (void)(max_cycles);                                          \
  } while (0)
#define spi_lpdma_profile_observe_transfer(ctx, transfer_len) \
  do {                                                       \
    (void)(ctx);                                            \
    (void)(transfer_len);                                   \
  } while (0)
#endif

static uint32_t spi_lpdma_saturate_u8(uint32_t value)
{
  return (value > 255u) ? 255u : value;
}

static bool spi_lpdma_valid(const stm32_spi_lpdma_t *ctx)
{
  return ctx != NULL &&
         ctx->config != NULL &&
         ctx->config->spi != NULL &&
         ctx->config->tx_channel != NULL &&
         ctx->config->rx_channel != NULL &&
         ctx->tx_buffer != NULL &&
         ctx->rx_buffer != NULL &&
         ctx->buffer_len != 0u;
}

static uint32_t spi_lpdma_timeout_us(const stm32_spi_lpdma_t *ctx)
{
  if (ctx->config->timeout_us == 0u) {
    return STM32_SPI_LPDMA_DEFAULT_TIMEOUT_US;
  }
  return ctx->config->timeout_us;
}

static void spi_lpdma_record_timeout(stm32_spi_lpdma_t *ctx)
{
  const stm32_spi_lpdma_config_t *config = ctx->config;
  uint32_t flags = 0u;
  uint32_t rx_remaining = LL_DMA_GetBlkDataLength(config->rx_channel);
  uint32_t tx_remaining = LL_DMA_GetBlkDataLength(config->tx_channel);

  if (ctx->active) {
    flags |= 1u;
  }
  if (ctx->rx_done) {
    flags |= 2u;
  }
  if (LL_SPI_IsActiveFlag_EOT(config->spi) != 0u) {
    flags |= 4u;
  }
  if (LL_SPI_IsActiveFlag_TXC(config->spi) != 0u) {
    flags |= 8u;
  }
  if (LL_SPI_IsActiveFlag_RXP(config->spi) != 0u) {
    flags |= 16u;
  }
  if (LL_SPI_IsActiveFlag_TXP(config->spi) != 0u) {
    flags |= 32u;
  }
  if (LL_DMA_IsActiveFlag_TC(config->rx_channel) != 0u) {
    flags |= 64u;
  }
  if (LL_DMA_IsActiveFlag_TC(config->tx_channel) != 0u) {
    flags |= 128u;
  }

  if (ctx->profile.timeout_count != UINT32_MAX) {
    ctx->profile.timeout_count++;
  }
  ctx->profile.timeout_context_packed =
      (flags & 0xffu) |
      (spi_lpdma_saturate_u8(ctx->transfer_len) << 8u) |
      (spi_lpdma_saturate_u8(rx_remaining) << 16u) |
      (spi_lpdma_saturate_u8(tx_remaining) << 24u);
  ctx->profile.timeout_spi_sr = config->spi->SR;
  ctx->profile.timeout_spi_cr1 = config->spi->CR1;
  ctx->profile.timeout_spi_cr2 = config->spi->CR2;
  ctx->profile.timeout_spi_cfg1 = config->spi->CFG1;
  ctx->profile.timeout_spi_cfg2 = config->spi->CFG2;
  ctx->profile.timeout_spi_ier = config->spi->IER;
#if defined(STM32H5xx)
  ctx->profile.timeout_spi_autocr = 0u; /* H562 has no autonomous SPI register. */
#else
  ctx->profile.timeout_spi_autocr = config->spi->AUTOCR;
#endif
  ctx->profile.timeout_dma_rx_csr = config->rx_channel->CSR;
  ctx->profile.timeout_dma_rx_ccr = config->rx_channel->CCR;
  ctx->profile.timeout_dma_rx_ctr1 = config->rx_channel->CTR1;
  ctx->profile.timeout_dma_rx_ctr2 = config->rx_channel->CTR2;
  ctx->profile.timeout_dma_rx_cbr1 = config->rx_channel->CBR1;
  ctx->profile.timeout_dma_rx_csar = config->rx_channel->CSAR;
  ctx->profile.timeout_dma_rx_cdar = config->rx_channel->CDAR;
  ctx->profile.timeout_dma_tx_csr = config->tx_channel->CSR;
  ctx->profile.timeout_dma_tx_ccr = config->tx_channel->CCR;
  ctx->profile.timeout_dma_tx_ctr1 = config->tx_channel->CTR1;
  ctx->profile.timeout_dma_tx_ctr2 = config->tx_channel->CTR2;
  ctx->profile.timeout_dma_tx_cbr1 = config->tx_channel->CBR1;
  ctx->profile.timeout_dma_tx_csar = config->tx_channel->CSAR;
  ctx->profile.timeout_dma_tx_cdar = config->tx_channel->CDAR;
}

static bool spi_lpdma_spi_transfer_done(const stm32_spi_lpdma_t *ctx)
{
  return ctx->rx_done &&
         LL_SPI_IsActiveFlag_EOT(ctx->config->spi) != 0u;
}

static bool spi_lpdma_dma_channel_error_active(
    const DMA_Channel_TypeDef *channel)
{
  return LL_DMA_IsActiveFlag_DTE(channel) != 0u ||
         LL_DMA_IsActiveFlag_USE(channel) != 0u ||
         LL_DMA_IsActiveFlag_ULE(channel) != 0u;
}

static bool spi_lpdma_dma_error_active(
    const stm32_spi_lpdma_t *ctx)
{
  return spi_lpdma_dma_channel_error_active(
             ctx->config->tx_channel) ||
         spi_lpdma_dma_channel_error_active(
             ctx->config->rx_channel);
}

static void spi_lpdma_latch_foreground_dma_error(
    stm32_spi_lpdma_t *ctx)
{
  if (!spi_lpdma_dma_error_active(ctx)) {
    return;
  }
  ctx->error = true;
  ctx->rx_done_cycle_valid = false;
  ctx->profile.flags |=
      STM32_SPI_LPDMA_PROFILE_FLAG_FOREGROUND_DMA_ERROR;
}

static bool spi_lpdma_rx_fifo_has_data(SPI_TypeDef *spi)
{
  return LL_SPI_IsActiveFlag_RXP(spi) != 0u ||
         LL_SPI_IsActiveFlag_RXWNE(spi) != 0u ||
         LL_SPI_GetRxFIFOPackingLevel(spi) != 0u;
}

static void spi_lpdma_drain_rx_fifo(const stm32_spi_lpdma_t *ctx)
{
  SPI_TypeDef *spi = ctx->config->spi;
  for (uint32_t drain = 0u;
       drain < ctx->buffer_len && spi_lpdma_rx_fifo_has_data(spi);
       drain++) {
    if (LL_SPI_IsActiveFlag_RXWNE(spi) != 0u) {
      (void)LL_SPI_ReceiveData32(spi);
    } else {
      (void)LL_SPI_ReceiveData8(spi);
    }
  }
}

static bool spi_lpdma_try_eot_recovery(stm32_spi_lpdma_t *ctx)
{
  SPI_TypeDef *spi = ctx->config->spi;

  if (ctx->eot_recovery_tried ||
      !ctx->rx_done ||
      LL_SPI_IsActiveFlag_EOT(spi) != 0u ||
      LL_SPI_IsActiveFlag_TXC(spi) == 0u ||
      LL_SPI_GetRemainingDataFrames(spi) != 0u ||
      !spi_lpdma_rx_fifo_has_data(spi)) {
    return false;
  }

  ctx->eot_recovery_tried = true;
  ctx->profile.eot_recovery_last_sr_before = spi->SR;
  spi_lpdma_drain_rx_fifo(ctx);
  for (uint32_t wait = 0u; wait < 64u; wait++) {
    if (LL_SPI_IsActiveFlag_EOT(spi) != 0u) {
      break;
    }
    __NOP();
  }
  ctx->profile.eot_recovery_last_sr_after = spi->SR;
  if (LL_SPI_IsActiveFlag_EOT(spi) != 0u) {
    ctx->profile.eot_recovery_count++;
    return true;
  }
  ctx->profile.eot_recovery_fail_count++;
  return false;
}

static bool spi_lpdma_timeout_cycles(
    const stm32_spi_lpdma_t *ctx,
    uint32_t *timeout_cycles)
{
  uint32_t cycles_per_us;
  uint32_t timeout_us;

  if (timeout_cycles == NULL ||
      !cyclo_stm32_timebase_has_cycle_counter()) {
    return false;
  }
  cycles_per_us = cyclo_stm32_timebase_cycles_per_us();
  timeout_us = spi_lpdma_timeout_us(ctx);
  if (cycles_per_us == 0u ||
      timeout_us > UINT32_MAX / cycles_per_us) {
    return false;
  }
  *timeout_cycles = timeout_us * cycles_per_us;
  return true;
}

static stm32_spi_lpdma_deadline_result_t
spi_lpdma_classify_completion(
    const stm32_spi_lpdma_t *ctx,
    bool transfer_done,
    uint32_t foreground_cycles)
{
  stm32_spi_lpdma_deadline_observation_t observation;
  uint32_t timeout_cycles = 0u;
  const bool cycle_counter_available =
      spi_lpdma_timeout_cycles(ctx, &timeout_cycles);

  memset(&observation, 0, sizeof(observation));
  observation.error_observed = ctx->error;
  observation.transfer_done = transfer_done;
  observation.cycle_counter_available =
      cycle_counter_available;
  observation.rx_done_cycle_valid =
      ctx->rx_done_cycle_valid;
  observation.start_cycle = ctx->start_cycles;
  observation.rx_done_cycle = ctx->rx_done_cycle;
  observation.foreground_cycle = foreground_cycles;
  observation.timeout_cycles = timeout_cycles;
  return stm32_spi_lpdma_deadline_classify(
      &observation);
}

static bool spi_lpdma_deadline_result_failed(
    stm32_spi_lpdma_deadline_result_t result)
{
  return result ==
             STM32_SPI_LPDMA_DEADLINE_FAIL_ERROR ||
         result ==
             STM32_SPI_LPDMA_DEADLINE_FAIL_TIMEOUT ||
         result ==
             STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE ||
         result ==
             STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE;
}

static void spi_lpdma_mark_deadline_failure(
    stm32_spi_lpdma_t *ctx,
    stm32_spi_lpdma_deadline_result_t result)
{
  if (result ==
      STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE) {
    ctx->profile.flags |=
        STM32_SPI_LPDMA_PROFILE_FLAG_PHYSICAL_LATE_REJECTED;
  } else if (result ==
             STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE) {
    ctx->profile.flags |=
        STM32_SPI_LPDMA_PROFILE_FLAG_UNPROVEN_LATE_REJECTED;
  }

  if (result ==
          STM32_SPI_LPDMA_DEADLINE_FAIL_TIMEOUT ||
      result ==
          STM32_SPI_LPDMA_DEADLINE_FAIL_PHYSICAL_LATE ||
      result ==
          STM32_SPI_LPDMA_DEADLINE_FAIL_UNPROVEN_LATE) {
    ctx->error = true;
    ctx->rx_done_cycle_valid = false;
    spi_lpdma_record_timeout(ctx);
  }
}

static void spi_lpdma_observe_late_complete(
    stm32_spi_lpdma_t *ctx,
    uint32_t complete_cycles)
{
  uint32_t elapsed_cycles;

  elapsed_cycles = complete_cycles - ctx->start_cycles;
  if (ctx->profile.late_complete_count != UINT32_MAX) {
    ctx->profile.late_complete_count++;
  }
  ctx->profile.flags |=
      STM32_SPI_LPDMA_PROFILE_FLAG_LATE_REAP_ACCEPTED;
  ctx->profile.late_complete_last_cycles = elapsed_cycles;
  if (elapsed_cycles >
      ctx->profile.late_complete_max_cycles) {
    ctx->profile.late_complete_max_cycles = elapsed_cycles;
  }
}

static void spi_lpdma_clear_spi_flags(stm32_spi_lpdma_t *ctx)
{
  SPI_TypeDef *spi = ctx->config->spi;
  spi_lpdma_drain_rx_fifo(ctx);
  if (LL_SPI_IsActiveFlag_OVR(spi) != 0u) {
    LL_SPI_ClearFlag_OVR(spi);
  }
  if (LL_SPI_IsActiveFlag_UDR(spi) != 0u) {
    LL_SPI_ClearFlag_UDR(spi);
  }
  LL_SPI_ClearFlag_EOT(spi);
  LL_SPI_ClearFlag_TXTF(spi);
}

static bool spi_lpdma_stop_hw(stm32_spi_lpdma_t *ctx,
                              bool release_cs)
{
  const stm32_spi_lpdma_config_t *config = ctx->config;
  bool dma_error;

  LL_SPI_DisableDMAReq_TX(config->spi);
  LL_SPI_DisableDMAReq_RX(config->spi);
  LL_SPI_Disable(config->spi);
  LL_DMA_DisableChannel(config->tx_channel);
  LL_DMA_DisableChannel(config->rx_channel);
  /*
   * Once both channels are disabled, no new transfer error can be generated.
   * Sample the hardware flags before clearing them so a pending IRQ cannot be
   * erased and then reported as a successful completion.
   */
  __DSB();
  dma_error = spi_lpdma_dma_error_active(ctx);
  LL_DMA_ClearFlag(config->tx_channel, LL_DMA_FLAG_ALL);
  LL_DMA_ClearFlag(config->rx_channel, LL_DMA_FLAG_ALL);
  if (release_cs && ctx->cs_port != NULL) {
    LL_GPIO_SetOutputPin(ctx->cs_port, ctx->cs_pin);
  }
  return dma_error;
}

void stm32_spi_lpdma_init(stm32_spi_lpdma_t *ctx,
                            const stm32_spi_lpdma_config_t *config,
                            uint8_t *tx_buffer,
                            uint8_t *rx_buffer,
                            uint16_t buffer_len)
{
  if (ctx == NULL) {
    return;
  }

  memset(ctx, 0, sizeof(*ctx));
  ctx->config = config;
  ctx->tx_buffer = tx_buffer;
  ctx->rx_buffer = rx_buffer;
  ctx->buffer_len = buffer_len;
  if (tx_buffer != NULL && buffer_len != 0u) {
    memset(tx_buffer, 0xff, buffer_len);
  }
  if (rx_buffer != NULL && buffer_len != 0u) {
    memset(rx_buffer, 0, buffer_len);
  }
  stm32_spi_lpdma_reset_profile(ctx);

  if (!spi_lpdma_valid(ctx)) {
    return;
  }

  NVIC_DisableIRQ(config->tx_irqn);
  NVIC_DisableIRQ(config->rx_irqn);
  LL_DMA_DisableIT(config->tx_channel, STM32_SPI_LPDMA_DONE_IT);
  LL_DMA_DisableIT(config->rx_channel, STM32_SPI_LPDMA_DONE_IT);
  LL_DMA_DisableChannel(config->tx_channel);
  LL_DMA_DisableChannel(config->rx_channel);
  LL_DMA_ClearFlag(config->tx_channel, LL_DMA_FLAG_ALL);
  LL_DMA_ClearFlag(config->rx_channel, LL_DMA_FLAG_ALL);

  NVIC_SetPriority(config->tx_irqn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(),
                                       config->irq_preempt_priority,
                                       config->irq_sub_priority));
  NVIC_SetPriority(config->rx_irqn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(),
                                       config->irq_preempt_priority,
                                       config->irq_sub_priority));
  NVIC_EnableIRQ(config->tx_irqn);
  NVIC_EnableIRQ(config->rx_irqn);
}

static bool spi_lpdma_start_prepared(stm32_spi_lpdma_t *ctx,
                                     GPIO_TypeDef *cs_port,
                                     uint32_t cs_pin,
                                     uint8_t *rx_data,
                                     uint16_t transfer_len,
                                     uint16_t rx_copy_offset,
                                     uint16_t rx_copy_len,
                                     bool hold_cs_after_complete)
{
#if STM32_SPI_LPDMA_PROFILE
  uint32_t total_start_cycles;
  uint32_t phase_start_cycles;
#endif
  const stm32_spi_lpdma_config_t *config;
  SPI_TypeDef *spi;

  if (!spi_lpdma_valid(ctx) ||
      cs_port == NULL ||
      rx_data == NULL ||
      transfer_len == 0u ||
      transfer_len > ctx->buffer_len ||
      rx_copy_offset > transfer_len ||
      rx_copy_len > (uint16_t)(transfer_len - rx_copy_offset) ||
      ctx->active) {
    return false;
  }

  config = ctx->config;
  spi = config->spi;

#if STM32_SPI_LPDMA_PROFILE
  total_start_cycles = spi_lpdma_cycles_now();
  phase_start_cycles = total_start_cycles;
#endif
  ctx->cs_port = cs_port;
  ctx->cs_pin = cs_pin;
  ctx->dst = rx_data;
  ctx->dst_len = rx_copy_len;
  ctx->rx_copy_offset = rx_copy_offset;
  ctx->transfer_len = transfer_len;
  ctx->rx_done = false;
  ctx->error = false;
  ctx->hold_cs_after_complete = hold_cs_after_complete;
  ctx->start_cycles = cyclo_stm32_timebase_cycles_now();
  ctx->rx_done_cycle = 0u;
  ctx->rx_done_cycle_valid = false;
  ctx->eot_recovery_tried = false;
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_prepare_last_cycles,
                            &ctx->profile.start_prepare_max_cycles);

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  LL_SPI_DisableDMAReq_TX(spi);
  LL_SPI_DisableDMAReq_RX(spi);
  LL_DMA_DisableChannel(config->tx_channel);
  LL_DMA_DisableChannel(config->rx_channel);
  LL_DMA_ClearFlag(config->tx_channel, LL_DMA_FLAG_ALL);
  LL_DMA_ClearFlag(config->rx_channel, LL_DMA_FLAG_ALL);
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_dma_reset_last_cycles,
                            &ctx->profile.start_dma_reset_max_cycles);

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  if (LL_SPI_IsEnabled(spi) != 0u) {
    LL_SPI_Disable(spi);
  }
  spi_lpdma_clear_spi_flags(ctx);
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_spi_reset_last_cycles,
                            &ctx->profile.start_spi_reset_max_cycles);

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  LL_DMA_SetPeriphRequest(config->rx_channel, config->rx_request);
  LL_DMA_SetDataTransferDirection(config->rx_channel, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
  LL_DMA_ConfigTransfer(config->rx_channel,
                        LL_DMA_SRC_ADDR_FIXED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                        LL_DMA_DEST_ADDR_INCREMENTED | LL_DMA_DEST_DATA_WIDTH_BYTE);
  LL_DMA_SetBlkDataLength(config->rx_channel, transfer_len);
  LL_DMA_ConfigAddresses(config->rx_channel,
                         LL_SPI_DMA_GetRxRegAddr(spi),
                         (uint32_t)ctx->rx_buffer);
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_rx_config_last_cycles,
                            &ctx->profile.start_rx_config_max_cycles);

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  LL_DMA_SetPeriphRequest(config->tx_channel, config->tx_request);
  LL_DMA_SetDataTransferDirection(config->tx_channel, LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
  LL_DMA_ConfigTransfer(config->tx_channel,
                        LL_DMA_SRC_ADDR_INCREMENTED | LL_DMA_SRC_DATA_WIDTH_BYTE |
                        LL_DMA_DEST_ADDR_FIXED | LL_DMA_DEST_DATA_WIDTH_BYTE);
  LL_DMA_SetBlkDataLength(config->tx_channel, transfer_len);
  LL_DMA_ConfigAddresses(config->tx_channel,
                         (uint32_t)ctx->tx_buffer,
                         LL_SPI_DMA_GetTxRegAddr(spi));
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_tx_config_last_cycles,
                            &ctx->profile.start_tx_config_max_cycles);

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  LL_DMA_EnableIT(config->tx_channel, STM32_SPI_LPDMA_DONE_IT);
  LL_DMA_EnableIT(config->rx_channel, STM32_SPI_LPDMA_DONE_IT);

  ctx->active = true;
  LL_GPIO_ResetOutputPin(cs_port, cs_pin);
  LL_DMA_EnableChannel(config->rx_channel);
  LL_DMA_EnableChannel(config->tx_channel);
  LL_SPI_SetTransferSize(spi, transfer_len);
  LL_SPI_EnableDMAReq_RX(spi);
  LL_SPI_EnableDMAReq_TX(spi);
  LL_SPI_Enable(spi);
  LL_SPI_StartMasterTransfer(spi);
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.start_enable_last_cycles,
                            &ctx->profile.start_enable_max_cycles);
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - total_start_cycles,
                            &ctx->profile.start_total_last_cycles,
                            &ctx->profile.start_total_max_cycles);
#endif
  spi_lpdma_profile_observe_transfer(ctx, transfer_len);
  return true;
}

bool stm32_spi_lpdma_start_transfer(stm32_spi_lpdma_t *ctx,
                                      GPIO_TypeDef *cs_port,
                                      uint32_t cs_pin,
                                      const uint8_t *tx_data,
                                      uint8_t *rx_data,
                                      uint16_t length)
{
  return stm32_spi_lpdma_start_transfer_ex(ctx,
                                             cs_port,
                                             cs_pin,
                                             tx_data,
                                             rx_data,
                                             length,
                                             false);
}

bool stm32_spi_lpdma_start_transfer_ex(stm32_spi_lpdma_t *ctx,
                                         GPIO_TypeDef *cs_port,
                                         uint32_t cs_pin,
                                         const uint8_t *tx_data,
                                         uint8_t *rx_data,
                                         uint16_t length,
                                         bool hold_cs_after_complete)
{
  if (!spi_lpdma_valid(ctx) ||
      length == 0u ||
      length > ctx->buffer_len) {
    return false;
  }
  if (tx_data != NULL) {
    memcpy(ctx->tx_buffer, tx_data, length);
  } else {
    memset(ctx->tx_buffer, 0xff, length);
  }
  return spi_lpdma_start_prepared(ctx,
                                  cs_port,
                                  cs_pin,
                                  rx_data,
                                  length,
                                  0u,
                                  length,
                                  hold_cs_after_complete);
}

bool stm32_spi_lpdma_start_read(stm32_spi_lpdma_t *ctx,
                                  GPIO_TypeDef *cs_port,
                                  uint32_t cs_pin,
                                  uint8_t reg,
                                  uint8_t *data,
                                  uint16_t length)
{
  uint16_t transfer_len = (uint16_t)(length + 1u);

  if (!spi_lpdma_valid(ctx) ||
      length == 0u ||
      transfer_len > ctx->buffer_len) {
    return false;
  }

  ctx->tx_buffer[0] = (uint8_t)(reg | ctx->config->read_command_mask);
  memset(&ctx->tx_buffer[1], 0xff, length);
  return spi_lpdma_start_prepared(ctx,
                                  cs_port,
                                  cs_pin,
                                  data,
                                  transfer_len,
                                  1u,
                                  length,
                                  false);
}

bool stm32_spi_lpdma_ready(stm32_spi_lpdma_t *ctx)
{
  bool transfer_done;
  uint32_t foreground_cycles;
  stm32_spi_lpdma_deadline_result_t deadline_result;

  if (!spi_lpdma_valid(ctx) || !ctx->active) {
    return true;
  }
  spi_lpdma_latch_foreground_dma_error(ctx);
  if (ctx->error) {
    return true;
  }

  transfer_done = spi_lpdma_spi_transfer_done(ctx);
  if (!transfer_done) {
    transfer_done = spi_lpdma_try_eot_recovery(ctx);
  }
  foreground_cycles = cyclo_stm32_timebase_cycles_now();
  deadline_result = spi_lpdma_classify_completion(
      ctx, transfer_done, foreground_cycles);
  if (spi_lpdma_deadline_result_failed(deadline_result)) {
    spi_lpdma_mark_deadline_failure(ctx, deadline_result);
    return true;
  }
  return deadline_result !=
      STM32_SPI_LPDMA_DEADLINE_WAIT;
}

bool stm32_spi_lpdma_complete_ex(
    stm32_spi_lpdma_t *ctx,
    stm32_spi_lpdma_completion_t *completion)
{
  bool transfer_done;
  bool stop_dma_error;
  uint32_t complete_cycles;
  stm32_spi_lpdma_deadline_result_t deadline_result;
#if STM32_SPI_LPDMA_PROFILE
  uint32_t total_start_cycles = spi_lpdma_cycles_now();
  uint32_t phase_start_cycles;
  uint32_t rx_done_cycle;
#endif

  if (completion != NULL) {
    memset(completion, 0, sizeof(*completion));
  }

  if (!spi_lpdma_valid(ctx) || !ctx->active) {
    return true;
  }

  /* DMA errors are authoritative, even if TC and EOT are also asserted. */
  spi_lpdma_latch_foreground_dma_error(ctx);
  transfer_done = false;
  if (!ctx->error) {
    transfer_done = spi_lpdma_spi_transfer_done(ctx);
    if (!transfer_done) {
      transfer_done = spi_lpdma_try_eot_recovery(ctx);
    }
  }
  complete_cycles = cyclo_stm32_timebase_cycles_now();
  deadline_result = spi_lpdma_classify_completion(
      ctx, transfer_done, complete_cycles);
  if (spi_lpdma_deadline_result_failed(deadline_result)) {
    spi_lpdma_mark_deadline_failure(ctx, deadline_result);
#if STM32_SPI_LPDMA_PROFILE
    phase_start_cycles = spi_lpdma_cycles_now();
#endif
    stop_dma_error = spi_lpdma_stop_hw(ctx, true);
#if STM32_SPI_LPDMA_PROFILE
    spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                              &ctx->profile.complete_stop_last_cycles,
                              &ctx->profile.complete_stop_max_cycles);
#endif
    if (stop_dma_error) {
      ctx->profile.flags |=
          STM32_SPI_LPDMA_PROFILE_FLAG_FOREGROUND_DMA_ERROR;
    }
    ctx->error = true;
    ctx->active = false;
    ctx->hold_cs_after_complete = false;
    ctx->rx_done_cycle_valid = false;
#if STM32_SPI_LPDMA_PROFILE
    spi_lpdma_profile_observe(spi_lpdma_cycles_now() - total_start_cycles,
                              &ctx->profile.complete_total_last_cycles,
                              &ctx->profile.complete_total_max_cycles);
#endif
    return true;
  }

  if (deadline_result ==
      STM32_SPI_LPDMA_DEADLINE_WAIT) {
    return false;
  }
#if STM32_SPI_LPDMA_PROFILE
  rx_done_cycle = ctx->rx_done_cycle;
  if (ctx->rx_done_cycle_valid) {
    spi_lpdma_profile_observe(total_start_cycles - rx_done_cycle,
                              &ctx->profile.rx_done_to_complete_last_cycles,
                              &ctx->profile.rx_done_to_complete_max_cycles);
  }

  phase_start_cycles = spi_lpdma_cycles_now();
#endif
  stop_dma_error =
      spi_lpdma_stop_hw(ctx, !ctx->hold_cs_after_complete);
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                            &ctx->profile.complete_stop_last_cycles,
                            &ctx->profile.complete_stop_max_cycles);
#endif
  /*
   * An error IRQ may preempt between the initial decision and hardware stop.
   * The stop helper also samples channel error flags before clearing them.
   * Recheck both sources before copying or reporting success.
   */
  if (ctx->error || stop_dma_error) {
    ctx->error = true;
    ctx->rx_done_cycle_valid = false;
    ctx->profile.flags |=
        STM32_SPI_LPDMA_PROFILE_FLAG_FOREGROUND_DMA_ERROR;
    if (ctx->cs_port != NULL) {
      LL_GPIO_SetOutputPin(ctx->cs_port, ctx->cs_pin);
    }
    ctx->active = false;
    ctx->hold_cs_after_complete = false;
#if STM32_SPI_LPDMA_PROFILE
    spi_lpdma_profile_observe(
        spi_lpdma_cycles_now() - total_start_cycles,
        &ctx->profile.complete_total_last_cycles,
        &ctx->profile.complete_total_max_cycles);
#endif
    return true;
  }
  if (deadline_result ==
      STM32_SPI_LPDMA_DEADLINE_ACCEPT_LATE_REAP) {
    spi_lpdma_observe_late_complete(
        ctx, complete_cycles);
  }
  if (ctx->dst != NULL && ctx->dst_len != 0u) {
#if STM32_SPI_LPDMA_PROFILE
    phase_start_cycles = spi_lpdma_cycles_now();
#endif
    memcpy(ctx->dst, &ctx->rx_buffer[ctx->rx_copy_offset], ctx->dst_len);
#if STM32_SPI_LPDMA_PROFILE
    spi_lpdma_profile_observe(spi_lpdma_cycles_now() - phase_start_cycles,
                              &ctx->profile.complete_copy_last_cycles,
                              &ctx->profile.complete_copy_max_cycles);
#endif
  }
  ctx->active = false;
  ctx->hold_cs_after_complete = false;
  if (completion != NULL) {
    completion->transfer_ok = true;
    completion->rx_done_cycle = ctx->rx_done_cycle;
    completion->rx_done_cycle_valid =
        ctx->rx_done_cycle_valid;
  }
#if STM32_SPI_LPDMA_PROFILE
  spi_lpdma_profile_observe(spi_lpdma_cycles_now() - total_start_cycles,
                            &ctx->profile.complete_total_last_cycles,
                            &ctx->profile.complete_total_max_cycles);
#endif
  return true;
}

bool stm32_spi_lpdma_complete(stm32_spi_lpdma_t *ctx, bool *ok)
{
  stm32_spi_lpdma_completion_t completion;
  bool complete = stm32_spi_lpdma_complete_ex(ctx, &completion);

  if (complete && ok != NULL) {
    *ok = completion.transfer_ok;
  }
  return complete;
}

void stm32_spi_lpdma_abort(stm32_spi_lpdma_t *ctx)
{
  if (!spi_lpdma_valid(ctx) || !ctx->active) {
    return;
  }
  spi_lpdma_stop_hw(ctx, true);
  ctx->active = false;
  ctx->error = true;
  ctx->rx_done_cycle_valid = false;
  ctx->hold_cs_after_complete = false;
  ctx->profile.abort_count++;
}

void stm32_spi_lpdma_release_cs(stm32_spi_lpdma_t *ctx)
{
  if (ctx == NULL || ctx->cs_port == NULL) {
    return;
  }
  LL_GPIO_SetOutputPin(ctx->cs_port, ctx->cs_pin);
  ctx->hold_cs_after_complete = false;
}

void stm32_spi_lpdma_tx_irq_handler(stm32_spi_lpdma_t *ctx)
{
  const stm32_spi_lpdma_config_t *config;

  if (!spi_lpdma_valid(ctx)) {
    return;
  }
  config = ctx->config;
  if (LL_DMA_IsActiveFlag_DTE(config->tx_channel) != 0u ||
      LL_DMA_IsActiveFlag_USE(config->tx_channel) != 0u ||
      LL_DMA_IsActiveFlag_ULE(config->tx_channel) != 0u) {
    ctx->error = true;
    ctx->rx_done_cycle_valid = false;
    ctx->profile.tx_error_irq_count++;
  }
  LL_DMA_ClearFlag(config->tx_channel, LL_DMA_FLAG_ALL);
}

void stm32_spi_lpdma_rx_irq_handler(stm32_spi_lpdma_t *ctx)
{
  const stm32_spi_lpdma_config_t *config;

  if (!spi_lpdma_valid(ctx)) {
    return;
  }
  config = ctx->config;
  if (LL_DMA_IsActiveFlag_DTE(config->rx_channel) != 0u ||
      LL_DMA_IsActiveFlag_USE(config->rx_channel) != 0u ||
      LL_DMA_IsActiveFlag_ULE(config->rx_channel) != 0u) {
    ctx->error = true;
    ctx->rx_done_cycle_valid = false;
    ctx->profile.rx_error_irq_count++;
  }
  if (LL_DMA_IsActiveFlag_TC(config->rx_channel) != 0u) {
    uint32_t done_cycle = 0u;
    const bool cycle_counter_valid =
        cyclo_stm32_timebase_capture_cycles(&done_cycle);
    const bool done_cycle_valid =
        !ctx->error && cycle_counter_valid;

    ctx->rx_done = true;
    ctx->rx_done_cycle = done_cycle;
    ctx->rx_done_cycle_valid = done_cycle_valid;
#if STM32_SPI_LPDMA_PROFILE
    if (done_cycle_valid) {
      spi_lpdma_profile_observe(done_cycle - ctx->start_cycles,
                                &ctx->profile.rx_done_from_start_last_cycles,
                                &ctx->profile.rx_done_from_start_max_cycles);
    }
#endif
  }
  LL_DMA_ClearFlag(config->rx_channel, LL_DMA_FLAG_ALL);
}

void stm32_spi_lpdma_get_profile(const stm32_spi_lpdma_t *ctx,
                                   stm32_spi_lpdma_profile_t *profile)
{
  if (ctx == NULL || profile == NULL) {
    return;
  }
  *profile = ctx->profile;
}

void stm32_spi_lpdma_reset_profile(stm32_spi_lpdma_t *ctx)
{
  if (ctx == NULL) {
    return;
  }
  memset(&ctx->profile, 0, sizeof(ctx->profile));
  if (cyclo_stm32_timebase_has_cycle_counter()) {
    ctx->profile.flags |=
        STM32_SPI_LPDMA_PROFILE_FLAG_CYCLE_COUNTER;
  }
}
