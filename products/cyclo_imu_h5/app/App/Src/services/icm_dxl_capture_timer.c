#include "icm_dxl_capture_timer.h"
#include "cyclo_stm32_timebase.h"
#include "main.h"

#if DXL_ENABLE_FAST_SYNC_OPT && ICM_IMU_PRODUCTION_PIPELINE
/* Only this one accepted request may use the compare channel. The interrupt
 * reads a completed bank and copies one bounded segment. Protocol callbacks,
 * CRC, DMA ownership and predecessor validation stay with the existing sender. */
static const cyclo_ct_snapshot_bank_t *capture_bank;
static const icm_realtime_snapshot_t *capture_samples;
static uint8_t *capture_data;
static size_t opt_capture_offset;
static uint16_t opt_capture_length;
static volatile bool opt_capture_ready;
static void icm_opt_capture_now(void)
{
  const uint8_t bank = capture_bank->active;
  const uint8_t *sample = (const uint8_t *)&capture_samples[bank];
  memcpy(capture_data, sample + opt_capture_offset, opt_capture_length);
  __DMB();
  opt_capture_ready = true;
}

void TIM2_IRQHandler(void)
{
  if ((TIM2->DIER & TIM_DIER_CC1IE) && (TIM2->SR & TIM_SR_CC1IF)) {
    TIM2->DIER = 0u;
    TIM2->SR = 0u;
    icm_opt_capture_now();
  }
}

static void icm_opt_finish_capture(bool cancel)
{
  TIM2->DIER = 0u;
  __DSB();
  TIM2->SR = 0u;
  if (!cancel && !opt_capture_ready) icm_opt_capture_now();
  opt_capture_ready = false;
}

static bool icm_opt_arm_capture(dxl_slave_t *slave, uint32_t due_us)
{
  if (!icm_snapshot_capture_offset(slave->control_table, slave->opt_read_address,
                                   slave->opt_read_length, &opt_capture_offset)) return false;
  capture_data = slave->fast_response_snapshot;
  opt_capture_length = slave->opt_read_length;
  opt_capture_ready = false;
  /* APB1 timer and DXL time use different epochs. Pair the reads before
   * programming, then check the compare again to close the just-expired race. */
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = cyclo_stm32_timebase_micros();
  uint32_t compare = TIM2->CNT + (due_us - now);
  TIM2->CCR1 = compare;
  TIM2->SR = 0u;
  TIM2->DIER = TIM_DIER_CC1IE;
  if ((int32_t)(TIM2->CNT - compare) >= 0) TIM2->EGR = TIM_EGR_CC1G;
  __set_PRIMASK(mask);
  return true;
}

bool icm_dxl_capture_timer_ready(void)
{
  return opt_capture_ready;
}

void icm_dxl_capture_timer_init(dxl_slave_t *slave,
                                const cyclo_ct_snapshot_bank_t *bank,
                                const icm_realtime_snapshot_t *samples)
{
  capture_bank = bank;
  capture_samples = samples;
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
  TIM2->CR1 = 0u;
  TIM2->PSC = SystemCoreClock / 1000000u - 1u; /* REV07 APB1 prescaler = 1. */
  TIM2->ARR = UINT32_MAX;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->DIER = 0u;
  TIM2->SR = 0u;
  TIM2->CR1 = TIM_CR1_CEN;
  NVIC_SetPriority(TIM2_IRQn, 9u);
  NVIC_ClearPendingIRQ(TIM2_IRQn);
  NVIC_EnableIRQ(TIM2_IRQn);
  NVIC_EnableIRQ(UART5_IRQn);
  slave->opt_arm_capture = icm_opt_arm_capture;
  slave->opt_finish_capture = icm_opt_finish_capture;
}
#endif
