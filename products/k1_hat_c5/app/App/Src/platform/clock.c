#include "platform/clock.h"

#include "cyclo_startup_wait.h"
#include "stm32_hal.h"
#include "stm32_ll.h"

#define CLOCK_READY_TIMEOUT_MS 100u
#define CLOCK_READY_MAX_POLLS 5000000u

static uint32_t startup_now(void *context)
{
  (void)context;
  return HAL_GetTick();
}

static bool hse_ready(void *context)
{
  (void)context;
  return LL_RCC_HSE_IsReady() == 1u;
}

static bool psis_ready(void *context)
{
  (void)context;
  return LL_RCC_PSIS_IsReady() == 1u;
}

static bool sysclk_psis_ready(void *context)
{
  (void)context;
  return LL_RCC_GetSysClkSource() == LL_RCC_SYS_CLKSOURCE_STATUS_PSIS;
}

static bool wait_until(cyclo_startup_ready_fn ready)
{
  const cyclo_startup_wait_config_t config = {
      .ready = ready,
      .ready_context = NULL,
      .now = startup_now,
      .now_context = NULL,
      .timeout_ticks = CLOCK_READY_TIMEOUT_MS,
      .max_polls = CLOCK_READY_MAX_POLLS,
  };

  return cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_READY;
}

platform_clock_result_t platform_clock_config(void)
{
  LL_RCC_HSE_DisableBypass();
  LL_RCC_HSE_SelectAnalogClock();
  LL_RCC_HSE_Enable();
  if (!wait_until(hse_ready))
  {
    return PLATFORM_CLOCK_HSE_TIMEOUT;
  }

  LL_RCC_ConfigPSI(LL_RCC_PSIFREQ_144MHZ,
                   LL_RCC_PSIREF_16MHZ,
                   LL_RCC_PSISOURCE_HSE);

  LL_RCC_PSIS_Enable();
  if (!wait_until(psis_ready))
  {
    return PLATFORM_CLOCK_PSIS_TIMEOUT;
  }

  LL_RCC_ConfigBusClock(LL_RCC_HCLK_PRESCALER_1 |
                        LL_RCC_APB1_PRESCALER_1 |
                        LL_RCC_APB2_PRESCALER_1 |
                        LL_RCC_APB3_PRESCALER_1);

  LL_FLASH_SetLatency(FLASH, LL_FLASH_LATENCY_4WS);
  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PSIS);
  if (!wait_until(sysclk_psis_ready))
  {
    return PLATFORM_CLOCK_SYSCLK_TIMEOUT;
  }

  LL_FLASH_SetProgrammingDelay(FLASH, LL_FLASH_PROGRAM_DELAY_2);
  LL_SetSystemCoreClock(144000000U);
  LL_Init1msTick(SystemCoreClock);
  SysTick_EnableIT();

  return PLATFORM_CLOCK_OK;
}
