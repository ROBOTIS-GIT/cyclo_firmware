#include "h5_watchdog.h"

#include "cyclo_foreground_watchdog.h"
#include "cyclo_iwdg.h"
#include "main.h"

#define H5_WATCHDOG_PRESCALER_DIV64 4u
#define H5_WATCHDOG_RELOAD_4S       1999u
#define H5_WATCHDOG_UPDATE_POLLS     1000000u

static cyclo_foreground_watchdog_t s_supervisor;
static const cyclo_iwdg_registers_t s_registers = {
    .key = &IWDG->KR,
    .prescaler = &IWDG->PR,
    .reload = &IWDG->RLR,
    .status = &IWDG->SR,
    .window = &IWDG->WINR,
};

bool H5_Watchdog_Init(void)
{
  const cyclo_iwdg_config_t config = {
      /* 32 kHz nominal LSI / 64 / (1999 + 1) gives a 4 s timeout. */
      .prescaler = H5_WATCHDOG_PRESCALER_DIV64,
      .reload = H5_WATCHDOG_RELOAD_4S,
      .update_mask = IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU,
      .max_update_polls = H5_WATCHDOG_UPDATE_POLLS,
  };

  cyclo_foreground_watchdog_init(&s_supervisor);
  if (cyclo_iwdg_start(&s_registers, &config) != CYCLO_IWDG_START_OK) {
    return false;
  }
  __DSB();
  return true;
}

void H5_Watchdog_Begin(uint32_t required_mask)
{
  (void)cyclo_foreground_watchdog_begin(&s_supervisor, required_mask);
}

void H5_Watchdog_Heartbeat(uint32_t service_mask)
{
  cyclo_foreground_watchdog_heartbeat(&s_supervisor, service_mask);
}

void H5_Watchdog_Complete(void)
{
  if (cyclo_foreground_watchdog_complete(&s_supervisor)) {
    __DSB();
    cyclo_iwdg_refresh(&s_registers);
    __DSB();
  }
}
