#include "services/status_service.h"

#include "platform/board.h"

#define STATUS_BOOT_PERIOD_MS   100u
#define STATUS_READY_PERIOD_MS  500u
#define STATUS_FAULT_PERIOD_MS   50u

static status_service_mode_t s_status_mode;
static uint32_t s_last_toggle_ms;
static int s_status_active;

static uint32_t status_period_ms(void)
{
  switch (s_status_mode) {
  case STATUS_SERVICE_MODE_BOOT:
    return STATUS_BOOT_PERIOD_MS;
  case STATUS_SERVICE_MODE_FAULT:
    return STATUS_FAULT_PERIOD_MS;
  case STATUS_SERVICE_MODE_READY:
  default:
    return STATUS_READY_PERIOD_MS;
  }
}

void status_service_init(void)
{
  s_status_mode = STATUS_SERVICE_MODE_BOOT;
  s_last_toggle_ms = 0u;
  s_status_active = 0;
  board_led_set_active(s_status_active);
}

void status_service_set_mode(status_service_mode_t mode)
{
  s_status_mode = mode;
}

void status_service_process(uint32_t now_ms)
{
  const uint32_t period_ms = status_period_ms();

  if ((uint32_t)(now_ms - s_last_toggle_ms) < period_ms) {
    return;
  }

  s_last_toggle_ms = now_ms;
  s_status_active = !s_status_active;
  board_led_set_active(s_status_active);
}
