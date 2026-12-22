#include "services/estop_service.h"

#include "dxl/k1_dxl_table.h"
#include "platform/board.h"
#include "services/led_service.h"
#include "services/remote_control_service.h"

#define ESTOP_PWM_PERIOD_COUNTS 0xFFFFu

static uint32_t s_duty_counts;
static uint8_t s_active = 1u;
static uint8_t s_pwm_started;

static void set_fet_pwm(uint32_t counts)
{
  if (counts > ESTOP_PWM_PERIOD_COUNTS) {
    counts = ESTOP_PWM_PERIOD_COUNTS;
  }
  s_duty_counts = counts;
  board_rc_estop_set_pulse(counts);
}

static uint8_t physical_estop_active(void)
{
  const uint8_t estop1_released = board_estop1_read() != 0u ? 1u : 0u;
  const uint8_t estop2_released = board_estop2_read() != 0u ? 1u : 0u;

  return (estop1_released && estop2_released) ? 0u : 1u;
}

static uint8_t remote_estop_active(void)
{
  return (remote_control_service_stop_mask() & 2u) != 0u;
}

static uint8_t combined_estop_active(void)
{
  return (physical_estop_active() || remote_estop_active()) ? 1u : 0u;
}

void estop_service_force_fet_off_early(void)
{
  s_pwm_started = 0u;
  set_fet_pwm(0u);
}

void estop_service_publish_state(void)
{
  k1_dxl_table_write8(K1_CT_ESTOP_ACTIVE, s_active);
  k1_dxl_table_write16(K1_CT_FET_PWM_DUTY, (uint16_t)s_duty_counts);
  k1_dxl_table_write8(K1_CT_FET_PWM_STARTED, s_pwm_started);
}

void estop_service_init(void)
{
  s_active = combined_estop_active();
  s_pwm_started = 1u;
  set_fet_pwm(0u);
  estop_service_publish_state();
  led_service_set_estop_active(s_active);
}

void estop_service_process(uint32_t now_ms)
{
  (void)now_ms;
  const uint8_t new_active = combined_estop_active();

  const uint32_t duty = (s_pwm_started && !new_active) ? ESTOP_PWM_PERIOD_COUNTS : 0u;
  const uint8_t changed = s_active != new_active || s_duty_counts != duty;
  s_active = new_active;
  set_fet_pwm(duty);
  if (changed) {
    estop_service_publish_state();
    led_service_set_estop_active(s_active);
  }
}

uint8_t estop_service_is_active(void)
{
  return s_active;
}

uint16_t estop_service_get_fet_pwm_duty(void)
{
  return (uint16_t)s_duty_counts;
}

uint8_t estop_service_is_pwm_started(void)
{
  return s_pwm_started;
}

uint8_t estop_service_get_pin_level(void)
{
  return (uint8_t)((board_estop1_read() != 0u ? 1u : 0u) |
                   (board_estop2_read() != 0u ? 2u : 0u));
}
