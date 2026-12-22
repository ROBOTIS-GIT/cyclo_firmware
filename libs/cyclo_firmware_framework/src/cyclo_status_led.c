#include "cyclo_status_led.h"

#include <string.h>

static uint8_t blink_state(uint32_t now_ms, uint32_t toggle_ms)
{
  if (toggle_ms == 0u) {
    return 0u;
  }
  return (((now_ms / toggle_ms) & 1u) == 0u) ? 1u : 0u;
}

static uint8_t heartbeat_state(const cyclo_status_led_config_t *cfg,
                               uint32_t now_ms)
{
  uint32_t phase;

  if (cfg == NULL || cfg->heartbeat_period_ms == 0u ||
      cfg->heartbeat_on_ms == 0u) {
    return 0u;
  }

  phase = now_ms % cfg->heartbeat_period_ms;
  return phase < cfg->heartbeat_on_ms ? 1u : 0u;
}

void cyclo_status_led_config_defaults(cyclo_status_led_config_t *config)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->boot_on_ms = 3000u;
  config->boot_toggle_ms = 125u;
  config->cal_toggle_ms = 500u;
  config->sensor_error_toggle_ms = 125u;
  config->data_error_toggle_ms = 250u;
  config->dxl_error_toggle_ms = 100u;
  config->bootloader_toggle_ms = 100u;
  config->update_toggle_ms = 100u;
  config->normal_heartbeat = false;
  config->heartbeat_period_ms = 2000u;
  config->heartbeat_on_ms = 40u;
}

bool cyclo_status_led_init(cyclo_status_led_t *led,
                           const cyclo_status_led_config_t *config)
{
  cyclo_status_led_config_t defaults;

  if (led == NULL) {
    return false;
  }

  memset(led, 0, sizeof(*led));
  if (config == NULL) {
    cyclo_status_led_config_defaults(&defaults);
    led->cfg = defaults;
  } else {
    led->cfg = *config;
  }

  led->last_state = CYCLO_STATUS_LED_OK;
  led->initialized = 1u;
  return true;
}

uint8_t cyclo_status_led_compute(cyclo_status_led_t *led,
                                 uint8_t mode,
                                 cyclo_status_led_state_t state,
                                 uint32_t now_ms)
{
  uint8_t output = 0u;

  if (led == NULL || led->initialized == 0u) {
    return 0u;
  }

  if (mode == CYCLO_LED_MODE_OFF) {
    output = 0u;
  } else if (mode == CYCLO_LED_MODE_ON) {
    output = 1u;
  } else {
    if (now_ms < led->cfg.boot_on_ms) {
      output = 1u;
    } else {
      switch (state) {
      case CYCLO_STATUS_LED_OK:
        output = led->cfg.normal_heartbeat ?
          heartbeat_state(&led->cfg, now_ms) : 0u;
        break;
      case CYCLO_STATUS_LED_BOOTING:
        output = blink_state(now_ms, led->cfg.boot_toggle_ms);
        break;
      case CYCLO_STATUS_LED_CAL_REQUIRED:
        output = blink_state(now_ms, led->cfg.cal_toggle_ms);
        break;
      case CYCLO_STATUS_LED_SENSOR_ERROR:
        output = blink_state(now_ms, led->cfg.sensor_error_toggle_ms);
        break;
      case CYCLO_STATUS_LED_DATA_ERROR:
        output = blink_state(now_ms, led->cfg.data_error_toggle_ms);
        break;
      case CYCLO_STATUS_LED_DXL_ERROR:
        output = blink_state(now_ms, led->cfg.dxl_error_toggle_ms);
        break;
      case CYCLO_STATUS_LED_BOOTLOADER:
        output = blink_state(now_ms, led->cfg.bootloader_toggle_ms);
        break;
      case CYCLO_STATUS_LED_UPDATE:
        output = blink_state(now_ms, led->cfg.update_toggle_ms);
        break;
      default:
        output = 0u;
        break;
      }
    }
  }

  led->last_state = state;
  led->output_state = output;
  return output;
}
