#ifndef CYCLO_STATUS_LED_H_
#define CYCLO_STATUS_LED_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  CYCLO_LED_MODE_OFF = 0,
  CYCLO_LED_MODE_ON = 1,
  CYCLO_LED_MODE_AUTO = 2,
} cyclo_led_mode_t;

typedef enum {
  CYCLO_STATUS_LED_OK = 0,
  CYCLO_STATUS_LED_BOOTING,
  CYCLO_STATUS_LED_CAL_REQUIRED,
  CYCLO_STATUS_LED_SENSOR_ERROR,
  CYCLO_STATUS_LED_DATA_ERROR,
  CYCLO_STATUS_LED_DXL_ERROR,
  CYCLO_STATUS_LED_BOOTLOADER,
  CYCLO_STATUS_LED_UPDATE,
} cyclo_status_led_state_t;

typedef struct {
  uint32_t boot_on_ms;
  uint32_t boot_toggle_ms;
  uint32_t cal_toggle_ms;
  uint32_t sensor_error_toggle_ms;
  uint32_t data_error_toggle_ms;
  uint32_t dxl_error_toggle_ms;
  uint32_t bootloader_toggle_ms;
  uint32_t update_toggle_ms;
  bool normal_heartbeat;
  uint32_t heartbeat_period_ms;
  uint32_t heartbeat_on_ms;
} cyclo_status_led_config_t;

typedef struct {
  cyclo_status_led_config_t cfg;
  cyclo_status_led_state_t last_state;
  uint8_t initialized;
  uint8_t output_state;
} cyclo_status_led_t;

void cyclo_status_led_config_defaults(cyclo_status_led_config_t *config);
bool cyclo_status_led_init(cyclo_status_led_t *led,
                           const cyclo_status_led_config_t *config);
uint8_t cyclo_status_led_compute(cyclo_status_led_t *led,
                                 uint8_t mode,
                                 cyclo_status_led_state_t state,
                                 uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
