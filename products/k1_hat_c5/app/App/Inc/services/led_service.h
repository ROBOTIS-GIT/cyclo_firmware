#ifndef K1_HAT_C5_LED_SERVICE_H
#define K1_HAT_C5_LED_SERVICE_H

#include <stdint.h>

#define K1_LED_COUNT_MAX 14u

#ifdef __cplusplus
extern "C" {
#endif

void led_service_init(void);
void led_service_process(uint32_t now_ms);
void led_service_set_mode(uint8_t mode);
void led_service_set_user_brightness(uint8_t brightness);
void led_service_set_user_rgb(uint8_t red, uint8_t green, uint8_t blue);
void led_service_set_policy(uint8_t policy);
void led_service_set_count(uint8_t count);
void led_service_set_system_status(uint16_t flags,
                                   uint8_t passthrough_state,
                                   uint8_t bms_fault_code);
void led_service_set_estop_active(uint8_t active);
uint8_t led_service_get_mode(void);
uint8_t led_service_get_user_brightness(void);
uint8_t led_service_get_user_red(void);
uint8_t led_service_get_user_green(void);
uint8_t led_service_get_user_blue(void);
uint8_t led_service_get_policy(void);
uint8_t led_service_get_count(void);

#ifdef __cplusplus
}
#endif

#endif
