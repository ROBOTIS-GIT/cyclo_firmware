#ifndef K1_HAT_C5_ESTOP_SERVICE_H
#define K1_HAT_C5_ESTOP_SERVICE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void estop_service_init(void);
void estop_service_publish_state(void);
void estop_service_force_fet_off_early(void);
void estop_service_process(uint32_t now_ms);
uint8_t estop_service_is_active(void);
uint16_t estop_service_get_fet_pwm_duty(void);
uint8_t estop_service_is_pwm_started(void);
uint8_t estop_service_get_pin_level(void);

#ifdef __cplusplus
}
#endif

#endif
