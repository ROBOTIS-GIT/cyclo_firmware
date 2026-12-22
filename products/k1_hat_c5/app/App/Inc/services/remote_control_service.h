#ifndef REMOTE_CONTROL_SERVICE_H
#define REMOTE_CONTROL_SERVICE_H
#include <stdint.h>
void remote_control_service_init(void);
void remote_control_service_process(uint32_t now_ms);
uint8_t remote_control_service_stop_mask(void);
#endif
