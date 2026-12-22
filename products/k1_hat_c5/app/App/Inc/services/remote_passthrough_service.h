#ifndef K1_HAT_C5_REMOTE_PASSTHROUGH_SERVICE_H
#define K1_HAT_C5_REMOTE_PASSTHROUGH_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void remote_passthrough_service_init(void);
bool remote_passthrough_service_start_from_ct(uint32_t now_ms);
void remote_passthrough_service_stop(uint8_t state);
void remote_passthrough_service_process(uint32_t now_ms);
bool remote_passthrough_service_is_active(void);

#ifdef __cplusplus
}
#endif

#endif
