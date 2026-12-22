#ifndef K1_HAT_C5_STATUS_SERVICE_H
#define K1_HAT_C5_STATUS_SERVICE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  STATUS_SERVICE_MODE_BOOT = 0,
  STATUS_SERVICE_MODE_READY,
  STATUS_SERVICE_MODE_FAULT,
} status_service_mode_t;

void status_service_init(void);
void status_service_set_mode(status_service_mode_t mode);
void status_service_process(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
