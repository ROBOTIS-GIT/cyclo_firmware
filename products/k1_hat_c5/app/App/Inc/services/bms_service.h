#ifndef BMS_SERVICE_H
#define BMS_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void bms_service_init(void);
void bms_service_process(uint32_t now_ms);
void bms_service_suspend(void);
bool bms_service_resume(void);
bool bms_service_is_active(void);
bool bms_service_transport_idle(void);

#ifdef __cplusplus
}
#endif

#endif
