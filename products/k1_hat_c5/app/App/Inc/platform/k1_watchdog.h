#ifndef K1_WATCHDOG_H_
#define K1_WATCHDOG_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  K1_WATCHDOG_SERVICE_CRSF = UINT32_C(1) << 0,
  K1_WATCHDOG_SERVICE_BMS = UINT32_C(1) << 1,
  K1_WATCHDOG_SERVICE_ESTOP = UINT32_C(1) << 2,
  K1_WATCHDOG_SERVICE_DXL = UINT32_C(1) << 3,
  K1_WATCHDOG_SERVICE_LED = UINT32_C(1) << 4,
  K1_WATCHDOG_SERVICE_STATUS = UINT32_C(1) << 5,
  K1_WATCHDOG_SERVICE_FAULT_LOG = UINT32_C(1) << 6,
  K1_WATCHDOG_SERVICE_PASSTHROUGH = UINT32_C(1) << 7,
} k1_watchdog_service_t;

bool k1_watchdog_init(void);
void k1_watchdog_begin(uint32_t required_mask);
void k1_watchdog_heartbeat(uint32_t service_mask);
void k1_watchdog_complete(void);

#endif
