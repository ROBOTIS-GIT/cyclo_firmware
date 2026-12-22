#ifndef H5_WATCHDOG_H_
#define H5_WATCHDOG_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  H5_WATCHDOG_SERVICE_USB_MODE = UINT32_C(1) << 0,
  H5_WATCHDOG_SERVICE_NETWORK = UINT32_C(1) << 1,
  /* Bit 2 is reserved for the retired debug socket. */
  H5_WATCHDOG_SERVICE_CDC_BRIDGE = UINT32_C(1) << 3,
  H5_WATCHDOG_SERVICE_VCP_DXL = UINT32_C(1) << 4,
  H5_WATCHDOG_SERVICE_FAULT_LOG = UINT32_C(1) << 5,
} h5_watchdog_service_t;

bool H5_Watchdog_Init(void);
void H5_Watchdog_Begin(uint32_t required_mask);
void H5_Watchdog_Heartbeat(uint32_t service_mask);
void H5_Watchdog_Complete(void);

#endif
