#ifndef C5_DXL_BOOT_SERVICE_H
#define C5_DXL_BOOT_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  C5_DXL_BOOT_SERVICE_INIT_OK = 0,
  C5_DXL_BOOT_SERVICE_INIT_CONTROL_TABLE,
  C5_DXL_BOOT_SERVICE_INIT_UART_TRANSPORT,
  C5_DXL_BOOT_SERVICE_INIT_SLAVE,
  C5_DXL_BOOT_SERVICE_INIT_DEVICE,
  C5_DXL_BOOT_SERVICE_INIT_RUNTIME,
  C5_DXL_BOOT_SERVICE_INIT_CRC,
} c5_dxl_boot_service_init_result_t;

c5_dxl_boot_service_init_result_t c5_dxl_boot_service_init(void);
void c5_dxl_boot_service_process(void);
void c5_dxl_boot_service_refresh_status(void);
void c5_dxl_boot_service_raw_begin(void);
void c5_dxl_boot_service_raw_end(void);
/* A false result requires terminating the passthrough session. */
bool c5_dxl_boot_service_raw_read(uint8_t *data, uint16_t capacity, uint16_t *length);
bool c5_dxl_boot_service_raw_write(const uint8_t *data, uint16_t length);
bool c5_dxl_boot_service_raw_tx_busy(void);
bool c5_dxl_boot_service_transport_idle(void);

#ifdef __cplusplus
}
#endif

#endif
