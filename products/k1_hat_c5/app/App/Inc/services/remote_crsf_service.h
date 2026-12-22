#ifndef K1_HAT_C5_REMOTE_CRSF_SERVICE_H
#define K1_HAT_C5_REMOTE_CRSF_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "services/remote_crsf_input.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { REMOTE_CRSF_PERSONAL, REMOTE_CRSF_GROUP, REMOTE_CRSF_SOURCE_COUNT } remote_crsf_source_t;

typedef struct {
  uint8_t active;
  uint8_t signal_known;
  uint8_t seen_rc;
  uint8_t failsafe;
  uint16_t last_rc_age_ms;
  uint32_t frame_count;
  uint32_t uart_error_count;
} remote_crsf_status_t;

void remote_crsf_service_process_source(remote_crsf_source_t source, uint32_t now_ms);
const remote_crsf_input_t *remote_crsf_service_input(remote_crsf_source_t source, uint32_t now_ms);
uint16_t remote_crsf_service_get_channel_source(remote_crsf_source_t source, uint8_t index);
void remote_crsf_service_get_status_source(remote_crsf_source_t source, uint32_t now_ms, remote_crsf_status_t *status);
void remote_crsf_service_init(void);
/* Rebuild the receiver records after the control table is reset in place. */
void remote_crsf_service_republish(void);
bool remote_crsf_service_start(void);
bool remote_crsf_service_suspend_source(remote_crsf_source_t source);
bool remote_crsf_service_resume_source(remote_crsf_source_t source);
bool remote_crsf_service_raw_rx_start_source(remote_crsf_source_t source);
void remote_crsf_service_raw_rx_stop_source(remote_crsf_source_t source);
bool remote_crsf_service_raw_rx_read_source(remote_crsf_source_t source,
                                            uint8_t *data, uint16_t capacity,
                                            uint16_t *length);
void remote_crsf_service_suspend(void);
bool remote_crsf_service_resume(void);
/* Remote 1 compatibility wrappers. Maintenance owns the selected UART while
 * its CRSF parser is suspended; the same UART RX DMA delivers raw bytes. */
bool remote_crsf_service_raw_rx_start(void);
void remote_crsf_service_raw_rx_stop(void);
bool remote_crsf_service_raw_rx_read(uint8_t *data, uint16_t capacity,
                                     uint16_t *length);
void remote_crsf_service_process(uint32_t now_ms);
bool remote_crsf_service_is_active(void);
bool remote_crsf_service_tx_idle(void);
uint16_t remote_crsf_service_get_channel(uint8_t index);
void remote_crsf_service_get_status(uint32_t now_ms,
                                    remote_crsf_status_t *status);

#ifdef __cplusplus
}
#endif

#endif
