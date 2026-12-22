#ifndef K1_DXL_TABLE_H
#define K1_DXL_TABLE_H

#include <stdint.h>

#include "dxl/k1_dxl_ct.h"

#ifdef __cplusplus
extern "C" {
#endif

#define K1_DXL_TABLE_WRITE_CHANGE_NONE 0u
#define K1_DXL_TABLE_WRITE_CHANGE_LED  (1u << 0)
#define K1_DXL_TABLE_WRITE_CHANGE_PASSTHROUGH (1u << 2)
#define K1_DXL_TABLE_WRITE_CHANGE_PERSIST (1u << 3)

typedef struct {
  uint32_t dxl_rx_packet_count;
  uint32_t dxl_tx_packet_count;
  uint32_t dxl_rx_error_count;
  uint32_t uart_rx_error_count;
  uint32_t uart_tx_error_count;
  uint32_t uart_rx_overflow_count;
  uint32_t uart_rx_overflow_dropped_bytes;
  uint16_t uart_rx_overflow_last_available;
  uint16_t uart_rx_overflow_last_dropped;
  uint16_t uart_rx_overflow_last_head;
  uint16_t uart_rx_overflow_last_tail;
  uint8_t dxl_tx_mode;
  uint8_t dxl_transport_fault;
  uint8_t master_seen;
  uint8_t master_active;
  uint32_t master_last_packet_age_ms;
  uint8_t estop_level;
  uint8_t crsf_signal_known;
  uint8_t crsf_seen;
  uint8_t crsf_failsafe;
} k1_dxl_table_runtime_t;

void k1_dxl_table_init(uint8_t id, uint32_t ticks_per_us);
void k1_dxl_table_publish_clock(uint32_t now_ms);
void k1_dxl_table_publish_bms_fault(void);
/* Return the same status flags published to the control table. */
uint16_t k1_dxl_table_refresh_runtime(const k1_dxl_table_runtime_t *runtime);

uint8_t *k1_dxl_table_data(void);
const uint8_t *k1_dxl_table_const_data(void);
uint16_t k1_dxl_table_size(void);

uint8_t k1_dxl_table_read8(uint16_t address);
uint16_t k1_dxl_table_read16(uint16_t address);
uint32_t k1_dxl_table_read32(uint16_t address);
/* Borrow through immediate capture only. Any CT update can change it. */
const uint8_t *k1_dxl_table_read_view(uint16_t address, uint16_t length);
int k1_dxl_table_read(uint16_t address, uint8_t *data, uint16_t length);

void k1_dxl_table_write8(uint16_t address, uint8_t value);
void k1_dxl_table_write16(uint16_t address, uint16_t value);
void k1_dxl_table_write32(uint16_t address, uint32_t value);

int k1_dxl_table_range_valid(uint16_t address, uint16_t length);
int k1_dxl_table_range_writable(uint16_t address, uint16_t length);
int k1_dxl_table_write(uint16_t address,
                       const uint8_t *data,
                       uint16_t length,
                       uint8_t *change_flags);

#ifdef __cplusplus
}
#endif

#endif
