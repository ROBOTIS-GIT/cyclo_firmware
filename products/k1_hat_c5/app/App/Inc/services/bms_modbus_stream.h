#ifndef K1_BMS_MODBUS_STREAM_H_
#define K1_BMS_MODBUS_STREAM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "services/bms_modbus_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  uint8_t length;
  uint8_t expected_length;
  bool malformed_seen;
} k1_bms_modbus_stream_t;

void k1_bms_modbus_stream_reset(k1_bms_modbus_stream_t *stream);
bool k1_bms_modbus_stream_feed(k1_bms_modbus_stream_t *stream,
                               uint8_t byte,
                               const uint8_t **frame,
                               size_t *length);

#ifdef __cplusplus
}
#endif

#endif
