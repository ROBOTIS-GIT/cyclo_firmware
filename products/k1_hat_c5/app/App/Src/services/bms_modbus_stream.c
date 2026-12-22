#include "services/bms_modbus_stream.h"

#include <string.h>

static void restart_from_byte(k1_bms_modbus_stream_t *stream, uint8_t byte)
{
  stream->length = 0u;
  stream->expected_length = 0u;
  if (byte == K1_BMS_MODBUS_SLAVE_ID) {
    stream->frame[0] = byte;
    stream->length = 1u;
  }
}

void k1_bms_modbus_stream_reset(k1_bms_modbus_stream_t *stream)
{
  if (stream != NULL) {
    memset(stream, 0, sizeof(*stream));
  }
}

bool k1_bms_modbus_stream_feed(k1_bms_modbus_stream_t *stream,
                               uint8_t byte,
                               const uint8_t **frame,
                               size_t *length)
{
  if ((stream == NULL) || (frame == NULL) || (length == NULL)) {
    return false;
  }

  *frame = NULL;
  *length = 0u;

  if (stream->length == 0u) {
    if (byte == K1_BMS_MODBUS_SLAVE_ID) {
      stream->frame[0] = byte;
      stream->length = 1u;
    }
    return false;
  }

  if (stream->length == 1u) {
    const uint8_t exception_function =
      K1_BMS_MODBUS_FUNCTION_READ_HOLDING | 0x80u;
    if ((byte != K1_BMS_MODBUS_FUNCTION_READ_HOLDING) &&
        (byte != exception_function)) {
      stream->malformed_seen = true;
      restart_from_byte(stream, byte);
      return false;
    }
    stream->frame[stream->length++] = byte;
    return false;
  }

  if (stream->length == 2u) {
    if (stream->frame[1] ==
        (K1_BMS_MODBUS_FUNCTION_READ_HOLDING | 0x80u)) {
      stream->expected_length = K1_BMS_MODBUS_EXCEPTION_SIZE;
    } else if (byte == (K1_BMS_MODBUS_REGISTER_COUNT * 2u)) {
      stream->expected_length = K1_BMS_MODBUS_RESPONSE_SIZE;
    } else {
      stream->malformed_seen = true;
      restart_from_byte(stream, byte);
      return false;
    }
  }

  if (stream->length >= sizeof(stream->frame)) {
    stream->malformed_seen = true;
    restart_from_byte(stream, byte);
    return false;
  }

  stream->frame[stream->length++] = byte;
  if ((stream->expected_length != 0u) &&
      (stream->length == stream->expected_length)) {
    *frame = stream->frame;
    *length = stream->length;
    stream->length = 0u;
    stream->expected_length = 0u;
    return true;
  }

  return false;
}
