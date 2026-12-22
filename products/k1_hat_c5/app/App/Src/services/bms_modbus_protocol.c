#include "services/bms_modbus_protocol.h"

#include <string.h>

static bool crc_is_valid(const uint8_t *frame, size_t length)
{
  const uint16_t expected = k1_bms_modbus_crc16(frame, length - 2u);
  const uint16_t received =
    (uint16_t)frame[length - 2u] | ((uint16_t)frame[length - 1u] << 8u);

  return expected == received;
}

static uint16_t register_be(const uint8_t *frame, size_t index)
{
  const size_t offset = 3u + (index * 2u);
  return ((uint16_t)frame[offset] << 8u) | frame[offset + 1u];
}

static bool operating_state_is_known(uint8_t state)
{
  return (state == 0x00u) || (state == 0x01u) || (state == 0x02u) ||
         (state == 0x04u) || (state == 0x08u);
}

uint16_t k1_bms_modbus_crc16(const uint8_t *data, size_t length)
{
  uint16_t crc = 0xffffu;

  if ((data == NULL) && (length != 0u)) {
    return 0u;
  }

  for (size_t i = 0u; i < length; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0u; bit < 8u; bit++) {
      crc = (crc & 1u) != 0u ?
              (uint16_t)((crc >> 1u) ^ 0xa001u) :
              (uint16_t)(crc >> 1u);
    }
  }
  return crc;
}

size_t k1_bms_modbus_build_request(uint8_t *frame, size_t capacity)
{
  uint16_t crc;

  if ((frame == NULL) || (capacity < K1_BMS_MODBUS_REQUEST_SIZE)) {
    return 0u;
  }

  frame[0] = K1_BMS_MODBUS_SLAVE_ID;
  frame[1] = K1_BMS_MODBUS_FUNCTION_READ_HOLDING;
  frame[2] = (uint8_t)(K1_BMS_MODBUS_START_ADDRESS >> 8u);
  frame[3] = (uint8_t)K1_BMS_MODBUS_START_ADDRESS;
  frame[4] = (uint8_t)(K1_BMS_MODBUS_REGISTER_COUNT >> 8u);
  frame[5] = (uint8_t)K1_BMS_MODBUS_REGISTER_COUNT;
  crc = k1_bms_modbus_crc16(frame, 6u);
  frame[6] = (uint8_t)crc;
  frame[7] = (uint8_t)(crc >> 8u);
  return K1_BMS_MODBUS_REQUEST_SIZE;
}

k1_bms_modbus_result_t k1_bms_modbus_classify_timeout(
  size_t received_length)
{
  return received_length == 0u ?
           K1_BMS_MODBUS_TIMEOUT :
           K1_BMS_MODBUS_SHORT_FRAME;
}

k1_bms_modbus_result_t k1_bms_modbus_parse_response(
  const uint8_t *frame,
  size_t length,
  k1_bms_modbus_snapshot_t *snapshot,
  uint8_t *exception_code)
{
  k1_bms_modbus_snapshot_t parsed;
  uint8_t fet_raw;

  if ((frame == NULL) || (snapshot == NULL)) {
    return K1_BMS_MODBUS_INVALID_ARGUMENT;
  }
  if (exception_code != NULL) {
    *exception_code = 0u;
  }
  if (length < K1_BMS_MODBUS_EXCEPTION_SIZE) {
    return K1_BMS_MODBUS_SHORT_FRAME;
  }
  if (frame[0] != K1_BMS_MODBUS_SLAVE_ID) {
    return K1_BMS_MODBUS_WRONG_SLAVE;
  }

  if (frame[1] == (K1_BMS_MODBUS_FUNCTION_READ_HOLDING | 0x80u)) {
    if (length != K1_BMS_MODBUS_EXCEPTION_SIZE) {
      return K1_BMS_MODBUS_WRONG_LENGTH;
    }
    if (!crc_is_valid(frame, length)) {
      return K1_BMS_MODBUS_CRC_ERROR;
    }
    if (exception_code != NULL) {
      *exception_code = frame[2];
    }
    return K1_BMS_MODBUS_EXCEPTION;
  }

  if (frame[1] != K1_BMS_MODBUS_FUNCTION_READ_HOLDING) {
    return K1_BMS_MODBUS_WRONG_FUNCTION;
  }
  if (frame[2] != (K1_BMS_MODBUS_REGISTER_COUNT * 2u)) {
    return K1_BMS_MODBUS_WRONG_BYTE_COUNT;
  }
  if (length != K1_BMS_MODBUS_RESPONSE_SIZE) {
    return K1_BMS_MODBUS_WRONG_LENGTH;
  }
  if (!crc_is_valid(frame, length)) {
    return K1_BMS_MODBUS_CRC_ERROR;
  }

  memset(&parsed, 0, sizeof(parsed));
  parsed.raw_status = register_be(frame, 0u);
  parsed.raw_fault = register_be(frame, 1u);
  fet_raw = (uint8_t)(parsed.raw_status >> 8u);
  parsed.fet_state = fet_raw == 0u ? K1_BMS_FET_OFF :
                     fet_raw == 1u ? K1_BMS_FET_ON :
                                     K1_BMS_FET_UNKNOWN;
  parsed.operating_state = (uint8_t)parsed.raw_status;
  parsed.operating_state_known =
    operating_state_is_known(parsed.operating_state);
  parsed.fault_code = (uint8_t)parsed.raw_fault;
  parsed.fault_active = (parsed.operating_state == 0x08u) ||
                        (parsed.fault_code != 0u);
  parsed.unknown_fault = parsed.fault_code > 0x05u;
  parsed.status_mismatch =
    ((parsed.operating_state == 0x08u) && (parsed.fault_code == 0u)) ||
    ((parsed.operating_state != 0x08u) && (parsed.fault_code != 0u));
  parsed.pack_voltage_raw = register_be(frame, 2u);
  parsed.current_raw = (int16_t)register_be(frame, 3u);
  parsed.average_temperature_raw = (int16_t)register_be(frame, 7u);
  parsed.soc_percent = register_be(frame, 10u);
  parsed.soh_percent = register_be(frame, 11u);
  parsed.time_to_full_min = register_be(frame, 12u);
  parsed.time_to_empty_min = register_be(frame, 13u);
  parsed.hardware_version_raw = register_be(frame, 14u);
  parsed.firmware_version_raw = register_be(frame, 15u);

  *snapshot = parsed;
  return K1_BMS_MODBUS_OK;
}
