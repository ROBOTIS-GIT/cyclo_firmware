#ifndef K1_BMS_MODBUS_PROTOCOL_H_
#define K1_BMS_MODBUS_PROTOCOL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define K1_BMS_MODBUS_SLAVE_ID 0x01u
#define K1_BMS_MODBUS_FUNCTION_READ_HOLDING 0x03u
#define K1_BMS_MODBUS_START_ADDRESS 0x0000u
#define K1_BMS_MODBUS_REGISTER_COUNT 19u
#define K1_BMS_MODBUS_REQUEST_SIZE 8u
#define K1_BMS_MODBUS_RESPONSE_SIZE \
  (5u + (K1_BMS_MODBUS_REGISTER_COUNT * 2u))
#define K1_BMS_MODBUS_EXCEPTION_SIZE 5u
#define K1_BMS_FAULT_CODE_OVERCURRENT 0x05u

typedef enum {
  K1_BMS_MODBUS_OK = 0,
  K1_BMS_MODBUS_INVALID_ARGUMENT,
  K1_BMS_MODBUS_SHORT_FRAME,
  K1_BMS_MODBUS_WRONG_SLAVE,
  K1_BMS_MODBUS_WRONG_FUNCTION,
  K1_BMS_MODBUS_WRONG_BYTE_COUNT,
  K1_BMS_MODBUS_WRONG_LENGTH,
  K1_BMS_MODBUS_CRC_ERROR,
  K1_BMS_MODBUS_TIMEOUT,
  K1_BMS_MODBUS_EXCEPTION
} k1_bms_modbus_result_t;

typedef enum {
  K1_BMS_FET_OFF = 0,
  K1_BMS_FET_ON = 1,
  K1_BMS_FET_UNKNOWN = 2
} k1_bms_fet_state_t;

typedef struct {
  uint16_t raw_status;
  uint16_t raw_fault;
  k1_bms_fet_state_t fet_state;
  uint8_t operating_state;
  bool operating_state_known;
  uint8_t fault_code;
  bool fault_active;
  bool unknown_fault;
  bool status_mismatch;
  uint16_t pack_voltage_raw;
  int16_t current_raw;
  int16_t average_temperature_raw;
  uint16_t soc_percent;
  uint16_t soh_percent;
  uint16_t time_to_full_min;
  uint16_t time_to_empty_min;
  uint16_t hardware_version_raw;
  uint16_t firmware_version_raw;
} k1_bms_modbus_snapshot_t;

uint16_t k1_bms_modbus_crc16(const uint8_t *data, size_t length);
size_t k1_bms_modbus_build_request(uint8_t *frame, size_t capacity);
k1_bms_modbus_result_t k1_bms_modbus_classify_timeout(
  size_t received_length);
k1_bms_modbus_result_t k1_bms_modbus_parse_response(
  const uint8_t *frame,
  size_t length,
  k1_bms_modbus_snapshot_t *snapshot,
  uint8_t *exception_code);

#ifdef __cplusplus
}
#endif

#endif
