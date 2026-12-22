#include "services/bms_modbus_protocol.h"
#include "services/bms_modbus_stream.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void require_true(bool condition, const char *message)
{
  if (!condition) {
    fprintf(stderr, "FAIL: %s\n", message);
    exit(1);
  }
}

static void finish_crc(uint8_t *frame, size_t length)
{
  const uint16_t crc = k1_bms_modbus_crc16(frame, length - 2u);
  frame[length - 2u] = (uint8_t)crc;
  frame[length - 1u] = (uint8_t)(crc >> 8u);
}

static void set_register(uint8_t *frame, size_t index, uint16_t value)
{
  const size_t offset = 3u + (index * 2u);
  frame[offset] = (uint8_t)(value >> 8u);
  frame[offset + 1u] = (uint8_t)value;
}

static void make_response(uint8_t *frame, uint16_t status, uint16_t fault)
{
  memset(frame, 0, K1_BMS_MODBUS_RESPONSE_SIZE);
  frame[0] = K1_BMS_MODBUS_SLAVE_ID;
  frame[1] = K1_BMS_MODBUS_FUNCTION_READ_HOLDING;
  frame[2] = K1_BMS_MODBUS_REGISTER_COUNT * 2u;
  set_register(frame, 0u, status);
  set_register(frame, 1u, fault);
  set_register(frame, 2u, 500u);
  set_register(frame, 3u, (uint16_t)(int16_t)-1);
  set_register(frame, 7u, 256u);
  set_register(frame, 10u, 59u);
  set_register(frame, 11u, 99u);
  set_register(frame, 12u, 12u);
  set_register(frame, 13u, 34u);
  finish_crc(frame, K1_BMS_MODBUS_RESPONSE_SIZE);
}

static k1_bms_modbus_result_t parse(uint8_t *frame,
                                    size_t length,
                                    k1_bms_modbus_snapshot_t *snapshot)
{
  return k1_bms_modbus_parse_response(frame, length, snapshot, NULL);
}

static void test_request(void)
{
  static const uint8_t expected[] = {
    0x01u, 0x03u, 0x00u, 0x00u, 0x00u, 0x13u, 0x04u, 0x07u
  };
  uint8_t request[K1_BMS_MODBUS_REQUEST_SIZE];

  require_true(k1_bms_modbus_build_request(request, sizeof(request)) ==
                 sizeof(expected),
               "request length");
  require_true(memcmp(request, expected, sizeof(expected)) == 0,
               "fixed request bytes");
}

static void test_operating_states(void)
{
  static const uint8_t states[] = {0x00u, 0x01u, 0x02u, 0x04u};
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_snapshot_t snapshot;

  for (size_t i = 0u; i < sizeof(states); i++) {
    make_response(frame, (uint16_t)(0x0100u | states[i]), 0u);
    require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
                 "documented operating state parses");
    require_true(snapshot.fet_state == K1_BMS_FET_ON, "FET ON decode");
    require_true(snapshot.operating_state == states[i], "operating state raw");
    require_true(snapshot.operating_state_known, "operating state known");
    require_true(!snapshot.fault_active, "normal state is not fault active");
    require_true(!snapshot.status_mismatch, "normal state is consistent");
  }

  make_response(frame, 0x0000u, 0u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "FET off response parses");
  require_true(snapshot.fet_state == K1_BMS_FET_OFF, "FET OFF decode");

  make_response(frame, 0x0203u, 0u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "unknown status parses without normalization");
  require_true(snapshot.fet_state == K1_BMS_FET_UNKNOWN, "unknown FET state");
  require_true(!snapshot.operating_state_known, "unknown operation preserved");
}

static void test_faults(void)
{
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_snapshot_t snapshot;

  for (uint8_t fault = 1u; fault <= 5u; fault++) {
    make_response(frame, 0x0008u, fault);
    require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
                 "documented fault parses");
    require_true(snapshot.fault_code == fault, "fault code preserved");
    require_true(snapshot.fault_active, "documented fault is active");
    require_true(!snapshot.unknown_fault, "documented fault is known");
    require_true(!snapshot.status_mismatch, "fault status is consistent");
  }

  make_response(frame, 0x0008u, 0x42u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "unknown fault parses");
  require_true(snapshot.unknown_fault, "unknown fault marked");
  require_true(snapshot.fault_active, "unknown nonzero fault remains active");
}

static void test_mismatches(void)
{
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_snapshot_t snapshot;

  make_response(frame, 0x0008u, 0u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "fault state with zero code parses");
  require_true(snapshot.status_mismatch, "fault state mismatch detected");

  make_response(frame, 0x0000u, 1u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "normal state with fault code parses");
  require_true(snapshot.status_mismatch, "nonfault state mismatch detected");
}

static void test_invalid_frames(void)
{
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_snapshot_t snapshot;
  k1_bms_modbus_snapshot_t before;

  memset(&snapshot, 0xa5, sizeof(snapshot));
  before = snapshot;

  make_response(frame, 0x0100u, 0u);
  frame[0] = 2u;
  require_true(parse(frame, sizeof(frame), &snapshot) ==
                 K1_BMS_MODBUS_WRONG_SLAVE,
               "wrong slave rejected");
  require_true(memcmp(&snapshot, &before, sizeof(snapshot)) == 0,
               "invalid frame preserves last snapshot");

  make_response(frame, 0x0100u, 0u);
  frame[1] = 4u;
  require_true(parse(frame, sizeof(frame), &snapshot) ==
                 K1_BMS_MODBUS_WRONG_FUNCTION,
               "wrong function rejected");

  make_response(frame, 0x0100u, 0u);
  frame[2] = 2u;
  require_true(parse(frame, sizeof(frame), &snapshot) ==
                 K1_BMS_MODBUS_WRONG_BYTE_COUNT,
               "wrong byte count rejected");

  make_response(frame, 0x0100u, 0u);
  require_true(parse(frame, sizeof(frame) - 1u, &snapshot) ==
                 K1_BMS_MODBUS_WRONG_LENGTH,
               "short complete frame rejected");
  require_true(parse(frame, 4u, &snapshot) == K1_BMS_MODBUS_SHORT_FRAME,
               "short header rejected");

  make_response(frame, 0x0100u, 0u);
  frame[8] ^= 0x01u;
  require_true(parse(frame, sizeof(frame), &snapshot) ==
                 K1_BMS_MODBUS_CRC_ERROR,
               "bad CRC rejected");

  make_response(frame, 0x0100u, 0u);
  {
    const uint8_t low = frame[sizeof(frame) - 2u];
    frame[sizeof(frame) - 2u] = frame[sizeof(frame) - 1u];
    frame[sizeof(frame) - 1u] = low;
  }
  require_true(parse(frame, sizeof(frame), &snapshot) ==
                 K1_BMS_MODBUS_CRC_ERROR,
               "reversed CRC wire order rejected");

  require_true(k1_bms_modbus_classify_timeout(0u) ==
                 K1_BMS_MODBUS_TIMEOUT,
               "empty response classified as timeout");
  require_true(k1_bms_modbus_classify_timeout(4u) ==
                 K1_BMS_MODBUS_SHORT_FRAME,
               "partial response classified as short frame");

  make_response(frame, 0x0101u, 0u);
  require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
               "normal frame recovers after malformed frame");
  require_true(snapshot.operating_state == 1u,
               "recovered snapshot is updated");
}

static void test_exception(void)
{
  uint8_t frame[K1_BMS_MODBUS_EXCEPTION_SIZE] = {
    K1_BMS_MODBUS_SLAVE_ID,
    K1_BMS_MODBUS_FUNCTION_READ_HOLDING | 0x80u,
    0x02u,
    0u,
    0u
  };
  k1_bms_modbus_snapshot_t snapshot;
  uint8_t exception = 0u;

  finish_crc(frame, sizeof(frame));
  require_true(k1_bms_modbus_parse_response(frame, sizeof(frame), &snapshot,
                                             &exception) ==
                 K1_BMS_MODBUS_EXCEPTION,
               "MODBUS exception classified");
  require_true(exception == 0x02u, "exception code preserved");
}

static void test_stream_resynchronization(void)
{
  uint8_t response[K1_BMS_MODBUS_RESPONSE_SIZE];
  uint8_t bad_response[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_stream_t stream;
  const uint8_t *completed = NULL;
  size_t completed_length = 0u;
  size_t completed_count = 0u;

  make_response(response, 0x0101u, 0u);
  memcpy(bad_response, response, sizeof(bad_response));
  bad_response[8] ^= 0x01u;
  k1_bms_modbus_stream_reset(&stream);

  {
    static const uint8_t noise[] = {0xffu, 0x00u, 0x01u, 0x7fu, 0x55u};
    for (size_t i = 0u; i < sizeof(noise); i++) {
      require_true(!k1_bms_modbus_stream_feed(&stream, noise[i],
                                               &completed,
                                               &completed_length),
                   "noise does not complete a frame");
    }
  }

  for (size_t i = 0u; i < sizeof(response); i++) {
    if (k1_bms_modbus_stream_feed(&stream, response[i],
                                  &completed, &completed_length)) {
      completed_count++;
    }
  }
  require_true(completed_count == 1u, "stream recovers after prefix noise");
  require_true(completed_length == sizeof(response), "stream frame length");
  require_true(memcmp(completed, response, sizeof(response)) == 0,
               "stream preserves complete response");
  require_true(stream.malformed_seen, "malformed prefix is recorded");

  k1_bms_modbus_stream_reset(&stream);
  completed_count = 0u;
  for (size_t i = 0u; i < sizeof(bad_response); i++) {
    if (k1_bms_modbus_stream_feed(&stream, bad_response[i],
                                  &completed, &completed_length)) {
      k1_bms_modbus_snapshot_t snapshot;
      require_true(k1_bms_modbus_parse_response(completed, completed_length,
                                                 &snapshot, NULL) ==
                     K1_BMS_MODBUS_CRC_ERROR,
                   "corrupt complete frame is surfaced to validator");
      completed_count++;
    }
  }
  for (size_t i = 0u; i < sizeof(response); i++) {
    if (k1_bms_modbus_stream_feed(&stream, response[i],
                                  &completed, &completed_length)) {
      k1_bms_modbus_snapshot_t snapshot;
      require_true(k1_bms_modbus_parse_response(completed, completed_length,
                                                 &snapshot, NULL) ==
                     K1_BMS_MODBUS_OK,
                   "valid frame after CRC failure parses");
      completed_count++;
    }
  }
  require_true(completed_count == 2u,
               "stream continues after a corrupt complete frame");
}

static void test_bms_versions(void)
{
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE];
  k1_bms_modbus_snapshot_t snapshot;
  const uint16_t versions[][2] = {{220u, 104u}, {0xabcdu, 0x1234u},
                                 {0u, 0u}, {UINT16_MAX, UINT16_MAX}};
  for (size_t i = 0; i < sizeof(versions)/sizeof(versions[0]); ++i) {
    make_response(frame, 0x0100u, 0u);
    set_register(frame, 14u, versions[i][0]);
    set_register(frame, 15u, versions[i][1]);
    finish_crc(frame, sizeof(frame));
    require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_OK,
                 "version frame parses");
    require_true(snapshot.hardware_version_raw == versions[i][0], "hardware version raw");
    require_true(snapshot.firmware_version_raw == versions[i][1], "firmware version raw");
    const k1_bms_modbus_snapshot_t before = snapshot;
    frame[33] ^= 1u;
    require_true(parse(frame, sizeof(frame), &snapshot) == K1_BMS_MODBUS_CRC_ERROR,
                 "damaged firmware version rejected");
    require_true(memcmp(&snapshot, &before, sizeof(snapshot)) == 0,
                 "bad version frame leaves snapshot intact");
  }
}

int main(void)
{
  test_request();
  test_bms_versions();
  test_operating_states();
  test_faults();
  test_mismatches();
  test_invalid_frames();
  test_exception();
  test_stream_resynchronization();
  puts("K1 BMS MODBUS protocol tests passed");
  return 0;
}
