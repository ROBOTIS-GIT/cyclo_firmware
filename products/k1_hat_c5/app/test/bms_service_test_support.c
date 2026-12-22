/* Exercise the production response handler without modeling UART timing. */
#include "../App/Src/services/bms_service.c"

hal_uart_handle_t *mx_uart4_uart_gethandle(void)
{
  static hal_uart_handle_t handle;
  return &handle;
}

static bool publish_values(int16_t raw_current, uint16_t soc, uint16_t soh,
                           uint16_t ttf, uint16_t tte, uint16_t hw_version,
                           uint16_t fw_version, bool valid_crc)
{
  uint8_t frame[K1_BMS_MODBUS_RESPONSE_SIZE] = {1u, 3u, 38u};
  const uint16_t words[K1_BMS_MODBUS_REGISTER_COUNT] = {
    0x0100u, 0u, 533u, (uint16_t)raw_current,
    4100u, 4200u, 4000u, 250u, 300u, 200u, soc, soh, ttf, tte,
    hw_version, fw_version
  };
  for (size_t i = 0; i < K1_BMS_MODBUS_REGISTER_COUNT; ++i) {
    frame[3u + i * 2u] = (uint8_t)(words[i] >> 8u);
    frame[4u + i * 2u] = (uint8_t)words[i];
  }
  const uint16_t crc = k1_bms_modbus_crc16(frame, sizeof(frame) - 2u);
  frame[sizeof(frame) - 2u] = (uint8_t)crc;
  frame[sizeof(frame) - 1u] = (uint8_t)(crc >> 8u);
  if (!valid_crc) frame[sizeof(frame) - 1u] ^= 1u;
  return handle_frame(frame, sizeof(frame), 1000u);
}

bool test_bms_publish_values(int16_t raw_current, uint16_t soc, uint16_t soh,
                             uint16_t ttf, uint16_t tte, bool valid_crc)
{
  return publish_values(raw_current, soc, soh, ttf, tte, 220u, 104u, valid_crc);
}

bool test_bms_publish_versions(uint16_t hw_version, uint16_t fw_version,
                               bool valid_crc)
{
  return publish_values(-1, 47u, UINT16_MAX, 0u, 0u,
                         hw_version, fw_version, valid_crc);
}

bool test_bms_publish_current(int16_t raw_current, bool valid_crc)
{
  return test_bms_publish_values(raw_current, 37u, 81u, 0u, 0u, valid_crc);
}
