#include "cyclo_dxl_baud.h"

bool cyclo_dxl_baud_index_supported(uint8_t index, uint16_t supported_mask)
{
  if (index >= CYCLO_DXL_BAUD_INDEX_COUNT) {
    return false;
  }
  return (supported_mask & CYCLO_DXL_BAUD_MASK(index)) != 0u;
}

uint8_t cyclo_dxl_baud_sanitize_index(uint8_t index,
                                      uint8_t default_index,
                                      uint16_t supported_mask)
{
  if (cyclo_dxl_baud_index_supported(index, supported_mask)) {
    return index;
  }
  if (cyclo_dxl_baud_index_supported(default_index, supported_mask)) {
    return default_index;
  }
  return CYCLO_DXL_BAUD_115200_INDEX;
}

uint32_t cyclo_dxl_baudrate_from_index(uint8_t index,
                                       uint32_t fallback_baudrate)
{
  static const uint32_t baudrates[CYCLO_DXL_BAUD_INDEX_COUNT] = {
    9600u,
    57600u,
    115200u,
    1000000u,
    2000000u,
    3000000u,
    4000000u,
    4500000u,
    6000000u,
  };

  if (index >= CYCLO_DXL_BAUD_INDEX_COUNT) {
    return fallback_baudrate;
  }
  return baudrates[index];
}

uint16_t cyclo_dxl_effective_return_delay_us(uint8_t return_delay_index,
                                             uint8_t baud_index)
{
  (void)baud_index;
  return (uint16_t)return_delay_index * 2u;
}
