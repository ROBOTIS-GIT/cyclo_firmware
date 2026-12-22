#include "dxl/k1_dxl_ct.h"

uint32_t k1_dxl_baudrate_from_index(uint8_t index)
{
  switch (index) {
  case K1_DXL_BAUD_9600_INDEX:
    return 9600u;
  case K1_DXL_BAUD_57600_INDEX:
    return 57600u;
  case K1_DXL_BAUD_115200_INDEX:
    return 115200u;
  case K1_DXL_BAUD_1M_INDEX:
    return 1000000u;
  case K1_DXL_BAUD_2M_INDEX:
    return 2000000u;
  case K1_DXL_BAUD_3M_INDEX:
    return 3000000u;
  case K1_DXL_BAUD_4M_INDEX:
    return 4000000u;
  case K1_DXL_BAUD_4M5_INDEX:
    return 4500000u;
  case K1_DXL_BAUD_6M_INDEX:
    return 6000000u;
  default:
    return k1_dxl_baudrate_from_index(K1_DXL_BAUD_DEFAULT_INDEX);
  }
}

uint8_t k1_dxl_baud_index_sanitize(uint8_t index)
{
  switch (index) {
  case K1_DXL_BAUD_9600_INDEX:
  case K1_DXL_BAUD_57600_INDEX:
  case K1_DXL_BAUD_115200_INDEX:
  case K1_DXL_BAUD_1M_INDEX:
  case K1_DXL_BAUD_2M_INDEX:
  case K1_DXL_BAUD_3M_INDEX:
  case K1_DXL_BAUD_4M_INDEX:
  case K1_DXL_BAUD_4M5_INDEX:
  case K1_DXL_BAUD_6M_INDEX:
    return index;
  default:
    return K1_DXL_BAUD_DEFAULT_INDEX;
  }
}
