#ifndef CYCLO_DXL_BAUD_H_
#define CYCLO_DXL_BAUD_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CYCLO_DXL_BAUD_9600_INDEX      0u
#define CYCLO_DXL_BAUD_57600_INDEX     1u
#define CYCLO_DXL_BAUD_115200_INDEX    2u
#define CYCLO_DXL_BAUD_1M_INDEX        3u
#define CYCLO_DXL_BAUD_2M_INDEX        4u
#define CYCLO_DXL_BAUD_3M_INDEX        5u
#define CYCLO_DXL_BAUD_4M_INDEX        6u
#define CYCLO_DXL_BAUD_4M5_INDEX       7u
#define CYCLO_DXL_BAUD_6M_INDEX        8u
#define CYCLO_DXL_BAUD_INDEX_COUNT     9u

#define CYCLO_DXL_BAUD_MASK(index) ((uint16_t)(1u << (index)))
#define CYCLO_DXL_BAUD_MASK_ALL_STANDARD \
  ((uint16_t)((1u << CYCLO_DXL_BAUD_INDEX_COUNT) - 1u))

bool cyclo_dxl_baud_index_supported(uint8_t index, uint16_t supported_mask);
uint8_t cyclo_dxl_baud_sanitize_index(uint8_t index,
                                      uint8_t default_index,
                                      uint16_t supported_mask);
uint32_t cyclo_dxl_baudrate_from_index(uint8_t index,
                                       uint32_t fallback_baudrate);
uint16_t cyclo_dxl_effective_return_delay_us(uint8_t return_delay_index,
                                             uint8_t baud_index);

#ifdef __cplusplus
}
#endif

#endif
