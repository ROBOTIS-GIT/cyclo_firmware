#ifndef CYCLO_DXL_INDIRECT_H_
#define CYCLO_DXL_INDIRECT_H_

#include <stdbool.h>
#include <stdint.h>

#include "dxl_control_table.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t address_base;
  uint16_t address_count;
  uint16_t data_base;
  uint16_t data_count;
  dxl_ct_indirect_map_entry_t *map;
  uint16_t map_count;
} cyclo_dxl_indirect_config_t;

typedef struct {
  uint16_t address;
  uint16_t length;
} cyclo_dxl_protected_range_t;

bool cyclo_dxl_configure_indirect(dxl_control_table_t *ct,
                                  const cyclo_dxl_indirect_config_t *cfg);

/*
 * Validate the complete mapping values produced by an incoming write before
 * mutating the control table.  This lets safety-critical projects prohibit
 * indirect writes to transactional fields (for example ID/baud), which would
 * otherwise be expanded and committed one byte at a time.
 */
bool cyclo_dxl_indirect_mapping_write_valid(
    const dxl_control_table_t *ct,
    uint16_t address,
    const uint8_t *data,
    uint16_t length,
    const cyclo_dxl_protected_range_t *protected_ranges,
    uint16_t protected_range_count);

#ifdef __cplusplus
}
#endif

#endif
