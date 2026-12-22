#ifndef CYCLO_CT_MEMORY_H_
#define CYCLO_CT_MEMORY_H_

#include <stdint.h>

#include "cyclo_dynamic_ct.h"
#include "dxl_control_table.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  dxl_control_table_t *ct;
  const cyclo_dynamic_ct_region_t *dynamic_regions;
  uint16_t dynamic_region_count;
} cyclo_ct_memory_read_context_t;

void cyclo_ct_memory_read_context_init(
    cyclo_ct_memory_read_context_t *context,
    dxl_control_table_t *ct,
    const cyclo_dynamic_ct_region_t *dynamic_regions,
    uint16_t dynamic_region_count);

int16_t cyclo_ct_memory_read_cb(uint16_t address,
                                uint8_t *data,
                                uint16_t length,
                                void *user_data);

#ifdef __cplusplus
}
#endif

#endif
