#include "cyclo_ct_memory.h"

#include <stddef.h>
#include <string.h>

void cyclo_ct_memory_read_context_init(
    cyclo_ct_memory_read_context_t *context,
    dxl_control_table_t *ct,
    const cyclo_dynamic_ct_region_t *dynamic_regions,
    uint16_t dynamic_region_count)
{
  if (context == NULL) {
    return;
  }

  context->ct = ct;
  context->dynamic_regions = dynamic_regions;
  context->dynamic_region_count = dynamic_region_count;
}

int16_t cyclo_ct_memory_read_cb(uint16_t address,
                                uint8_t *data,
                                uint16_t length,
                                void *user_data)
{
  cyclo_ct_memory_read_context_t *context =
      (cyclo_ct_memory_read_context_t *)user_data;
  const uint8_t *view = NULL;

  if (context == NULL ||
      context->ct == NULL ||
      data == NULL ||
      length == 0u ||
      length > (uint16_t)INT16_MAX) {
    return -1;
  }

  cyclo_dynamic_ct_refresh_overlaps(context->dynamic_regions,
                                    context->dynamic_region_count,
                                    address,
                                    length);
  if (!dxl_ct_prepare_read_view(context->ct, address, length, &view)) {
    return -1;
  }

  memcpy(data, view, length);
  return (int16_t)length;
}
