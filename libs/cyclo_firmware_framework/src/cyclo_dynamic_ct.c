#include "cyclo_dynamic_ct.h"

#include <stddef.h>

bool cyclo_ct_range_overlaps(uint16_t address,
                             uint16_t length,
                             uint16_t other_address,
                             uint16_t other_length)
{
  const uint32_t end = (uint32_t)address + length;
  const uint32_t other_end = (uint32_t)other_address + other_length;

  return length > 0u &&
         other_length > 0u &&
         (uint32_t)address < other_end &&
         (uint32_t)other_address < end;
}

void cyclo_dynamic_ct_refresh_context_init(
    cyclo_dynamic_ct_refresh_context_t *context,
    const cyclo_dynamic_ct_region_t *regions,
    uint16_t region_count)
{
  if (context == NULL) {
    return;
  }

  context->regions = regions;
  context->region_count = region_count;
}

void cyclo_dynamic_ct_refresh_overlaps(const cyclo_dynamic_ct_region_t *regions,
                                       uint16_t region_count,
                                       uint16_t address,
                                       uint16_t length)
{
  if (regions == NULL || length == 0u) {
    return;
  }

  for (uint16_t i = 0u; i < region_count; i++) {
    if (regions[i].refresh != NULL &&
        cyclo_ct_range_overlaps(address,
                                length,
                                regions[i].address,
                                regions[i].length)) {
      bool already_refreshed = false;
      for (uint16_t j = 0u; j < i; j++) {
        if (regions[j].refresh == regions[i].refresh &&
            regions[j].user == regions[i].user &&
            cyclo_ct_range_overlaps(address,
                                    length,
                                    regions[j].address,
                                    regions[j].length)) {
          already_refreshed = true;
          break;
        }
      }
      if (already_refreshed) {
        continue;
      }
      regions[i].refresh(regions[i].user);
    }
  }
}

void cyclo_dynamic_ct_refresh_observer_cb(uint16_t address,
                                          uint16_t length,
                                          void *user_data)
{
  cyclo_dynamic_ct_refresh_context_t *context =
      (cyclo_dynamic_ct_refresh_context_t *)user_data;

  if (context == NULL) {
    return;
  }

  cyclo_dynamic_ct_refresh_overlaps(context->regions,
                                    context->region_count,
                                    address,
                                    length);
}
