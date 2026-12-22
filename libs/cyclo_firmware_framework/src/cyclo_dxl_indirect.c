#include "cyclo_dxl_indirect.h"

#include <stddef.h>

static bool ranges_overlap(uint16_t left_address,
                           uint16_t left_length,
                           uint16_t right_address,
                           uint16_t right_length)
{
  uint32_t left_end = (uint32_t)left_address + left_length;
  uint32_t right_end = (uint32_t)right_address + right_length;

  return left_length != 0u &&
         right_length != 0u &&
         (uint32_t)left_address < right_end &&
         (uint32_t)right_address < left_end;
}

bool cyclo_dxl_configure_indirect(dxl_control_table_t *ct,
                                  const cyclo_dxl_indirect_config_t *cfg)
{
  uint32_t address_end;
  uint32_t data_end;

  if (ct == NULL ||
      cfg == NULL ||
      cfg->address_count == 0u ||
      cfg->data_count == 0u ||
      cfg->address_count != cfg->data_count ||
      cfg->map == NULL ||
      cfg->map_count < cfg->data_count) {
    return false;
  }

  address_end = (uint32_t)cfg->address_base + ((uint32_t)cfg->address_count * 2u);
  data_end = (uint32_t)cfg->data_base + cfg->data_count;
  if (address_end > ct->size || data_end > ct->size ||
      ((uint32_t)cfg->address_base < data_end &&
       (uint32_t)cfg->data_base < address_end)) {
    return false;
  }

  dxl_ct_configure_indirect(ct,
                            cfg->address_base,
                            cfg->address_count,
                            cfg->data_base,
                            cfg->data_count);
  dxl_ct_configure_indirect_map_cache(ct, cfg->map, cfg->map_count);
  return true;
}

bool cyclo_dxl_indirect_mapping_write_valid(
    const dxl_control_table_t *ct,
    uint16_t address,
    const uint8_t *data,
    uint16_t length,
    const cyclo_dxl_protected_range_t *protected_ranges,
    uint16_t protected_range_count)
{
  uint32_t write_end;
  uint32_t mapping_end;

  if (ct == NULL || ct->data == NULL || data == NULL || length == 0u) {
    return false;
  }
  if (protected_range_count != 0u && protected_ranges == NULL) {
    return false;
  }
  write_end = (uint32_t)address + length;
  if (write_end > ct->size) {
    return false;
  }
  if (ct->indirect_address_count == 0u) {
    return true;
  }

  mapping_end = (uint32_t)ct->indirect_address_base +
                ((uint32_t)ct->indirect_address_count * 2u);
  if ((uint32_t)address >= mapping_end ||
      (uint32_t)ct->indirect_address_base >= write_end) {
    return true;
  }

  for (uint16_t index = 0u;
       index < ct->indirect_address_count;
       ++index) {
    uint16_t entry_address =
        (uint16_t)(ct->indirect_address_base + (index * 2u));
    uint8_t low;
    uint8_t high;
    uint16_t target;

    if (!ranges_overlap(address, length, entry_address, 2u)) {
      continue;
    }

    low = ct->data[entry_address];
    high = ct->data[entry_address + 1u];
    if (entry_address >= address && entry_address < write_end) {
      low = data[entry_address - address];
    }
    if ((uint16_t)(entry_address + 1u) >= address &&
        (uint32_t)entry_address + 1u < write_end) {
      high = data[(uint16_t)(entry_address + 1u - address)];
    }
    target = (uint16_t)low | ((uint16_t)high << 8u);

    /*
     * Zero disables an entry.  Reject every other invalid mapping at write
     * time instead of accepting a configuration that will fail later when its
     * indirect-data byte is used.
     */
    if (target == 0u) {
      continue;
    }
    if (target >= ct->size ||
        target >= ct->indirect_address_base) {
      return false;
    }
    for (uint16_t range_index = 0u;
         range_index < protected_range_count;
         ++range_index) {
      if (ranges_overlap(target,
                         1u,
                         protected_ranges[range_index].address,
                         protected_ranges[range_index].length)) {
        return false;
      }
    }
  }

  return true;
}
