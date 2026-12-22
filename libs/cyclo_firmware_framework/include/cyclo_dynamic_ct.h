#ifndef CYCLO_DYNAMIC_CT_H_
#define CYCLO_DYNAMIC_CT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t address;
  uint16_t length;
  void (*refresh)(void *user);
  void *user;
} cyclo_dynamic_ct_region_t;

typedef struct {
  const cyclo_dynamic_ct_region_t *regions;
  uint16_t region_count;
} cyclo_dynamic_ct_refresh_context_t;

bool cyclo_ct_range_overlaps(uint16_t address,
                             uint16_t length,
                             uint16_t other_address,
                             uint16_t other_length);
void cyclo_dynamic_ct_refresh_context_init(
    cyclo_dynamic_ct_refresh_context_t *context,
    const cyclo_dynamic_ct_region_t *regions,
    uint16_t region_count);
void cyclo_dynamic_ct_refresh_overlaps(const cyclo_dynamic_ct_region_t *regions,
                                       uint16_t region_count,
                                       uint16_t address,
                                       uint16_t length);
void cyclo_dynamic_ct_refresh_observer_cb(uint16_t address,
                                          uint16_t length,
                                          void *user_data);

#ifdef __cplusplus
}
#endif

#endif
