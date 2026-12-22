#ifndef K1_DXL_PERSIST_H
#define K1_DXL_PERSIST_H

#include <stdbool.h>
#include <stdint.h>

#include "cyclo_persist_runtime.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  cyclo_persist_dxl_fields_t dxl;
  uint32_t bms_baud;
  uint16_t bms_poll_period_ms;
  uint16_t bms_stale_timeout_ms;
  uint8_t bms_enable;
  uint8_t bms_crsf_mirror_enable;
} k1_persist_params_t;

void k1_dxl_persist_defaults(k1_persist_params_t *params);
bool k1_dxl_persist_init(k1_persist_params_t *params);
bool k1_dxl_persist_save(const k1_persist_params_t *params);
bool k1_dxl_persist_factory_reset(const k1_persist_params_t *params);
bool k1_dxl_persist_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif
