#ifndef CYCLO_DEFERRED_NOTIFY_H_
#define CYCLO_DEFERRED_NOTIFY_H_

#include <stdbool.h>
#include <stdint.h>

#include "dxl_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t address;
  uint16_t end;
  uint8_t pending;
} cyclo_deferred_notify_t;

void cyclo_deferred_notify_init(cyclo_deferred_notify_t *notify);
bool cyclo_deferred_notify_queue(cyclo_deferred_notify_t *notify,
                                 uint16_t address,
                                 uint16_t length);
bool cyclo_deferred_notify_take(cyclo_deferred_notify_t *notify,
                                uint16_t *address,
                                uint16_t *length);
bool cyclo_deferred_notify_pending(const cyclo_deferred_notify_t *notify);
void cyclo_deferred_notify_clear(cyclo_deferred_notify_t *notify);
void cyclo_deferred_notify_ct_write_cb(uint16_t address,
                                       uint16_t length,
                                       void *user_data);
void cyclo_deferred_notify_dxl_fast_write_cb(dxl_slave_t *slave,
                                             uint16_t address,
                                             uint16_t length,
                                             void *user_data);

#ifdef __cplusplus
}
#endif

#endif
