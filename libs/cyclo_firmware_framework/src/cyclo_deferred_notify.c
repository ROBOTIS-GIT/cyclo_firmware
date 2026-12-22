#include "cyclo_deferred_notify.h"

#include <string.h>

void cyclo_deferred_notify_init(cyclo_deferred_notify_t *notify)
{
  if (notify != NULL) {
    memset(notify, 0, sizeof(*notify));
  }
}

bool cyclo_deferred_notify_queue(cyclo_deferred_notify_t *notify,
                                 uint16_t address,
                                 uint16_t length)
{
  uint32_t end;

  if (notify == NULL || length == 0u) {
    return false;
  }

  end = (uint32_t)address + length;
  if (end > 0x10000u) {
    return false;
  }

  if (notify->pending == 0u) {
    notify->address = address;
    notify->end = (uint16_t)end;
    notify->pending = 1u;
    return true;
  }

  if (address < notify->address) {
    notify->address = address;
  }
  if (end > notify->end) {
    notify->end = (uint16_t)end;
  }
  return true;
}

bool cyclo_deferred_notify_take(cyclo_deferred_notify_t *notify,
                                uint16_t *address,
                                uint16_t *length)
{
  uint16_t start;
  uint16_t end;

  if (notify == NULL || address == NULL || length == NULL || notify->pending == 0u) {
    return false;
  }

  start = notify->address;
  end = notify->end;
  notify->pending = 0u;
  notify->address = 0u;
  notify->end = 0u;

  if (end <= start) {
    return false;
  }

  *address = start;
  *length = (uint16_t)(end - start);
  return true;
}

bool cyclo_deferred_notify_pending(const cyclo_deferred_notify_t *notify)
{
  return notify != NULL && notify->pending != 0u;
}

void cyclo_deferred_notify_clear(cyclo_deferred_notify_t *notify)
{
  if (notify != NULL) {
    notify->pending = 0u;
    notify->address = 0u;
    notify->end = 0u;
  }
}

void cyclo_deferred_notify_ct_write_cb(uint16_t address,
                                      uint16_t length,
                                      void *user_data)
{
  (void)cyclo_deferred_notify_queue((cyclo_deferred_notify_t *)user_data,
                                    address,
                                    length);
}

void cyclo_deferred_notify_dxl_fast_write_cb(dxl_slave_t *slave,
                                             uint16_t address,
                                             uint16_t length,
                                             void *user_data)
{
  (void)slave;
  (void)cyclo_deferred_notify_queue((cyclo_deferred_notify_t *)user_data,
                                    address,
                                    length);
}
