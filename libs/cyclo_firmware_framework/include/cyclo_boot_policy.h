#ifndef CYCLO_BOOT_POLICY_H_
#define CYCLO_BOOT_POLICY_H_

#include <stdint.h>

#include "dxl_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  dxl_hal_t *hal;
  uint32_t guard_us;
  void (*delay_us)(uint32_t us, void *user);
  void (*request_reboot)(void *user);
  void (*request_bootloader)(void *user);
  void *user;
} cyclo_boot_policy_t;

void cyclo_boot_policy_apply_defaults(cyclo_boot_policy_t *policy);
void cyclo_boot_policy_guard(const cyclo_boot_policy_t *policy);
void cyclo_boot_policy_request_reboot(const cyclo_boot_policy_t *policy);
void cyclo_boot_policy_request_bootloader(const cyclo_boot_policy_t *policy);

#ifdef __cplusplus
}
#endif

#endif
