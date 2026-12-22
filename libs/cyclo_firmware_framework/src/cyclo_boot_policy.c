#include "cyclo_boot_policy.h"

#include "cyclo_dxl_device.h"

void cyclo_boot_policy_apply_defaults(cyclo_boot_policy_t *policy)
{
  if (policy == NULL) {
    return;
  }
  if (policy->guard_us == 0u) {
    policy->guard_us = CYCLO_DXL_DEFAULT_RESET_GUARD_US;
  }
}

void cyclo_boot_policy_guard(const cyclo_boot_policy_t *policy)
{
  uint32_t guard_us;

  if (policy == NULL) {
    return;
  }

  guard_us = policy->guard_us;
  if (guard_us == 0u) {
    guard_us = CYCLO_DXL_DEFAULT_RESET_GUARD_US;
  }

  if (policy->delay_us != NULL) {
    policy->delay_us(guard_us, policy->user);
  } else if (policy->hal != NULL && policy->hal->delay_us != NULL) {
    policy->hal->delay_us(policy->hal, guard_us);
  }
}

void cyclo_boot_policy_request_reboot(const cyclo_boot_policy_t *policy)
{
  if (policy == NULL) {
    return;
  }
  cyclo_boot_policy_guard(policy);
  if (policy->request_reboot != NULL) {
    policy->request_reboot(policy->user);
  }
}

void cyclo_boot_policy_request_bootloader(const cyclo_boot_policy_t *policy)
{
  if (policy == NULL) {
    return;
  }
  cyclo_boot_policy_guard(policy);
  if (policy->request_bootloader != NULL) {
    policy->request_bootloader(policy->user);
  }
}
