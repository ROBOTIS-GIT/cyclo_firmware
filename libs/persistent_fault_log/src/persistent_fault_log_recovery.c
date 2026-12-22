#include "persistent_fault_log_recovery.h"

#include <stddef.h>

static bool in_range(const persistent_fault_log_read_guard_t *guard,
                     uintptr_t address, uint32_t length)
{
  return guard != NULL && guard->size != 0u &&
    guard->size <= PFL_READ_MAX_BLOCKS * PFL_READ_BLOCK_SIZE &&
    guard->base <= UINTPTR_MAX - guard->size && length != 0u &&
    address >= guard->base && address <= guard->base + guard->size &&
    length <= guard->base + guard->size - address;
}

bool persistent_fault_log_read_allowed(const persistent_fault_log_read_guard_t *guard,
                                       uintptr_t address, uint32_t length)
{
  if (!in_range(guard, address, length)) return false;
  const uint32_t first = (uint32_t)(address - guard->base) / PFL_READ_BLOCK_SIZE;
  const uint32_t last = (uint32_t)(address - guard->base + length - 1u) / PFL_READ_BLOCK_SIZE;
  for (uint32_t block = first; block <= last; ++block)
    if ((guard->blocked[block / 32u] & (UINT32_C(1) << (block % 32u))) != 0u)
      return false;
  return true;
}

bool persistent_fault_log_read_begin(persistent_fault_log_read_guard_t *guard,
                                     uintptr_t address, uint32_t length)
{
  if (!persistent_fault_log_read_allowed(guard, address, length) ||
      guard->active_length != 0u) return false;
  guard->failed = 0u;
  guard->active_address = address;
  guard->active_length = length;
  return true;
}

bool persistent_fault_log_read_end(persistent_fault_log_read_guard_t *guard)
{
  if (guard == NULL || guard->active_length == 0u) return false;
  guard->active_length = 0u;
  return guard->failed == 0u;
}

bool persistent_fault_log_read_ecc(persistent_fault_log_read_guard_t *guard,
                                   uintptr_t address)
{
  if (!in_range(guard, address, 16u) || guard->active_length == 0u ||
      address > UINTPTR_MAX - 16u || address >= guard->active_address + guard->active_length ||
      address + 16u <= guard->active_address) return false;
  const uint32_t block = (uint32_t)(address - guard->base) / PFL_READ_BLOCK_SIZE;
  guard->blocked[block / 32u] |= UINT32_C(1) << (block % 32u);
  guard->failed = 1u;
  return true;
}

void persistent_fault_log_read_erased(persistent_fault_log_read_guard_t *guard,
                                      uintptr_t address, uint32_t length)
{
  if (!in_range(guard, address, length) ||
      ((address - guard->base) % PFL_READ_BLOCK_SIZE) != 0u ||
      (length % PFL_READ_BLOCK_SIZE) != 0u) return;
  const uint32_t first = (uint32_t)(address - guard->base) / PFL_READ_BLOCK_SIZE;
  const uint32_t end = first + length / PFL_READ_BLOCK_SIZE;
  for (uint32_t block = first; block < end; ++block)
    guard->blocked[block / 32u] &= ~(UINT32_C(1) << (block % 32u));
}

bool persistent_fault_log_exception_frame_read(
  persistent_fault_log_exception_frame_t *frame, uintptr_t stack,
  uint32_t exc_return, uint32_t cfsr, uintptr_t ram_start, uintptr_t ram_end)
{
  if (frame == NULL) return false;
  frame->pc = frame->lr = frame->xpsr = UINT32_MAX;
  if ((cfsr & PFL_CFSR_BAD_STACK) != 0u ||
      (exc_return & UINT32_C(0xff000001)) != UINT32_C(0xff000001) ||
      (stack & 3u) != 0u || stack < ram_start || stack > ram_end ||
      ram_end - stack < 8u * sizeof(uint32_t)) return false;
  /* Integer registers are first in both basic and extended Armv8-M frames. */
  const volatile uint32_t *words = (const volatile uint32_t *)stack;
  if ((words[7] & (UINT32_C(1) << 24u)) == 0u) return false;
  frame->pc = words[6];
  frame->lr = words[5];
  frame->xpsr = words[7];
  return true;
}
