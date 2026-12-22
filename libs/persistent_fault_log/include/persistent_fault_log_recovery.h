#ifndef PERSISTENT_FAULT_LOG_RECOVERY_H_
#define PERSISTENT_FAULT_LOG_RECOVERY_H_

#include <stdbool.h>
#include <stdint.h>

#define PFL_READ_BLOCK_SIZE 64u
#define PFL_READ_MAX_BLOCKS 384u
#define PFL_CFSR_BAD_STACK UINT32_C(0x00103838)

typedef struct {
  uintptr_t base;
  uint32_t size;
  volatile uintptr_t active_address;
  volatile uint32_t active_length;
  volatile uint32_t blocked[PFL_READ_MAX_BLOCKS / 32u];
  volatile uint8_t failed;
} persistent_fault_log_read_guard_t;

bool persistent_fault_log_read_allowed(const persistent_fault_log_read_guard_t *guard,
                                       uintptr_t address, uint32_t length);
bool persistent_fault_log_read_begin(persistent_fault_log_read_guard_t *guard,
                                     uintptr_t address, uint32_t length);
bool persistent_fault_log_read_end(persistent_fault_log_read_guard_t *guard);
/* NMI may quarantine only the Flash word belonging to an active guarded read. */
bool persistent_fault_log_read_ecc(persistent_fault_log_read_guard_t *guard,
                                   uintptr_t address);
void persistent_fault_log_read_erased(persistent_fault_log_read_guard_t *guard,
                                      uintptr_t address, uint32_t length);

typedef struct { uint32_t pc, lr, xpsr; } persistent_fault_log_exception_frame_t;
bool persistent_fault_log_exception_frame_read(
  persistent_fault_log_exception_frame_t *frame, uintptr_t stack,
  uint32_t exc_return, uint32_t cfsr, uintptr_t ram_start, uintptr_t ram_end);

#endif
