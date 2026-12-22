#ifndef K1_FAULT_LOG_SERVICE_H_
#define K1_FAULT_LOG_SERVICE_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum {
  K1_STARTUP_FAILURE_WATCHDOG = UINT32_C(0x100),
} k1_startup_failure_t;

void k1_fault_log_service_init(void);
void k1_fault_log_service_process(uint32_t now_ms);
void k1_fault_log_capture_intentional_reset(uint32_t reason);
void k1_fault_log_capture_error_handler(uint32_t reason);
void k1_fault_log_capture_hardfault(uint32_t *stack_frame, uint32_t exc_return);
bool k1_fault_log_handle_ecc_nmi(void);
void k1_fault_log_capture_nmi(uint32_t reason);
void k1_fault_log_capture_startup_failure(uint32_t reason);
void k1_fault_log_record_dxl_init_failure(uint32_t reason);

#endif
