#ifndef H5_FAULT_LOG_H_
#define H5_FAULT_LOG_H_

#include <stdint.h>
#include <stdbool.h>
#include "w5300_startup.h"
#include "w5300_fmc_test.h"

#define H5_FAULT_LOG_CT_BASE 640u
#define H5_FAULT_LOG_CT_SIZE 128u

typedef enum {
  H5_STARTUP_FAILURE_FLASH_LATENCY = 1u,
  H5_STARTUP_FAILURE_VOLTAGE_SCALE,
  H5_STARTUP_FAILURE_HSE,
  H5_STARTUP_FAILURE_HSI48,
  H5_STARTUP_FAILURE_LSI,
  H5_STARTUP_FAILURE_CSI,
  H5_STARTUP_FAILURE_PLL1,
  H5_STARTUP_FAILURE_SYSCLK,
  H5_STARTUP_FAILURE_HAL_TICK,
  H5_STARTUP_FAILURE_PLL2,
  H5_STARTUP_FAILURE_IWDG,
} h5_startup_failure_t;

void H5_FaultLog_CaptureResetFlags(uint32_t flags);
void H5_FaultLog_Init(void);
void H5_FaultLog_Process(uint32_t now_ms);
uint8_t H5_FaultLog_Read(uint16_t address, uint8_t *data, uint16_t length);
uint8_t H5_FaultLog_Write(uint16_t address, const uint8_t *data,
                          uint16_t length);
void H5_FaultLog_RecordEthernetInitFailure(uint32_t detail);
void H5_FaultLog_RecordFmcSelfTest(const w5300_fmc_test_report_t *report);
#ifdef H5_FMC_EXPERIMENT
void H5_FaultLog_RecordFmcSweep(const uint32_t details[7]);
#endif
void H5_FaultLog_RecordNetworkStartup(w5300_startup_event_t event,
                                      const w5300_startup_failure_t *failure,
                                      uint8_t attempt, uint8_t state,
                                      uint32_t now_ms);
void H5_FaultLog_CaptureIntentionalReset(uint32_t reason);
void H5_FaultLog_CaptureHardFault(uint32_t *stack_frame, uint32_t exc_return);
bool H5_FaultLog_HandleEccNmi(uint32_t rcc_cifr, uint32_t ecc);
void H5_FaultLog_CaptureNmi(uint32_t rcc_cifr, uint32_t flash_eccdetr,
                            uint32_t flash_eccdr);
void H5_FaultLog_CaptureErrorHandler(uint32_t reason);
void H5_FaultLog_CaptureStartupFailure(h5_startup_failure_t reason);

#endif
