#ifndef W5300_FMC_TEST_H
#define W5300_FMC_TEST_H

#include <stdint.h>

/* One boot-time report. Reading it never accesses the W5300 again. */
typedef struct {
  int32_t result;
  uint32_t stage;       /* 1=IDR, 2=DBW, 3=RTR readback, 4=IDR after reset */
  uint32_t expected;
  uint32_t actual;
  uint32_t initial_idr;
  uint32_t mr;
  uint32_t elapsed_ms;
} w5300_fmc_test_report_t;

const w5300_fmc_test_report_t *W5300_FmcTest_GetReport(void);

/**
 * @brief Validate W5300 register access through FMC.
 *
 * Sequence: IDR(0x5300) → MR 16-bit mode bit → _RTR_ write/read → recheck IDR after software reset
 *
 * @return 0 on success or a negative stage-specific error recorded in the report.
 */
int32_t W5300_FmcTest_Run(void);

#endif /* W5300_FMC_TEST_H */
