/**
 * W5300 × STM32 FMC (16-bit data, 9-bit address) register-access validation
 *
 * With D-Cache enabled, caching the 0x60000000 region can yield incorrect values.
 * In that case, configure the FMC region as non-cacheable in the MPU.
 */

#include "w5300_fmc_test.h"

#include "main.h"
#include "wizchip_conf.h"
#include "w5300.h"

#define W5300_EXPECT_ID   0x5300u

enum {
  ERR_NONE = 0,
  ERR_IDR = -1,
  ERR_MR_DBW = -2,
  ERR_RTR_RW = -3,
  ERR_RESET_IDR = -4
};

static w5300_fmc_test_report_t s_report;

const w5300_fmc_test_report_t *W5300_FmcTest_GetReport(void)
{
  return &s_report;
}

static int32_t finish_test(int32_t result, uint32_t started_ms)
{
  s_report.result = result;
  s_report.elapsed_ms = HAL_GetTick() - started_ms;
  return result;
}

int32_t W5300_FmcTest_Run(void)
{
  uint16_t idr;
  uint16_t mr;
  uint16_t rtr_saved;
  uint16_t rtr_read;
  uint32_t started_ms = HAL_GetTick();
  s_report = (w5300_fmc_test_report_t){0};

  /* 1) Chip ID (IDR @ 0xFE) — always 0x5300 with a correct connection */
  idr = getIDR();
  s_report.stage = 1u;
  s_report.expected = W5300_EXPECT_ID;
  s_report.actual = idr;
  s_report.initial_idr = idr;
  if (idr != W5300_EXPECT_ID) {
    return finish_test(ERR_IDR, started_ms);
  }

  /* 2) MR bit15(DBW): read-only 1 on a 16-bit bus */
  mr = getMR();
  s_report.stage = 2u;
  s_report.expected = MR_DBW;
  s_report.actual = mr & MR_DBW;
  s_report.mr = mr;
  if ((mr & MR_DBW) == 0u) {
    return finish_test(ERR_MR_DBW, started_ms);
  }

  /* 3) _RTR_ write/read (network timeout register; restore after testing pattern) */
  rtr_saved = getRTR();
  WIZCHIP_WRITE(_RTR_, 0xABCDu);
  __DSB();
  rtr_read = WIZCHIP_READ(_RTR_);
  WIZCHIP_WRITE(_RTR_, rtr_saved);
  __DSB();

  s_report.stage = 3u;
  s_report.expected = 0xABCDu;
  s_report.actual = rtr_read;
  if (rtr_read != 0xABCDu) {
    return finish_test(ERR_RTR_RW, started_ms);
  }

  /* 4) IDR preserved after software reset */
  setMR(MR_RST);
  __DSB();
  HAL_Delay(2);

  idr = getIDR();
  s_report.stage = 4u;
  s_report.expected = W5300_EXPECT_ID;
  s_report.actual = idr;
  if (idr != W5300_EXPECT_ID) {
    return finish_test(ERR_RESET_IDR, started_ms);
  }

  return finish_test(ERR_NONE, started_ms);
}
