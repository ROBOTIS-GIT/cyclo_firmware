/* Opt-in boot-only experiment. Never starts networking or any motor bridge. */
#include "fmc_experiment.h"
#include "fmc.h"
#include "h5_fault_log.h"
#include "persistent_fault_log.h"
#include "stm32h5xx_ll_gpio.h"
#include "w5300.h"
#include <stddef.h>
#include <string.h>

_Static_assert(5u + 4u <= PERSISTENT_FAULT_LOG_QUEUE_CAPACITY,
               "Boot experiment summaries must fit the journal queue");
static fmc_experiment_report_t s_report;
static const uint8_t s_sequence[9] = {0, 1, 0, 2, 0, 3, 0, 4, 0};

static void timings(FMC_NORSRAM_TimingTypeDef *read,
                    FMC_NORSRAM_TimingTypeDef *write, uint8_t profile)
{
  *read = (FMC_NORSRAM_TimingTypeDef){0};
  read->AddressSetupTime = 2u; read->AddressHoldTime = 1u;
  read->DataSetupTime = 18u; read->DataHoldTime = 1u;
  read->BusTurnAroundDuration = 4u;
  read->CLKDivision = 16u; read->DataLatency = 17u;
  read->AccessMode = FMC_ACCESS_MODE_A;
  *write = *read;
  write->AddressSetupTime = 1u; write->DataSetupTime = 13u;
  if (profile == 1u) { write->DataHoldTime = 3u; }
  if (profile == 2u || profile == 4u) {
    write->AddressSetupTime = 4u; write->DataSetupTime = 32u;
    write->DataHoldTime = 3u; write->BusTurnAroundDuration = 8u;
  }
  if (profile == 3u || profile == 4u) {
    read->AddressSetupTime = 4u; read->DataSetupTime = 32u;
    read->DataHoldTime = 3u; read->BusTurnAroundDuration = 8u;
  }
}

static void copy_timing(uint32_t out[4], const FMC_NORSRAM_TimingTypeDef *in)
{
  out[0] = in->AddressSetupTime; out[1] = in->DataSetupTime;
  out[2] = in->DataHoldTime; out[3] = in->BusTurnAroundDuration;
}

static uint16_t pattern(uint32_t index)
{
  static const uint16_t fixed[6] = {0x0000,0xffff,0xaaaa,0x5555,0xabcd,0xabed};
  if (index < 6u) { return fixed[index]; }
  if (index < 22u) { return (uint16_t)(1u << (index - 6u)); }
  return (uint16_t)~(1u << (index - 22u));
}

void H5_FmcExperiment_Run(void)
{
  /* Called once, before VCP_Dxl_Init and before the foreground watchdog. */
  memset(&s_report, 0, sizeof(s_report));
  s_report.magic = FMC_EXPERIMENT_MAGIC; s_report.abi = FMC_EXPERIMENT_ABI;
  s_report.header_size = 64u; s_report.total_size = sizeof(s_report);
  s_report.sections = FMC_EXPERIMENT_SECTIONS;
  s_report.patterns = FMC_EXPERIMENT_PATTERNS;
  s_report.reads_per_pattern = FMC_EXPERIMENT_READS;
  s_report.hclk_hz = HAL_RCC_GetHCLKFreq();
  s_report.original_bcr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1];
  s_report.original_btr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1 + 1u];
  s_report.original_bwtr = hsram1.Extended->BWTR[FMC_NORSRAM_BANK1];
  for (uint32_t order = 0; order < FMC_EXPERIMENT_SECTIONS; ++order) {
    fmc_section_result_t *s = &s_report.section[order];
    uint32_t started = HAL_GetTick();
    s->order = order; s->profile = s_sequence[order];
    FMC_NORSRAM_TimingTypeDef read, write;
    timings(&read, &write, (uint8_t)s->profile);
    copy_timing(s->read_timing, &read); copy_timing(s->write_timing, &write);
    __DSB();
    __FMC_NORSRAM_DISABLE(hsram1.Instance, FMC_NORSRAM_BANK1);
    HAL_StatusTypeDef r = FMC_NORSRAM_Timing_Init(hsram1.Instance, &read, FMC_NORSRAM_BANK1);
    HAL_StatusTypeDef w = FMC_NORSRAM_Extended_Timing_Init(hsram1.Extended, &write,
                            FMC_NORSRAM_BANK1, FMC_EXTENDED_MODE_ENABLE);
    __FMC_NORSRAM_ENABLE(hsram1.Instance, FMC_NORSRAM_BANK1);
    __DSB();
    s->bcr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1];
    s->btr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1 + 1u];
    s->bwtr = hsram1.Extended->BWTR[FMC_NORSRAM_BANK1];
    if (r != HAL_OK || w != HAL_OK) { s->status = 3u; goto section_done; }
    LL_GPIO_ResetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
    HAL_Delay(10u);
    LL_GPIO_SetOutputPin(FMC_RST_GPIO_Port, FMC_RST_Pin);
    HAL_Delay(100u);
    __DSB();
    s->idr = getIDR();
    if (s->idr != 0x5300u) { s->status = 1u; goto section_done; }
    s->mr = getMR();
    if ((s->mr & MR_DBW) == 0u) { s->status = 2u; goto section_done; }
    s->saved_rtr = getRTR();
    for (uint32_t i = 0; i < FMC_EXPERIMENT_PATTERNS; ++i) {
      fmc_pattern_result_t *p = &s->patterns[i];
      p->expected = pattern(i);
      WIZCHIP_WRITE(_RTR_, (uint16_t)p->expected); s->writes++;
      __DSB();
      uint32_t first_read = 0u;
      for (uint32_t j = 0; j < FMC_EXPERIMENT_READS; ++j) {
        uint32_t value = WIZCHIP_READ(_RTR_); s->reads++;
        if (j == 0u) { first_read = value; p->first_actual = value; }
        p->variation_mask |= value ^ first_read;
        p->xor_mask |= value ^ p->expected;
        if (value != p->expected) {
          if (p->errors == 0u) { p->first_actual = value; }
          p->errors++; s->errors++;
        }
      }
      s->xor_mask |= p->xor_mask;
    }
    WIZCHIP_WRITE(_RTR_, (uint16_t)s->saved_rtr);
    __DSB();
    s->restored_rtr = getRTR();
    s->restore_ok = s->restored_rtr == s->saved_rtr;
section_done:
    s->elapsed_ms = HAL_GetTick() - started;
  }
  /* Restore the exact pre-experiment FMC registers, including FIFO settings. */
  __DSB();
  __FMC_NORSRAM_DISABLE(hsram1.Instance, FMC_NORSRAM_BANK1);
  hsram1.Instance->BTCR[FMC_NORSRAM_BANK1 + 1u] = s_report.original_btr;
  hsram1.Extended->BWTR[FMC_NORSRAM_BANK1] = s_report.original_bwtr;
  hsram1.Instance->BTCR[FMC_NORSRAM_BANK1] = s_report.original_bcr;
  __DSB();
  s_report.final_bcr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1];
  s_report.final_btr = hsram1.Instance->BTCR[FMC_NORSRAM_BANK1 + 1u];
  s_report.final_bwtr = hsram1.Extended->BWTR[FMC_NORSRAM_BANK1];
  s_report.complete = 1u;
  for (uint32_t profile = 0; profile < 5u; ++profile) {
    uint32_t summary[7] = {profile,0,0,0,0,0,0};
    uint8_t first = 0u;
    for (uint32_t order = 0; order < FMC_EXPERIMENT_SECTIONS; ++order) {
      const fmc_section_result_t *s = &s_report.section[order];
      if (s->profile != profile) { continue; }
      summary[1]++;
      summary[2] += s->status != 0u || !s->restore_ok;
      summary[3] += s->errors; summary[4] |= s->xor_mask;
      if (!first && s->status != 0u) {
        summary[5] = s->status == 1u ? 0x5300u : MR_DBW;
        summary[6] = s->status == 1u ? s->idr : s->mr;
        first = 1u;
      }
      for (uint32_t i = 0; i < FMC_EXPERIMENT_PATTERNS && !first; ++i) {
        if (s->patterns[i].errors != 0u) {
          summary[5] = s->patterns[i].expected;
          summary[6] = s->patterns[i].first_actual; first = 1u;
        }
      }
    }
    H5_FaultLog_RecordFmcSweep(summary);
  }
}

uint8_t H5_FmcExperiment_Read(uint16_t address, uint8_t *data, uint16_t length)
{
  uint32_t end = (uint32_t)address + length;
  if (data == NULL || length == 0u || address < FMC_EXPERIMENT_BASE ||
      end > FMC_EXPERIMENT_END) { return 0u; }
  memcpy(data, (const uint8_t *)&s_report + (address - FMC_EXPERIMENT_BASE), length);
  return 1u;
}
