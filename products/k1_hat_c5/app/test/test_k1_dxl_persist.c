#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dxl/k1_dxl_persist.h"
#include "dxl/k1_dxl_ct.h"
#include "stm32_eeprom.h"

#define TEST_AREA_SIZE 4096u
#define TEST_PROGRAM_UNIT 16u

static bool fail_program;
static bool fail_after_program;
static bool fail_init;
static unsigned program_count;
static _Alignas(TEST_PROGRAM_UNIT) uint8_t s_area0[TEST_AREA_SIZE];
static _Alignas(TEST_PROGRAM_UNIT) uint8_t s_area1[TEST_AREA_SIZE];

static bool test_range(uintptr_t address, uint32_t length)
{
  const uintptr_t end = address + length;
  const uintptr_t area0 = (uintptr_t)s_area0;
  const uintptr_t area1 = (uintptr_t)s_area1;

  return address <= end &&
         ((address >= area0 && end <= area0 + sizeof(s_area0)) ||
          (address >= area1 && end <= area1 + sizeof(s_area1)));
}

static bool test_erase(uintptr_t address, uint32_t length)
{
  if (!test_range(address, length)) {
    return false;
  }
  memset((void *)address, 0xff, length);
  return true;
}

static bool test_program(uintptr_t address,
                         const void *data,
                         uint32_t length)
{
  if (fail_program) return false;
  ++program_count;
  uint8_t *destination = (uint8_t *)address;
  const uint8_t *source = (const uint8_t *)data;

  if (data == NULL ||
      !test_range(address, length) ||
      (address % TEST_PROGRAM_UNIT) != 0u ||
      (length % TEST_PROGRAM_UNIT) != 0u) {
    return false;
  }
  for (uint32_t i = 0u; i < length; ++i) {
    if ((destination[i] & source[i]) != source[i]) {
      return false;
    }
  }
  for (uint32_t i = 0u; i < length; ++i) {
    destination[i] &= source[i];
  }
  return !fail_after_program;
}

bool k1_stm32_eeprom_port_init(void)
{
  if (fail_init) return false;
  const stm32_eep_config_t config = {
    .area0_base = (uintptr_t)s_area0,
    .area0_size = sizeof(s_area0),
    .area1_base = (uintptr_t)s_area1,
    .area1_size = sizeof(s_area1),
    .flash_program_unit = TEST_PROGRAM_UNIT,
    .erase = test_erase,
    .program = test_program,
    .invalidate_cache = NULL,
  };

  return stm32_eep_init(&config);
}

static void assert_params(const k1_persist_params_t *params,
                          uint8_t id,
                          uint8_t delay,
                          uint8_t status,
                          uint8_t bms_enable,
                          uint8_t bms_mirror,
                          uint32_t bms_baud,
                          uint16_t poll_ms,
                          uint16_t stale_ms)
{
  assert(params->dxl.id == id);
  assert(params->dxl.baud_rate == 8u);
  assert(params->dxl.return_delay == delay);
  assert(params->dxl.status_return_level == status);
  assert(params->bms_enable == bms_enable);
  assert(params->bms_crsf_mirror_enable == bms_mirror);
  assert(params->bms_baud == bms_baud);
  assert(params->bms_poll_period_ms == poll_ms);
  assert(params->bms_stale_timeout_ms == stale_ms);
}

int main(void)
{
  k1_persist_params_t params;

  memset(s_area0, 0xff, sizeof(s_area0));
  memset(s_area1, 0xff, sizeof(s_area1));

  assert(k1_dxl_persist_init(&params));
  assert_params(&params, 1u, 0u, 2u, 1u, 1u, 115200u, 500u, 2000u);

  params.dxl.id = 201u;
  params.dxl.return_delay = 7u;
  params.dxl.status_return_level = 1u;
  params.bms_enable = 0u;
  params.bms_crsf_mirror_enable = 0u;
  params.bms_baud = 57600u;
  params.bms_poll_period_ms = 750u;
  params.bms_stale_timeout_ms = 3500u;
  assert(k1_dxl_persist_save(&params));

  memset(&params, 0, sizeof(params));
  assert(k1_dxl_persist_init(&params));
  assert_params(&params, 201u, 7u, 1u, 0u, 0u, 57600u, 750u, 3500u);

  unsigned before = program_count;
  assert(k1_dxl_persist_save(&params));
  assert(program_count == before); /* Identical settings do not wear flash. */
  params.bms_poll_period_ms = 800u;
  fail_program = true;
  assert(!k1_dxl_persist_save(&params));
  fail_program = false;
  assert(k1_dxl_persist_init(&params));
  assert(params.bms_poll_period_ms == 750u);
  params.bms_poll_period_ms = 800u;
  fail_after_program = true;
  assert(k1_dxl_persist_save(&params));
  fail_after_program = false;
  assert(k1_dxl_persist_init(&params));
  assert(params.bms_poll_period_ms == 800u);
  params.bms_poll_period_ms = 750u;
  assert(k1_dxl_persist_save(&params));
  assert(k1_dxl_persist_init(&params));
  assert(params.bms_poll_period_ms == 750u);
  fail_init = true;
  assert(!k1_dxl_persist_init(&params));
  assert(!k1_dxl_persist_is_ready());
  fail_init = false;
  assert(k1_dxl_persist_init(&params));

  /* A legacy OFF record or a malformed record must not affect DXL/BMS
   * settings, trigger a repair write or prevent a later save. */
  const uint8_t legacy[][12] = {
    {0x32, 0x52, 0x31, 0x4b, 1, 0, 12, 0, 0, 0xff, 0, 0},
    {0},
  };
  for (unsigned i = 0; i < sizeof(legacy) / sizeof(legacy[0]); ++i) {
    assert(stm32_eep_put(0x1006u, 2u, legacy[i], sizeof(legacy[i])));
    before = program_count;
    assert(k1_dxl_persist_init(&params));
    assert_params(&params, 201u, 7u, 1u, 0u, 0u, 57600u, 750u, 3500u);
    assert(k1_dxl_persist_save(&params));
    assert(program_count == before);
  }
  params.dxl.baud_rate = 7u;
  assert(!k1_dxl_persist_save(&params));
  params.dxl.baud_rate = 8u;
  params.bms_poll_period_ms = 100u;
  assert(!k1_dxl_persist_save(&params));
  memset(&params, 0, sizeof(params));
  assert(k1_dxl_persist_init(&params));
  assert_params(&params, 201u, 7u, 1u, 0u, 0u, 57600u, 750u, 3500u);

  k1_dxl_persist_defaults(&params);
  assert(k1_dxl_persist_factory_reset(&params));
  memset(&params, 0, sizeof(params));
  assert(k1_dxl_persist_init(&params));
  assert_params(&params, 1u, 0u, 2u, 1u, 1u, 115200u, 500u, 2000u);

  puts("K1 DXL/BMS persistence, legacy Remote 2, failure and reset tests passed");
  return 0;
}
