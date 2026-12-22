#include "cyclo_iwdg.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
  uint32_t key;
  uint32_t prescaler;
  uint32_t reload;
  uint32_t status;
  uint32_t window;
} fake_iwdg_t;

static cyclo_iwdg_registers_t fake_registers(fake_iwdg_t *fake)
{
  const cyclo_iwdg_registers_t registers = {
      .key = &fake->key,
      .prescaler = &fake->prescaler,
      .reload = &fake->reload,
      .status = &fake->status,
      .window = &fake->window,
  };
  return registers;
}

static cyclo_iwdg_config_t valid_config(void)
{
  const cyclo_iwdg_config_t config = {
      .prescaler = 4u,
      .reload = 1999u,
      .update_mask = 0x07u,
      .max_update_polls = 8u,
  };
  return config;
}

static void test_start_configures_and_reloads(void)
{
  fake_iwdg_t fake = {0};
  cyclo_iwdg_registers_t registers = fake_registers(&fake);
  cyclo_iwdg_config_t config = valid_config();
  assert(cyclo_iwdg_start(&registers, &config) == CYCLO_IWDG_START_OK);
  assert(fake.prescaler == config.prescaler);
  assert(fake.reload == config.reload);
  assert(fake.window == CYCLO_IWDG_MAX_WINDOW);
  assert(fake.key == CYCLO_IWDG_KEY_RELOAD);
}

static void test_stuck_update_is_bounded(void)
{
  fake_iwdg_t fake = {.status = 0x02u};
  cyclo_iwdg_registers_t registers = fake_registers(&fake);
  cyclo_iwdg_config_t config = valid_config();
  assert(cyclo_iwdg_start(&registers, &config) ==
         CYCLO_IWDG_START_UPDATE_TIMEOUT);
  assert(fake.key == CYCLO_IWDG_KEY_WRITE_DISABLE);
}

static void test_invalid_geometry_is_rejected_before_start(void)
{
  fake_iwdg_t fake = {0};
  cyclo_iwdg_registers_t registers = fake_registers(&fake);
  cyclo_iwdg_config_t config = valid_config();
  config.reload = CYCLO_IWDG_MAX_RELOAD + 1u;
  assert(cyclo_iwdg_start(&registers, &config) ==
         CYCLO_IWDG_START_INVALID);
  assert(fake.key == 0u);
  config = valid_config();
  config.max_update_polls = 0u;
  assert(cyclo_iwdg_start(&registers, &config) ==
         CYCLO_IWDG_START_INVALID);
  assert(cyclo_iwdg_start(NULL, &config) == CYCLO_IWDG_START_INVALID);
}

static void test_refresh_only_writes_reload_key(void)
{
  fake_iwdg_t fake = {.key = 0x1234u};
  cyclo_iwdg_registers_t registers = fake_registers(&fake);
  cyclo_iwdg_refresh(&registers);
  assert(fake.key == CYCLO_IWDG_KEY_RELOAD);
  cyclo_iwdg_refresh(NULL);
}

int main(void)
{
  test_start_configures_and_reloads();
  test_stuck_update_is_bounded();
  test_invalid_geometry_is_rejected_before_start();
  test_refresh_only_writes_reload_key();
  puts("cyclo_iwdg tests passed");
  return 0;
}
