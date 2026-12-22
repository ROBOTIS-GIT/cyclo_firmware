#include "platform/k1_stm32_eeprom_port.h"

#include <stddef.h>

#include "stm32c5_eeprom_port.h"
#include "stm32c5xx_hal.h"
#include "stm32c5xx_ll_icache.h"

#define K1_FLASH_BASE              0x08000000u
#define K1_FLASH_SIZE              (256u * 1024u)
#define K1_EEPROM_AREA0_BASE       0x08018000u
#define K1_EEPROM_AREA_SIZE        (16u * 1024u)
#define K1_FLASH_PAGE_SIZE         (8u * 1024u)
#define K1_FLASH_PROGRAM_UNIT      16u
#define K1_FLASH_TIMEOUT_MS        1000u

static volatile uint8_t s_flash_owner;

bool k1_stm32_flash_try_acquire(k1_flash_owner_t owner)
{
  if (owner == K1_FLASH_OWNER_NONE || s_flash_owner != K1_FLASH_OWNER_NONE) {
    return false;
  }
  s_flash_owner = (uint8_t)owner;
  return true;
}

void k1_stm32_flash_release(k1_flash_owner_t owner)
{
  if (s_flash_owner == (uint8_t)owner) {
    s_flash_owner = K1_FLASH_OWNER_NONE;
  }
}

static bool eeprom_flash_acquire(void *user)
{
  (void)user;
  return k1_stm32_flash_try_acquire(K1_FLASH_OWNER_EEPROM);
}

static void eeprom_flash_release(void *user)
{
  (void)user;
  k1_stm32_flash_release(K1_FLASH_OWNER_EEPROM);
}

void k1_stm32_flash_cache_invalidate(uintptr_t address, uint32_t length,
                                      void *user)
{
  const uint32_t start = HAL_GetTick();
  (void)address;
  (void)length;
  (void)user;

  if (LL_ICACHE_IsEnabled(ICACHE) == 0u) {
    return;
  }

  LL_ICACHE_ClearFlag_BSYEND(ICACHE);
  LL_ICACHE_Invalidate(ICACHE);
  while (LL_ICACHE_IsActiveFlag_BUSY(ICACHE) != 0u) {
    if ((uint32_t)(HAL_GetTick() - start) > K1_FLASH_TIMEOUT_MS) {
      break;
    }
  }
  __DSB();
  __ISB();
}

bool k1_stm32_eeprom_port_init(void)
{
  const stm32c5_eeprom_port_config_t config = {
    .flash_base = K1_FLASH_BASE,
    .flash_size = K1_FLASH_SIZE,
    .area0_base = K1_EEPROM_AREA0_BASE,
    .area_size = K1_EEPROM_AREA_SIZE,
    .flash_page_size = K1_FLASH_PAGE_SIZE,
    .flash_program_unit = K1_FLASH_PROGRAM_UNIT,
    .flash_timeout_ms = K1_FLASH_TIMEOUT_MS,
    .try_acquire_flash = eeprom_flash_acquire,
    .release_flash = eeprom_flash_release,
    .flash_owner_user = NULL,
    .invalidate_cache = k1_stm32_flash_cache_invalidate,
    .invalidate_cache_user = NULL,
  };

  return stm32c5_eeprom_port_init(&config);
}
