#include "stm32c5_eeprom_port.h"

#include <string.h>

#include "stm32_eeprom.h"
#include "stm32c5xx_hal.h"
#include "stm32c5xx_hal_flash.h"
#include "stm32c5xx_hal_flash_itf.h"

typedef struct {
  stm32c5_eeprom_port_config_t config;
  uint32_t area1_base;
  uint32_t eeprom_end;
  hal_flash_handle_t flash_handle;
  volatile uint32_t recovered_double_ecc_count;
  volatile uint32_t last_double_ecc_address;
  bool flash_ready;
  bool initialized;
} stm32c5_eeprom_port_state_t;

static stm32c5_eeprom_port_state_t s_port;

static bool address_in_eeprom(uint32_t address)
{
  return s_port.initialized &&
         address >= s_port.config.area0_base &&
         address < s_port.eeprom_end;
}

static uint32_t user_flash_ecc_address(uint32_t offset, bool bank2)
{
  uint32_t bank_base = s_port.config.flash_base;

  if (bank2) {
    bank_base += s_port.config.flash_size / 2u;
  }
  return bank_base + (offset << 4u);
}

static bool range_in_eeprom(uintptr_t address, uint32_t length)
{
  const uintptr_t end = address + length;

  return s_port.initialized &&
         length > 0u &&
         address >= s_port.config.area0_base &&
         end <= s_port.eeprom_end &&
         address <= end;
}

static uint32_t bank_end_for_address(uint32_t address)
{
  const uint32_t bank0_end =
      s_port.config.flash_base + s_port.config.flash_size / 2u;
  return (address < bank0_end) ?
         bank0_end :
         (s_port.config.flash_base + s_port.config.flash_size);
}

static uint32_t bank_for_address(uint32_t address)
{
  return address < (s_port.config.flash_base + s_port.config.flash_size / 2u) ?
         LL_FLASH_ERASE_BANK_1 : LL_FLASH_ERASE_BANK_2;
}

static uint32_t page_for_address(uint32_t address)
{
  const uint32_t bank_size = s_port.config.flash_size / 2u;
  const uint32_t bank_offset = (address - s_port.config.flash_base) % bank_size;

  return bank_offset / s_port.config.flash_page_size;
}

static bool flash_wait_ready(uint32_t timeout_ms)
{
  const uint32_t start = HAL_GetTick();

  while (LL_FLASH_IsActiveFlag_BSY(FLASH) != 0u) {
    if (timeout_ms == 0u ||
        (timeout_ms != HAL_MAX_DELAY && (HAL_GetTick() - start) > timeout_ms)) {
      return false;
    }
  }

  return LL_FLASH_ReadFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL) == 0u;
}

static void flash_clear_status(void)
{
  LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP | LL_FLASH_FLAG_ERRORS_ALL);
}

static bool flash_unlock(void)
{
  return HAL_FLASH_ITF_Unlock(HAL_FLASH) == HAL_OK;
}

static void flash_lock(void)
{
  (void)HAL_FLASH_ITF_Lock(HAL_FLASH);
}

static bool flash_acquire(void)
{
  return s_port.config.try_acquire_flash == NULL ||
         s_port.config.try_acquire_flash(s_port.config.flash_owner_user);
}

static void flash_release(void)
{
  if (s_port.config.release_flash != NULL) {
    s_port.config.release_flash(s_port.config.flash_owner_user);
  }
}

static bool eep_erase(uintptr_t address, uint32_t length)
{
  bool ok = true;
  uint32_t current;
  uint32_t remaining;

  if (!range_in_eeprom(address, length) ||
      (address % s_port.config.flash_page_size) != 0u ||
      (length % s_port.config.flash_page_size) != 0u) {
    return false;
  }

  if (!s_port.flash_ready || !flash_acquire()) {
    return false;
  }
  if (!flash_unlock()) {
    flash_release();
    return false;
  }

  current = (uint32_t)address;
  remaining = length;
  while (remaining > 0u) {
    uint32_t step = bank_end_for_address(current) - current;
    if (step > remaining) {
      step = remaining;
    }
    for (uint32_t erased = 0u; erased < step;
         erased += s_port.config.flash_page_size) {
      const uint32_t page_address = current + erased;

      if (!flash_wait_ready(s_port.config.flash_timeout_ms)) {
        ok = false;
        break;
      }
      flash_clear_status();
      LL_FLASH_StartErasePage(FLASH,
                              bank_for_address(page_address),
                              LL_FLASH_ERASE_USER_AREA,
                              page_for_address(page_address));
      if (!flash_wait_ready(s_port.config.flash_timeout_ms)) {
        ok = false;
        break;
      }
      flash_clear_status();
    }
    LL_FLASH_DisablePageErase(FLASH);
    if (!ok) {
      break;
    }
    current += step;
    remaining -= step;
  }

  flash_lock();
  flash_release();
  return ok;
}

static bool eep_program(uintptr_t address, const void *data, uint32_t length)
{
  hal_flash_handle_t *hflash;
  const uint8_t *src;
  bool ok;

  if (data == NULL ||
      !range_in_eeprom(address, length) ||
      (address % s_port.config.flash_program_unit) != 0u ||
      (length % s_port.config.flash_program_unit) != 0u) {
    return false;
  }

  hflash = s_port.flash_ready ? &s_port.flash_handle : NULL;
  if (hflash == NULL || !flash_acquire()) {
    return false;
  }
  if (!flash_unlock()) {
    flash_release();
    return false;
  }

  src = (const uint8_t *)data;
  ok = (HAL_FLASH_SetProgrammingMode(hflash, HAL_FLASH_PROGRAM_QUADWORD) == HAL_OK);
  for (uint32_t offset = 0u; ok && offset < length;
       offset += s_port.config.flash_program_unit) {
    uint32_t words[4] = {0u, 0u, 0u, 0u};
    memcpy(words, src + offset, sizeof(words));
    ok = (HAL_FLASH_ProgramByAddr(hflash,
                                  (uint32_t)address + offset,
                                  words,
                                  sizeof(words),
                                  s_port.config.flash_timeout_ms) == HAL_OK);
  }
  (void)HAL_FLASH_SetProgrammingMode(hflash, HAL_FLASH_PROGRAM_BYTE);

  flash_lock();
  flash_release();
  return ok;
}

static void eep_invalidate_cache(uintptr_t address, uint32_t length)
{
  if (s_port.config.invalidate_cache != NULL) {
    s_port.config.invalidate_cache(address,
                                   length,
                                   s_port.config.invalidate_cache_user);
  }
}

bool stm32c5_eeprom_port_init(const stm32c5_eeprom_port_config_t *config)
{
  stm32_eep_config_t eep_config;
  stm32_eep_scan_diagnostics_t scan_diagnostics;
  bool initialized;
  bool repair_required;

  if (config == NULL ||
      config->flash_size == 0u ||
      (config->flash_size & 1u) != 0u ||
      config->area_size == 0u ||
      config->flash_page_size == 0u ||
      (config->flash_page_size & (config->flash_page_size - 1u)) != 0u ||
      config->flash_program_unit != 16u ||
      config->flash_timeout_ms == 0u) {
    return false;
  }

  memset(&s_port, 0, sizeof(s_port));
  s_port.config = *config;
  s_port.area1_base = config->area0_base + config->area_size;
  s_port.eeprom_end = s_port.area1_base + config->area_size;

  if (s_port.area1_base < config->area0_base ||
      s_port.eeprom_end < s_port.area1_base ||
      s_port.eeprom_end > (config->flash_base + config->flash_size)) {
    return false;
  }

  if (HAL_FLASH_Init(&s_port.flash_handle, HAL_FLASH) != HAL_OK) {
    return false;
  }
  if (HAL_FLASH_SetProgrammingMode(&s_port.flash_handle,
                                   HAL_FLASH_PROGRAM_BYTE) != HAL_OK) {
    return false;
  }
  s_port.flash_ready = true;
  s_port.initialized = true;

  eep_config.area0_base = config->area0_base;
  eep_config.area0_size = config->area_size;
  eep_config.area1_base = s_port.area1_base;
  eep_config.area1_size = config->area_size;
  eep_config.flash_program_unit = config->flash_program_unit;
  eep_config.erase = eep_erase;
  eep_config.program = eep_program;
  eep_config.invalidate_cache = eep_invalidate_cache;

  initialized = stm32_eep_init(&eep_config);
  if (!initialized) {
    return false;
  }

  stm32_eep_get_scan_diagnostics(&scan_diagnostics);
  repair_required = s_port.recovered_double_ecc_count != 0u ||
                    scan_diagnostics.simultaneous_valid_area_count != 0u;

  /*
   * Remove a damaged line after scanning, and finish cleanup if a previous
   * compaction committed its new area but reset or timed out erasing the old.
   */
  if (repair_required && !stm32_eep_repair()) {
    return false;
  }

  return true;
}

bool stm32c5_eeprom_port_handle_flash_ecc_nmi(void)
{
  uint32_t address;

  if (!s_port.initialized || LL_FLASH_IsActiveFlag_ECCD(FLASH) == 0u) {
    return false;
  }

  /* System flash, OTP and data-flash faults are never EEPROM records. */
  if (LL_FLASH_IsActiveFlag_SYSF_ECCD(FLASH) != 0u ||
      LL_FLASH_IsActiveFlag_OTP_ECCD(FLASH) != 0u ||
      LL_FLASH_IsActiveFlag_EDATA_ECCD(FLASH) != 0u) {
    return false;
  }

  address = user_flash_ecc_address(
      LL_FLASH_GetECCDAddressOffset(FLASH),
      LL_FLASH_IsActiveFlag_BK_ECCD(FLASH) != 0u);

  if (!address_in_eeprom(address)) {
    return false;
  }

  s_port.last_double_ecc_address = address;
  s_port.recovered_double_ecc_count++;

  /* A corrected error can be latched beside ECCD for the same damaged EEPROM
   * page. Clear it only when its own address is also inside EEPROM; retaining
   * code/system-flash evidence is intentional. */
  if (LL_FLASH_IsActiveFlag_ECCC(FLASH) != 0u) {
    const uint32_t corrected_address = user_flash_ecc_address(
        LL_FLASH_GetECCCAddressOffset(FLASH),
        LL_FLASH_IsActiveFlag_BK_ECCC(FLASH) != 0u);
    if (address_in_eeprom(corrected_address)) {
      LL_FLASH_ClearFlag_ECCC(FLASH);
    }
  }
  LL_FLASH_ClearFlag_ECCD(FLASH);
  return true;
}

void stm32c5_eeprom_port_get_diagnostics(
    stm32c5_eeprom_port_diagnostics_t *diagnostics)
{
  if (diagnostics == NULL) {
    return;
  }

  diagnostics->recovered_double_ecc_count =
      s_port.recovered_double_ecc_count;
  diagnostics->last_double_ecc_address = s_port.last_double_ecc_address;
}
