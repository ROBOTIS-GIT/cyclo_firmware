#include "hat_boot_flash.h"
#include "bootloader_entry.h"

#include <string.h>

#include "main.h"
#include "mx_flash.h"
#include "mx_icache.h"
#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"
#include "stm32c5xx_ll_flash.h"

#define STATIC_ASSERT(cond, name) typedef char static_assert_##name[(cond) ? 1 : -1]

STATIC_ASSERT(HAT_BOOTLOADER_SIZE <= (HAT_FAULT_LOG_BASE - HAT_FLASH_BASE), bootloader_does_not_overlap_fault_log);
STATIC_ASSERT(HAT_APP_BASE >= HAT_EEPROM_END, app_starts_after_bank1_data);
STATIC_ASSERT(HAT_EEPROM_END == (HAT_FLASH_BASE + (HAT_FLASH_SIZE / 2u)), eeprom_ends_at_bank1_end);
STATIC_ASSERT(HAT_RAM_BASE + HAT_RAM_SIZE == BL_ENTRY_REQUEST_ADDR_C5, retained_request_at_ram_end);
STATIC_ASSERT(HAT_FLASH_ERASE_UNIT == FLASH_PAGE_SIZE, erase_unit_matches_hardware_page);
STATIC_ASSERT((HAT_APP_BASE % HAT_FLASH_ERASE_UNIT) == 0u, app_base_erase_aligned);
STATIC_ASSERT((HAT_APP_MAX_SIZE % HAT_FLASH_ERASE_UNIT) == 0u, app_size_erase_aligned);

#define HAT_FLASH_TIMEOUT_MS 1000u
#define HAT_FLASH_PAGE_SIZE  FLASH_PAGE_SIZE
#define HAT_FLASH_BANK_SIZE  (HAT_FLASH_SIZE / 2u)
#define HAT_FLASH_PAGES_PER_BANK (HAT_FLASH_BANK_SIZE / HAT_FLASH_PAGE_SIZE)

static bool is_app_range(uint32_t address, uint32_t length)
{
    return address >= HAT_APP_BASE && length <= HAT_APP_MAX_SIZE &&
           address <= HAT_APP_END && (address + length) <= HAT_APP_END &&
           address <= (address + length);
}

static bool is_eeprom_range(uint32_t address, uint32_t length)
{
    return address >= HAT_EEPROM_AREA0_BASE &&
           length <= (2u * HAT_EEPROM_AREA_SIZE) &&
           (address + length) <= HAT_EEPROM_END &&
           address <= (address + length);
}

static uint32_t bank_end_for_address(uint32_t address)
{
    const uint32_t bank0_end = HAT_FLASH_BASE + HAT_FLASH_BANK_SIZE;
    return (address < bank0_end) ? bank0_end : (HAT_FLASH_BASE + HAT_FLASH_SIZE);
}

static uint32_t bank_for_address(uint32_t address)
{
    return (address < (HAT_FLASH_BASE + HAT_FLASH_BANK_SIZE)) ?
           LL_FLASH_ERASE_BANK_1 :
           LL_FLASH_ERASE_BANK_2;
}

static uint32_t page_for_address(uint32_t address)
{
    uint32_t bank_offset = (address - HAT_FLASH_BASE) % HAT_FLASH_BANK_SIZE;
    return bank_offset / HAT_FLASH_PAGE_SIZE;
}

static bool flash_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (LL_FLASH_IsActiveFlag_BSY(FLASH) != 0u) {
        if ((timeout_ms != HAL_MAX_DELAY) &&
            (((HAL_GetTick() - start) > timeout_ms) || (timeout_ms == 0u))) {
            return false;
        }
    }

    return (LL_FLASH_ReadFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL) == 0u);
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

static bool erase_range(uint32_t address, uint32_t length, bool allow_app, bool allow_eeprom)
{
    if ((address % HAT_FLASH_PAGE_SIZE) != 0u ||
        (length % HAT_FLASH_PAGE_SIZE) != 0u ||
        length == 0u) {
        return false;
    }
    if (!((allow_app && is_app_range(address, length)) ||
          (allow_eeprom && is_eeprom_range(address, length)))) {
        return false;
    }

    hal_flash_handle_t *hflash = mx_flash_gethandle();
    if (hflash == NULL || !flash_unlock()) {
        return false;
    }

    bool ok = true;
    uint32_t current = address;
    uint32_t remaining = length;
    while (remaining > 0u) {
        uint32_t step = bank_end_for_address(current) - current;
        if (step > remaining) {
            step = remaining;
        }

        for (uint32_t erased = 0u; erased < step; erased += HAT_FLASH_PAGE_SIZE) {
            uint32_t page_addr = current + erased;
            uint32_t page = page_for_address(page_addr);

            if (page >= HAT_FLASH_PAGES_PER_BANK || !flash_wait_ready(HAT_FLASH_TIMEOUT_MS)) {
                ok = false;
                break;
            }

            flash_clear_status();
            LL_FLASH_StartErasePage(FLASH,
                                    bank_for_address(page_addr),
                                    LL_FLASH_ERASE_USER_AREA,
                                    page);

            if (!flash_wait_ready(HAT_FLASH_TIMEOUT_MS)) {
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
    return ok;
}

static bool eep_erase(uintptr_t address, uint32_t length)
{
    return erase_range((uint32_t)address, length, false, true);
}

static bool eep_program(uintptr_t address, const void *data, uint32_t length)
{
    return hat_boot_program((uint32_t)address, data, length, NULL);
}

static void eep_invalidate_cache(uintptr_t address, uint32_t length)
{
    hat_boot_invalidate_cache((uint32_t)address, length, NULL);
}

bool hat_boot_flash_init(void)
{
    if (mx_flash_gethandle() == NULL) {
        return false;
    }

    const stm32_eep_config_t cfg = {
        .area0_base = HAT_EEPROM_AREA0_BASE,
        .area0_size = HAT_EEPROM_AREA_SIZE,
        .area1_base = HAT_EEPROM_AREA1_BASE,
        .area1_size = HAT_EEPROM_AREA_SIZE,
        .flash_program_unit = HAT_FLASH_PROGRAM_UNIT,
        .erase = eep_erase,
        .program = eep_program,
        .invalidate_cache = eep_invalidate_cache,
    };

    return stm32_eep_init(&cfg);
}

bool hat_boot_erase(uint32_t address, uint32_t length, void *user)
{
    (void)user;
    return erase_range(address, length, true, false);
}

bool hat_boot_program(uint32_t address, const void *data, uint32_t length, void *user)
{
    (void)user;
    if (data == NULL) {
        return false;
    }
    if (((address % HAT_FLASH_PROGRAM_UNIT) != 0u) ||
        ((length % HAT_FLASH_PROGRAM_UNIT) != 0u) ||
        !((is_app_range(address, length)) || is_eeprom_range(address, length))) {
        return false;
    }

    hal_flash_handle_t *hflash = mx_flash_gethandle();
    if (hflash == NULL || !flash_unlock()) {
        return false;
    }

    const uint8_t *src = (const uint8_t *)data;
    bool ok = true;
    LL_FLASH_EnableProgramming(FLASH);
    for (uint32_t offset = 0u; ok && offset < length; offset += HAT_FLASH_PROGRAM_UNIT) {
        uint32_t words[4] = {0u, 0u, 0u, 0u};
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(address + offset);
        uint32_t primask;

        if (!flash_wait_ready(HAT_FLASH_TIMEOUT_MS)) {
            ok = false;
            break;
        }

        flash_clear_status();
        memcpy(words, src + offset, sizeof(words));

        primask = __get_PRIMASK();
        __disable_irq();
        dst[0] = words[0];
        dst[1] = words[1];
        dst[2] = words[2];
        dst[3] = words[3];
        __set_PRIMASK(primask);

        ok = flash_wait_ready(HAT_FLASH_TIMEOUT_MS);
        if (ok) {
            flash_clear_status();
        }
    }
    LL_FLASH_DisableProgramming(FLASH);

    flash_lock();
    return ok;
}

bool hat_boot_read(uint32_t address, void *out, uint32_t length, void *user)
{
    (void)user;
    if (!is_app_range(address, length) && !is_eeprom_range(address, length)) {
        return false;
    }
    memcpy(out, (const void *)(uintptr_t)address, length);
    return true;
}

void hat_boot_invalidate_cache(uint32_t address, uint32_t length, void *user)
{
    (void)address;
    (void)length;
    (void)user;
    hal_icache_handle_t *hicache = mx_icache_gethandle();
    if (hicache != NULL) {
        (void)HAL_ICACHE_Invalidate(hicache);
    }
}

bool hat_boot_meta_get_u8(uint16_t key, uint8_t *out, void *user)
{
    (void)user;
    return stm32_eep_get_u8(STM32_EEP_NS_BOOT, key, out);
}

bool hat_boot_meta_put_u8(uint16_t key, uint8_t value, void *user)
{
    (void)user;
    return stm32_eep_put_u8(STM32_EEP_NS_BOOT, key, value);
}

bool hat_boot_meta_get_u32(uint16_t key, uint32_t *out, void *user)
{
    (void)user;
    uint16_t actual = 0u;
    return stm32_eep_get(STM32_EEP_NS_BOOT, key, out, sizeof(*out), &actual) &&
           actual == sizeof(*out);
}

bool hat_boot_meta_put_u32(uint16_t key, uint32_t value, void *user)
{
    (void)user;
    return stm32_eep_put(STM32_EEP_NS_BOOT, key, &value, sizeof(value));
}
