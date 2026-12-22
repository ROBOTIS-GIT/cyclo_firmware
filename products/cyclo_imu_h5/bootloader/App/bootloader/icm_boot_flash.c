#include "icm_boot_flash.h"
#include "bootloader_entry.h"

#include <string.h>

#include "main.h"
#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

#define ICM_FLASH_BANK_SIZE (ICM_FLASH_SIZE / 2u)
#define STATIC_ASSERT(cond, name) typedef char static_assert_##name[(cond) ? 1 : -1]

_Static_assert(ICM_RAM_BASE + ICM_RAM_SIZE == BL_ENTRY_REQUEST_ADDR_H5,
               "retained boot request must immediately follow application RAM");

STATIC_ASSERT((ICM_APP_BASE % ICM_FLASH_ERASE_UNIT) == 0u, app_base_erase_aligned);
STATIC_ASSERT((ICM_APP_MAX_SIZE % ICM_FLASH_ERASE_UNIT) == 0u, app_size_erase_aligned);
STATIC_ASSERT(ICM_FLASH_ERASE_UNIT == 8192u, erase_unit_matches_sector);
STATIC_ASSERT(ICM_FLASH_PROGRAM_UNIT == 16u, program_unit_matches_quadword);
STATIC_ASSERT(ICM_APP_END == (ICM_FLASH_BASE + ICM_FLASH_BANK_SIZE), app_ends_at_bank1);
STATIC_ASSERT(ICM_EEPROM_AREA0_BASE >= (ICM_FLASH_BASE + ICM_FLASH_BANK_SIZE), eeprom_in_bank2);

static bool is_app_range(uint32_t address, uint32_t length)
{
    return address >= ICM_APP_BASE && length <= ICM_APP_MAX_SIZE &&
           address <= ICM_APP_END && length <= ICM_APP_END - address;
}

static bool is_eeprom_range(uint32_t address, uint32_t length)
{
    const uint32_t eep_end = ICM_EEPROM_AREA1_BASE + ICM_EEPROM_AREA_SIZE;
    return address >= ICM_EEPROM_AREA0_BASE && address <= eep_end &&
           length <= (2u * ICM_EEPROM_AREA_SIZE) && length <= eep_end - address;
}

static bool erase_range(uint32_t address, uint32_t length, bool allow_app, bool allow_eeprom)
{
    const uint32_t flash_offset = address - ICM_FLASH_BASE;
    if ((address % ICM_FLASH_ERASE_UNIT) != 0u ||
        (length % ICM_FLASH_ERASE_UNIT) != 0u ||
        length == 0u) {
        return false;
    }
    if (!((allow_app && is_app_range(address, length)) ||
          (allow_eeprom && is_eeprom_range(address, length)))) {
        return false;
    }

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0u;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = flash_offset < ICM_FLASH_BANK_SIZE ? FLASH_BANK_1 : FLASH_BANK_2;
    erase.Sector = (flash_offset % ICM_FLASH_BANK_SIZE) / ICM_FLASH_ERASE_UNIT;
    erase.NbSectors = length / ICM_FLASH_ERASE_UNIT;

    const bool cache_enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    if (HAL_FLASH_Unlock() != HAL_OK) {
        if (cache_enabled) LL_ICACHE_Enable();
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    HAL_StatusTypeDef rc = HAL_FLASHEx_Erase(&erase, &error);
    HAL_FLASH_Lock();
    if (cache_enabled) LL_ICACHE_Enable();

    return rc == HAL_OK;
}

static bool eep_erase(uintptr_t address, uint32_t length)
{
    return erase_range((uint32_t)address, length, false, true);
}

static bool eep_program(uintptr_t address, const void *data, uint32_t length)
{
    return icm_boot_program((uint32_t)address, data, length, NULL);
}

static void eep_invalidate_cache(uintptr_t address, uint32_t length)
{
    icm_boot_invalidate_cache((uint32_t)address, length, NULL);
}

bool icm_boot_flash_init(void)
{
    const stm32_eep_config_t cfg = {
        .area0_base = ICM_EEPROM_AREA0_BASE,
        .area0_size = ICM_EEPROM_AREA_SIZE,
        .area1_base = ICM_EEPROM_AREA1_BASE,
        .area1_size = ICM_EEPROM_AREA_SIZE,
        .flash_program_unit = ICM_FLASH_PROGRAM_UNIT,
        .erase = eep_erase,
        .program = eep_program,
        .invalidate_cache = eep_invalidate_cache,
    };

    return stm32_eep_init(&cfg);
}

bool icm_boot_erase(uint32_t address, uint32_t length, void *user)
{
    (void)user;
    return erase_range(address, length, true, false);
}

bool icm_boot_program(uint32_t address, const void *data, uint32_t length, void *user)
{
    (void)user;
    if (data == NULL || length == 0u || ((address % ICM_FLASH_PROGRAM_UNIT) != 0u) ||
        ((length % ICM_FLASH_PROGRAM_UNIT) != 0u) ||
        !((is_app_range(address, length)) || is_eeprom_range(address, length))) {
        return false;
    }

    const uint8_t *src = (const uint8_t *)data;
    HAL_StatusTypeDef rc = HAL_OK;

    const bool cache_enabled = LL_ICACHE_IsEnabled() != 0u;
    LL_ICACHE_Disable();
    if (HAL_FLASH_Unlock() != HAL_OK) {
        if (cache_enabled) LL_ICACHE_Enable();
        return false;
    }
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    for (uint32_t offset = 0u; offset < length && rc == HAL_OK; offset += ICM_FLASH_PROGRAM_UNIT) {
        uint32_t quadword[4] __attribute__((aligned(16)));
        memcpy(quadword, src + offset, sizeof(quadword));
        rc = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD,
                               address + offset,
                               (uint32_t)(uintptr_t)quadword);
    }
    HAL_FLASH_Lock();
    if (cache_enabled) LL_ICACHE_Enable();
    return rc == HAL_OK;
}

bool icm_boot_read(uint32_t address, void *out, uint32_t length, void *user)
{
    (void)user;
    if (out == NULL || (!is_app_range(address, length) && !is_eeprom_range(address, length))) {
        return false;
    }
    memcpy(out, (const void *)(uintptr_t)address, length);
    return true;
}

void icm_boot_invalidate_cache(uint32_t address, uint32_t length, void *user)
{
    (void)address;
    (void)length;
    (void)user;
    LL_ICACHE_Invalidate();
}

bool icm_boot_meta_get_u8(uint16_t key, uint8_t *out, void *user)
{
    (void)user;
    return stm32_eep_get_u8(STM32_EEP_NS_BOOT, key, out);
}

bool icm_boot_meta_put_u8(uint16_t key, uint8_t value, void *user)
{
    (void)user;
    return stm32_eep_put_u8(STM32_EEP_NS_BOOT, key, value);
}

bool icm_boot_meta_get_u32(uint16_t key, uint32_t *out, void *user)
{
    (void)user;
    uint16_t actual = 0u;
    return stm32_eep_get(STM32_EEP_NS_BOOT, key, out, sizeof(*out), &actual) &&
           actual == sizeof(*out);
}

bool icm_boot_meta_put_u32(uint16_t key, uint32_t value, void *user)
{
    (void)user;
    return stm32_eep_put(STM32_EEP_NS_BOOT, key, &value, sizeof(value));
}
