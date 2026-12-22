#include "stm32_eeprom_port.h"

#include <string.h>

#include "flash.h"
#include "dcache.h"
#include "stm32_eeprom.h"

#define DYNAMIXEL_HUB_EEPROM_AREA0_BASE     0x080e0000u
#define DYNAMIXEL_HUB_EEPROM_AREA_SIZE      (64u * 1024u)
#define DYNAMIXEL_HUB_EEPROM_AREA1_BASE     (DYNAMIXEL_HUB_EEPROM_AREA0_BASE + DYNAMIXEL_HUB_EEPROM_AREA_SIZE)
#define DYNAMIXEL_HUB_EEPROM_PROGRAM_UNIT   16u
#define DYNAMIXEL_HUB_FLASH_BASE            0x08000000u
#define DYNAMIXEL_HUB_FLASH_SECTOR_SIZE     0x2000u

static void dynamixel_hub_dcache_invalidate_range(uintptr_t address, uint32_t length)
{
    DYNAMIXEL_HUB_DCache_OpRangeOrReset(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                                        (const void *)address, length);
}

static void dynamixel_hub_eep_invalidate_cache(uintptr_t address, uint32_t length)
{
    dynamixel_hub_dcache_invalidate_range(address, length);
    if (LL_ICACHE_IsEnabled() != 0u) {
        LL_ICACHE_Invalidate();
    }
}

static bool dynamixel_hub_eep_erase(uintptr_t address, uint32_t length)
{
    if ((address < DYNAMIXEL_HUB_EEPROM_AREA0_BASE) ||
        ((address + length) > (DYNAMIXEL_HUB_EEPROM_AREA1_BASE + DYNAMIXEL_HUB_EEPROM_AREA_SIZE)) ||
        ((address % DYNAMIXEL_HUB_FLASH_SECTOR_SIZE) != 0u) ||
        ((length % DYNAMIXEL_HUB_FLASH_SECTOR_SIZE) != 0u)) {
        return false;
    }

    return FLASH_EraseSectors((uint32_t)((address - DYNAMIXEL_HUB_FLASH_BASE) / DYNAMIXEL_HUB_FLASH_SECTOR_SIZE),
                              length / DYNAMIXEL_HUB_FLASH_SECTOR_SIZE) != 0u;
}

static bool dynamixel_hub_eep_program(uintptr_t address, const void *data, uint32_t length)
{
    const uint8_t *src = (const uint8_t *)data;

    if (((address % DYNAMIXEL_HUB_EEPROM_PROGRAM_UNIT) != 0u) ||
        ((length % DYNAMIXEL_HUB_EEPROM_PROGRAM_UNIT) != 0u)) {
        return false;
    }

    for (uint32_t offset = 0u; offset < length; offset += DYNAMIXEL_HUB_EEPROM_PROGRAM_UNIT) {
        U_FLASH_DATA unit;

        memcpy(unit.pucByte, src + offset, sizeof(unit.pucByte));
        if (ucFlash_WriteHWord((uint32_t)(address + offset), unit) == 0u) {
            return false;
        }
        dynamixel_hub_eep_invalidate_cache(address + offset, sizeof(unit.pucByte));
        if (memcmp((const void *)(address + offset), unit.pucByte, sizeof(unit.pucByte)) != 0) {
            return false;
        }
    }

    return true;
}

bool STM32_EEPROM_Port_Init(void)
{
    const stm32_eep_config_t cfg = {
        .area0_base = DYNAMIXEL_HUB_EEPROM_AREA0_BASE,
        .area0_size = DYNAMIXEL_HUB_EEPROM_AREA_SIZE,
        .area1_base = DYNAMIXEL_HUB_EEPROM_AREA1_BASE,
        .area1_size = DYNAMIXEL_HUB_EEPROM_AREA_SIZE,
        .flash_program_unit = DYNAMIXEL_HUB_EEPROM_PROGRAM_UNIT,
        .erase = dynamixel_hub_eep_erase,
        .program = dynamixel_hub_eep_program,
        .invalidate_cache = dynamixel_hub_eep_invalidate_cache,
    };

    return stm32_eep_init(&cfg);
}
