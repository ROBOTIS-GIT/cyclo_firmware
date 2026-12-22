/* SPDX-License-Identifier: Apache-2.0
 * Verify SWD metadata using the production EEPROM parser and boot decision. */
#include <assert.h>
#include <stdio.h>
#define SIM_FLASH_SIZE (384u * 1024u)
#include "sim_flash.h"
#include "dynamixel_hub_boot_flash.h"
#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

static _Alignas(16) uint8_t areas[2][DYNAMIXEL_HUB_EEPROM_AREA_SIZE];

static bool read_u8(uint16_t key, uint8_t *out, void *user)
{
    return stm32_eep_get_u8(STM32_EEP_NS_BOOT, key, out);
}

static bool read_u32(uint16_t key, uint32_t *out, void *user)
{
    uint16_t length = 0;
    return stm32_eep_get(STM32_EEP_NS_BOOT, key, out, sizeof(*out), &length)
        && length == sizeof(*out);
}

static bool no_erase(uintptr_t address, uint32_t size)
{
    assert(false);
    return false;
}

static bool no_program(uintptr_t address, const void *data, uint32_t size)
{
    assert(false);
    return false;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    bl_config_t cfg = make_config();
    cfg.ram_size = DYNAMIXEL_HUB_RAM_SIZE;
    cfg.flash_program_unit = 16;
    cfg.meta_get_u8 = read_u8;
    cfg.meta_get_u32 = read_u32;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    FILE *app = fopen(argv[1], "rb");
    assert(app);
    size_t length = fread(flash_mem, 1, sizeof(flash_mem), app);
    assert(!ferror(app) && getc(app) == EOF);
    fclose(app);
    memset(areas, 0xff, sizeof(areas));
    const stm32_eep_config_t eeprom = {
        .area0_base = (uintptr_t)areas[0], .area0_size = sizeof(areas[0]),
        .area1_base = (uintptr_t)areas[1], .area1_size = sizeof(areas[1]),
        .flash_program_unit = 16, .erase = no_erase, .program = no_program,
    };
    assert(fread(areas[0], 1, sizeof(areas[0]), stdin) == 16 + 6 * 32);
    assert(stm32_eep_init(&eeprom));
    assert(bl_app_metadata_valid(&ctx) && ctx.expected_size == length);
    flash_mem[length - 1] ^= 1;
    assert(!bl_app_metadata_valid(&ctx));
    flash_mem[length - 1] ^= 1;
    memset(&areas[0][16 + 5 * 32], 0xff, 32);
    assert(stm32_eep_init(&eeprom) && !bl_app_metadata_valid(&ctx));
    puts("H5 SWD metadata: EEPROM and boot checks passed, corruption and missing valid flag rejected");
    return 0;
}
