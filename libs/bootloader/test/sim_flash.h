/* Shared RAM-backed flash and EEPROM fixture. */
#ifndef BL_TEST_SIM_FLASH_H
#define BL_TEST_SIM_FLASH_H
#include "bootloader.h"
#include <string.h>

#define SIM_APP_BASE 0x08020000u
#ifndef SIM_FLASH_SIZE
#define SIM_FLASH_SIZE 0x00028000u
#endif
#define SIM_ERASE_UNIT 0x00002000u

static uint8_t flash_mem[SIM_FLASH_SIZE];
static uint8_t meta_u8[16];
static uint32_t meta_u32[16];
static uint32_t erase_call_count;
static uint32_t erase_last_address;
static uint32_t erase_last_length;
static bool erase_result;
static uint32_t meta_put_u8_call_count;
static uint32_t meta_put_u32_call_count;
static bool meta_put_u8_result;
static bool meta_put_u32_result;
static uint32_t meta_put_u8_fail_on_call;
static uint32_t meta_put_u32_fail_on_call;
static bool sim_read(uint32_t address, void *out, uint32_t length, void *user)
{
    (void)user;
    if (address < SIM_APP_BASE || (address - SIM_APP_BASE + length) > SIM_FLASH_SIZE) {
        return false;
    }
    memcpy(out, &flash_mem[address - SIM_APP_BASE], length);
    return true;
}

static bool sim_erase(uint32_t address, uint32_t length, void *user)
{
    (void)user;
    erase_call_count++;
    erase_last_address = address;
    erase_last_length = length;
    if (!erase_result ||
        address != SIM_APP_BASE ||
        length == 0u ||
        (length % SIM_ERASE_UNIT) != 0u ||
        length > SIM_FLASH_SIZE) {
        return false;
    }
    memset(flash_mem, 0xff, length);
    return true;
}

static bool sim_program(uint32_t address, const void *data, uint32_t length, void *user)
{
    (void)user;
    if (address < SIM_APP_BASE || (address - SIM_APP_BASE + length) > SIM_FLASH_SIZE) {
        return false;
    }
    memcpy(&flash_mem[address - SIM_APP_BASE], data, length);
    return true;
}

static bool sim_meta_get_u8(uint16_t key, uint8_t *out, void *user)
{
    (void)user;
    if (key >= 16u) {
        return false;
    }
    *out = meta_u8[key];
    return true;
}

static bool sim_meta_put_u8(uint16_t key, uint8_t value, void *user)
{
    (void)user;
    meta_put_u8_call_count++;
    if (!meta_put_u8_result ||
        (meta_put_u8_fail_on_call != 0u &&
         meta_put_u8_call_count == meta_put_u8_fail_on_call) ||
        key >= 16u) {
        return false;
    }
    meta_u8[key] = value;
    return true;
}

static bool sim_meta_get_u32(uint16_t key, uint32_t *out, void *user)
{
    (void)user;
    if (key >= 16u) {
        return false;
    }
    *out = meta_u32[key];
    return true;
}

static bool sim_meta_put_u32(uint16_t key, uint32_t value, void *user)
{
    (void)user;
    meta_put_u32_call_count++;
    if (!meta_put_u32_result ||
        (meta_put_u32_fail_on_call != 0u &&
         meta_put_u32_call_count == meta_put_u32_fail_on_call) ||
        key >= 16u) {
        return false;
    }
    meta_u32[key] = value;
    return true;
}

static bl_config_t make_config(void)
{
    const bl_config_t cfg = {
        .board_id = "test",
        .app_base = SIM_APP_BASE,
        .app_max_size = SIM_FLASH_SIZE,
        .app_erase_unit = SIM_ERASE_UNIT,
        .ram_base = 0x20000000u,
        .ram_size = 128u * 1024u,
        .flash_program_unit = 32,
        .preferred_chunk_size = 1024,
        .erase = sim_erase,
        .program = sim_program,
        .read = sim_read,
        .meta_get_u8 = sim_meta_get_u8,
        .meta_put_u8 = sim_meta_put_u8,
        .meta_get_u32 = sim_meta_get_u32,
        .meta_put_u32 = sim_meta_put_u32,
    };

    return cfg;
}

static void reset_sim(void)
{
    memset(meta_u8, 0, sizeof(meta_u8));
    memset(meta_u32, 0, sizeof(meta_u32));
    memset(flash_mem, 0xff, sizeof(flash_mem));
    erase_call_count = 0u;
    erase_last_address = 0u;
    erase_last_length = 0u;
    erase_result = true;
    meta_put_u8_call_count = 0u;
    meta_put_u32_call_count = 0u;
    meta_put_u8_result = true;
    meta_put_u32_result = true;
    meta_put_u8_fail_on_call = 0u;
    meta_put_u32_fail_on_call = 0u;
}

static void make_ctx_with_config(bl_context_t *ctx, const bl_config_t *cfg)
{
    reset_sim();
    bl_init(ctx, cfg);
}

#endif
