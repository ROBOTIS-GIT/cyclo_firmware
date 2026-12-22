// SPDX-License-Identifier: Apache-2.0
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "hub_settings.h"
#include "stm32_eeprom.h"
#include "cyclo_persist_runtime.h"

static _Alignas(16) uint8_t flash[2][4096];
static unsigned writes;
static unsigned fail_at;
static bool fail_after_program;
static bool erase(uintptr_t addr, uint32_t size)
{
    memset((void *)addr, 255, size);
    return true;
}
static bool program(uintptr_t addr, const void *data, uint32_t size)
{
    ++writes;
    if (writes == fail_at) {
        memcpy((void *)addr, data, size / 2u);
        return false;
    }
    memcpy((void *)addr, data, size);
    return !fail_after_program;
}
bool STM32_EEPROM_Port_Init(void)
{
    const stm32_eep_config_t cfg = {
        .area0_base=(uintptr_t)flash[0], .area1_base=(uintptr_t)flash[1],
        .area0_size=4096, .area1_size=4096, .flash_program_unit=16,
        .erase=erase, .program=program
    };
    return stm32_eep_init(&cfg);
}
int main(void)
{
    memset(flash, 255, sizeof(flash));
    hub_settings_init();
    const unsigned initial = writes;
    const uint8_t bad[] = {42, 9};
    assert(!hub_settings_write(7, bad, 2) && !hub_settings_write(8, bad, 1));
    assert(!hub_settings_write(7, (uint8_t[]){253}, 1) && !hub_settings_write(9, (uint8_t[]){255}, 1));
    assert(!hub_settings_write(19, bad, 1) && !hub_settings_write(34, bad, 1));
    assert(!hub_settings_write(59, bad, 2) && !hub_settings_write(65535, bad, 1));
    assert(!hub_settings_write(40, bad, 1) && !hub_settings_write(41, bad, 1));
    assert(!hub_settings_write(6, bad, 1) && !hub_settings_write(7, bad, 0));
    assert(writes == initial && hub_settings[7] == 1);
    fail_after_program = true;
    assert(hub_settings_write(20, (uint8_t[]){10}, 1));
    fail_after_program = false;
    assert(hub_settings[20] == 10);
    assert(hub_settings_write(20, (uint8_t[]){192}, 1));
    hub_settings_init();
    assert(hub_settings[20] == 192);
    const uint8_t ip[] = {10, 20, 30, 40};
    assert(hub_settings_write(20, ip, 4) && hub_settings_write(40, (uint8_t[]){255,255}, 2));
    hub_settings_init();
    assert(!memcmp(&hub_settings[20], ip, 4) && hub_settings[40]==255 && hub_settings[41]==255);
    const unsigned stable = writes;
    assert(hub_settings_write(20, ip, 4) && writes == stable);
    fail_at = writes + 1;
    assert(!hub_settings_write(20, (uint8_t[]){5,6,7,8}, 4));
    assert(!memcmp(&hub_settings[20], ip, 4));
    fail_at = 0;
    hub_settings_init();
    assert(!memcmp(&hub_settings[20], ip, 4));
    assert(hub_settings_write(7, (uint8_t[]){42,3,0}, 3));
    hub_settings_init();
    assert(!memcmp(hub_settings+7, (uint8_t[]){42,3,0}, 3));
    const unsigned unchanged = writes;
    assert(hub_settings_write(7, (uint8_t[]){42,3,0}, 3));
    assert(hub_settings_write(32, (uint8_t[]){9,9}, 2));
    assert(writes == unchanged);
    hub_settings_init();
    assert(hub_settings[32] == 0);
    fail_at = writes + 2;
    assert(!hub_settings_write(7, (uint8_t[]){11,6,1}, 3));
    hub_settings_init();
    assert(!memcmp(hub_settings+7, (uint8_t[]){42,3,0}, 3));

    /* Interrupt every program operation in a mixed factory reset. */
    uint8_t saved[sizeof(flash)], before[HUB_SETTINGS_SIZE], after[HUB_SETTINGS_SIZE];
    memcpy(saved, flash, sizeof(saved));
    memcpy(before, hub_settings, sizeof(before));
    const unsigned start = writes;
    assert(hub_settings_prepare_reset(true, true));
    const unsigned steps = writes - start;
    assert(steps > 1 && !memcmp(before, hub_settings, sizeof(before)));
    hub_settings_apply_reset();
    memcpy(after, hub_settings, sizeof(after));
    assert(!memcmp(after+7, (uint8_t[]){42,3,250}, 3));
    assert(after[20] == 192 && after[40] == 137 && after[41] == 19);
    for (unsigned i = 1; i <= steps; ++i) {
        memcpy(flash, saved, sizeof(saved));
        hub_settings_init();
        fail_at = writes + i;
        bool ok = hub_settings_prepare_reset(true, true);
        fail_at = 0;
        assert(!memcmp(before, hub_settings, sizeof(before)));
        hub_settings_init();
        assert(!memcmp(hub_settings, ok ? after : before, sizeof(before)));
    }
    memcpy(flash, saved, sizeof(saved));
    hub_settings_init();
    assert(hub_settings_prepare_reset(true, true));
    hub_settings_apply_reset();
    hub_settings_init();
    assert(!memcmp(hub_settings, after, sizeof(after)));
    assert(hub_settings_prepare_reset(true, false));
    hub_settings_apply_reset();
    hub_settings_init();
    assert(hub_settings[7] == 42 && hub_settings[8] == 8 && hub_settings[20] == 192);
    assert(hub_settings_prepare_reset(false, false));
    hub_settings_apply_reset();
    hub_settings_init();
    assert(hub_settings[7] == 1 && hub_settings[20] == 192);
}
