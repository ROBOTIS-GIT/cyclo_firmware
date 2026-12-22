#include "icm_boot_settings.h"

#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define TEST_AREA_SIZE     512u
#define TEST_PROGRAM_UNIT  16u

static uint8_t area0[TEST_AREA_SIZE] __attribute__((aligned(TEST_PROGRAM_UNIT)));
static uint8_t area1[TEST_AREA_SIZE] __attribute__((aligned(TEST_PROGRAM_UNIT)));
static uint32_t program_calls;
static uint32_t fail_program_call;

static bool test_erase(uintptr_t address, uint32_t length)
{
    memset((void *)address, 0xff, length);
    return true;
}

static bool test_program(uintptr_t address, const void *data, uint32_t length)
{
    uint8_t *dst = (uint8_t *)address;
    const uint8_t *src = (const uint8_t *)data;

    assert((address % TEST_PROGRAM_UNIT) == 0u);
    assert((length % TEST_PROGRAM_UNIT) == 0u);
    program_calls++;
    if (fail_program_call == program_calls) {
        return false;
    }
    for (uint32_t i = 0u; i < length; i++) {
        assert((dst[i] & src[i]) == src[i]);
        dst[i] = (uint8_t)(dst[i] & src[i]);
    }
    return true;
}

static bool init_storage(void)
{
    const stm32_eep_config_t config = {
        .area0_base = (uintptr_t)area0,
        .area0_size = sizeof(area0),
        .area1_base = (uintptr_t)area1,
        .area1_size = sizeof(area1),
        .flash_program_unit = TEST_PROGRAM_UNIT,
        .erase = test_erase,
        .program = test_program,
        .invalidate_cache = NULL,
    };

    return stm32_eep_init(&config);
}

static void reset_storage(void)
{
    memset(area0, 0xff, sizeof(area0));
    memset(area1, 0xff, sizeof(area1));
    program_calls = 0u;
    fail_program_call = 0u;
    assert(init_storage());
    program_calls = 0u;
}

static void test_empty_and_legacy_storage(void)
{
    icm_boot_settings_selection_t selection;

    reset_storage();
    selection = icm_boot_settings_load(true);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_EMPTY_DEFAULT);
    assert(!selection.force_recovery);

    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            42u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_BAUD_RATE,
                            8u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_RETURN_DELAY,
                            0u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_STATUS_RETURN_LEVEL,
                            2u));
    selection = icm_boot_settings_load(true);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_LEGACY);
    assert(!selection.force_recovery);
}

static void test_transactional_storage_overrides_legacy(void)
{
    const stm32_eep_dxl_settings_t settings = { 202u, 8u, 0u, 2u };
    icm_boot_settings_selection_t selection;
    uint32_t generation = 0u;

    reset_storage();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            42u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_BAUD_RATE,
                            8u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_RETURN_DELAY,
                            0u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_STATUS_RETURN_LEVEL,
                            2u));
    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);

    selection = icm_boot_settings_load(true);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_TRANSACTIONAL);
    assert(selection.generation == 1u);
    assert(!selection.force_recovery);
}

static void test_corrupt_storage_uses_fixed_recovery_endpoint(void)
{
    icm_boot_settings_selection_t selection;

    reset_storage();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            42u));
    area0[0u] = 0u;
    assert(!init_storage());

    selection = icm_boot_settings_load(false);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_STORAGE_RECOVERY);
    assert(selection.force_recovery);
    assert(ICM_BOOT_RECOVERY_UART_BAUD == 115200u);
}

static void test_recovered_transaction_is_scrubbed_before_boot(void)
{
    const stm32_eep_dxl_settings_t committed = { 42u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t interrupted = { 202u, 7u, 4u, 1u };
    stm32_eep_dxl_settings_t loaded;
    icm_boot_settings_selection_t selection;
    uint32_t generation = 0u;

    reset_storage();
    assert(stm32_eep_dxl_settings_commit(&committed, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);

    program_calls = 0u;
    fail_program_call = 2u;
    assert(stm32_eep_dxl_settings_commit(&interrupted, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);

    fail_program_call = 0u;
    selection = icm_boot_settings_load(true);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_RECOVERED_REPAIRED);
    assert(selection.generation == 2u);
    assert(!selection.force_recovery);
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 2u);
    assert(loaded.id == committed.id);
    assert(loaded.baud_rate == committed.baud_rate);
    assert(loaded.return_delay == committed.return_delay);
    assert(loaded.status_return_level == committed.status_return_level);
}

int main(void)
{
    test_empty_and_legacy_storage();
    test_transactional_storage_overrides_legacy();
    test_corrupt_storage_uses_fixed_recovery_endpoint();
    test_recovered_transaction_is_scrubbed_before_boot();
    puts("icm boot settings EEPROM integration tests passed");
    return 0;
}
