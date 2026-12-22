#include "icm_boot_settings.h"

#include "stm32_eeprom.h"

#include <assert.h>
#include <stdio.h>

static stm32_eep_dxl_settings_result_t fake_result;
static stm32_eep_dxl_settings_result_t fake_reload_result;
static stm32_eep_dxl_settings_t fake_settings;
static stm32_eep_dxl_settings_t fake_reload_settings;
static uint32_t fake_generation;
static uint32_t fake_reload_generation;
static uint32_t fake_load_calls;
static stm32_eep_dxl_settings_result_t fake_commit_result;
static uint32_t fake_commit_generation;
static uint32_t fake_commit_calls;

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load_or_legacy(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out)
{
    fake_load_calls++;
    if (fake_load_calls == 1u) {
        *out = fake_settings;
        if (generation_out != NULL) {
            *generation_out = fake_generation;
        }
        return fake_result;
    }

    *out = fake_reload_settings;
    if (generation_out != NULL) {
        *generation_out = fake_reload_generation;
    }
    return fake_reload_result;
}

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_commit(
    const stm32_eep_dxl_settings_t *settings,
    uint32_t *generation_out)
{
    assert(settings != NULL);
    fake_commit_calls++;
    if (generation_out != NULL) {
        *generation_out = fake_commit_generation;
    }
    return fake_commit_result;
}

static void set_fake(stm32_eep_dxl_settings_result_t result,
                     uint8_t id,
                     uint32_t generation)
{
    fake_result = result;
    fake_settings.id = id;
    fake_settings.baud_rate = 8u;
    fake_settings.return_delay = 0u;
    fake_settings.status_return_level = 2u;
    fake_generation = generation;
    fake_reload_result = result;
    fake_reload_settings = fake_settings;
    fake_reload_generation = generation;
    fake_load_calls = 0u;
    fake_commit_result = STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED;
    fake_commit_generation = generation + 1u;
    fake_commit_calls = 0u;
}

static void set_fake_reload(stm32_eep_dxl_settings_result_t result,
                            uint8_t id,
                            uint32_t generation)
{
    fake_reload_result = result;
    fake_reload_settings = fake_settings;
    fake_reload_settings.id = id;
    fake_reload_generation = generation;
}

static void test_storage_failure_forces_invariant_recovery(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 202u, 7u);
    selection = icm_boot_settings_load(false);
    assert(fake_load_calls == 0u);
    assert(selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_STORAGE_RECOVERY);
    assert(selection.generation == 0u);
    assert(ICM_BOOT_RECOVERY_UART_BAUD == 115200u);
}

static void test_transactional_settings_allow_boot(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 202u, 7u);
    selection = icm_boot_settings_load(true);
    assert(fake_load_calls == 1u);
    assert(!selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_TRANSACTIONAL);
    assert(selection.generation == 7u);
}

static void test_legacy_settings_allow_boot(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED, 42u, 99u);
    selection = icm_boot_settings_load(true);
    assert(!selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_LEGACY);
    assert(selection.generation == 0u);
}

static void test_empty_storage_uses_default_without_false_fault(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND, 99u, 99u);
    selection = icm_boot_settings_load(true);
    assert(!selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_EMPTY_DEFAULT);
    assert(selection.generation == 0u);
}

static void test_recovered_pair_is_repaired_before_app_boot(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED, 202u, 11u);
    set_fake_reload(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 202u, 12u);
    selection = icm_boot_settings_load(true);
    assert(!selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_RECOVERED_REPAIRED);
    assert(selection.generation == 12u);
    assert(fake_load_calls == 2u);
    assert(fake_commit_calls == 1u);
}

static void test_ambiguous_repair_result_is_reloaded_not_rolled_back(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED, 202u, 11u);
    fake_commit_result = STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED;
    set_fake_reload(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 202u, 12u);
    selection = icm_boot_settings_load(true);
    assert(!selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_RECOVERED_REPAIRED);
    assert(selection.generation == 12u);
}

static void test_failed_repair_forces_fixed_recovery_endpoint(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED, 202u, 11u);
    fake_commit_result = STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED;
    set_fake_reload(STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED, 202u, 11u);
    selection = icm_boot_settings_load(true);
    assert(selection.force_recovery);
    assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_RECOVERY_REPAIR_FAILED);
    assert(selection.generation == 0u);
}

static void test_invalid_or_impossible_result_forces_default_recovery(void)
{
    const stm32_eep_dxl_settings_result_t invalid_results[] = {
        STM32_EEP_DXL_SETTINGS_RESULT_INVALID,
        STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED,
        STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED,
        STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED,
        STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED,
    };

    for (size_t i = 0u; i < sizeof(invalid_results) / sizeof(invalid_results[0]); i++) {
        icm_boot_settings_selection_t selection;

        set_fake(invalid_results[i], 202u, 7u);
        selection = icm_boot_settings_load(true);
        assert(selection.force_recovery);
        assert(selection.source == ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY);
        assert(selection.generation == 0u);
    }
}

static void test_defensive_id_and_generation_checks(void)
{
    icm_boot_settings_selection_t selection;

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 253u, 7u);
    selection = icm_boot_settings_load(true);
    assert(selection.force_recovery);

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LOADED, 202u, 0u);
    selection = icm_boot_settings_load(true);
    assert(selection.force_recovery);

    set_fake(STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED, 253u, 0u);
    selection = icm_boot_settings_load(true);
    assert(selection.force_recovery);
}

int main(void)
{
    test_storage_failure_forces_invariant_recovery();
    test_transactional_settings_allow_boot();
    test_legacy_settings_allow_boot();
    test_empty_storage_uses_default_without_false_fault();
    test_recovered_pair_is_repaired_before_app_boot();
    test_ambiguous_repair_result_is_reloaded_not_rolled_back();
    test_failed_repair_forces_fixed_recovery_endpoint();
    test_invalid_or_impossible_result_forces_default_recovery();
    test_defensive_id_and_generation_checks();
    puts("icm boot settings tests passed");
    return 0;
}
