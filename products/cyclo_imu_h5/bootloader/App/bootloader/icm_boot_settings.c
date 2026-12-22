#include "icm_boot_settings.h"

#include "stm32_eeprom.h"

static icm_boot_settings_selection_t recovery_selection(
    icm_boot_settings_source_t source)
{
    icm_boot_settings_selection_t selection;

    selection.force_recovery = true;
    selection.source = source;
    selection.generation = 0u;
    return selection;
}

static bool settings_equal(const stm32_eep_dxl_settings_t *left,
                           const stm32_eep_dxl_settings_t *right)
{
    return left->id == right->id &&
           left->baud_rate == right->baud_rate &&
           left->return_delay == right->return_delay &&
           left->status_return_level == right->status_return_level;
}

icm_boot_settings_selection_t icm_boot_settings_load(bool storage_ready)
{
    icm_boot_settings_selection_t selection;
    stm32_eep_dxl_settings_t settings;
    stm32_eep_dxl_settings_result_t result;
    uint32_t generation = 0u;

    if (!storage_ready) {
        return recovery_selection(ICM_BOOT_SETTINGS_SOURCE_STORAGE_RECOVERY);
    }

    result = stm32_eep_dxl_settings_load_or_legacy(&settings, &generation);
    switch (result) {
    case STM32_EEP_DXL_SETTINGS_RESULT_LOADED:
        if (settings.id > STM32_EEP_DXL_MAX_ID || generation == 0u) {
            return recovery_selection(ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY);
        }
        selection.force_recovery = false;
        selection.source = ICM_BOOT_SETTINGS_SOURCE_TRANSACTIONAL;
        selection.generation = generation;
        return selection;

    case STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED:
        if (settings.id > STM32_EEP_DXL_MAX_ID || generation == 0u) {
            return recovery_selection(ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY);
        }
        {
            const stm32_eep_dxl_settings_t authoritative = settings;
            uint32_t repaired_generation = generation;
            stm32_eep_dxl_settings_result_t repair_result =
                stm32_eep_dxl_settings_commit(&authoritative,
                                              &repaired_generation);

            /*
             * WRITE_FAILED/READBACK_FAILED are outcome-ambiguous: a complete
             * commit may have reached flash before the callback reported the
             * failure.  Always reload instead of rolling back by assumption.
             */
            (void)repair_result;
            result = stm32_eep_dxl_settings_load_or_legacy(&settings,
                                                           &generation);
            if (result != STM32_EEP_DXL_SETTINGS_RESULT_LOADED ||
                generation == 0u ||
                !settings_equal(&settings, &authoritative)) {
                return recovery_selection(
                    ICM_BOOT_SETTINGS_SOURCE_RECOVERY_REPAIR_FAILED);
            }

            selection.force_recovery = false;
            selection.source = ICM_BOOT_SETTINGS_SOURCE_RECOVERED_REPAIRED;
            selection.generation = generation;
            return selection;
        }

    case STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED:
        if (settings.id > STM32_EEP_DXL_MAX_ID) {
            return recovery_selection(ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY);
        }
        selection.force_recovery = false;
        selection.source = ICM_BOOT_SETTINGS_SOURCE_LEGACY;
        selection.generation = 0u;
        return selection;

    case STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND:
        selection.force_recovery = false;
        selection.source = ICM_BOOT_SETTINGS_SOURCE_EMPTY_DEFAULT;
        selection.generation = 0u;
        return selection;

    case STM32_EEP_DXL_SETTINGS_RESULT_INVALID:
    case STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED:
    case STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED:
    case STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED:
    case STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED:
    default:
        return recovery_selection(ICM_BOOT_SETTINGS_SOURCE_INVALID_RECOVERY);
    }
}
