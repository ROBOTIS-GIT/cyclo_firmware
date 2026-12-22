#include "icm_persist.h"
#include "icm_eeprom_keys.h"
#include "icm_board_profile.h"
#include "stm32_eeprom.h"
#include "retained_storage.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define AREA_SIZE 8192u
static _Alignas(16) uint8_t flash[4][AREA_SIZE];
static uint8_t baseline[sizeof(flash)];
static const uint8_t uid[12] = {1,2,3,4,5,6,7,8,9,10,11,12};
static unsigned programs;
static unsigned erases;
static unsigned cut_at;
static bool power_lost;

static bool erase(uintptr_t address, uint32_t length)
{
    if (power_lost) return false;
    erases++;
    assert(length == AREA_SIZE);
    assert(address == (uintptr_t)flash[0] || address == (uintptr_t)flash[1] ||
           address == (uintptr_t)flash[2] || address == (uintptr_t)flash[3]);
    memset((void *)address, 255, length);
    return true;
}

static bool program(uintptr_t address, const void *source, uint32_t length)
{
    uint8_t *dest = (uint8_t *)address;
    const uint8_t *data = source;
    if (power_lost) return false;
    assert(address % 16u == 0u && length % 16u == 0u);
    for (unsigned unit = 0u; unit < length; unit += 16u) {
        const bool cut = ++programs == cut_at;
        for (unsigned i = unit; i < unit + (cut ? 8u : 16u); ++i) {
            assert((dest[i] & data[i]) == data[i]);
            dest[i] &= data[i];
        }
        if (cut) {
            power_lost = true;
            return false;
        }
    }
    return true;
}

bool ICM_STM32_EEPROM_Port_Init(void)
{
    const stm32_eep_config_t config = {
        .area0_base = (uintptr_t)flash[0], .area0_size = AREA_SIZE,
        .area1_base = (uintptr_t)flash[1], .area1_size = AREA_SIZE,
        .flash_program_unit = 16u, .erase = erase, .program = program,
    };
    return stm32_eep_init(&config);
}

static bool retained_read_fake(uintptr_t address, void *data, uint32_t length, void *user)
{ (void)user; if (power_lost) return false; memcpy(data, (void *)address, length); return true; }
static bool retained_erase_fake(uintptr_t address, uint32_t length, void *user)
{ (void)user; return erase(address, length); }
static bool retained_program_fake(uintptr_t address, const void *data, uint32_t length, void *user)
{ (void)user; return program(address, data, length); }
retained_store_t ICM_Retained_Backup_Store(void)
{
    const retained_store_t store = {.base = (uintptr_t)flash[2], .kind = RETAINED_KIND_CALIBRATION,
        .read = retained_read_fake, .erase = retained_erase_fake, .program = retained_program_fake};
    return store;
}

static icm_persist_params_t reboot(void)
{
    icm_persist_params_t params;
    power_lost = false;
    cut_at = 0u;
    (void)icm_persist_load(&params);
    return params;
}

static icm_persist_params_t auto_reboot(const uint8_t device_uid[12])
{
    icm_persist_params_t params;
    power_lost = false;
    cut_at = 0u;
    (void)icm_persist_load_with_sensor_backup(&params, device_uid);
    return params;
}

static icm_persist_params_t calibrated(int32_t bias)
{
    icm_persist_params_t params;
    icm_persist_defaults(&params);
    params.id = 202u;
    params.gyro_cal_valid = true;
    params.gyro_cal_saved_version = 1u;
    params.gyro_bias_q20[0] = bias;
    params.accel_cal_valid = true;
    params.accel_cal_saved_version = 1u;
    params.accel_cal_pose_mask = 0x7eu;
    params.accel_bias_q20[1] = bias;
    params.mount_alignment_valid = true;
    params.mount_alignment_source = ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    params.mount_alignment_saved_version = 2u;
    params.manual_trim_valid = true;
    params.manual_trim_saved_version = 1u;
    params.manual_trim_base_source = ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    params.manual_trim_base_saved_version = 2u;
    return params;
}

static void save_active(const icm_persist_params_t *params)
{
    assert(icm_persist_save(params));
    assert(icm_persist_save_gyro_calibration(params));
    assert(icm_persist_save_accel_calibration(params));
    assert(icm_persist_save_mount_alignment(params));
    assert(icm_persist_save_manual_trim(params));
}

static void setup(void)
{
    memset(flash, 255, sizeof(flash));
    programs = cut_at = 0u;
    power_lost = false;
    (void)reboot();
    const icm_persist_params_t params = calibrated(100);
    save_active(&params);
}

static void expect_complete(const icm_persist_params_t *params, int32_t bias)
{
    assert(params->gyro_cal_valid && params->accel_cal_valid);
    assert(params->mount_alignment_valid && params->manual_trim_valid);
    assert(params->gyro_bias_q20[0] == bias && params->accel_bias_q20[1] == bias);
}

static void test_factory_reset_and_explicit_restore(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    icm_cal_backup_info_t before, after;
    assert(icm_persist_cal_backup_info(uid, &before) == ICM_CAL_BACKUP_OK);
    assert(before.components == 15u && before.firmware_version == 57u);
    icm_persist_params_t defaults;
    icm_persist_defaults(&defaults);
    assert(icm_persist_factory_reset(&defaults));
    icm_persist_params_t params = reboot();
    assert(params.id == 1u && !params.gyro_cal_valid && !params.accel_cal_valid);
    assert(!params.mount_alignment_valid && !params.manual_trim_valid);
    assert(icm_persist_cal_backup_info(uid, &after) == ICM_CAL_BACKUP_OK);
    assert(memcmp(&before, &after, sizeof(before)) == 0);
    assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_OK);
    params = reboot();
    expect_complete(&params, 100);
    assert(params.id == 1u); /* Restore never changes the communication tuple. */
    assert(icm_persist_cal_backup_clear() == ICM_CAL_BACKUP_OK);
    assert(icm_persist_cal_backup_info(uid, &after) == ICM_CAL_BACKUP_NOT_FOUND);
    params = reboot();
    expect_complete(&params, 100);
}

static void test_validation_and_durable_only(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    icm_cal_backup_info_t info;
    uint8_t wrong_uid[12] = {42};
    unsigned count = programs;
    assert(icm_persist_cal_backup_restore(wrong_uid) == ICM_CAL_BACKUP_WRONG_DEVICE);
    assert(programs == count);
    for (unsigned i = 0u; i < 20u; ++i)
        assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
    assert(programs == count); /* Status reads never write Flash. */
    uint8_t record[208];
    retained_info_t metadata;
    const retained_store_t store = ICM_Retained_Backup_Store();
    assert(retained_read(&store, record, sizeof(record), &metadata) == RETAINED_VALID);
    record[40] ^= 1u;
    assert(retained_write(&store, record, sizeof(record), false) == RETAINED_VALID);
    count = programs;
    assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_INVALID);
    assert(programs == count);
    const icm_persist_params_t params = reboot();
    expect_complete(&params, 100);
}

static void test_restore_power_cut(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    icm_persist_params_t changed = calibrated(200);
    save_active(&changed);
    memcpy(baseline, flash, sizeof(flash));
    programs = 0u;
    assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_OK);
    const unsigned total = programs;
    assert(total >= 6u);
    for (unsigned cut = 1u; cut <= total; ++cut) {
        memcpy(flash, baseline, sizeof(flash));
        (void)reboot();
        programs = 0u;
        cut_at = cut;
        assert(icm_persist_cal_backup_restore(uid) != ICM_CAL_BACKUP_OK);
        icm_persist_params_t params = auto_reboot(uid);
        icm_persist_storage_status_t status;
        icm_persist_get_storage_status(&status);
        if (status.calibration_restore_incomplete) {
            assert(!params.gyro_cal_valid && !params.accel_cal_valid);
            assert(!params.mount_alignment_valid && !params.manual_trim_valid);
            assert(!icm_persist_save_gyro_calibration(&changed));
            assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_OK);
            params = reboot();
            expect_complete(&params, 100);
        } else {
            expect_complete(&params, 200);
        }
    }
    printf("restore power-cut: %u program stages passed\n", total);
}

static void test_backup_replacement_power_cut(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    memcpy(baseline, flash, sizeof(flash));
    programs = 0u;
    assert(icm_persist_cal_backup_save(uid, 58u) == ICM_CAL_BACKUP_OK);
    const unsigned total = programs;
    for (unsigned cut = 1u; cut <= total; ++cut) {
        memcpy(flash, baseline, sizeof(flash));
        (void)reboot();
        programs = 0u;
        cut_at = cut;
        assert(icm_persist_cal_backup_save(uid, 58u) != ICM_CAL_BACKUP_OK);
        icm_persist_params_t params = reboot();
        expect_complete(&params, 100);
        icm_cal_backup_info_t info;
        assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
        assert((info.generation == 1u && info.firmware_version == 57u) ||
               (info.generation == 2u && info.firmware_version == 58u));
    }
    printf("backup replacement power-cut: %u program stages passed\n", total);
}

static void test_optional_alignment_absence_and_unready(void)
{
    setup();
    assert(icm_persist_clear_mount_alignment());
    assert(icm_persist_clear_manual_trim());
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    icm_cal_backup_info_t info;
    assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
    assert(info.components == 3u);
    const icm_persist_params_t changed = calibrated(200);
    save_active(&changed);
    assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_OK);
    icm_persist_params_t params = reboot();
    assert(params.gyro_cal_valid && params.accel_cal_valid);
    assert(params.gyro_bias_q20[0] == 100 && !params.mount_alignment_valid && !params.manual_trim_valid);
    icm_persist_defaults(&params);
    assert(icm_persist_factory_reset(&params));
    (void)reboot();
    const unsigned count = programs;
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_INVALID);
    assert(programs == count); /* Do not overwrite a good backup with empty defaults. */
    assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
}

static void test_compaction_and_dependency_validation(void)
{
    setup();
    icm_persist_params_t params = calibrated(100);
    params.mount_alignment_source = ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    params.mount_accel_cal_saved_version = params.accel_cal_saved_version;
    params.mount_accel_cal_pose_mask = params.accel_cal_pose_mask;
    memcpy(params.mount_accel_bias_q20, params.accel_bias_q20, sizeof(params.accel_bias_q20));
    memcpy(params.mount_accel_scale_q20, params.accel_scale_q20, sizeof(params.accel_scale_q20));
    params.manual_trim_base_source = ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    save_active(&params);
    for (unsigned i = 0u; i < 100u; ++i) {
        assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    }
    icm_cal_backup_info_t info;
    assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
    assert(info.generation == 100u); /* More than two areas' worth of history. */
    params.accel_bias_q20[1] = 200;
    assert(icm_persist_save_accel_calibration(&params));
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_INVALID);
    assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_OK);
    assert(info.generation == 100u);
    assert(icm_persist_cal_backup_restore(uid) == ICM_CAL_BACKUP_OK);
    params = reboot();
    expect_complete(&params, 100);
}

static void test_legacy_migration_and_clear(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 57u) == ICM_CAL_BACKUP_OK);
    const retained_store_t store = ICM_Retained_Backup_Store();
    uint8_t record[208], legacy[208];
    retained_info_t metadata;
    uint16_t size;
    assert(retained_read(&store, record, sizeof(record), &metadata) == RETAINED_VALID);
    assert(stm32_eep_put(STM32_EEP_NS_IMU_CAL_BACKUP, STM32_EEP_IMU_CAL_BACKUP, record, sizeof(record)));
    memset(flash[2], 255, 2u * AREA_SIZE);
    memcpy(baseline, flash, sizeof(flash));
    assert(icm_persist_cal_backup_migrate(uid) == ICM_CAL_BACKUP_OK);
    assert(memcmp(baseline, flash, 2u * AREA_SIZE) == 0);
    assert(stm32_eep_get(STM32_EEP_NS_IMU_CAL_BACKUP, STM32_EEP_IMU_CAL_BACKUP, legacy, sizeof(legacy), &size));
    assert(size == sizeof(record) && memcmp(record, legacy, size) == 0);
    assert(icm_persist_cal_backup_clear() == ICM_CAL_BACKUP_OK);
    (void)reboot();
    assert(icm_persist_cal_backup_migrate(uid) == ICM_CAL_BACKUP_OK);
    icm_cal_backup_info_t info;
    assert(icm_persist_cal_backup_info(uid, &info) == ICM_CAL_BACKUP_NOT_FOUND);
}

static void reset_active(void)
{
    icm_persist_params_t defaults;
    icm_persist_defaults(&defaults);
    defaults.id = 202u;
    assert(icm_persist_factory_reset(&defaults));
}

static void test_auto_load_read_only_and_active_priority(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    reset_active();
    memcpy(baseline, flash, sizeof(flash));
    const unsigned count = programs;
    const unsigned erase_count = erases;
    for (unsigned i = 0u; i < 20u; ++i) {
        const icm_persist_params_t params = auto_reboot(uid);
        assert(params.id == 202u);
        assert(params.gyro_cal_valid && params.accel_cal_valid);
        assert(params.gyro_cal_source == ICM_CAL_SOURCE_RETAINED);
        assert(params.accel_cal_source == ICM_CAL_SOURCE_RETAINED);
        assert(params.gyro_bias_q20[0] == 100 && params.accel_bias_q20[1] == 100);
        assert(!params.mount_alignment_valid && !params.manual_trim_valid);
        icm_persist_storage_status_t status;
        icm_persist_get_storage_status(&status);
        assert(!status.storage_anomaly_latched);
    }
    assert(programs == count && erases == erase_count && memcmp(baseline, flash, sizeof(flash)) == 0);
    icm_persist_params_t changed = calibrated(200);
    assert(icm_persist_save_gyro_calibration(&changed));
    icm_persist_params_t params = auto_reboot(uid);
    assert(params.gyro_bias_q20[0] == 200 && params.accel_bias_q20[1] == 100);
    assert(params.gyro_cal_source == ICM_CAL_SOURCE_ACTIVE_EEPROM);
    assert(params.accel_cal_source == ICM_CAL_SOURCE_RETAINED);
    save_active(&changed);
    params = auto_reboot(uid);
    expect_complete(&params, 200);
    assert(params.accel_cal_source == ICM_CAL_SOURCE_ACTIVE_EEPROM);
}

static void test_auto_load_explicit_clear_and_empty_backup(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    reset_active();
    (void)auto_reboot(uid);
    assert(icm_persist_clear_gyro_calibration());
    icm_persist_params_t params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && params.accel_cal_source == ICM_CAL_SOURCE_RETAINED);
    assert(icm_persist_clear_accel_calibration());
    params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid);
    reset_active();
    params = auto_reboot(uid);
    assert(params.gyro_cal_valid && params.accel_cal_valid);
    assert(icm_persist_cal_backup_clear() == ICM_CAL_BACKUP_OK);
    params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid);
    icm_persist_storage_status_t status;
    icm_persist_get_storage_status(&status);
    assert(!status.storage_anomaly_latched);
}

static void test_auto_load_rejects_invalid_state(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    reset_active();
    const unsigned count = programs;
    const uint8_t wrong_uid[12] = {42};
    icm_persist_params_t params = auto_reboot(wrong_uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid && programs == count);
    icm_persist_storage_status_t status;
    icm_persist_get_storage_status(&status);
    assert(status.storage_anomaly_latched);
    uint8_t malformed[20] = {0};
    assert(stm32_eep_put(STM32_EEP_NS_ICM, STM32_EEP_ICM_GYRO_CALIBRATION, malformed, sizeof(malformed)));
    params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.gyro_calibration_rejected && status.storage_anomaly_latched);
    reset_active();
    const uint32_t invalid_policy = 42u;
    assert(stm32_eep_put(STM32_EEP_NS_ICM, STM32_EEP_ICM_CAL_FALLBACK_BLOCK, &invalid_policy, sizeof(invalid_policy)));
    params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.storage_anomaly_latched);
    reset_active();
    const retained_store_t store = ICM_Retained_Backup_Store();
    retained_info_t metadata;
    uint8_t record[208];
    assert(retained_read(&store, record, sizeof(record), &metadata) == RETAINED_VALID);
    record[40] ^= 1u;
    assert(retained_write(&store, record, sizeof(record), false) == RETAINED_VALID);
    params = auto_reboot(uid);
    assert(!params.gyro_cal_valid && !params.accel_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.storage_anomaly_latched);
}

static void test_auto_load_edit_power_cut(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    reset_active();
    (void)auto_reboot(uid);
    memcpy(baseline, flash, sizeof(flash));
    const icm_persist_params_t changed = calibrated(200);
    programs = 0u;
    assert(icm_persist_save_gyro_calibration(&changed));
    const unsigned total = programs;
    for (unsigned cut = 1u; cut <= total; ++cut) {
        memcpy(flash, baseline, sizeof(flash));
        (void)auto_reboot(uid);
        programs = 0u; cut_at = cut;
        assert(!icm_persist_save_gyro_calibration(&changed));
        const icm_persist_params_t params = auto_reboot(uid);
        assert(params.gyro_cal_source != ICM_CAL_SOURCE_RETAINED);
        assert(!params.gyro_cal_valid || params.gyro_bias_q20[0] == 200);
    }
    printf("auto-load explicit-edit power-cut: %u program stages passed\n", total);
}

static void test_auto_load_active_alignment_dependency(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    reset_active();
    icm_persist_params_t params = auto_reboot(uid);
    params.mount_alignment_valid = true;
    params.mount_alignment_source = ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    params.mount_alignment_saved_version = 2u;
    params.mount_accel_cal_saved_version = params.accel_cal_saved_version;
    params.mount_accel_cal_pose_mask = params.accel_cal_pose_mask;
    memcpy(params.mount_accel_bias_q20, params.accel_bias_q20, sizeof(params.accel_bias_q20));
    memcpy(params.mount_accel_scale_q20, params.accel_scale_q20, sizeof(params.accel_scale_q20));
    assert(icm_persist_save_mount_alignment(&params));
    params = auto_reboot(uid);
    assert(params.accel_cal_source == ICM_CAL_SOURCE_RETAINED && params.mount_alignment_valid);
    icm_persist_storage_status_t status;
    icm_persist_get_storage_status(&status);
    assert(!status.mount_alignment_dependency_mismatch);
}

static void test_auto_load_factory_reset_power_cut(void)
{
    setup();
    assert(icm_persist_cal_backup_save(uid, 59u) == ICM_CAL_BACKUP_OK);
    const icm_persist_params_t changed = calibrated(200);
    save_active(&changed);
    memcpy(baseline, flash, sizeof(flash));
    icm_persist_params_t defaults;
    icm_persist_defaults(&defaults);
    programs = 0u;
    assert(icm_persist_factory_reset(&defaults));
    const unsigned total = programs;
    for (unsigned cut = 1u; cut <= total; ++cut) {
        memcpy(flash, baseline, sizeof(flash));
        (void)auto_reboot(uid);
        programs = 0u; cut_at = cut;
        (void)icm_persist_factory_reset(&defaults);
        const icm_persist_params_t params = auto_reboot(uid);
        assert(params.gyro_cal_valid == params.accel_cal_valid);
        if (params.gyro_cal_valid) {
            assert(params.gyro_cal_source == params.accel_cal_source);
            if (params.gyro_cal_source == ICM_CAL_SOURCE_RETAINED) {
                assert(params.gyro_bias_q20[0] == 100 && params.accel_bias_q20[1] == 100);
                assert(!params.mount_alignment_valid && !params.manual_trim_valid);
            } else expect_complete(&params, 200);
        } else {
            icm_persist_storage_status_t status;
            icm_persist_get_storage_status(&status);
            assert(status.storage_anomaly_latched);
        }
    }
    printf("auto-load factory-reset power-cut: %u program stages passed\n", total);
}

int main(void)
{
    test_factory_reset_and_explicit_restore();
    test_restore_power_cut();
    test_backup_replacement_power_cut();
    test_optional_alignment_absence_and_unready();
    test_compaction_and_dependency_validation();
    test_validation_and_durable_only();
    test_legacy_migration_and_clear();
    test_auto_load_read_only_and_active_priority();
    test_auto_load_explicit_clear_and_empty_backup();
    test_auto_load_rejects_invalid_state();
    test_auto_load_edit_power_cut();
    test_auto_load_active_alignment_dependency();
    test_auto_load_factory_reset_power_cut();
    puts("calibration backup tests passed");
    return 0;
}
