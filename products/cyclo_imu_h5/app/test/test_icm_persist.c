/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm_persist.h"

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cyclo_persist_runtime.h"
#include "icm_board_profile.h"
#include "icm_eeprom_keys.h"
#include "imu_accel_calibration.h"
#include "stm32_eeprom.h"

#define TEST_Q20_ONE INT32_C(1048576)
#define TEST_ACCEL_CAL_MAGIC UINT32_C(0x41434331)
#define TEST_ACCEL_CAL_VERSION UINT16_C(1)
#define TEST_GYRO_CAL_MAGIC UINT32_C(0x47595231)
#define TEST_GYRO_CAL_VERSION UINT16_C(1)
#define TEST_MOUNT_ALIGNMENT_MAGIC UINT32_C(0x31544e4d)
#define TEST_MOUNT_ALIGNMENT_VERSION_V1 UINT16_C(1)
#define TEST_MOUNT_ALIGNMENT_VERSION UINT16_C(2)
#define TEST_MANUAL_TRIM_MAGIC UINT32_C(0x314d5254)
#define TEST_MANUAL_TRIM_VERSION UINT16_C(1)

_Static_assert(STM32_EEP_NS_RETIRED_ICM42670_G4 == UINT16_C(0x1002),
               "retired G4 namespace changed");
_Static_assert(STM32_EEP_NS_ICM42688_C5 == UINT16_C(0x1008),
               "active C5 namespace changed");
_Static_assert(STM32_EEP_NS_ICM == STM32_EEP_NS_ICM42688_C5,
               "active namespace alias changed");
_Static_assert(STM32_EEP_ICM_GYRO_LPF_CUTOFF_HZ == UINT16_C(0x0001),
               "gyro LPF key changed");
_Static_assert(STM32_EEP_ICM_ACCEL_CALIBRATION == UINT16_C(0x0002),
               "accelerometer calibration key changed");
_Static_assert(STM32_EEP_ICM_ORIENTATION_GYRO_SOURCE == UINT16_C(0x0003),
               "orientation gyro source key changed");
_Static_assert(STM32_EEP_ICM_GYRO_CALIBRATION == UINT16_C(0x0004),
               "gyroscope calibration key changed");
_Static_assert(STM32_EEP_ICM_LEVEL_CALIBRATION == UINT16_C(0x0005),
               "retired level calibration key changed");
_Static_assert(STM32_EEP_ICM_MOUNT_ALIGNMENT == UINT16_C(0x0006),
               "mount alignment key changed");
_Static_assert(STM32_EEP_ICM_MANUAL_TRIM == UINT16_C(0x0007),
               "manual trim key changed");

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t bias_q20[3];
    int32_t scale_q20[3];
    uint8_t pose_mask;
    uint8_t reserved8;
    uint16_t reserved16;
} test_accel_cal_record_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t bias_q20[3];
} test_gyro_cal_record_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint32_t board_transform_id;
    uint8_t source;
    uint8_t flags;
    uint16_t reserved16;
    int32_t q_robot_from_board_q30[4];
    uint16_t accel_cal_saved_version;
    uint8_t accel_cal_pose_mask;
    uint8_t reserved8;
    int32_t accel_bias_q20[3];
    int32_t accel_scale_q20[3];
    uint32_t reserved32;
} test_mount_alignment_record_t;

_Static_assert(sizeof(test_mount_alignment_record_t) == 64u,
               "test mount record layout mismatch");

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t record_size;
    uint32_t board_transform_id;
    uint8_t base_source;
    uint8_t flags;
    uint16_t base_saved_version;
    int32_t q_robot_from_base_q30[4];
    int32_t base_q_robot_from_board_q30[4];
    uint32_t reserved32;
} test_manual_trim_record_t;

_Static_assert(sizeof(test_manual_trim_record_t) == 52u,
               "test manual trim record layout mismatch");

typedef union {
    max_align_t alignment;
    uint8_t bytes[STM32_EEP_MAX_PAYLOAD_SIZE];
} test_store_t;

static test_store_t test_store;
static uint16_t test_store_namespace;
static uint16_t test_store_key;
static uint16_t test_store_length;
static test_store_t test_secondary_store;
static uint16_t test_secondary_store_namespace;
static uint16_t test_secondary_store_key;
static uint16_t test_secondary_store_length;
static uint32_t test_put_count;
static uint32_t test_put_u8_count;
static bool test_store_present;
static bool test_secondary_store_present;
static bool test_put_allowed;
static bool test_put_applies_on_failure;
static bool test_get_allowed;
static bool test_get_length_override;
static uint16_t test_get_length;
static bool test_get_corruption;
static uint16_t test_get_corruption_offset;
static uint8_t test_get_corruption_mask;
static bool test_delete_allowed;
static bool test_delete_applies_on_failure;
static bool test_delete_removes_store;
static uint32_t test_delete_count;
static bool test_factory_reset_allowed;
static bool test_port_init_allowed;
static stm32_eep_scan_diagnostics_t test_scan_diagnostics;
static cyclo_persist_dxl_result_t test_common_load_result;
static cyclo_persist_dxl_fields_t test_common_load_fields;
static uint32_t test_common_load_generation;
static uint32_t test_common_load_count;
static cyclo_persist_dxl_commit_report_t test_common_commit_report;
static bool test_common_commit_durable_override;
static cyclo_persist_dxl_fields_t test_common_last_commit_fields;
static uint32_t test_common_commit_count;

static int32_t max_bias_q20(void)
{
    return (int32_t)(IMU_ACCEL_CAL_MAX_ABS_BIAS_G * (float)TEST_Q20_ONE);
}

static void reset_store(void)
{
    memset(&test_store, 0, sizeof(test_store));
    test_store_namespace = 0u;
    test_store_key = 0u;
    test_store_length = 0u;
    memset(&test_secondary_store, 0, sizeof(test_secondary_store));
    test_secondary_store_namespace = 0u;
    test_secondary_store_key = 0u;
    test_secondary_store_length = 0u;
    test_put_count = 0u;
    test_put_u8_count = 0u;
    test_store_present = false;
    test_secondary_store_present = false;
    test_put_allowed = true;
    test_put_applies_on_failure = false;
    test_get_allowed = true;
    test_get_length_override = false;
    test_get_length = 0u;
    test_get_corruption = false;
    test_get_corruption_offset = 0u;
    test_get_corruption_mask = 0u;
    test_delete_allowed = true;
    test_delete_applies_on_failure = false;
    test_delete_removes_store = true;
    test_delete_count = 0u;
    test_factory_reset_allowed = true;
    test_port_init_allowed = true;
    memset(&test_scan_diagnostics, 0, sizeof(test_scan_diagnostics));
    test_common_load_result = CYCLO_PERSIST_DXL_RESULT_NOT_FOUND;
    memset(&test_common_load_fields, 0, sizeof(test_common_load_fields));
    test_common_load_generation = 0u;
    test_common_load_count = 0u;
    memset(&test_common_commit_report, 0, sizeof(test_common_commit_report));
    test_common_commit_report.result = CYCLO_PERSIST_DXL_RESULT_UNCHANGED;
    test_common_commit_report.initial_result =
        CYCLO_PERSIST_DXL_RESULT_UNCHANGED;
    test_common_commit_report.durable_fields_valid = true;
    test_common_commit_durable_override = false;
    memset(&test_common_last_commit_fields,
           0,
           sizeof(test_common_last_commit_fields));
    test_common_commit_count = 0u;
}

static icm_persist_params_t valid_accel_params(void)
{
    icm_persist_params_t params;

    icm_persist_defaults(&params);
    params.accel_cal_valid = true;
    params.accel_cal_pose_mask = IMU_ACCEL_CAL_POSE_MASK_ALL;
    params.accel_bias_q20[0] = max_bias_q20();
    params.accel_bias_q20[1] = -max_bias_q20();
    params.accel_bias_q20[2] = 0;
    params.accel_scale_q20[0] = TEST_Q20_ONE;
    params.accel_scale_q20[1] = TEST_Q20_ONE;
    params.accel_scale_q20[2] = TEST_Q20_ONE;
    return params;
}

static icm_persist_params_t valid_manual_mount_params(void)
{
    icm_persist_params_t params;

    icm_persist_defaults(&params);
    params.mount_alignment_valid = true;
    params.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL;
    params.mount_alignment_saved_version =
        TEST_MOUNT_ALIGNMENT_VERSION;
    params.mount_q_robot_from_board_q30[0] = TEST_Q20_ONE * 1024;
    return params;
}

static icm_persist_params_t valid_level_mount_params(void)
{
    icm_persist_params_t params = valid_accel_params();

    params.accel_cal_saved_version = TEST_ACCEL_CAL_VERSION;
    params.mount_alignment_valid = true;
    params.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    params.mount_alignment_saved_version =
        TEST_MOUNT_ALIGNMENT_VERSION;
    params.mount_q_robot_from_board_q30[0] = TEST_Q20_ONE * 1024;
    params.mount_accel_cal_saved_version =
        params.accel_cal_saved_version;
    params.mount_accel_cal_pose_mask =
        params.accel_cal_pose_mask;
    memcpy(params.mount_accel_bias_q20,
           params.accel_bias_q20,
           sizeof(params.mount_accel_bias_q20));
    memcpy(params.mount_accel_scale_q20,
           params.accel_scale_q20,
           sizeof(params.mount_accel_scale_q20));
    return params;
}

static icm_persist_params_t valid_manual_trim_params(void)
{
    icm_persist_params_t params =
        valid_manual_mount_params();

    params.manual_trim_valid = true;
    params.manual_trim_saved_version =
        TEST_MANUAL_TRIM_VERSION;
    params.manual_trim_board_transform_id =
        ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID;
    params.manual_trim_q_robot_from_base_q30[0] =
        TEST_Q20_ONE * 1024;
    params.manual_trim_base_source =
        params.mount_alignment_source;
    params.manual_trim_base_saved_version =
        params.mount_alignment_saved_version;
    memcpy(params.manual_trim_base_q_robot_from_board_q30,
           params.mount_q_robot_from_board_q30,
           sizeof(params.manual_trim_base_q_robot_from_board_q30));
    return params;
}

static void move_primary_store_to_secondary(void)
{
    assert(test_store_present);
    test_secondary_store = test_store;
    test_secondary_store_namespace = test_store_namespace;
    test_secondary_store_key = test_store_key;
    test_secondary_store_length = test_store_length;
    test_secondary_store_present = true;
    memset(&test_store, 0, sizeof(test_store));
    test_store_namespace = 0u;
    test_store_key = 0u;
    test_store_length = 0u;
    test_store_present = false;
}

static void install_secondary_accel_record(
    const icm_persist_params_t *params)
{
    test_accel_cal_record_t record;

    assert(params != NULL);
    assert(params->accel_cal_valid);
    memset(&record, 0, sizeof(record));
    record.magic = TEST_ACCEL_CAL_MAGIC;
    record.version = TEST_ACCEL_CAL_VERSION;
    memcpy(record.bias_q20,
           params->accel_bias_q20,
           sizeof(record.bias_q20));
    memcpy(record.scale_q20,
           params->accel_scale_q20,
           sizeof(record.scale_q20));
    record.pose_mask = params->accel_cal_pose_mask;

    memset(&test_secondary_store, 0, sizeof(test_secondary_store));
    memcpy(test_secondary_store.bytes, &record, sizeof(record));
    test_secondary_store_namespace = STM32_EEP_NS_ICM;
    test_secondary_store_key = STM32_EEP_ICM_ACCEL_CALIBRATION;
    test_secondary_store_length = sizeof(record);
    test_secondary_store_present = true;
}

bool ICM_STM32_EEPROM_Port_Init(void)
{
    return test_port_init_allowed;
}

void stm32_eep_get_scan_diagnostics(
    stm32_eep_scan_diagnostics_t *diagnostics)
{
    if (diagnostics != NULL) {
        *diagnostics = test_scan_diagnostics;
    }
}

uint8_t cyclo_dxl_baud_sanitize_index(uint8_t index,
                                      uint8_t default_index,
                                      uint16_t supported_mask)
{
    (void)default_index;
    (void)supported_mask;
    return index;
}

void cyclo_persist_default_limits(cyclo_persist_limits_t *limits)
{
    assert(limits != NULL);
    memset(limits, 0, sizeof(*limits));
}

bool cyclo_persist_dxl_load_result_has_value(
    cyclo_persist_dxl_result_t result)
{
    return result == CYCLO_PERSIST_DXL_RESULT_LOADED ||
           result == CYCLO_PERSIST_DXL_RESULT_RECOVERED ||
           result == CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED;
}

bool cyclo_persist_dxl_commit_result_is_success(
    cyclo_persist_dxl_result_t result)
{
    return result == CYCLO_PERSIST_DXL_RESULT_UNCHANGED ||
           result == CYCLO_PERSIST_DXL_RESULT_COMMITTED ||
           result == CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED;
}

cyclo_persist_dxl_result_t cyclo_persist_load_common_dxl_checked(
    cyclo_persist_dxl_fields_t *fields,
    const cyclo_persist_dxl_fields_t *defaults,
    const cyclo_persist_limits_t *limits,
    uint32_t *generation_out)
{
    (void)limits;
    assert(fields != NULL);
    assert(defaults != NULL);
    assert(generation_out != NULL);
    test_common_load_count++;
    *generation_out = test_common_load_generation;
    *fields = cyclo_persist_dxl_load_result_has_value(
                  test_common_load_result)
                  ? test_common_load_fields
                  : *defaults;
    return test_common_load_result;
}

cyclo_persist_dxl_result_t cyclo_persist_save_common_dxl_report(
    const cyclo_persist_dxl_fields_t *fields,
    cyclo_persist_dxl_commit_report_t *report)
{
    assert(fields != NULL);
    assert(report != NULL);
    test_common_commit_count++;
    test_common_last_commit_fields = *fields;
    *report = test_common_commit_report;

    if (!test_common_commit_durable_override) {
        report->durable_fields = *fields;
        report->durable_fields_valid = true;
    }
    return report->result;
}

static cyclo_persist_dxl_fields_t common_fields(uint8_t id,
                                                uint8_t baud_rate,
                                                uint8_t return_delay,
                                                uint8_t status_return_level)
{
    cyclo_persist_dxl_fields_t fields;

    fields.id = id;
    fields.baud_rate = baud_rate;
    fields.return_delay = return_delay;
    fields.status_return_level = status_return_level;
    return fields;
}

static bool common_fields_equal(const cyclo_persist_dxl_fields_t *a,
                                const cyclo_persist_dxl_fields_t *b)
{
    return a != NULL &&
           b != NULL &&
           a->id == b->id &&
           a->baud_rate == b->baud_rate &&
           a->return_delay == b->return_delay &&
           a->status_return_level == b->status_return_level;
}

static bool params_have_common_fields(
    const icm_persist_params_t *params,
    const cyclo_persist_dxl_fields_t *fields)
{
    return params != NULL &&
           fields != NULL &&
           params->id == fields->id &&
           params->baud_rate == fields->baud_rate &&
           params->return_delay == fields->return_delay &&
           params->status_return_level == fields->status_return_level;
}

static void configure_common_load(cyclo_persist_dxl_result_t result,
                                  cyclo_persist_dxl_fields_t fields,
                                  uint32_t generation)
{
    test_common_load_result = result;
    test_common_load_fields = fields;
    test_common_load_generation = generation;
}

static void configure_common_commit(
    cyclo_persist_dxl_result_t result,
    cyclo_persist_dxl_result_t initial_result,
    uint32_t generation,
    const cyclo_persist_dxl_fields_t *durable_fields,
    bool durable_fields_valid)
{
    memset(&test_common_commit_report, 0, sizeof(test_common_commit_report));
    test_common_commit_report.result = result;
    test_common_commit_report.initial_result = initial_result;
    test_common_commit_report.generation = generation;
    test_common_commit_durable_override =
        durable_fields != NULL || !durable_fields_valid;
    if (durable_fields != NULL) {
        test_common_commit_report.durable_fields = *durable_fields;
    }
    test_common_commit_report.durable_fields_valid = durable_fields_valid;
}

bool stm32_eep_get(uint16_t ns,
                   uint16_t key,
                   void *out,
                   uint16_t out_len,
                   uint16_t *actual_len)
{
    if (test_get_allowed &&
        test_secondary_store_present &&
        ns == test_secondary_store_namespace &&
        key == test_secondary_store_key &&
        out != NULL &&
        actual_len != NULL) {
        *actual_len = test_secondary_store_length;
        if (out_len < test_secondary_store_length) {
            return false;
        }
        memcpy(out,
               test_secondary_store.bytes,
               test_secondary_store_length);
        return true;
    }

    if (!test_get_allowed ||
        !test_store_present ||
        ns != test_store_namespace ||
        key != test_store_key ||
        out == NULL ||
        actual_len == NULL) {
        return false;
    }

    /*
     * Match the production EEPROM API: it exposes the stored payload length
     * even when the caller's output buffer is too small.
     */
    *actual_len = test_get_length_override
                      ? test_get_length
                      : test_store_length;
    if (out_len < test_store_length) {
        return false;
    }

    memcpy(out, test_store.bytes, test_store_length);
    if (test_get_corruption &&
        test_get_corruption_offset < test_store_length) {
        ((uint8_t *)out)[test_get_corruption_offset] ^=
            test_get_corruption_mask;
    }
    return true;
}

bool stm32_eep_put(uint16_t ns,
                   uint16_t key,
                   const void *data,
                   uint16_t len)
{
    if (data == NULL ||
        len > sizeof(test_store.bytes)) {
        return false;
    }
    if (!test_put_allowed && !test_put_applies_on_failure) {
        return false;
    }

    memcpy(test_store.bytes, data, len);
    test_store_namespace = ns;
    test_store_key = key;
    test_store_length = len;
    test_store_present = true;
    test_put_count++;
    return test_put_allowed;
}

bool stm32_eep_get_u8(uint16_t ns, uint16_t key, uint8_t *out)
{
    (void)ns;
    (void)key;
    (void)out;
    return false;
}

bool stm32_eep_put_u8(uint16_t ns, uint16_t key, uint8_t value)
{
    (void)ns;
    (void)key;
    (void)value;
    test_put_u8_count++;
    return true;
}

bool stm32_eep_delete(uint16_t ns, uint16_t key)
{
    if (!test_delete_allowed &&
        !test_delete_applies_on_failure) {
        return false;
    }
    test_delete_count++;
    if (test_delete_removes_store &&
        test_store_present &&
        ns == test_store_namespace &&
        key == test_store_key) {
        test_store_present = false;
    }
    if (test_delete_removes_store &&
        test_secondary_store_present &&
        ns == test_secondary_store_namespace &&
        key == test_secondary_store_key) {
        test_secondary_store_present = false;
    }
    return test_delete_allowed;
}

bool stm32_eep_factory_reset(uint16_t ns)
{
    if (!test_factory_reset_allowed) {
        return false;
    }
    if (test_store_present && ns == test_store_namespace) {
        test_store_present = false;
    }
    if (test_secondary_store_present &&
        ns == test_secondary_store_namespace) {
        test_secondary_store_present = false;
    }
    return true;
}

static void test_not_found_uses_defaults_and_exposes_status(void)
{
    icm_persist_params_t params;
    icm_persist_params_t defaults;
    icm_persist_storage_status_t status;
    icm_persist_storage_status_t second_snapshot;
    cyclo_persist_dxl_fields_t ignored =
        common_fields(91u, 7u, 33u, 1u);
    cyclo_persist_dxl_fields_t expected;

    reset_store();
    configure_common_load(CYCLO_PERSIST_DXL_RESULT_NOT_FOUND, ignored, 0u);
    memset(&params, 0xa5, sizeof(params));
    assert(!icm_persist_load(&params));

    icm_persist_defaults(&defaults);
    expected = common_fields(defaults.id,
                             defaults.baud_rate,
                             defaults.return_delay,
                             defaults.status_return_level);
    assert(params_have_common_fields(&params, &expected));
    assert(test_common_load_count == 1u);
    assert(test_common_commit_count == 0u);

    memset(&status, 0xa5, sizeof(status));
    icm_persist_get_storage_status(&status);
    assert(status.eeprom_ready);
    assert(status.common_load_result ==
           CYCLO_PERSIST_DXL_RESULT_NOT_FOUND);
    assert(status.common_save_result == CYCLO_PERSIST_DXL_RESULT_INVALID);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_INVALID);
    assert(status.common_generation == 0u);
    assert(!status.durable_common_fields_valid);
    assert(!status.legacy_migration_attempted);
    assert(!status.redundancy_repair_attempted);
    assert(!status.storage_anomaly_latched);
    assert(!status.outcome_unknown_latched);
    assert(!status.gyro_calibration_record_present);
    assert(!status.gyro_calibration_rejected);
    assert(!status.accel_calibration_record_present);
    assert(!status.accel_calibration_rejected);

    /* The getter exposes a snapshot, not writable internal state. */
    status.eeprom_ready = false;
    status.storage_anomaly_latched = true;
    icm_persist_get_storage_status(NULL);
    icm_persist_get_storage_status(&second_snapshot);
    assert(second_snapshot.eeprom_ready);
    assert(!second_snapshot.storage_anomaly_latched);
}

static void test_eeprom_scan_anomaly_is_latched(void)
{
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    reset_store();
    test_scan_diagnostics.invalid_record_payload_count = 1u;
    assert(!icm_persist_load(&params));
    icm_persist_get_storage_status(&status);
    assert(status.eeprom_ready);
    assert(status.eeprom_scan_anomaly);
    assert(status.storage_anomaly_latched);
}

static void test_legacy_load_migrates_transactionally(void)
{
    const cyclo_persist_dxl_fields_t legacy =
        common_fields(42u, 3u, 9u, 1u);
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    reset_store();
    configure_common_load(CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED,
                          legacy,
                          0u);
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_COMMITTED,
                            CYCLO_PERSIST_DXL_RESULT_COMMITTED,
                            1u,
                            NULL,
                            true);

    assert(icm_persist_load(&params));
    assert(params_have_common_fields(&params, &legacy));
    assert(test_common_commit_count == 1u);
    assert(common_fields_equal(&test_common_last_commit_fields, &legacy));

    icm_persist_get_storage_status(&status);
    assert(status.common_load_result ==
           CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED);
    assert(status.legacy_migration_attempted);
    assert(!status.legacy_migration_failed);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(status.common_generation == 1u);
    assert(status.durable_common_fields_valid);
    assert(common_fields_equal(&status.durable_common_fields, &legacy));
    assert(!status.storage_anomaly_latched);
}

static void test_legacy_migration_failure_is_visible(void)
{
    const cyclo_persist_dxl_fields_t legacy =
        common_fields(43u, 3u, 10u, 1u);
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    reset_store();
    configure_common_load(CYCLO_PERSIST_DXL_RESULT_LEGACY_LOADED,
                          legacy,
                          0u);
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED,
                            CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED,
                            0u,
                            NULL,
                            false);

    /* The legacy value remains usable, but failed migration is never hidden. */
    assert(icm_persist_load(&params));
    assert(params_have_common_fields(&params, &legacy));
    icm_persist_get_storage_status(&status);
    assert(status.legacy_migration_attempted);
    assert(status.legacy_migration_failed);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert(!status.durable_common_fields_valid);
    assert(status.storage_anomaly_latched);
    assert(!status.outcome_unknown_latched);
}

static void test_recovered_load_attempts_and_reports_repair(void)
{
    const cyclo_persist_dxl_fields_t recovered =
        common_fields(44u, 3u, 11u, 2u);
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    reset_store();
    configure_common_load(CYCLO_PERSIST_DXL_RESULT_RECOVERED,
                          recovered,
                          7u);
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_COMMITTED,
                            CYCLO_PERSIST_DXL_RESULT_COMMITTED,
                            8u,
                            NULL,
                            true);

    assert(icm_persist_load(&params));
    assert(params_have_common_fields(&params, &recovered));
    assert(test_common_commit_count == 1u);
    assert(common_fields_equal(&test_common_last_commit_fields, &recovered));
    icm_persist_get_storage_status(&status);
    assert(status.common_load_result == CYCLO_PERSIST_DXL_RESULT_RECOVERED);
    assert(status.redundancy_repair_attempted);
    assert(!status.redundancy_repair_failed);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(status.common_generation == 8u);
    assert(status.storage_anomaly_latched);
    assert(!status.outcome_unknown_latched);
}

static void test_target_invalid_load_is_latched_and_defaults(void)
{
    icm_persist_params_t params;
    icm_persist_params_t defaults;
    icm_persist_storage_status_t status;
    const cyclo_persist_dxl_fields_t ignored =
        common_fields(45u, 3u, 12u, 1u);
    cyclo_persist_dxl_fields_t expected;

    reset_store();
    configure_common_load(CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID,
                          ignored,
                          0u);
    assert(!icm_persist_load(&params));

    icm_persist_defaults(&defaults);
    expected = common_fields(defaults.id,
                             defaults.baud_rate,
                             defaults.return_delay,
                             defaults.status_return_level);
    assert(params_have_common_fields(&params, &expected));
    assert(test_common_commit_count == 0u);
    icm_persist_get_storage_status(&status);
    assert(status.common_load_result ==
           CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID);
    assert(status.storage_anomaly_latched);
    assert(!status.durable_common_fields_valid);
}

static void test_committed_recovered_is_success_with_anomaly_evidence(void)
{
    icm_persist_params_t params;
    icm_persist_storage_status_t status;
    cyclo_persist_dxl_fields_t candidate;

    reset_store();
    assert(!icm_persist_load(&params));
    params.id = 51u;
    params.baud_rate = 3u;
    params.return_delay = 13u;
    params.status_return_level = 1u;
    candidate = common_fields(params.id,
                              params.baud_rate,
                              params.return_delay,
                              params.status_return_level);
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED,
                            CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED,
                            12u,
                            NULL,
                            true);

    assert(icm_persist_save(&params));
    assert(test_common_commit_count == 1u);
    assert(common_fields_equal(&test_common_last_commit_fields, &candidate));
    icm_persist_get_storage_status(&status);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED);
    assert(status.common_generation == 12u);
    assert(status.durable_common_fields_valid);
    assert(common_fields_equal(&status.durable_common_fields, &candidate));
    assert(status.storage_anomaly_latched);
    assert(!status.outcome_unknown_latched);
}

static void test_previous_retained_is_failure_with_durable_previous_value(void)
{
    icm_persist_params_t params;
    icm_persist_params_t defaults;
    icm_persist_storage_status_t status;
    cyclo_persist_dxl_fields_t previous;

    reset_store();
    assert(!icm_persist_load(&params));
    icm_persist_defaults(&defaults);
    previous = common_fields(defaults.id,
                             defaults.baud_rate,
                             defaults.return_delay,
                             defaults.status_return_level);
    params.id = 52u;
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED,
                            CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED,
                            15u,
                            &previous,
                            true);

    assert(!icm_persist_save(&params));
    icm_persist_get_storage_status(&status);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert(status.common_generation == 15u);
    assert(status.durable_common_fields_valid);
    assert(common_fields_equal(&status.durable_common_fields, &previous));
    assert(status.storage_anomaly_latched);
    assert(!status.outcome_unknown_latched);
    /* Failed common commit returns before optional comparator writes. */
    assert(test_put_count == 0u);
    assert(test_put_u8_count == 0u);
}

static void test_outcome_unknown_is_latched_and_never_reported_as_success(void)
{
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    reset_store();
    assert(!icm_persist_load(&params));
    params.id = 53u;
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN,
                            CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED,
                            0u,
                            NULL,
                            false);

    assert(!icm_persist_save(&params));
    icm_persist_get_storage_status(&status);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED);
    assert(!status.durable_common_fields_valid);
    assert(status.storage_anomaly_latched);
    assert(status.outcome_unknown_latched);
    assert(test_put_count == 0u);
    assert(test_put_u8_count == 0u);
}

static void test_accel_bias_bound_on_save(void)
{
    icm_persist_params_t params;
    uint32_t puts_before_rejection;

    reset_store();
    assert(!icm_persist_load(&params));

    params = valid_accel_params();
    assert(icm_persist_save_accel_calibration(&params));
    assert(test_store_namespace == STM32_EEP_NS_ICM);
    assert(test_store_key == STM32_EEP_ICM_ACCEL_CALIBRATION);
    puts_before_rejection = test_put_count;

    params.accel_bias_q20[0] = max_bias_q20() + 1;
    assert(!icm_persist_save_accel_calibration(&params));
    assert(test_put_count == puts_before_rejection);

    params = valid_accel_params();
    params.accel_bias_q20[1] = -max_bias_q20() - 1;
    assert(!icm_persist_save_accel_calibration(&params));
    assert(test_put_count == puts_before_rejection);
}

static void test_semantically_corrupt_bias_rejected_on_load(void)
{
    icm_persist_params_t params = valid_accel_params();
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_accel_cal_record_t record;

    reset_store();
    assert(!icm_persist_load(&loaded));
    assert(icm_persist_save_accel_calibration(&params));
    assert(test_store_length == sizeof(record));
    assert(icm_persist_load(&loaded));
    assert(loaded.accel_cal_valid);
    assert(loaded.accel_bias_q20[0] == max_bias_q20());
    assert(loaded.accel_bias_q20[1] == -max_bias_q20());
    icm_persist_get_storage_status(&status);
    assert(status.accel_calibration_record_present);
    assert(!status.accel_calibration_rejected);
    assert(!status.storage_anomaly_latched);

    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.magic == TEST_ACCEL_CAL_MAGIC);
    assert(record.version == TEST_ACCEL_CAL_VERSION);
    record.bias_q20[2] = max_bias_q20() + 1;
    memcpy(test_store.bytes, &record, sizeof(record));

    assert(!icm_persist_load(&loaded));
    assert(!loaded.accel_cal_valid);
    assert(loaded.accel_bias_q20[0] == 0);
    assert(loaded.accel_bias_q20[1] == 0);
    assert(loaded.accel_bias_q20[2] == 0);
    icm_persist_get_storage_status(&status);
    assert(status.accel_calibration_record_present);
    assert(status.accel_calibration_rejected);
    assert(status.storage_anomaly_latched);
}

static void test_gyro_record_rejection_is_not_silent(void)
{
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_gyro_cal_record_t record;

    reset_store();
    assert(!icm_persist_load(&params));
    params.gyro_cal_valid = true;
    params.gyro_bias_q20[0] = 1;
    params.gyro_bias_q20[1] = -2;
    params.gyro_bias_q20[2] = 3;
    assert(icm_persist_save_gyro_calibration(&params));

    assert(icm_persist_load(&loaded));
    assert(loaded.gyro_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.gyro_calibration_record_present);
    assert(!status.gyro_calibration_rejected);
    assert(!status.storage_anomaly_latched);

    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.magic == TEST_GYRO_CAL_MAGIC);
    assert(record.version == TEST_GYRO_CAL_VERSION);
    record.bias_q20[0] = TEST_Q20_ONE / 10;
    memcpy(test_store.bytes, &record, sizeof(record));
    assert(!icm_persist_load(&loaded));
    assert(!loaded.gyro_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.gyro_calibration_record_present);
    assert(status.gyro_calibration_rejected);
    assert(status.storage_anomaly_latched);
}

static void test_accel_pose_mask_extra_bits_are_rejected(void)
{
    icm_persist_params_t params = valid_accel_params();
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_accel_cal_record_t record;

    reset_store();
    assert(!icm_persist_load(&loaded));
    assert(icm_persist_save_accel_calibration(&params));
    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.pose_mask == IMU_ACCEL_CAL_POSE_MASK_ALL);
    record.pose_mask |= 0x01u;
    memcpy(test_store.bytes, &record, sizeof(record));

    assert(!icm_persist_load(&loaded));
    assert(!loaded.accel_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.accel_calibration_record_present);
    assert(status.accel_calibration_rejected);
    assert(status.storage_anomaly_latched);
}

static void test_oversized_calibration_record_is_not_silent(void)
{
    icm_persist_params_t params = valid_accel_params();
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_accel_cal_record_t record;

    reset_store();
    assert(!icm_persist_load(&loaded));
    assert(icm_persist_save_accel_calibration(&params));
    assert(test_store_length == sizeof(record));

    /*
     * The EEPROM API reports the stored payload length even when the output
     * buffer is too small. A future or malformed oversized record must be
     * visible as rejected storage, never mistaken for an absent calibration.
     */
    test_store_length = (uint16_t)(sizeof(record) + 1u);
    assert(!icm_persist_load(&loaded));
    assert(!loaded.accel_cal_valid);
    icm_persist_get_storage_status(&status);
    assert(status.accel_calibration_record_present);
    assert(status.accel_calibration_rejected);
    assert(status.storage_anomaly_latched);
}

static void initialize_persistence(icm_persist_params_t *params)
{
    reset_store();
    assert(!icm_persist_load(params));
}

static void assert_accel_absent_after_reboot(void)
{
    icm_persist_params_t loaded;

    test_get_allowed = true;
    test_get_length_override = false;
    test_get_corruption = false;
    assert(!icm_persist_load(&loaded));
    assert(!loaded.accel_cal_valid);
}

static void test_accel_save_requires_exact_valid_readback(void)
{
    icm_persist_params_t params;

    initialize_persistence(&params);
    params = valid_accel_params();
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
    assert(test_delete_count == 0u);
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
    assert(test_delete_count == 0u);

    initialize_persistence(&params);
    params = valid_accel_params();
    test_put_allowed = false;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_WRITE_FAILED);
    assert(test_put_count == 0u);
    assert(test_delete_count == 0u);

    initialize_persistence(&params);
    params = valid_accel_params();
    test_put_allowed = false;
    test_put_applies_on_failure = true;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
    assert(test_delete_count == 0u);
    assert(test_store_present);

    initialize_persistence(&params);
    params = valid_accel_params();
    test_put_allowed = false;
    test_put_applies_on_failure = true;
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(test_accel_cal_record_t, reserved);
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_WRITE_FAILED_QUARANTINED);
    assert(test_put_count == 1u);
    assert(test_delete_count == 1u);
    assert(!test_store_present);

    initialize_persistence(&params);
    params = valid_accel_params();
    test_get_allowed = false;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_FAILED);
    assert(test_put_count == 1u);
    assert(test_delete_count == 1u);
    assert_accel_absent_after_reboot();

    initialize_persistence(&params);
    params = valid_accel_params();
    test_get_length_override = true;
    test_get_length = (uint16_t)(sizeof(test_accel_cal_record_t) - 1u);
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_LENGTH_MISMATCH);
    assert(test_delete_count == 1u);
    assert_accel_absent_after_reboot();

    initialize_persistence(&params);
    params = valid_accel_params();
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(test_accel_cal_record_t, magic);
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID);
    assert(test_delete_count == 1u);
    assert_accel_absent_after_reboot();

    initialize_persistence(&params);
    params = valid_accel_params();
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(test_accel_cal_record_t, reserved);
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH);
    assert(test_delete_count == 1u);
    assert_accel_absent_after_reboot();

    initialize_persistence(&params);
    params = valid_accel_params();
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(test_accel_cal_record_t, reserved);
    test_get_corruption_mask = 1u;
    test_delete_allowed = false;
    assert(icm_persist_save_accel_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED);
    assert(test_delete_count == 0u);
}

static void test_gyro_save_requires_exact_valid_readback(void)
{
    icm_persist_params_t params;

    initialize_persistence(&params);
    params.gyro_cal_valid = true;
    params.gyro_bias_q20[0] = 1;
    params.gyro_bias_q20[1] = -2;
    params.gyro_bias_q20[2] = 3;
    assert(icm_persist_save_gyro_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
    assert(icm_persist_save_gyro_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);

    test_get_corruption = true;
    test_get_corruption_offset = 0u;
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_gyro_calibration_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_SEMANTIC_INVALID);
    assert(test_delete_count == 1u);
    assert(!test_store_present);
}

static void test_calibration_clear_requires_verified_absence(void)
{
    icm_persist_params_t params;

    initialize_persistence(&params);
    params = valid_accel_params();
    assert(icm_persist_save_accel_calibration(&params));
    assert(test_store_present);
    assert(icm_persist_clear_accel_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_delete_count == 1u);
    assert(!test_store_present);

    initialize_persistence(&params);
    params = valid_accel_params();
    assert(icm_persist_save_accel_calibration(&params));
    test_delete_allowed = false;
    assert(icm_persist_clear_accel_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED);
    assert(test_delete_count == 0u);
    assert(test_store_present);

    initialize_persistence(&params);
    params = valid_accel_params();
    assert(icm_persist_save_accel_calibration(&params));
    test_delete_allowed = false;
    test_delete_applies_on_failure = true;
    assert(icm_persist_clear_accel_calibration());
    assert(test_delete_count == 1u);
    assert(!test_store_present);

    initialize_persistence(&params);
    params.gyro_cal_valid = true;
    params.gyro_bias_q20[0] = 1;
    params.gyro_bias_q20[1] = -2;
    params.gyro_bias_q20[2] = 3;
    assert(icm_persist_save_gyro_calibration(&params));
    test_delete_removes_store = false;
    assert(icm_persist_clear_gyro_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_INVALIDATION_FAILED);
    assert(test_delete_count == 1u);
    assert(test_store_present);
}

static void test_mount_alignment_checked_save_and_manual_reboot_load(void)
{
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_mount_alignment_record_t record;

    initialize_persistence(&params);
    params = valid_manual_mount_params();
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
    assert(test_store_namespace == STM32_EEP_NS_ICM);
    assert(test_store_key == STM32_EEP_ICM_MOUNT_ALIGNMENT);
    assert(test_store_length == sizeof(record));
    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.magic == TEST_MOUNT_ALIGNMENT_MAGIC);
    assert(record.version == TEST_MOUNT_ALIGNMENT_VERSION);
    assert(record.record_size == sizeof(record));
    assert(record.board_transform_id ==
           ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID);
    assert(record.source == ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);
    assert(record.flags == 0u);

    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);
    assert(loaded.mount_board_transform_id ==
           ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID);
    assert(memcmp(loaded.mount_q_robot_from_board_q30,
                  params.mount_q_robot_from_board_q30,
                  sizeof(loaded.mount_q_robot_from_board_q30)) == 0);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(!status.mount_alignment_rejected);
    assert(!status.mount_alignment_dependency_mismatch);

    /* An exact repeated save is a flash-endurance no-op. */
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 1u);
}

static void test_mount_alignment_v1_load_and_precision_v2_save(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    test_mount_alignment_record_t record;

    initialize_persistence(&initialized);
    params = valid_manual_mount_params();
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    memcpy(&record, test_store.bytes, sizeof(record));
    record.version = TEST_MOUNT_ALIGNMENT_VERSION_V1;
    memcpy(test_store.bytes, &record, sizeof(record));
    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_saved_version ==
           TEST_MOUNT_ALIGNMENT_VERSION_V1);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);

    initialize_persistence(&initialized);
    params = valid_level_mount_params();
    params.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL;
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.version == TEST_MOUNT_ALIGNMENT_VERSION);
    assert(record.source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL);
    install_secondary_accel_record(&params);
    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_saved_version ==
           TEST_MOUNT_ALIGNMENT_VERSION);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_PRECISION_LEVEL);
}

static void test_mount_alignment_rejects_invalid_and_stale_records(void)
{
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_mount_alignment_record_t record;

    initialize_persistence(&params);
    params = valid_manual_mount_params();
    params.mount_board_transform_id ^= 1u;
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_INVALID_RECORD);
    assert(test_put_count == 0u);

    params = valid_manual_mount_params();
    params.mount_q_robot_from_board_q30[0] = 0;
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_INVALID_RECORD);
    assert(test_put_count == 0u);

    /*
     * A level-derived record binds the exact durable six-face solution. The
     * fake store intentionally contains only the mount record after reboot,
     * so absence of that dependency must reject rather than silently apply.
     */
    params = valid_accel_params();
    params.accel_cal_saved_version = TEST_ACCEL_CAL_VERSION;
    params.mount_alignment_valid = true;
    params.mount_alignment_source =
        ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL;
    params.mount_alignment_saved_version =
        TEST_MOUNT_ALIGNMENT_VERSION;
    params.mount_q_robot_from_board_q30[0] = TEST_Q20_ONE * 1024;
    params.mount_accel_cal_saved_version =
        params.accel_cal_saved_version;
    params.mount_accel_cal_pose_mask =
        params.accel_cal_pose_mask;
    memcpy(params.mount_accel_bias_q20,
           params.accel_bias_q20,
           sizeof(params.mount_accel_bias_q20));
    memcpy(params.mount_accel_scale_q20,
           params.accel_scale_q20,
           sizeof(params.mount_accel_scale_q20));
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_store_length == sizeof(record));

    assert(!icm_persist_load(&loaded));
    assert(!loaded.mount_alignment_valid);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(status.mount_alignment_rejected);
    assert(status.mount_alignment_dependency_mismatch);
    assert(status.storage_anomaly_latched);
}

static void test_level_mount_dependency_tracks_exact_accel_solution(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t level_params;
    icm_persist_params_t changed_accel;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;

    initialize_persistence(&initialized);
    level_params = valid_level_mount_params();
    assert(icm_persist_save_mount_alignment_checked(&level_params) ==
           ICM_PERSIST_CAL_SAVE_OK);

    /*
     * The exact six-face solution that produced the level alignment permits
     * the record to load.
     */
    install_secondary_accel_record(&level_params);
    assert(icm_persist_load(&loaded));
    assert(loaded.accel_cal_valid);
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_LEVEL);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(!status.mount_alignment_rejected);
    assert(!status.mount_alignment_dependency_mismatch);
    assert(!status.storage_anomaly_latched);

    /*
     * A later calibration generation still uses record format v1, but its
     * changed exact solution must invalidate the level-derived alignment.
     */
    changed_accel = level_params;
    changed_accel.accel_bias_q20[2] += 1;
    install_secondary_accel_record(&changed_accel);
    assert(icm_persist_load(&loaded));
    assert(loaded.accel_cal_valid);
    assert(loaded.accel_bias_q20[2] ==
           changed_accel.accel_bias_q20[2]);
    assert(!loaded.mount_alignment_valid);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(status.mount_alignment_rejected);
    assert(status.mount_alignment_dependency_mismatch);
    assert(status.storage_anomaly_latched);
}

static void test_manual_mount_is_independent_of_accel_solution(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t manual_params;
    icm_persist_params_t changed_accel;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;

    initialize_persistence(&initialized);
    manual_params = valid_manual_mount_params();
    assert(icm_persist_save_mount_alignment_checked(&manual_params) ==
           ICM_PERSIST_CAL_SAVE_OK);

    changed_accel = valid_accel_params();
    changed_accel.accel_cal_saved_version = TEST_ACCEL_CAL_VERSION;
    changed_accel.accel_bias_q20[2] = 123;
    changed_accel.accel_scale_q20[1] += 1;
    install_secondary_accel_record(&changed_accel);

    assert(icm_persist_load(&loaded));
    assert(loaded.accel_cal_valid);
    assert(loaded.accel_bias_q20[2] ==
           changed_accel.accel_bias_q20[2]);
    assert(loaded.accel_scale_q20[1] ==
           changed_accel.accel_scale_q20[1]);
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);
    assert(memcmp(loaded.mount_q_robot_from_board_q30,
                  manual_params.mount_q_robot_from_board_q30,
                  sizeof(loaded.mount_q_robot_from_board_q30)) == 0);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(!status.mount_alignment_rejected);
    assert(!status.mount_alignment_dependency_mismatch);
    assert(!status.storage_anomaly_latched);
}

static void test_valid_mount_survives_unrelated_scan_anomaly(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t manual_params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;

    initialize_persistence(&initialized);
    manual_params = valid_manual_mount_params();
    assert(icm_persist_save_mount_alignment_checked(&manual_params) ==
           ICM_PERSIST_CAL_SAVE_OK);

    /*
     * Corruption evidence elsewhere in the EEPROM remains a latched global
     * fault, but must not silently replace this independently valid mount
     * record with identity.
     */
    test_scan_diagnostics.invalid_record_payload_count = 1u;
    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(loaded.mount_alignment_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);
    assert(memcmp(loaded.mount_q_robot_from_board_q30,
                  manual_params.mount_q_robot_from_board_q30,
                  sizeof(loaded.mount_q_robot_from_board_q30)) == 0);
    icm_persist_get_storage_status(&status);
    assert(status.eeprom_scan_anomaly);
    assert(status.storage_anomaly_latched);
    assert(status.mount_alignment_record_present);
    assert(!status.mount_alignment_rejected);
    assert(!status.mount_alignment_dependency_mismatch);
}

static void test_oversized_mount_record_is_not_a_silent_fallback(void)
{
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;

    reset_store();
    test_store_namespace = STM32_EEP_NS_ICM;
    test_store_key = STM32_EEP_ICM_MOUNT_ALIGNMENT;
    test_store_length =
        (uint16_t)(sizeof(test_mount_alignment_record_t) + 1u);
    test_store_present = true;

    assert(!icm_persist_load(&loaded));
    assert(!loaded.mount_alignment_valid);
    icm_persist_get_storage_status(&status);
    assert(status.mount_alignment_record_present);
    assert(status.mount_alignment_rejected);
    assert(!status.mount_alignment_dependency_mismatch);
    assert(status.storage_anomaly_latched);

    /*
     * An explicit clear must tombstone an oversized record, while subsequent
     * clears of the already-absent optional setting are flash no-ops.
     */
    assert(icm_persist_clear_mount_alignment());
    assert(test_delete_count == 1u);
    assert(!test_store_present);
    assert(icm_persist_clear_mount_alignment());
    assert(test_delete_count == 1u);
}

static void test_mount_alignment_verification_failure_is_tombstoned(void)
{
    icm_persist_params_t params;

    initialize_persistence(&params);
    params = valid_manual_mount_params();
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(
            test_mount_alignment_record_t,
            q_robot_from_board_q30[1]);
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH);
    assert(test_put_count == 1u);
    assert(test_delete_count == 1u);
    assert(!test_store_present);

    initialize_persistence(&params);
    params = valid_manual_mount_params();
    assert(icm_persist_save_mount_alignment(&params));
    assert(test_store_present);
    assert(icm_persist_clear_mount_alignment_checked() ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(!test_store_present);
}

static void test_manual_trim_checked_save_load_and_clear(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_manual_trim_record_t record;

    initialize_persistence(&initialized);
    params = valid_manual_trim_params();
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    move_primary_store_to_secondary();

    assert(icm_persist_save_manual_trim_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_store_key == STM32_EEP_ICM_MANUAL_TRIM);
    assert(test_store_length == sizeof(record));
    memcpy(&record, test_store.bytes, sizeof(record));
    assert(record.magic == TEST_MANUAL_TRIM_MAGIC);
    assert(record.version == TEST_MANUAL_TRIM_VERSION);
    assert(record.record_size == sizeof(record));
    assert(record.board_transform_id ==
           ICM_BOARD_SENSOR_TO_BODY_TRANSFORM_ID);
    assert(record.base_source ==
           ICM_MOUNT_ALIGNMENT_SOURCE_MANUAL);
    assert(memcmp(record.q_robot_from_base_q30,
                  params.manual_trim_q_robot_from_base_q30,
                  sizeof(record.q_robot_from_base_q30)) == 0);
    assert(memcmp(record.base_q_robot_from_board_q30,
                  params.mount_q_robot_from_board_q30,
                  sizeof(record.base_q_robot_from_board_q30)) == 0);

    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(loaded.manual_trim_valid);
    assert(loaded.manual_trim_saved_version ==
           TEST_MANUAL_TRIM_VERSION);
    assert(memcmp(
               loaded.manual_trim_q_robot_from_base_q30,
               params.manual_trim_q_robot_from_base_q30,
               sizeof(loaded.manual_trim_q_robot_from_base_q30)) == 0);
    icm_persist_get_storage_status(&status);
    assert(status.manual_trim_record_present);
    assert(!status.manual_trim_rejected);
    assert(!status.manual_trim_dependency_mismatch);

    /* Exact repeat is a flash-endurance no-op. */
    assert(icm_persist_save_manual_trim_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(test_put_count == 2u);

    assert(icm_persist_clear_manual_trim_checked() ==
           ICM_PERSIST_CAL_SAVE_OK);
    assert(!test_store_present);
    assert(test_secondary_store_present);
    assert(test_secondary_store_key ==
           STM32_EEP_ICM_MOUNT_ALIGNMENT);
}

static void test_manual_trim_dependency_mismatch_is_visible(void)
{
    icm_persist_params_t initialized;
    icm_persist_params_t params;
    icm_persist_params_t loaded;
    icm_persist_storage_status_t status;
    test_mount_alignment_record_t base_record;

    initialize_persistence(&initialized);
    params = valid_manual_trim_params();
    assert(icm_persist_save_mount_alignment_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);
    move_primary_store_to_secondary();
    assert(icm_persist_save_manual_trim_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_OK);

    memcpy(&base_record,
           test_secondary_store.bytes,
           sizeof(base_record));
    base_record.q_robot_from_board_q30[1] = 1;
    memcpy(test_secondary_store.bytes,
           &base_record,
           sizeof(base_record));

    assert(icm_persist_load(&loaded));
    assert(loaded.mount_alignment_valid);
    assert(!loaded.manual_trim_valid);
    icm_persist_get_storage_status(&status);
    assert(status.manual_trim_record_present);
    assert(status.manual_trim_rejected);
    assert(status.manual_trim_dependency_mismatch);
    assert(status.storage_anomaly_latched);
}

static void test_manual_trim_rejects_invalid_record_and_readback(void)
{
    icm_persist_params_t params;

    initialize_persistence(&params);
    params = valid_manual_trim_params();
    params.manual_trim_board_transform_id ^= 1u;
    assert(icm_persist_save_manual_trim_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_INVALID_RECORD);
    assert(test_put_count == 0u);

    params = valid_manual_trim_params();
    test_get_corruption = true;
    test_get_corruption_offset =
        (uint16_t)offsetof(
            test_manual_trim_record_t,
            q_robot_from_base_q30[1]);
    test_get_corruption_mask = 1u;
    assert(icm_persist_save_manual_trim_checked(&params) ==
           ICM_PERSIST_CAL_SAVE_READBACK_DATA_MISMATCH);
    assert(test_put_count == 1u);
    assert(test_delete_count == 1u);
    assert(!test_store_present);
}

static void test_failed_factory_reset_quarantines_store_until_reinit(void)
{
    icm_persist_params_t params;
    icm_persist_storage_status_t status;

    initialize_persistence(&params);
    test_factory_reset_allowed = false;
    assert(!icm_persist_factory_reset(&params));
    icm_persist_get_storage_status(&status);
    assert(!status.eeprom_ready);
    assert(status.namespace_reset_failed);
    assert(status.storage_anomaly_latched);

    /* No operation may keep using state the EEPROM contract calls ambiguous. */
    assert(!icm_persist_save(&params));
    assert(icm_persist_clear_gyro_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_NOT_READY);
    assert(!icm_persist_clear_gyro_calibration());
    assert(icm_persist_clear_accel_calibration_checked() ==
           ICM_PERSIST_CAL_SAVE_NOT_READY);
    assert(!icm_persist_clear_accel_calibration());
    assert(icm_persist_clear_mount_alignment_checked() ==
           ICM_PERSIST_CAL_SAVE_NOT_READY);

    /*
     * Factory reset itself is the one explicit recovery path allowed to
     * re-open and retry the store without a power cycle.
     */
    test_factory_reset_allowed = true;
    assert(icm_persist_factory_reset(&params));
    icm_persist_get_storage_status(&status);
    assert(status.eeprom_ready);
}

static void test_exact_unchanged_common_save_follows_build_policy(void)
{
    icm_persist_params_t params;
    icm_persist_storage_status_t status;
    cyclo_persist_dxl_fields_t expected;

    reset_store();
    assert(!icm_persist_load(&params));
    expected = common_fields(params.id,
                             params.baud_rate,
                             params.return_delay,
                             params.status_return_level);
    configure_common_commit(CYCLO_PERSIST_DXL_RESULT_UNCHANGED,
                            CYCLO_PERSIST_DXL_RESULT_UNCHANGED,
                            21u,
                            NULL,
                            true);
    assert(icm_persist_save(&params));
    assert(test_common_commit_count == 1u);
    assert(common_fields_equal(&test_common_last_commit_fields, &expected));
    icm_persist_get_storage_status(&status);
    assert(status.common_save_result ==
           CYCLO_PERSIST_DXL_RESULT_UNCHANGED);
    assert(status.common_save_initial_result ==
           CYCLO_PERSIST_DXL_RESULT_UNCHANGED);
    assert(status.common_generation == 21u);
    assert(status.durable_common_fields_valid);
    assert(common_fields_equal(&status.durable_common_fields, &expected));
    assert(!status.storage_anomaly_latched);
    /* Production excludes the comparator and performs no auxiliary write. */
    assert(test_put_count == 0u);
    assert(test_put_u8_count == 0u);
}

int main(void)
{
    test_not_found_uses_defaults_and_exposes_status();
    test_eeprom_scan_anomaly_is_latched();
    test_legacy_load_migrates_transactionally();
    test_legacy_migration_failure_is_visible();
    test_recovered_load_attempts_and_reports_repair();
    test_target_invalid_load_is_latched_and_defaults();
    test_committed_recovered_is_success_with_anomaly_evidence();
    test_previous_retained_is_failure_with_durable_previous_value();
    test_outcome_unknown_is_latched_and_never_reported_as_success();
    test_accel_bias_bound_on_save();
    test_semantically_corrupt_bias_rejected_on_load();
    test_gyro_record_rejection_is_not_silent();
    test_accel_pose_mask_extra_bits_are_rejected();
    test_oversized_calibration_record_is_not_silent();
    test_accel_save_requires_exact_valid_readback();
    test_gyro_save_requires_exact_valid_readback();
    test_calibration_clear_requires_verified_absence();
    test_mount_alignment_checked_save_and_manual_reboot_load();
    test_mount_alignment_v1_load_and_precision_v2_save();
    test_mount_alignment_rejects_invalid_and_stale_records();
    test_level_mount_dependency_tracks_exact_accel_solution();
    test_manual_mount_is_independent_of_accel_solution();
    test_valid_mount_survives_unrelated_scan_anomaly();
    test_oversized_mount_record_is_not_a_silent_fallback();
    test_mount_alignment_verification_failure_is_tombstoned();
    test_manual_trim_checked_save_load_and_clear();
    test_manual_trim_dependency_mismatch_is_visible();
    test_manual_trim_rejects_invalid_record_and_readback();
    test_failed_factory_reset_quarantines_store_until_reinit();
    test_exact_unchanged_common_save_follows_build_policy();
    return 0;
}
