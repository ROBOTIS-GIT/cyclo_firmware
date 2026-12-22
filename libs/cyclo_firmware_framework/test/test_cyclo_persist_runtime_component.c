/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Component test: real cyclo_persist_runtime + real stm32_eeprom over a
 * deterministic fake flash driver.  Faults are injected only at the flash
 * boundary, so the reconciliation classifications exercise production code.
 */

#include "cyclo_persist_runtime.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "stm32_eeprom.h"

#define TEST_AREA_SIZE 1024u
#define TEST_PROGRAM_UNIT 16u

static uint8_t test_area0[TEST_AREA_SIZE]
    __attribute__((aligned(TEST_PROGRAM_UNIT)));
static uint8_t test_area1[TEST_AREA_SIZE]
    __attribute__((aligned(TEST_PROGRAM_UNIT)));

static uint32_t test_program_count;
static uint32_t test_erase_count;
static uint32_t test_fail_program_call;
static uint32_t test_fail_after_bytes;
static uint32_t test_corrupt_program_call;
static bool test_flash_failed;

static bool fields_equal(const cyclo_persist_dxl_fields_t *left,
                         const cyclo_persist_dxl_fields_t *right)
{
    return left != NULL &&
           right != NULL &&
           left->id == right->id &&
           left->baud_rate == right->baud_rate &&
           left->return_delay == right->return_delay &&
           left->status_return_level == right->status_return_level;
}

static stm32_eep_dxl_settings_t storage_fields(
    const cyclo_persist_dxl_fields_t *fields)
{
    stm32_eep_dxl_settings_t stored;

    assert(fields != NULL);
    stored.id = fields->id;
    stored.baud_rate = fields->baud_rate;
    stored.return_delay = fields->return_delay;
    stored.status_return_level = fields->status_return_level;
    return stored;
}

static void reset_faults(void)
{
    test_program_count = 0u;
    test_erase_count = 0u;
    test_fail_program_call = 0u;
    test_fail_after_bytes = 0u;
    test_corrupt_program_call = 0u;
    test_flash_failed = false;
}

static bool fake_erase(uintptr_t address, uint32_t length)
{
    uint8_t *destination = (uint8_t *)address;

    test_erase_count++;
    if (test_flash_failed) {
        return false;
    }
    memset(destination, 0xff, length);
    return true;
}

static bool fake_program(uintptr_t address,
                         const void *data,
                         uint32_t length)
{
    uint8_t *destination = (uint8_t *)address;
    const uint8_t *source = (const uint8_t *)data;
    uint32_t bytes_to_program = length;
    uint32_t index;

    assert((address % TEST_PROGRAM_UNIT) == 0u);
    assert((length % TEST_PROGRAM_UNIT) == 0u);
    test_program_count++;

    if (test_flash_failed) {
        return false;
    }
    if (test_program_count == test_fail_program_call &&
        test_fail_after_bytes < bytes_to_program) {
        bytes_to_program = test_fail_after_bytes;
    }

    for (index = 0u; index < bytes_to_program; index++) {
        assert((destination[index] & source[index]) == source[index]);
        destination[index] =
            (uint8_t)(destination[index] & source[index]);
    }

    if (test_program_count == test_corrupt_program_call &&
        bytes_to_program > 0u) {
        /* Corrupt the generic record magic after the driver said success. */
        destination[0] = (uint8_t)(destination[0] & 0xfeu);
    }
    if (test_program_count == test_fail_program_call) {
        /*
         * UINT32_MAX programs the complete unit but still reports failure,
         * modeling a driver timeout after the flash commit point.
         */
        test_flash_failed = true;
        return false;
    }
    return true;
}

static void reset_flash(void)
{
    memset(test_area0, 0xff, sizeof(test_area0));
    memset(test_area1, 0xff, sizeof(test_area1));
    reset_faults();
}

static void init_eeprom(void)
{
    const stm32_eep_config_t config = {
        .area0_base = (uintptr_t)test_area0,
        .area0_size = TEST_AREA_SIZE,
        .area1_base = (uintptr_t)test_area1,
        .area1_size = TEST_AREA_SIZE,
        .flash_program_unit = TEST_PROGRAM_UNIT,
        .erase = fake_erase,
        .program = fake_program,
        .invalidate_cache = NULL,
    };

    assert(stm32_eep_init(&config));
}

static cyclo_persist_dxl_commit_report_t commit_successfully(
    const cyclo_persist_dxl_fields_t *fields)
{
    cyclo_persist_dxl_commit_report_t report;

    assert(cyclo_persist_save_common_dxl_report(fields, &report) ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(report.result == CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(report.initial_result == CYCLO_PERSIST_DXL_RESULT_COMMITTED);
    assert(report.durable_fields_valid);
    assert(fields_equal(&report.durable_fields, fields));
    return report;
}

static void assert_report_durable(
    const cyclo_persist_dxl_commit_report_t *report,
    const cyclo_persist_dxl_fields_t *expected,
    uint32_t expected_generation)
{
    assert(report != NULL);
    assert(report->durable_fields_valid);
    assert(fields_equal(&report->durable_fields, expected));
    assert(report->generation == expected_generation);
}

static void test_clean_commit_and_exact_unchanged_no_write(void)
{
    const cyclo_persist_dxl_fields_t settings = { 1u, 8u, 0u, 2u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    reset_faults();

    report = commit_successfully(&settings);
    assert(report.generation == 1u);
    assert(test_program_count == 2u);
    assert(test_erase_count == 0u);

    reset_faults();
    assert(cyclo_persist_save_common_dxl_report(&settings, &report) ==
           CYCLO_PERSIST_DXL_RESULT_UNCHANGED);
    assert(report.result == CYCLO_PERSIST_DXL_RESULT_UNCHANGED);
    assert(report.initial_result == CYCLO_PERSIST_DXL_RESULT_UNCHANGED);
    assert_report_durable(&report, &settings, 1u);
    assert(test_program_count == 0u);
    assert(test_erase_count == 0u);
}

static void test_target_invalid_load_is_not_silently_sanitized(void)
{
    const cyclo_persist_dxl_fields_t durable = { 200u, 8u, 7u, 2u };
    const cyclo_persist_dxl_fields_t defaults = { 1u, 8u, 0u, 2u };
    cyclo_persist_dxl_fields_t loaded = { 99u, 99u, 99u, 99u };
    cyclo_persist_limits_t limits;
    stm32_eep_dxl_settings_t stored = storage_fields(&durable);
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_commit(&stored, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(generation == 1u);

    cyclo_persist_default_limits(&limits);
    limits.max_id = 100u;
    assert(cyclo_persist_load_common_dxl_checked(&loaded,
                                                 &defaults,
                                                 &limits,
                                                 &generation) ==
           CYCLO_PERSIST_DXL_RESULT_TARGET_INVALID);
    assert(generation == 1u);
    assert(fields_equal(&loaded, &defaults));
    assert(!fields_equal(&loaded, &durable));
}

static void test_write_failure_reconciles_new_verified(void)
{
    const cyclo_persist_dxl_fields_t previous = { 1u, 8u, 0u, 2u };
    const cyclo_persist_dxl_fields_t requested = { 202u, 7u, 9u, 1u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    (void)commit_successfully(&previous);
    reset_faults();
    test_fail_program_call = 2u;
    test_fail_after_bytes = UINT32_MAX;

    assert(cyclo_persist_save_common_dxl_report(&requested, &report) ==
           CYCLO_PERSIST_DXL_RESULT_COMMITTED_RECOVERED);
    assert(report.initial_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert_report_durable(&report, &requested, 2u);
}

static void test_write_failure_reconciles_previous_retained(void)
{
    const cyclo_persist_dxl_fields_t previous = { 1u, 8u, 0u, 2u };
    const cyclo_persist_dxl_fields_t requested = { 202u, 7u, 9u, 1u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    (void)commit_successfully(&previous);
    reset_faults();
    test_fail_program_call = 1u;
    test_fail_after_bytes = 0u;

    assert(cyclo_persist_save_common_dxl_report(&requested, &report) ==
           CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED);
    assert(report.initial_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert_report_durable(&report, &previous, 1u);
}

static void test_first_write_failure_reconciles_outcome_unknown(void)
{
    const cyclo_persist_dxl_fields_t requested = { 1u, 8u, 0u, 2u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    reset_faults();
    test_fail_program_call = 1u;
    test_fail_after_bytes = 0u;

    assert(cyclo_persist_save_common_dxl_report(&requested, &report) ==
           CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN);
    assert(report.initial_result ==
           CYCLO_PERSIST_DXL_RESULT_WRITE_FAILED);
    assert(!report.durable_fields_valid);
    assert(report.generation == 0u);
}

static void test_readback_failure_reconciles_previous_retained(void)
{
    const cyclo_persist_dxl_fields_t previous = { 1u, 8u, 0u, 2u };
    const cyclo_persist_dxl_fields_t requested = { 202u, 7u, 9u, 1u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    (void)commit_successfully(&previous);
    reset_faults();
    test_corrupt_program_call = 1u;

    assert(cyclo_persist_save_common_dxl_report(&requested, &report) ==
           CYCLO_PERSIST_DXL_RESULT_PREVIOUS_RETAINED);
    assert(report.initial_result ==
           CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED);
    assert_report_durable(&report, &previous, 1u);
}

static void test_first_readback_failure_reconciles_outcome_unknown(void)
{
    const cyclo_persist_dxl_fields_t requested = { 1u, 8u, 0u, 2u };
    cyclo_persist_dxl_commit_report_t report;

    reset_flash();
    init_eeprom();
    reset_faults();
    test_corrupt_program_call = 1u;

    assert(cyclo_persist_save_common_dxl_report(&requested, &report) ==
           CYCLO_PERSIST_DXL_RESULT_OUTCOME_UNKNOWN);
    assert(report.initial_result ==
           CYCLO_PERSIST_DXL_RESULT_READBACK_FAILED);
    assert(!report.durable_fields_valid);
    assert(report.generation == 0u);
}

int main(void)
{
    test_clean_commit_and_exact_unchanged_no_write();
    test_target_invalid_load_is_not_silently_sanitized();
    test_write_failure_reconciles_new_verified();
    test_write_failure_reconciles_previous_retained();
    test_first_write_failure_reconciles_outcome_unknown();
    test_readback_failure_reconciles_previous_retained();
    test_first_readback_failure_reconciles_outcome_unknown();
    puts("cyclo persistence component tests passed");
    return 0;
}
