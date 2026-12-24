#include "stm32_eeprom_verified.h"
#include "stm32_eeprom_common_keys.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define STM32_EEP_NS_DYNAMIXEL_HUB              0x1000u
/* Historical on-flash identifiers: exercise compatibility, not a live product. */
#define STM32_EEP_NS_K1_IMU            0x1001u
#define STM32_EEP_K1_MOUNT_ORIENTATION 0x0002u
#define STM32_EEP_K1_CALIBRATION       0x0003u

#define AREA_SIZE 512u
#define PROGRAM_UNIT 16u

static uint8_t area0[AREA_SIZE] __attribute__((aligned(PROGRAM_UNIT)));
static uint8_t area1[AREA_SIZE] __attribute__((aligned(PROGRAM_UNIT)));
static uint8_t snapshot0[AREA_SIZE];
static uint8_t snapshot1[AREA_SIZE];
static int erased_area0;
static int erased_area1;
static uint32_t program_call_count;
static uint32_t program_lengths[32u];
static uint32_t erase_call_count;
static uint32_t erase_lengths[8u];
static uint32_t cut_program_call;
static uint32_t cut_program_after_bytes;
static uint32_t cut_erase_call;
static uint32_t cut_erase_after_bytes;
static uint32_t corrupt_program_call;
static bool simulated_power_lost;

static bool sim_erase(uintptr_t address, uint32_t length)
{
    uint8_t *ptr = (uint8_t *)address;
    uint32_t bytes_to_erase = length;

    erase_call_count++;
    if (erase_call_count <=
        (uint32_t)(sizeof(erase_lengths) / sizeof(erase_lengths[0]))) {
        erase_lengths[erase_call_count - 1u] = length;
    }

    if (ptr == area0 && length == AREA_SIZE) {
        erased_area0++;
    } else if (ptr == area1 && length == AREA_SIZE) {
        erased_area1++;
    }

    if (simulated_power_lost) {
        return false;
    }
    if (cut_erase_call == erase_call_count &&
        cut_erase_after_bytes < bytes_to_erase) {
        bytes_to_erase = cut_erase_after_bytes;
    }
    memset(ptr, 0xff, bytes_to_erase);
    if (cut_erase_call == erase_call_count) {
        simulated_power_lost = true;
        return false;
    }
    return true;
}

static bool sim_program(uintptr_t address, const void *data, uint32_t length)
{
    uint8_t *dst = (uint8_t *)address;
    const uint8_t *src = (const uint8_t *)data;
    uint32_t bytes_to_program = length;

    assert((address % PROGRAM_UNIT) == 0u);
    assert((length % PROGRAM_UNIT) == 0u);

    program_call_count++;
    if (program_call_count <=
        (uint32_t)(sizeof(program_lengths) / sizeof(program_lengths[0]))) {
        program_lengths[program_call_count - 1u] = length;
    }

    if (simulated_power_lost) {
        return false;
    }
    if (cut_program_call == program_call_count &&
        cut_program_after_bytes < bytes_to_program) {
        bytes_to_program = cut_program_after_bytes;
    }

    for (uint32_t i = 0u; i < bytes_to_program; i++) {
        assert((dst[i] & src[i]) == src[i]);
        dst[i] = (uint8_t)(dst[i] & src[i]);
    }

    if (cut_program_call == program_call_count) {
        simulated_power_lost = true;
        return false;
    }
    if (corrupt_program_call == program_call_count) {
        dst[0] = (uint8_t)(dst[0] & 0xfeu);
    }

    return true;
}

static void reset_sim_controls(void)
{
    program_call_count = 0u;
    memset(program_lengths, 0, sizeof(program_lengths));
    erase_call_count = 0u;
    memset(erase_lengths, 0, sizeof(erase_lengths));
    cut_program_call = 0u;
    cut_program_after_bytes = 0u;
    cut_erase_call = 0u;
    cut_erase_after_bytes = 0u;
    corrupt_program_call = 0u;
    simulated_power_lost = false;
}

static void reset_flash(void)
{
    memset(area0, 0xff, sizeof(area0));
    memset(area1, 0xff, sizeof(area1));
    erased_area0 = 0;
    erased_area1 = 0;
    reset_sim_controls();
}

static bool try_init_eeprom(void)
{
    stm32_eep_config_t cfg = {
        .area0_base = (uintptr_t)area0,
        .area0_size = AREA_SIZE,
        .area1_base = (uintptr_t)area1,
        .area1_size = AREA_SIZE,
        .flash_program_unit = PROGRAM_UNIT,
        .erase = sim_erase,
        .program = sim_program,
        .invalidate_cache = NULL,
    };

    return stm32_eep_init(&cfg);
}

static void init_eeprom(void)
{
    assert(try_init_eeprom());
}

static void save_flash_snapshot(void)
{
    memcpy(snapshot0, area0, sizeof(area0));
    memcpy(snapshot1, area1, sizeof(area1));
}

static void restore_flash_snapshot(void)
{
    memcpy(area0, snapshot0, sizeof(area0));
    memcpy(area1, snapshot1, sizeof(area1));
    erased_area0 = 0;
    erased_area1 = 0;
    reset_sim_controls();
}

static bool settings_equal(const stm32_eep_dxl_settings_t *left,
                           const stm32_eep_dxl_settings_t *right)
{
    return left->id == right->id &&
           left->baud_rate == right->baud_rate &&
           left->return_delay == right->return_delay &&
           left->status_return_level == right->status_return_level;
}

static uint32_t test_crc32(const void *data, uint32_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xffffffffu;

    while (len-- > 0u) {
        crc ^= *bytes++;
        for (uint32_t bit = 0u; bit < 8u; bit++) {
            const uint32_t mask = 0u - (crc & 1u);

            crc = (crc >> 1u) ^ (0xedb88320u & mask);
        }
    }
    return crc ^ 0xffffffffu;
}

static stm32_eep_record_header_t *find_test_record_header(
    uint16_t namespace_id,
    uint16_t key_id,
    uint32_t sequence)
{
    for (uint32_t offset = 0u;
         offset + sizeof(stm32_eep_record_header_t) <= AREA_SIZE;
         offset += PROGRAM_UNIT) {
        stm32_eep_record_header_t *header =
            (stm32_eep_record_header_t *)(void *)(area0 + offset);

        if (header->magic == STM32_EEP_RECORD_MAGIC &&
            header->namespace_id == namespace_id &&
            header->key_id == key_id &&
            header->sequence == sequence) {
            return header;
        }
    }
    return NULL;
}

static void test_empty_get_fails(void)
{
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(!stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
}

static void test_put_get_scalar_and_blob(void)
{
    const uint8_t blob[] = { 1u, 2u, 3u, 4u, 5u };
    uint8_t out[sizeof(blob)] = { 0u };
    uint8_t id = 0u;
    uint16_t len = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 42u));
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &id));
    assert(id == 42u);

    assert(stm32_eep_put(STM32_EEP_NS_K1_IMU, STM32_EEP_K1_CALIBRATION, blob, sizeof(blob)));
    assert(stm32_eep_get(STM32_EEP_NS_K1_IMU, STM32_EEP_K1_CALIBRATION, out, sizeof(out), &len));
    assert(len == sizeof(blob));
    assert(memcmp(blob, out, sizeof(blob)) == 0);
}

static void test_latest_wins(void)
{
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 1u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 2u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 3u));
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
    assert(value == 3u);
}

static void test_delete_and_factory_reset(void)
{
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 1u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 10u, 99u));
    assert(stm32_eep_delete(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID));
    assert(!stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
    assert(stm32_eep_get_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 10u, &value));
    assert(value == 99u);
    assert(stm32_eep_factory_reset(STM32_EEP_NS_DYNAMIXEL_HUB));
    assert(!stm32_eep_get_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 10u, &value));
}

static void test_factory_reset_near_full_preserves_other_namespaces(void)
{
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();

    for (uint8_t i = 0u; i < 10u; i++) {
        assert(stm32_eep_put_u8(STM32_EEP_NS_DYNAMIXEL_HUB, (uint16_t)(100u + i), i));
    }
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 42u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_K1_IMU, STM32_EEP_K1_MOUNT_ORIENTATION, 7u));

    assert(stm32_eep_factory_reset(STM32_EEP_NS_DYNAMIXEL_HUB));

    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
    assert(value == 42u);
    assert(stm32_eep_get_u8(STM32_EEP_NS_K1_IMU, STM32_EEP_K1_MOUNT_ORIENTATION, &value));
    assert(value == 7u);
    assert(!stm32_eep_get_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 100u, &value));
    assert(stm32_eep_put_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 200u, 11u));
    assert(stm32_eep_get_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 200u, &value));
    assert(value == 11u);
}

static void test_factory_reset_reports_obsolete_area_erase_failure(void)
{
    stm32_eep_scan_diagnostics_t diagnostics;
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            42u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 10u, 99u));

    reset_sim_controls();
    cut_erase_call = 1u;
    cut_erase_after_bytes = 0u;
    assert(!stm32_eep_factory_reset(STM32_EEP_NS_DYNAMIXEL_HUB));

    reset_sim_controls();
    init_eeprom();
    memset(&diagnostics, 0, sizeof(diagnostics));
    stm32_eep_get_scan_diagnostics(&diagnostics);
    assert(diagnostics.simultaneous_valid_area_count == 1u);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 42u);
    assert(!stm32_eep_get_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 10u, &value));
}

static void test_compaction_across_batches(void)
{
    static uint8_t flash[2][8192] __attribute__((aligned(PROGRAM_UNIT)));
    stm32_eep_config_t cfg = {
        .area0_base = (uintptr_t)flash[0],
        .area0_size = sizeof(flash[0]),
        .area1_base = (uintptr_t)flash[1],
        .area1_size = sizeof(flash[1]),
        .flash_program_unit = PROGRAM_UNIT,
        .erase = sim_erase,
        .program = sim_program,
    };
    uint8_t value;

    memset(flash, 0xff, sizeof(flash));
    reset_sim_controls();
    assert(stm32_eep_init(&cfg));

    /* Descending IDs displace earlier entries. Updates and tombstones must
     * win even if the original record was encountered in an earlier batch. */
    assert(stm32_eep_put_u8(UINT16_MAX, UINT16_MAX, 42u));
    for (int i = 129; i >= 0; --i) {
        assert(stm32_eep_put_u8(0, (uint16_t)i, (uint8_t)i));
    }
    assert(stm32_eep_put_u8(1, 64, 17));
    assert(stm32_eep_delete(0, 63));
    assert(stm32_eep_put_u8(0, 64, 99));
    assert(stm32_eep_delete(0, 128));

    /* Interrupt the second batch, reopen the original area and retry. */
    reset_sim_controls();
    cut_program_call = 70;
    cut_program_after_bytes = 8;
    assert(!stm32_eep_repair());
    assert(simulated_power_lost);
    reset_sim_controls();
    assert(stm32_eep_init(&cfg));
    assert(stm32_eep_repair());
    assert(stm32_eep_init(&cfg));
    for (uint16_t i = 0; i < 130; ++i) {
        bool present = stm32_eep_get_u8(0, i, &value);
        assert(present == (i != 63 && i != 128));
        if (present) {
            assert(value == (i == 64 ? 99 : i));
        }
    }
    assert(stm32_eep_get_u8(1, 64, &value) && value == 17);
    assert(stm32_eep_get_u8(UINT16_MAX, UINT16_MAX, &value) && value == 42);
    assert(stm32_eep_factory_reset(1));
    assert(stm32_eep_init(&cfg));
    assert(!stm32_eep_get_u8(1, 64, &value));
    assert(stm32_eep_get_u8(0, 64, &value) && value == 99);
    assert(stm32_eep_get_u8(UINT16_MAX, UINT16_MAX, &value) && value == 42);
}

static void test_compaction_preserves_latest(void)
{
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    for (uint8_t i = 0u; i < 20u; i++) {
        assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, i));
    }
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
    assert(value == 19u);
    assert((erased_area0 + erased_area1) > 0);
}

static void test_corrupt_record_is_ignored(void)
{
    stm32_eep_scan_diagnostics_t diagnostics;
    uint8_t value = 0u;
    uint8_t *cursor;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 7u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 8u));

    cursor = area0;
    for (uint32_t i = 0u; i < AREA_SIZE; i++) {
        if (cursor[i] == 8u) {
            cursor[i] = 0u;
            break;
        }
    }

    reset_sim_controls();
    init_eeprom();
    memset(&diagnostics, 0, sizeof(diagnostics));
    stm32_eep_get_scan_diagnostics(&diagnostics);
    assert(diagnostics.invalid_record_payload_count == 1u);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &value));
    assert(value == 7u);
}

static void test_repair_discards_corrupt_records(void)
{
    stm32_eep_record_header_t *header;
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            7u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            8u));

    header = find_test_record_header(STM32_EEP_NS_COMMON,
                                     STM32_EEP_KEY_DXL_ID,
                                     2u);
    assert(header != NULL);
    ((uint8_t *)(void *)(header + 1))[0] = 0u;

    assert(stm32_eep_repair());
    assert(erased_area0 == 1);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);

    reset_sim_controls();
    init_eeprom();
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);
}

static void test_torn_record_is_reported_while_previous_value_survives(void)
{
    stm32_eep_scan_diagnostics_t diagnostics;
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            7u));

    reset_sim_controls();
    cut_program_call = 1u;
    cut_program_after_bytes = 8u;
    assert(!stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                             STM32_EEP_KEY_DXL_ID,
                             8u));

    reset_sim_controls();
    init_eeprom();
    memset(&diagnostics, 0, sizeof(diagnostics));
    stm32_eep_get_scan_diagnostics(&diagnostics);
    assert(diagnostics.invalid_record_header_count != 0u);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);
}

static void test_invalid_record_flags_are_diagnostic_and_fail_closed(void)
{
    stm32_eep_record_header_t *header;
    stm32_eep_record_header_t rewritten;
    stm32_eep_scan_diagnostics_t diagnostics;
    uint8_t value = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            7u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            8u));

    header = find_test_record_header(STM32_EEP_NS_COMMON,
                                     STM32_EEP_KEY_DXL_ID,
                                     2u);
    assert(header != NULL);
    rewritten = *header;
    rewritten.flags = 0x8000u;
    rewritten.header_crc32 = 0u;
    rewritten.header_crc32 =
        test_crc32(&rewritten, sizeof(rewritten));
    memcpy(header, &rewritten, sizeof(rewritten));

    reset_sim_controls();
    init_eeprom();
    memset(&diagnostics, 0, sizeof(diagnostics));
    stm32_eep_get_scan_diagnostics(&diagnostics);
    assert(diagnostics.invalid_record_flags_count == 1u);

    /*
     * The unknown-flag record must not override, delete, or otherwise affect
     * the preceding known-valid value.
     */
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);

    /* Compaction must copy the prior valid value, never the unknown record. */
    for (uint8_t i = 0u; i < 20u; i++) {
        assert(stm32_eep_put_u8(STM32_EEP_NS_DYNAMIXEL_HUB, 100u, i));
    }
    assert((erased_area0 + erased_area1) > 0);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);

    /*
     * A tombstone carrying a payload is also outside the format contract and
     * must not delete the preceding value.
     */
    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            7u));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            8u));
    header = find_test_record_header(STM32_EEP_NS_COMMON,
                                     STM32_EEP_KEY_DXL_ID,
                                     2u);
    assert(header != NULL);
    rewritten = *header;
    rewritten.flags = STM32_EEP_FLAG_DELETED;
    rewritten.header_crc32 = 0u;
    rewritten.header_crc32 =
        test_crc32(&rewritten, sizeof(rewritten));
    memcpy(header, &rewritten, sizeof(rewritten));

    reset_sim_controls();
    init_eeprom();
    memset(&diagnostics, 0, sizeof(diagnostics));
    stm32_eep_get_scan_diagnostics(&diagnostics);
    assert(diagnostics.invalid_record_flags_count == 1u);
    assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            &value));
    assert(value == 7u);
}

static void test_blob_append_power_cut_never_exposes_partial_payload(void)
{
    uint8_t previous[64u];
    uint8_t replacement[64u];
    uint8_t loaded[64u];
    uint16_t loaded_len;
    uint32_t programmed_length;

    for (uint32_t i = 0u; i < sizeof(previous); i++) {
        previous[i] = (uint8_t)(i ^ 0x5au);
        replacement[i] = (uint8_t)(i ^ 0xa5u);
    }

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put(STM32_EEP_NS_K1_IMU,
                         STM32_EEP_K1_CALIBRATION,
                         previous,
                         sizeof(previous)));
    save_flash_snapshot();

    /* Measure the single append program operation including aligned padding. */
    restore_flash_snapshot();
    assert(stm32_eep_put(STM32_EEP_NS_K1_IMU,
                         STM32_EEP_K1_CALIBRATION,
                         replacement,
                         sizeof(replacement)));
    assert(program_call_count == 1u);
    programmed_length = program_lengths[0u];
    assert(programmed_length >=
           sizeof(stm32_eep_record_header_t) + sizeof(replacement));

    for (uint32_t cut = 0u; cut <= programmed_length; cut++) {
        bool previous_visible;
        bool replacement_visible;

        restore_flash_snapshot();
        cut_program_call = 1u;
        cut_program_after_bytes = cut;
        assert(!stm32_eep_put(STM32_EEP_NS_K1_IMU,
                              STM32_EEP_K1_CALIBRATION,
                              replacement,
                              sizeof(replacement)));

        reset_sim_controls();
        init_eeprom();
        memset(loaded, 0, sizeof(loaded));
        loaded_len = 0u;
        assert(stm32_eep_get(STM32_EEP_NS_K1_IMU,
                             STM32_EEP_K1_CALIBRATION,
                             loaded,
                             sizeof(loaded),
                             &loaded_len));
        assert(loaded_len == sizeof(loaded));
        previous_visible =
            memcmp(loaded, previous, sizeof(loaded)) == 0;
        replacement_visible =
            memcmp(loaded, replacement, sizeof(loaded)) == 0;
        assert(previous_visible != replacement_visible);
    }
}

static void test_interrupted_first_header(void)
{
    for (unsigned cut = 0; cut < 16; ++cut) {
        reset_flash();
        cut_program_call = 1;
        cut_program_after_bytes = cut;
        assert(!try_init_eeprom());
        reset_sim_controls();
        init_eeprom();
        assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, 7));
        init_eeprom();
        uint8_t id;
        assert(stm32_eep_get_u8(STM32_EEP_NS_COMMON, STM32_EEP_KEY_DXL_ID, &id) && id == 7);
    }
    reset_flash();
    area1[0] = 0;
    assert(!try_init_eeprom() && !erase_call_count);
    reset_flash();
    area0[0] = 0;
    assert(!try_init_eeprom() && !erase_call_count);
}

static void test_corrupt_storage_is_not_silently_erased(void)
{
    uint8_t before0[AREA_SIZE];
    uint8_t before1[AREA_SIZE];
    int erase0_before;
    int erase1_before;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            7u));
    area0[0u] = 0u;
    memcpy(before0, area0, sizeof(before0));
    memcpy(before1, area1, sizeof(before1));
    erase0_before = erased_area0;
    erase1_before = erased_area1;

    assert(!try_init_eeprom());
    assert(memcmp(before0, area0, sizeof(before0)) == 0);
    assert(memcmp(before1, area1, sizeof(before1)) == 0);
    assert(erased_area0 == erase0_before);
    assert(erased_area1 == erase1_before);
}

static void test_dxl_settings_commit_load_and_noop(void)
{
    const stm32_eep_dxl_settings_t first = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t second = { 42u, 3u, 7u, 1u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 99u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND);
    assert(generation == 0u);

    assert(stm32_eep_dxl_settings_commit(&first, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(generation == 1u);
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 1u);
    assert(settings_equal(&loaded, &first));

    reset_sim_controls();
    erased_area0 = 0;
    erased_area1 = 0;
    assert(stm32_eep_dxl_settings_commit(&first, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED);
    assert(generation == 1u);
    assert(program_call_count == 0u);
    assert(erased_area0 == 0);
    assert(erased_area1 == 0);

    assert(stm32_eep_dxl_settings_commit(&second, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(generation == 2u);
    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 2u);
    assert(settings_equal(&loaded, &second));
}

static void test_dxl_settings_invalid_is_fail_loud(void)
{
    stm32_eep_dxl_settings_t settings = { 253u, 8u, 0u, 2u };
    uint32_t generation = 99u;

    reset_flash();
    init_eeprom();
    reset_sim_controls();

    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(generation == 0u);
    assert(program_call_count == 0u);

    settings.id = 1u;
    settings.baud_rate = 9u;
    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(program_call_count == 0u);

    settings.baud_rate = 8u;
    settings.return_delay = 255u;
    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(program_call_count == 0u);

    settings.return_delay = 0u;
    settings.status_return_level = 3u;
    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(program_call_count == 0u);
}

static void test_dxl_settings_legacy_migration_is_explicit(void)
{
    const stm32_eep_dxl_settings_t expected = { 17u, 8u, 4u, 2u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 99u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            expected.id));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_BAUD_RATE,
                            expected.baud_rate));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_RETURN_DELAY,
                            expected.return_delay));
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_STATUS_RETURN_LEVEL,
                            expected.status_return_level));

    assert(stm32_eep_dxl_settings_load_legacy(&loaded) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED);
    assert(settings_equal(&loaded, &expected));
    assert(stm32_eep_dxl_settings_load_or_legacy(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED);
    assert(generation == 0u);
    assert(settings_equal(&loaded, &expected));

    assert(stm32_eep_dxl_settings_commit(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(generation == 1u);
    assert(stm32_eep_dxl_settings_load_or_legacy(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 1u);
    assert(settings_equal(&loaded, &expected));

    reset_flash();
    init_eeprom();
    assert(stm32_eep_put_u8(STM32_EEP_NS_COMMON,
                            STM32_EEP_KEY_DXL_ID,
                            expected.id));
    assert(stm32_eep_dxl_settings_load_legacy(&loaded) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(stm32_eep_dxl_settings_load_or_legacy(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
}

static void assert_old_or_new_committed(
    const stm32_eep_dxl_settings_t *old_settings,
    uint32_t old_generation,
    const stm32_eep_dxl_settings_t *new_settings,
    uint32_t new_generation)
{
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    stm32_eep_dxl_settings_result_t result;
    uint32_t generation = 0u;

    reset_sim_controls();
    init_eeprom();
    result = stm32_eep_dxl_settings_load(&loaded, &generation);
    assert(result == STM32_EEP_DXL_SETTINGS_RESULT_LOADED ||
           result == STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED);
    if (settings_equal(&loaded, old_settings)) {
        assert(generation == old_generation);
    } else {
        assert(settings_equal(&loaded, new_settings));
        assert(generation == new_generation);
    }
}

static void test_dxl_settings_power_cut_at_each_write_phase(void)
{
    const stm32_eep_dxl_settings_t old_settings = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t new_settings = { 202u, 7u, 9u, 1u };
    stm32_eep_dxl_settings_result_t result;
    uint32_t generation = 0u;
    uint32_t slot_program_length;
    uint32_t commit_program_length;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_commit(&old_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    save_flash_snapshot();

    restore_flash_snapshot();
    init_eeprom();
    reset_sim_controls();
    assert(stm32_eep_dxl_settings_commit(&new_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(program_call_count == 2u);
    slot_program_length = program_lengths[0u];
    commit_program_length = program_lengths[1u];
    assert(slot_program_length > 0u);
    assert(commit_program_length > 0u);

    for (uint32_t cut = 0u; cut <= slot_program_length; cut++) {
        restore_flash_snapshot();
        init_eeprom();
        reset_sim_controls();
        cut_program_call = 1u;
        cut_program_after_bytes = cut;
        result = stm32_eep_dxl_settings_commit(&new_settings, &generation);
        assert(result == STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);
        assert_old_or_new_committed(&old_settings, 1u, &new_settings, 2u);
    }

    for (uint32_t cut = 0u; cut <= commit_program_length; cut++) {
        restore_flash_snapshot();
        init_eeprom();
        reset_sim_controls();
        cut_program_call = 2u;
        cut_program_after_bytes = cut;
        result = stm32_eep_dxl_settings_commit(&new_settings, &generation);
        assert(result == STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);
        assert_old_or_new_committed(&old_settings, 1u, &new_settings, 2u);
    }
}

static void test_dxl_settings_slot_only_first_commit_is_invalid(void)
{
    const stm32_eep_dxl_settings_t settings = { 1u, 8u, 0u, 2u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    reset_sim_controls();
    cut_program_call = 2u;
    cut_program_after_bytes = 0u;
    assert(stm32_eep_dxl_settings_commit(&settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);

    reset_sim_controls();
    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
    assert(stm32_eep_dxl_settings_load_or_legacy(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_INVALID);
}

static void test_dxl_settings_inactive_residue_is_recovered_and_repaired(void)
{
    const stm32_eep_dxl_settings_t committed = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t interrupted = { 202u, 7u, 9u, 1u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_commit(&committed, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);

    reset_sim_controls();
    cut_program_call = 2u;
    cut_program_after_bytes = 0u;
    assert(stm32_eep_dxl_settings_commit(&interrupted, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);

    reset_sim_controls();
    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED);
    assert(generation == 1u);
    assert(settings_equal(&loaded, &committed));

    reset_sim_controls();
    assert(stm32_eep_dxl_settings_commit(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(generation == 2u);
    assert(program_call_count == 2u);
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 2u);
    assert(settings_equal(&loaded, &committed));

    reset_sim_controls();
    assert(stm32_eep_dxl_settings_commit(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED);
    assert(program_call_count == 0u);
}

static void test_dxl_settings_readback_failures_preserve_commit(void)
{
    const stm32_eep_dxl_settings_t old_settings = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t new_settings = { 202u, 7u, 9u, 1u };
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_commit(&old_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    save_flash_snapshot();

    restore_flash_snapshot();
    init_eeprom();
    reset_sim_controls();
    corrupt_program_call = 1u;
    assert(stm32_eep_dxl_settings_commit(&new_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED);
    assert_old_or_new_committed(&old_settings, 1u, &new_settings, 2u);

    restore_flash_snapshot();
    init_eeprom();
    reset_sim_controls();
    corrupt_program_call = 2u;
    assert(stm32_eep_dxl_settings_commit(&new_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED);
    assert_old_or_new_committed(&old_settings, 1u, &new_settings, 2u);
}

static void test_dxl_settings_recovery_is_not_silent(void)
{
    const stm32_eep_dxl_settings_t first = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t second = { 2u, 7u, 1u, 2u };
    const stm32_eep_dxl_settings_t interrupted = { 3u, 6u, 2u, 1u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    assert(stm32_eep_dxl_settings_commit(&first, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    assert(stm32_eep_dxl_settings_commit(&second, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);

    reset_sim_controls();
    corrupt_program_call = 2u;
    assert(stm32_eep_dxl_settings_commit(&interrupted, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED);
    reset_sim_controls();
    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED);
    assert(generation == 2u);
    assert(settings_equal(&loaded, &second));
}

static void test_dxl_settings_survive_log_compaction(void)
{
    stm32_eep_dxl_settings_t expected = { 1u, 8u, 0u, 2u };
    stm32_eep_dxl_settings_t loaded = { 0u, 0u, 0u, 0u };
    uint32_t generation = 0u;

    reset_flash();
    init_eeprom();
    for (uint8_t id = 1u; id <= 40u; id++) {
        expected.id = id;
        expected.return_delay = (uint8_t)(id % 20u);
        assert(stm32_eep_dxl_settings_commit(&expected, &generation) ==
               STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
        assert(generation == id);
    }
    assert(erased_area0 > 0);
    assert(erased_area1 > 0);

    init_eeprom();
    assert(stm32_eep_dxl_settings_load(&loaded, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_LOADED);
    assert(generation == 40u);
    assert(settings_equal(&loaded, &expected));
}

static void test_dxl_settings_power_cut_during_compaction(void)
{
    stm32_eep_dxl_settings_t old_settings = { 1u, 8u, 0u, 2u };
    const stm32_eep_dxl_settings_t new_settings = { 6u, 7u, 3u, 1u };
    stm32_eep_dxl_settings_result_t result;
    uint32_t generation = 0u;
    uint32_t successful_program_calls;
    uint32_t successful_erase_calls;
    uint32_t successful_program_lengths[32u];
    uint32_t successful_erase_lengths[8u];

    reset_flash();
    init_eeprom();
    for (uint8_t id = 1u; id <= 5u; id++) {
        old_settings.id = id;
        assert(stm32_eep_dxl_settings_commit(&old_settings, &generation) ==
               STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    }
    assert(generation == 5u);
    save_flash_snapshot();

    restore_flash_snapshot();
    init_eeprom();
    reset_sim_controls();
    assert(stm32_eep_dxl_settings_commit(&new_settings, &generation) ==
           STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED);
    successful_program_calls = program_call_count;
    successful_erase_calls = erase_call_count;
    assert(successful_program_calls > 2u);
    assert(successful_erase_calls == 1u);
    memcpy(successful_program_lengths,
           program_lengths,
           sizeof(successful_program_lengths));
    memcpy(successful_erase_lengths,
           erase_lengths,
           sizeof(successful_erase_lengths));

    for (uint32_t call = 1u; call <= successful_program_calls; call++) {
        uint32_t length = successful_program_lengths[call - 1u];

        assert(length > 0u);
        for (uint32_t cut = 0u; cut <= length; cut++) {
            restore_flash_snapshot();
            init_eeprom();
            reset_sim_controls();
            cut_program_call = call;
            cut_program_after_bytes = cut;
            result = stm32_eep_dxl_settings_commit(&new_settings, &generation);
            assert(result == STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);
            assert_old_or_new_committed(&old_settings,
                                        5u,
                                        &new_settings,
                                        6u);
        }
    }

    for (uint32_t call = 1u; call <= successful_erase_calls; call++) {
        uint32_t length = successful_erase_lengths[call - 1u];

        assert(length == AREA_SIZE);
        for (uint32_t cut = 0u; cut <= length; cut++) {
            restore_flash_snapshot();
            init_eeprom();
            reset_sim_controls();
            cut_erase_call = call;
            cut_erase_after_bytes = cut;
            result = stm32_eep_dxl_settings_commit(&new_settings, &generation);
            assert(result == STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED);
            assert_old_or_new_committed(&old_settings,
                                        5u,
                                        &new_settings,
                                        6u);
        }
    }

    for (uint32_t call = 1u; call <= successful_program_calls; call++) {
        restore_flash_snapshot();
        init_eeprom();
        reset_sim_controls();
        corrupt_program_call = call;
        result = stm32_eep_dxl_settings_commit(&new_settings, &generation);
        assert(result == STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED ||
               result == STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED);
        assert_old_or_new_committed(&old_settings,
                                    5u,
                                    &new_settings,
                                    6u);
    }
}

static void test_verified_write(void)
{
    const uint32_t old = 23u, next = 77u;
    uint32_t readback = 0;
    reset_flash();
    init_eeprom();
    stm32_eep_verification_t r = stm32_eep_put_verified(1, 2, &old, sizeof(old), &readback);
    assert(r.write_ok && r.matched && readback == old);
    const unsigned calls = program_call_count;
    assert(!stm32_eep_put_verified(1, 2, NULL, 4, &readback).matched);
    assert(!stm32_eep_put_verified(1, 2, &readback, 4, &readback).matched);
    assert(program_call_count == calls);
    save_flash_snapshot();
    const uint32_t size = program_lengths[calls - 1u];
    for (unsigned i = 0; i <= size; ++i) {
        restore_flash_snapshot();
        reset_sim_controls();
        init_eeprom();
        cut_program_call = 1;
        cut_program_after_bytes = i;
        r = stm32_eep_put_verified(1, 2, &next, sizeof(next), &readback);
        assert(!r.write_ok && r.read_ok && r.length == sizeof(next));
        assert(r.matched == (readback == next));
        if (!i) assert(!r.matched);
        if (i == size) assert(r.matched);
        reset_sim_controls();
        init_eeprom();
        uint32_t durable;
        assert(stm32_eep_get(1, 2, &durable, sizeof(durable), NULL));
        assert(durable == (r.matched ? next : old));
    }
    restore_flash_snapshot();
    reset_sim_controls();
    init_eeprom();
    corrupt_program_call = 1;
    r = stm32_eep_put_verified(1, 2, &next, sizeof(next), &readback);
    assert(r.write_ok && !r.matched && readback == old);
}

int main(void)
{
    test_verified_write();
    test_empty_get_fails();
    test_put_get_scalar_and_blob();
    test_latest_wins();
    test_delete_and_factory_reset();
    test_factory_reset_near_full_preserves_other_namespaces();
    test_factory_reset_reports_obsolete_area_erase_failure();
    test_compaction_preserves_latest();
    test_compaction_across_batches();
    test_corrupt_record_is_ignored();
    test_repair_discards_corrupt_records();
    test_torn_record_is_reported_while_previous_value_survives();
    test_invalid_record_flags_are_diagnostic_and_fail_closed();
    test_blob_append_power_cut_never_exposes_partial_payload();
    test_interrupted_first_header();
    test_corrupt_storage_is_not_silently_erased();
    test_dxl_settings_commit_load_and_noop();
    test_dxl_settings_invalid_is_fail_loud();
    test_dxl_settings_legacy_migration_is_explicit();
    test_dxl_settings_power_cut_at_each_write_phase();
    test_dxl_settings_slot_only_first_commit_is_invalid();
    test_dxl_settings_inactive_residue_is_recovered_and_repaired();
    test_dxl_settings_readback_failures_preserve_commit();
    test_dxl_settings_recovery_is_not_silent();
    test_dxl_settings_survive_log_compaction();
    test_dxl_settings_power_cut_during_compaction();
    puts("stm32_eeprom tests passed");
    return 0;
}
