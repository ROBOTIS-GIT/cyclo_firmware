#include "bootloader.h"
#include "cyclo_dxl_baud.h"
#include "bootloader_entry.h"
#include "bootloader_vcp.h"

#include <assert.h>
#include <string.h>

#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

#include "sim_flash.h"

static bool vcp_configured;
static bool vcp_hw_busy;
static bool vcp_tx_result;
static uint8_t vcp_last_tx[16];
static uint16_t vcp_last_tx_len;
static bl_entry_request_t entry_request_mem;

static void make_ctx(bl_context_t *ctx)
{
    const bl_config_t cfg = make_config();

    reset_sim();
    bl_init(ctx, &cfg);
}

static uint8_t status_result(const uint8_t *packet)
{
    assert(packet[7] == BL_INSTR_STATUS);
    return packet[8];
}

static void process(bl_context_t *ctx, uint8_t instruction,
                    const uint8_t *params, uint16_t params_len,
                    uint8_t *response, uint16_t *response_len)
{
    uint8_t packet[BL_MAX_PACKET_SIZE];
    uint16_t packet_len = bl_build_packet(BL_RECOVERY_ID, instruction, params, params_len,
                                          packet, sizeof(packet));
    assert(packet_len > 0u);
    uint8_t result = bl_process_packet(ctx, packet, packet_len, response, response_len,
                                       BL_MAX_PACKET_SIZE);
    assert(result == status_result(response));
}

static void write_u32_le(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value & 0xffu);
    out[1] = (uint8_t)((value >> 8) & 0xffu);
    out[2] = (uint8_t)((value >> 16) & 0xffu);
    out[3] = (uint8_t)((value >> 24) & 0xffu);
}

static uint8_t begin_update(bl_context_t *ctx, uint32_t image_size)
{
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0u;
    uint8_t params[12 + BL_UID_SIZE] = {0};
    memcpy(params + 12, ctx->cfg.device_uid, BL_UID_SIZE);

    write_u32_le(&params[0], image_size);
    write_u32_le(&params[4], 0x12345678u);
    process(
        ctx,
        BL_INSTR_BEGIN,
        params,
        sizeof(params),
        response,
        &response_len);
    assert(response_len > 0u);
    return status_result(response);
}

static void test_stream_parser(void)
{
    uint8_t packet[32];
    uint16_t packet_len = bl_build_packet(BL_RECOVERY_ID, BL_INSTR_INFO, NULL, 0, packet, sizeof(packet));
    bl_stream_t stream;
    uint8_t parsed[32];
    uint16_t parsed_len = 0;

    bl_stream_init(&stream);
    assert(bl_stream_push(&stream, 0x00, parsed, &parsed_len) == 0);
    for (uint16_t i = 0; i < packet_len - 1u; i++) {
        assert(bl_stream_push(&stream, packet[i], parsed, &parsed_len) == 0);
    }
    assert(bl_stream_push(&stream, packet[packet_len - 1u], parsed, &parsed_len) == 1);
    assert(parsed_len == packet_len);
    assert(memcmp(parsed, packet, packet_len) == 0);
}

static void test_info_v1_golden(void)
{
    static const uint8_t expected[] = {
        0xffu, 0xffu, 0xfdu, 0x0bu, 0x01u, 0x30u, 0x00u, 0x55u,
        0x00u, 0x01u, 0x01u, 0x00u, 0x00u, 0x00u, 0x02u, 0x08u,
        0x00u, 0x80u, 0x02u, 0x00u, 0x20u, 0x00u, 0x00u, 0x04u,
        0x01u, 0x78u, 0x56u, 0x34u, 0x12u, 0xefu, 0xcdu, 0xabu,
        0x89u, 0x04u, 0x74u, 0x65u, 0x73u, 0x74u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
        0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u, 0xdbu,
    };
    bl_config_t cfg = make_config();
    bl_context_t ctx;
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0u;

    make_ctx_with_config(&ctx, &cfg);
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_APP_SIZE] = 0x12345678u;
    meta_u32[STM32_EEP_BOOT_APP_CRC32] = 0x89abcdefu;

    process(
        &ctx,
        BL_INSTR_INFO,
        NULL,
        0u,
        response,
        &response_len);
    assert(response_len == sizeof(expected));
    assert(memcmp(response, expected, sizeof(expected)) == 0);
}

static void test_update_flow(void)
{
    bl_context_t ctx;
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0;
    uint8_t image[64];
    uint8_t params[80];

    make_ctx(&ctx);
    memset(image, 0xa5, sizeof(image));
    image[0] = 0x00;
    image[1] = 0x00;
    image[2] = 0x02;
    image[3] = 0x20;
    image[4] = 0x01;
    image[5] = 0x00;
    image[6] = 0x02;
    image[7] = 0x08;

    uint32_t image_crc = bl_crc32(image, sizeof(image));
    params[0] = sizeof(image) & 0xffu;
    params[1] = (sizeof(image) >> 8) & 0xffu;
    params[2] = 0;
    params[3] = 0;
    params[4] = image_crc & 0xffu;
    params[5] = (image_crc >> 8) & 0xffu;
    params[6] = (image_crc >> 16) & 0xffu;
    params[7] = (image_crc >> 24) & 0xffu;
    write_u32_le(params + 8, 1);
    memcpy(params + 12, ctx.cfg.device_uid, BL_UID_SIZE);
    process(&ctx, BL_INSTR_BEGIN, params, 12 + BL_UID_SIZE, response, &response_len);
    assert(response_len > 0u && status_result(response) == BL_RESULT_OK);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);

    memset(params, 0, sizeof(params));
    params[4] = sizeof(image);
    uint32_t chunk_crc = bl_crc32(image, sizeof(image));
    params[6] = chunk_crc & 0xffu;
    params[7] = (chunk_crc >> 8) & 0xffu;
    params[8] = (chunk_crc >> 16) & 0xffu;
    params[9] = (chunk_crc >> 24) & 0xffu;
    memcpy(&params[10], image, sizeof(image));
    process(&ctx, BL_INSTR_WRITE, params, (uint16_t)(10u + sizeof(image)), response, &response_len);
    assert(status_result(response) == BL_RESULT_OK);

    process(&ctx, BL_INSTR_VERIFY, NULL, 0, response, &response_len);
    assert(status_result(response) == BL_RESULT_OK);
    process(&ctx, BL_INSTR_COMMIT, NULL, 0, response, &response_len);
    assert(status_result(response) == BL_RESULT_OK);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 1u);
    assert(meta_u32[STM32_EEP_BOOT_APP_BASE] == SIM_APP_BASE);
}

static void test_commit_metadata_failures_keep_app_invalid(void)
{
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len;

    /*
     * COMMIT publishes five u32 metadata words before APP_VALID. A simulated
     * power loss/failure before any one of those writes must leave a rebooted
     * bootloader unable to accept the partially published image.
     */
    for (uint32_t failed_write = 1u; failed_write <= 5u; failed_write++) {
        const bl_config_t cfg = make_config();
        bl_context_t ctx;
        bl_context_t rebooted;

        make_ctx_with_config(&ctx, &cfg);
        ctx.update_started = true;
        ctx.verified = true;
        ctx.expected_size = 64u;
        ctx.expected_crc32 = 0x12345678u;
        ctx.expected_version = 0x00020001u;
        meta_u8[STM32_EEP_BOOT_APP_VALID] = 0u;
        meta_put_u32_fail_on_call = failed_write;
        response_len = 0u;

        process(&ctx,
                BL_INSTR_COMMIT,
                NULL,
                0u,
                response,
                &response_len);
        assert(status_result(response) == BL_RESULT_FLASH_ERROR);
        assert(meta_put_u32_call_count == failed_write);
        assert(meta_put_u8_call_count == 0u);
        assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
        assert(ctx.update_started);
        assert(ctx.verified);

        bl_init(&rebooted, &cfg);
        assert(!bl_app_metadata_valid(&rebooted));
    }

    /*
     * APP_VALID is the final publication write. If that write fails, all
     * descriptive metadata may exist, but reboot must still reject the app.
     */
    {
        const bl_config_t cfg = make_config();
        bl_context_t ctx;
        bl_context_t rebooted;

        make_ctx_with_config(&ctx, &cfg);
        ctx.update_started = true;
        ctx.verified = true;
        ctx.expected_size = 64u;
        ctx.expected_crc32 = 0x12345678u;
        ctx.expected_version = 0x00020001u;
        meta_u8[STM32_EEP_BOOT_APP_VALID] = 0u;
        meta_put_u8_fail_on_call = 1u;
        response_len = 0u;

        process(&ctx,
                BL_INSTR_COMMIT,
                NULL,
                0u,
                response,
                &response_len);
        assert(status_result(response) == BL_RESULT_FLASH_ERROR);
        assert(meta_put_u32_call_count == 5u);
        assert(meta_put_u8_call_count == 1u);
        assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
        assert(ctx.update_started);
        assert(ctx.verified);

        bl_init(&rebooted, &cfg);
        assert(!bl_app_metadata_valid(&rebooted));
    }
}

static void test_begin_uses_c5_erase_geometry(void)
{
    static const struct {
        uint32_t image_size;
        uint32_t erase_length;
    } cases[] = {
        {1u, 0x00002000u},
        {0x00002000u, 0x00002000u},
        {0x00002001u, 0x00004000u},
        {0x00020000u, 0x00020000u},
        {0x00020001u, 0x00022000u},
        {134936u, 0x00022000u},
        {0x00028000u, 0x00028000u},
    };

    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++) {
        bl_context_t ctx;

        make_ctx(&ctx);
        meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_OK;

        assert(begin_update(&ctx, cases[i].image_size) == BL_RESULT_OK);
        assert(erase_call_count == 1u);
        assert(erase_last_address == SIM_APP_BASE);
        assert(erase_last_length == cases[i].erase_length);
        assert(erase_last_length <= SIM_FLASH_SIZE);
        assert((erase_last_length % SIM_ERASE_UNIT) == 0u);
        assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
        assert(
            meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
            BL_UPDATE_RESULT_IN_PROGRESS);
        assert(ctx.update_started);
        assert(ctx.expected_size == cases[i].image_size);
    }
}

static void test_begin_rejects_outside_c5_slot_without_side_effects(void)
{
    static const uint32_t rejected_sizes[] = {
        0u,
        SIM_FLASH_SIZE + 1u,
        UINT32_MAX,
    };

    for (size_t i = 0u;
         i < sizeof(rejected_sizes) / sizeof(rejected_sizes[0]);
         i++) {
        bl_context_t ctx;

        make_ctx(&ctx);
        meta_u8[STM32_EEP_BOOT_APP_VALID] = 0x5au;
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = 0xa5a5a5a5u;

        assert(begin_update(&ctx, rejected_sizes[i]) == BL_RESULT_BAD_LENGTH);
        assert(erase_call_count == 0u);
        assert(meta_put_u8_call_count == 0u);
        assert(meta_put_u32_call_count == 0u);
        assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0x5au);
        assert(
            meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
            0xa5a5a5a5u);
        assert(!ctx.update_started);
    }
}

static void test_begin_rejects_invalid_geometry_without_side_effects(void)
{
    enum {
        INVALID_ZERO_ERASE_UNIT,
        INVALID_MISALIGNED_APP_BASE,
        INVALID_MISALIGNED_APP_SIZE,
        INVALID_WRAP_PRONE_APP_SIZE,
        INVALID_WRAPPED_APP_PARTITION,
        INVALID_ZERO_PROGRAM_UNIT,
        INVALID_OVERSIZED_PROGRAM_UNIT,
        INVALID_ERASE_PROGRAM_GEOMETRY,
        INVALID_PREFERRED_CHUNK_GEOMETRY,
        INVALID_CASE_COUNT,
    };

    for (unsigned int test_case = 0u;
         test_case < INVALID_CASE_COUNT;
         test_case++) {
        bl_context_t ctx;
        bl_config_t cfg = make_config();

        switch (test_case) {
        case INVALID_ZERO_ERASE_UNIT:
            cfg.app_erase_unit = 0u;
            break;
        case INVALID_MISALIGNED_APP_BASE:
            cfg.app_base++;
            break;
        case INVALID_MISALIGNED_APP_SIZE:
            cfg.app_max_size--;
            break;
        case INVALID_WRAP_PRONE_APP_SIZE:
            cfg.app_base = 0u;
            cfg.app_max_size = UINT32_MAX;
            break;
        case INVALID_WRAPPED_APP_PARTITION:
            cfg.app_base = UINT32_MAX - SIM_ERASE_UNIT + 1u;
            cfg.app_max_size = 2u * SIM_ERASE_UNIT;
            break;
        case INVALID_ZERO_PROGRAM_UNIT:
            cfg.flash_program_unit = 0u;
            break;
        case INVALID_OVERSIZED_PROGRAM_UNIT:
            cfg.flash_program_unit = 64u;
            break;
        case INVALID_ERASE_PROGRAM_GEOMETRY:
            cfg.flash_program_unit = 24u;
            break;
        case INVALID_PREFERRED_CHUNK_GEOMETRY:
            cfg.preferred_chunk_size = 1000u;
            break;
        default:
            assert(false);
        }

        make_ctx_with_config(&ctx, &cfg);
        meta_u8[STM32_EEP_BOOT_APP_VALID] = 0x3cu;
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = 0xc3c3c3c3u;

        assert(begin_update(&ctx, 1u) == BL_RESULT_FLASH_ERROR);
        assert(erase_call_count == 0u);
        assert(meta_put_u8_call_count == 0u);
        assert(meta_put_u32_call_count == 0u);
        assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0x3cu);
        assert(
            meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
            0xc3c3c3c3u);
        assert(!ctx.update_started);
    }
}

static void test_begin_erase_failure_is_latched(void)
{
    bl_context_t ctx;

    make_ctx(&ctx);
    memset(flash_mem, 0x96, sizeof(flash_mem));
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_OK;
    erase_result = false;

    assert(begin_update(&ctx, 134936u) == BL_RESULT_FLASH_ERROR);
    assert(erase_call_count == 1u);
    assert(erase_last_address == SIM_APP_BASE);
    assert(erase_last_length == 0x00022000u);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 2u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
    assert(
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
        BL_UPDATE_RESULT_FAILED);
    assert(flash_mem[0] == 0x96u);
    assert(flash_mem[sizeof(flash_mem) - 1u] == 0x96u);
    assert(!ctx.update_started);
}

static void test_begin_metadata_failures_do_not_erase(void)
{
    bl_context_t ctx;

    make_ctx(&ctx);
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_OK;
    meta_put_u8_result = false;

    assert(begin_update(&ctx, 134936u) == BL_RESULT_FLASH_ERROR);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 0u);
    assert(erase_call_count == 0u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 1u);
    assert(
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
        BL_UPDATE_RESULT_OK);
    assert(!ctx.update_started);

    make_ctx(&ctx);
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_OK;
    meta_put_u32_result = false;

    assert(begin_update(&ctx, 134936u) == BL_RESULT_FLASH_ERROR);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 1u);
    assert(erase_call_count == 0u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
    assert(
        meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
        BL_UPDATE_RESULT_OK);
    assert(!ctx.update_started);
}

static void test_abort_metadata_failures_are_reported(void)
{
    bl_context_t ctx;
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0u;

    make_ctx(&ctx);
    ctx.update_started = true;
    ctx.verified = true;
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_IN_PROGRESS;

    process(&ctx,
            BL_INSTR_ABORT,
            NULL,
            0u,
            response,
            &response_len);
    assert(status_result(response) == BL_RESULT_OK);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 1u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
    assert(meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
           BL_UPDATE_RESULT_ABORTED);
    assert(!ctx.update_started);
    assert(!ctx.verified);

    make_ctx(&ctx);
    ctx.update_started = true;
    ctx.verified = true;
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_IN_PROGRESS;
    meta_put_u8_result = false;

    process(&ctx,
            BL_INSTR_ABORT,
            NULL,
            0u,
            response,
            &response_len);
    assert(status_result(response) == BL_RESULT_FLASH_ERROR);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 1u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 1u);
    assert(meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
           BL_UPDATE_RESULT_ABORTED);
    assert(!ctx.update_started);
    assert(!ctx.verified);

    make_ctx(&ctx);
    ctx.update_started = true;
    ctx.verified = true;
    meta_u8[STM32_EEP_BOOT_APP_VALID] = 1u;
    meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] = BL_UPDATE_RESULT_IN_PROGRESS;
    meta_put_u32_result = false;

    process(&ctx,
            BL_INSTR_ABORT,
            NULL,
            0u,
            response,
            &response_len);
    assert(status_result(response) == BL_RESULT_FLASH_ERROR);
    assert(meta_put_u8_call_count == 1u);
    assert(meta_put_u32_call_count == 1u);
    assert(meta_u8[STM32_EEP_BOOT_APP_VALID] == 0u);
    assert(meta_u32[STM32_EEP_BOOT_LAST_UPDATE_RESULT] ==
           BL_UPDATE_RESULT_IN_PROGRESS);
    assert(!ctx.update_started);
    assert(!ctx.verified);
}

static void test_bad_chunk_crc(void)
{
    bl_context_t ctx;
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0;
    uint8_t begin[12 + BL_UID_SIZE] = {32, 0, 0, 0, 1, 2, 3, 4};
    uint8_t write[42] = {0};

    make_ctx(&ctx);
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &response_len);
    assert(status_result(response) == BL_RESULT_OK);
    write[4] = 32;
    process(&ctx, BL_INSTR_WRITE, write, sizeof(write), response, &response_len);
    assert(status_result(response) == BL_RESULT_BAD_CRC);
}

static void test_zero_length_write_is_rejected(void)
{
    bl_context_t ctx;
    uint8_t response[BL_MAX_PACKET_SIZE];
    uint16_t response_len = 0u;
    uint8_t write[10] = {0};

    make_ctx(&ctx);
    assert(begin_update(&ctx, 32u) == BL_RESULT_OK);
    process(
        &ctx,
        BL_INSTR_WRITE,
        write,
        sizeof(write),
        response,
        &response_len);
    assert(status_result(response) == BL_RESULT_BAD_LENGTH);
}

static void test_entry_request_valid_consumed_once(void)
{
    uintptr_t address = (uintptr_t)&entry_request_mem;

    memset(&entry_request_mem, 0, sizeof(entry_request_mem));
    bl_entry_request_write(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
    assert(bl_entry_request_is_valid(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
    assert(bl_entry_request_consume(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
    assert(!bl_entry_request_is_valid(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
    assert(!bl_entry_request_consume(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
}

static void test_entry_request_invalid_guard_ignored(void)
{
    uintptr_t address = (uintptr_t)&entry_request_mem;

    memset(&entry_request_mem, 0, sizeof(entry_request_mem));
    entry_request_mem.magic = BL_ENTRY_REQUEST_MAGIC;
    entry_request_mem.command = BL_ENTRY_REQUEST_COMMAND_BOOTLOADER;
    entry_request_mem.magic_xor = 0u;
    entry_request_mem.command_xor = ~BL_ENTRY_REQUEST_COMMAND_BOOTLOADER;
    assert(!bl_entry_request_is_valid(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
    assert(!bl_entry_request_consume(address, BL_ENTRY_REQUEST_COMMAND_BOOTLOADER));
}

static bool sim_vcp_is_configured(void *user)
{
    (void)user;
    return vcp_configured;
}

static bool sim_vcp_tx_busy(void *user)
{
    (void)user;
    return vcp_hw_busy;
}

static bool sim_vcp_start_tx(const uint8_t *data, uint16_t len, void *user)
{
    (void)user;
    if (!vcp_tx_result) {
        return false;
    }
    assert(len <= sizeof(vcp_last_tx));
    memcpy(vcp_last_tx, data, len);
    vcp_last_tx_len = len;
    return true;
}

static void test_vcp_rx_read_flush(void)
{
    const bl_vcp_config_t cfg = {
        .is_configured = sim_vcp_is_configured,
        .tx_busy = sim_vcp_tx_busy,
        .start_tx = sim_vcp_start_tx,
        .max_tx_len = sizeof(vcp_last_tx),
    };
    uint8_t out[4] = {0};

    bl_vcp_init(&cfg);
    bl_vcp_rx_push((const uint8_t *)"abc", 3);
    assert(bl_vcp_read(out, 2) == 2u);
    assert(out[0] == 'a' && out[1] == 'b');
    assert(bl_vcp_read(out, 2) == 1u);
    assert(out[0] == 'c');

    bl_vcp_rx_push((const uint8_t *)"xy", 2);
    bl_vcp_flush_rx();
    assert(bl_vcp_read(out, sizeof(out)) == 0u);
}

static void test_vcp_rx_overflow_keeps_existing_bytes(void)
{
    const bl_vcp_config_t cfg = {0};
    uint8_t out[2] = {0};
    uint8_t value = 0u;

    bl_vcp_init(&cfg);
    for (uint32_t i = 0u; i < BL_VCP_RX_RING_SIZE + 8u; i++) {
        value = (uint8_t)i;
        bl_vcp_rx_push(&value, 1);
    }

    assert(bl_vcp_read(out, 1) == 1u);
    assert(out[0] == 0u);
    for (uint32_t i = 1u; i < BL_VCP_RX_RING_SIZE - 1u; i++) {
        assert(bl_vcp_read(out, 1) == 1u);
        assert(out[0] == (uint8_t)i);
    }
    assert(bl_vcp_read(out, 1) == 0u);
}

static void test_vcp_write_guards_and_tx_complete(void)
{
    const bl_vcp_config_t cfg = {
        .is_configured = sim_vcp_is_configured,
        .tx_busy = sim_vcp_tx_busy,
        .start_tx = sim_vcp_start_tx,
        .max_tx_len = 4u,
    };
    const uint8_t msg[5] = {1, 2, 3, 4, 5};

    vcp_configured = false;
    vcp_hw_busy = false;
    vcp_tx_result = true;
    vcp_last_tx_len = 0u;
    bl_vcp_init(&cfg);
    assert(bl_vcp_write(msg, 1) == 0u);

    vcp_configured = true;
    vcp_hw_busy = true;
    assert(bl_vcp_write(msg, 1) == 0u);

    vcp_hw_busy = false;
    assert(bl_vcp_write(msg, sizeof(msg)) == 0u);

    vcp_tx_result = false;
    assert(bl_vcp_write(msg, 4) == 0u);
    assert(!bl_vcp_tx_busy());

    vcp_tx_result = true;
    assert(bl_vcp_write(msg, 4) == 4u);
    assert(vcp_last_tx_len == 4u);
    assert(memcmp(vcp_last_tx, msg, 4) == 0);
    assert(bl_vcp_tx_busy());
    bl_vcp_tx_complete();
    assert(!bl_vcp_tx_busy());
}

static void test_vcp_control_line_state(void)
{
    bl_vcp_init(NULL);
    assert(!bl_vcp_host_ready());
    bl_vcp_notify_control_line_state(0x0001u);
    assert(bl_vcp_host_ready());
    bl_vcp_notify_control_line_state(0x0000u);
    assert(!bl_vcp_host_ready());
}

static void sim_baud(uint8_t index, void *user)
{
    *(uint8_t *)user = index;
}

static void test_negotiated_begin(uint8_t fast)
{
    uint8_t rate = 2, invalid = 9;
    bl_config_t cfg = make_config();
    cfg.baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD;
    cfg.entry_baud_index = rate;
    cfg.set_baud = sim_baud;
    cfg.user = &rate;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    uint8_t response[BL_MAX_PACKET_SIZE], packet[BL_MAX_PACKET_SIZE];
    uint16_t len;
    process(&ctx, BL_INSTR_SET_BAUD, &invalid, 1, response, &len);
    assert(status_result(response) == BL_RESULT_BAD_PACKET);
    uint16_t n = bl_build_packet(BL_BROADCAST_ID, BL_INSTR_SET_BAUD, &fast, 1, packet, sizeof(packet));
    assert(bl_process_packet(&ctx, packet, n, response, &len, sizeof(response)) == BL_RESULT_BAD_PACKET);
    process(&ctx, BL_INSTR_SET_BAUD, &fast, 1, response, &len);
    assert(status_result(response) == BL_RESULT_OK && response[9] == fast && rate == 2);
    bl_baud_tx_complete(&ctx, false);
    assert(rate == 2 && !ctx.baud_change_pending);
    process(&ctx, BL_INSTR_SET_BAUD, &fast, 1, response, &len);
    bl_baud_tx_complete(&ctx, true);
    assert(rate == fast && begin_update(&ctx, 8) != BL_RESULT_OK);
    uint8_t begin[16 + BL_UID_SIZE] = {8};
    memcpy(begin + 16, cfg.device_uid, BL_UID_SIZE);
    uint8_t challenge[4] = {0xff, 0xff, 0xfd, 0xfd};
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) != BL_RESULT_OK);
    process(&ctx, BL_INSTR_INFO, challenge, 4, response, &len);
    assert(status_result(response) == BL_RESULT_OK && response[len - BL_UID_SIZE - 7] == fast);
    assert(!memcmp(response + len - BL_UID_SIZE - 6, challenge, 4));
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) != BL_RESULT_OK && erase_call_count == 0 && meta_put_u8_call_count == 0);
    memcpy(begin + 12, challenge, 4);
    bl_baud_restore(&ctx);
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) != BL_RESULT_OK && rate == 2 && erase_call_count == 0);
    process(&ctx, BL_INSTR_SET_BAUD, &fast, 1, response, &len);
    bl_baud_tx_complete(&ctx, true);
    process(&ctx, BL_INSTR_INFO, challenge, 4, response, &len);
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) == BL_RESULT_OK && erase_call_count == 1);
    process(&ctx, BL_INSTR_SET_BAUD, &fast, 1, response, &len);
    assert(status_result(response) == BL_RESULT_BUSY);
}

static bool host_rate_matches(uint8_t index, void *user)
{
    return index == *(const uint8_t *)user;
}

static void test_usb_host_line_coding(uint8_t fast)
{
    uint8_t host_index = 2;
    bl_config_t cfg = make_config();
    cfg.baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD;
    cfg.entry_baud_index = host_index;
    cfg.baud_matches = host_rate_matches;
    cfg.user = &host_index;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    uint8_t response[BL_MAX_PACKET_SIZE], challenge[4] = {1,2,3,4};
    uint8_t begin[16 + BL_UID_SIZE] = {8};
    memcpy(begin + 16, cfg.device_uid, BL_UID_SIZE);
    memcpy(begin + 12, challenge, sizeof(challenge));
    uint16_t len;
    process(&ctx, BL_INSTR_SET_BAUD, &fast, 1, response, &len);
    bl_baud_tx_complete(&ctx, true);
    process(&ctx, BL_INSTR_INFO, challenge, sizeof(challenge), response, &len);
    assert(status_result(response) == BL_RESULT_BAD_PACKET && !ctx.baud_probe_valid);
    host_index = fast;
    process(&ctx, BL_INSTR_INFO, challenge, sizeof(challenge), response, &len);
    assert(status_result(response) == BL_RESULT_OK && ctx.baud_probe_valid);
    host_index = 2;
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) == BL_RESULT_BAD_PACKET && !ctx.baud_probe_valid);
    host_index = fast;
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) == BL_RESULT_BAD_PACKET && erase_call_count == 0);
    process(&ctx, BL_INSTR_INFO, challenge, sizeof(challenge), response, &len);
    process(&ctx, BL_INSTR_BEGIN, begin, sizeof(begin), response, &len);
    assert(status_result(response) == BL_RESULT_OK && erase_call_count == 1);
}

static void test_entry_speed_begin(void)
{
    uint8_t rate = CYCLO_DXL_BAUD_115200_INDEX;
    bl_config_t cfg = make_config();
    cfg.baud_mask = CYCLO_DXL_BAUD_MASK_ALL_STANDARD;
    cfg.entry_baud_index = rate;
    cfg.set_baud = sim_baud;
    cfg.user = &rate;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    assert(begin_update(&ctx, 8) == BL_RESULT_OK);
    assert(erase_call_count == 1 && rate == CYCLO_DXL_BAUD_115200_INDEX);
}

static void test_recovery_identity(void)
{
    bl_config_t cfg = make_config();
    for (unsigned i = 0; i < BL_UID_SIZE; ++i) cfg.device_uid[i] = i + 1;
    bl_context_t ctx;
    make_ctx_with_config(&ctx, &cfg);
    uint8_t packet[64], response[128], begin[12 + BL_UID_SIZE] = {8};
    memcpy(begin + 12, cfg.device_uid, BL_UID_SIZE);
    uint16_t out;
    const uint8_t ids[] = {7, BL_BROADCAST_ID, BL_RECOVERY_ID, BL_RECOVERY_ID, BL_RECOVERY_ID};
    for (unsigned i = 0; i < sizeof(ids); ++i) {
        begin[12] = i == 3 ? 0 : cfg.device_uid[0];
        uint16_t len = bl_build_packet(ids[i], BL_INSTR_BEGIN, begin, i == 2 ? 12 : sizeof(begin),
                                       packet, sizeof(packet));
        uint8_t result = bl_process_packet(&ctx, packet, len, response, &out, sizeof(response));
        if (i < 4) {
            assert(result != BL_RESULT_OK && !ctx.update_started);
            assert(!erase_call_count && !meta_put_u8_call_count && !meta_put_u32_call_count);
            if (i < 2) assert(out == 0);
        } else {
            assert(result == BL_RESULT_OK && ctx.update_started && erase_call_count == 1);
        }
    }
}

int main(void)
{
    test_recovery_identity();
    static const uint32_t rates[] = {
        9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000, 6000000
    };
    _Static_assert(sizeof(rates) / sizeof(*rates) == CYCLO_DXL_BAUD_INDEX_COUNT,
                   "test all control-table baud rates");
    for (uint8_t i = 0; i < CYCLO_DXL_BAUD_INDEX_COUNT; ++i) {
        assert(cyclo_dxl_baudrate_from_index(i, 0) == rates[i]);
        if (i == CYCLO_DXL_BAUD_115200_INDEX) {
            test_entry_speed_begin();
        } else {
            test_usb_host_line_coding(i);
            test_negotiated_begin(i);
        }
    }
    assert(bl_crc32("123456789", 9) == 0xcbf43926u);
    test_stream_parser();
    test_info_v1_golden();
    test_update_flow();
    test_commit_metadata_failures_keep_app_invalid();
    test_begin_uses_c5_erase_geometry();
    test_begin_rejects_outside_c5_slot_without_side_effects();
    test_begin_rejects_invalid_geometry_without_side_effects();
    test_begin_erase_failure_is_latched();
    test_begin_metadata_failures_do_not_erase();
    test_abort_metadata_failures_are_reported();
    test_bad_chunk_crc();
    test_zero_length_write_is_rejected();
    test_entry_request_valid_consumed_once();
    test_entry_request_invalid_guard_ignored();
    test_vcp_rx_read_flush();
    test_vcp_rx_overflow_keeps_existing_bytes();
    test_vcp_write_guards_and_tx_complete();
    test_vcp_control_line_state();
    return 0;
}
