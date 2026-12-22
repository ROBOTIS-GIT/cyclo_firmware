#include "bootloader.h"

#include <string.h>

#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

#define BL_HEADER_0 0xffu
#define BL_HEADER_1 0xffu
#define BL_HEADER_2 0xfdu
#define BL_MIN_PACKET_SIZE 10u

static uint16_t read_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void write_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}

static void write_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static bool align_up_checked(
    uint32_t value,
    uint32_t alignment,
    uint32_t *result)
{
    uint32_t remainder;
    uint32_t increment;

    if (alignment == 0u || result == NULL) {
        return false;
    }
    remainder = value % alignment;
    increment = (remainder == 0u) ? 0u : alignment - remainder;
    if (value > UINT32_MAX - increment) {
        return false;
    }
    *result = value + increment;
    return true;
}

static bool range_end_checked(
    uint32_t base,
    uint32_t size,
    uint32_t *end)
{
    if (end == NULL || size > UINT32_MAX - base) {
        return false;
    }
    *end = base + size;
    return true;
}

uint16_t bl_crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0u;

    for (uint16_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t bit = 0; bit < 8u; bit++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x8005u) : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

uint32_t bl_crc32_update(uint32_t crc, const void *data, uint32_t length)
{
    const uint8_t *p = (const uint8_t *)data;

    crc = ~crc;
    for (uint32_t i = 0; i < length; i++) {
        crc ^= p[i];
        for (uint8_t bit = 0; bit < 8u; bit++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xedb88320u) : (crc >> 1);
        }
    }

    return ~crc;
}

uint32_t bl_crc32(const void *data, uint32_t length)
{
    return bl_crc32_update(0u, data, length);
}

void bl_init(bl_context_t *ctx, const bl_config_t *cfg)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->cfg = *cfg;
    ctx->active_baud_index = cfg->entry_baud_index;
    if (!cfg->set_baud && !cfg->baud_matches) ctx->cfg.baud_mask = 0u;
    if (ctx->cfg.preferred_chunk_size == 0u ||
        ctx->cfg.preferred_chunk_size > BL_MAX_CHUNK_SIZE) {
        ctx->cfg.preferred_chunk_size = BL_MAX_CHUNK_SIZE;
    }
}

void bl_baud_tx_complete(bl_context_t *ctx, bool delivered)
{
    if (!ctx->baud_change_pending) return;
    ctx->baud_change_pending = false;
    if (delivered) {
        if (ctx->cfg.set_baud) {
            ctx->cfg.set_baud(ctx->requested_baud_index, ctx->cfg.user);
        }
        ctx->active_baud_index = ctx->requested_baud_index;
        ctx->baud_probe_valid = false;
    }
}

void bl_baud_restore(bl_context_t *ctx)
{
    ctx->baud_change_pending = false;
    ctx->baud_probe_valid = false;
    if (ctx->active_baud_index != ctx->cfg.entry_baud_index) {
        if (ctx->cfg.set_baud) {
            ctx->cfg.set_baud(ctx->cfg.entry_baud_index, ctx->cfg.user);
        }
        ctx->active_baud_index = ctx->cfg.entry_baud_index;
    }
}

void bl_stream_init(bl_stream_t *stream)
{
    stream->len = 0u;
}

int bl_stream_push(bl_stream_t *stream, uint8_t byte, uint8_t *packet, uint16_t *packet_len)
{
    if (stream->len >= BL_MAX_PACKET_SIZE) {
        stream->len = 0u;
    }

    stream->buf[stream->len++] = byte;

    while (stream->len > 0u) {
        if (stream->buf[0] != BL_HEADER_0 ||
            (stream->len > 1u && stream->buf[1] != BL_HEADER_1) ||
            (stream->len > 2u && stream->buf[2] != BL_HEADER_2) ||
            (stream->len > 3u && stream->buf[3] != BL_RESERVED_BYTE)) {
            memmove(stream->buf, stream->buf + 1, stream->len - 1u);
            stream->len--;
            continue;
        }
        break;
    }

    if (stream->len < 7u) {
        return 0;
    }

    uint16_t length = read_le16(&stream->buf[5]);
    uint32_t total = 7u + length;
    if (length < 3u || total > BL_MAX_PACKET_SIZE) {
        stream->len = 0u;
        return -1;
    }

    if (stream->len < total) {
        return 0;
    }

    memcpy(packet, stream->buf, total);
    *packet_len = (uint16_t)total;
    memmove(stream->buf, stream->buf + total, stream->len - (uint16_t)total);
    stream->len -= (uint16_t)total;
    return 1;
}

uint16_t bl_build_packet(uint8_t id, uint8_t instruction, const uint8_t *params,
                         uint16_t params_len, uint8_t *out, uint16_t out_size)
{
    uint16_t length = (uint16_t)(params_len + 3u);
    uint16_t total = (uint16_t)(7u + length);
    if (out_size < total) {
        return 0u;
    }

    out[0] = BL_HEADER_0;
    out[1] = BL_HEADER_1;
    out[2] = BL_HEADER_2;
    out[3] = BL_RESERVED_BYTE;
    out[4] = id;
    write_le16(&out[5], length);
    out[7] = instruction;
    if (params_len > 0u) {
        memcpy(&out[8], params, params_len);
    }
    uint16_t crc = bl_crc16(out, (uint16_t)(total - 2u));
    write_le16(&out[total - 2u], crc);
    return total;
}

static uint8_t validate_request(const uint8_t *packet, uint16_t packet_len,
                                uint8_t *instruction,
                                const uint8_t **params, uint16_t *params_len)
{
    if (packet_len < BL_MIN_PACKET_SIZE ||
        packet[0] != BL_HEADER_0 || packet[1] != BL_HEADER_1 ||
        packet[2] != BL_HEADER_2 || packet[3] != BL_RESERVED_BYTE) {
        return BL_RESULT_BAD_PACKET;
    }

    uint16_t length = read_le16(&packet[5]);
    if (length < 3u || packet_len != (uint16_t)(7u + length)) {
        return BL_RESULT_BAD_LENGTH;
    }

    uint16_t expected_crc = read_le16(&packet[packet_len - 2u]);
    if (bl_crc16(packet, (uint16_t)(packet_len - 2u)) != expected_crc) {
        return BL_RESULT_BAD_CRC;
    }

    if (packet[4] != BL_RECOVERY_ID) {
        return BL_RESULT_BAD_PACKET;
    }

    *instruction = packet[7];
    *params = &packet[8];
    *params_len = (uint16_t)(length - 3u);
    return BL_RESULT_OK;
}

static bool meta_put_u8(bl_context_t *ctx, uint16_t key, uint8_t value)
{
    return ctx->cfg.meta_put_u8 ? ctx->cfg.meta_put_u8(key, value, ctx->cfg.user) : false;
}

static bool meta_put_u32(bl_context_t *ctx, uint16_t key, uint32_t value)
{
    return ctx->cfg.meta_put_u32 ? ctx->cfg.meta_put_u32(key, value, ctx->cfg.user) : false;
}

static bool meta_get_u8(bl_context_t *ctx, uint16_t key, uint8_t *value)
{
    return ctx->cfg.meta_get_u8 ? ctx->cfg.meta_get_u8(key, value, ctx->cfg.user) : false;
}

static bool meta_get_u32(bl_context_t *ctx, uint16_t key, uint32_t *value)
{
    return ctx->cfg.meta_get_u32 ? ctx->cfg.meta_get_u32(key, value, ctx->cfg.user) : false;
}

static uint8_t send_result(uint8_t result,
                           const uint8_t *extra, uint16_t extra_len,
                           uint8_t *response, uint16_t *response_len,
                           uint16_t response_size)
{
    uint8_t params[96];
    if (extra_len + 1u > sizeof(params)) {
        extra_len = (uint16_t)(sizeof(params) - 1u);
    }
    params[0] = result;
    if (extra_len > 0u) {
        memcpy(&params[1], extra, extra_len);
    }

    *response_len = bl_build_packet(BL_RECOVERY_ID, BL_INSTR_STATUS, params,
                                    (uint16_t)(extra_len + 1u), response, response_size);
    return (*response_len > 0u) ? result : BL_RESULT_BAD_LENGTH;
}

static uint8_t handle_info(bl_context_t *ctx, uint8_t *extra, uint16_t *extra_len)
{
    uint8_t app_valid = 0u;
    uint32_t app_size = 0u;
    uint32_t app_crc = 0u;
    const char *board = ctx->cfg.board_id ? ctx->cfg.board_id : "";
    uint16_t board_len = 0u;

    while (board[board_len] != '\0' && board_len < 31u) {
        board_len++;
    }

    (void)meta_get_u8(ctx, STM32_EEP_BOOT_APP_VALID, &app_valid);
    (void)meta_get_u32(ctx, STM32_EEP_BOOT_APP_SIZE, &app_size);
    (void)meta_get_u32(ctx, STM32_EEP_BOOT_APP_CRC32, &app_crc);

    uint16_t n = 0u;
    extra[n++] = BL_PROTOCOL_VERSION;
    write_le16(&extra[n], BL_BOOTLOADER_VERSION); n += 2u;
    write_le32(&extra[n], ctx->cfg.app_base); n += 4u;
    write_le32(&extra[n], ctx->cfg.app_max_size); n += 4u;
    write_le16(&extra[n], (uint16_t)ctx->cfg.flash_program_unit); n += 2u;
    write_le16(&extra[n], ctx->cfg.preferred_chunk_size); n += 2u;
    extra[n++] = app_valid;
    write_le32(&extra[n], app_size); n += 4u;
    write_le32(&extra[n], app_crc); n += 4u;
    extra[n++] = (uint8_t)board_len;
    memcpy(&extra[n], board, board_len); n = (uint16_t)(n + board_len);

    *extra_len = n;
    return BL_RESULT_OK;
}

static uint8_t handle_begin(bl_context_t *ctx, const uint8_t *params, uint16_t params_len)
{
    uint32_t erase_len;

    if (params_len != 12u) {
        return BL_RESULT_BAD_LENGTH;
    }

    uint32_t size = read_le32(&params[0]);
    uint32_t crc = read_le32(&params[4]);
    uint32_t version = read_le32(&params[8]);

    if (size == 0u || size > ctx->cfg.app_max_size) {
        return BL_RESULT_BAD_LENGTH;
    }
    if (!ctx->cfg.erase || !ctx->cfg.program || !ctx->cfg.read) {
        return BL_RESULT_FLASH_ERROR;
    }
    if (ctx->cfg.app_erase_unit == 0u ||
        ctx->cfg.flash_program_unit == 0u ||
        ctx->cfg.flash_program_unit >
            sizeof(ctx->chunk_buf) - BL_MAX_CHUNK_SIZE ||
        (ctx->cfg.app_base % ctx->cfg.app_erase_unit) != 0u ||
        (ctx->cfg.app_max_size % ctx->cfg.app_erase_unit) != 0u ||
        (ctx->cfg.app_base % ctx->cfg.flash_program_unit) != 0u ||
        (ctx->cfg.app_max_size % ctx->cfg.flash_program_unit) != 0u ||
        (ctx->cfg.app_erase_unit % ctx->cfg.flash_program_unit) != 0u ||
        (ctx->cfg.preferred_chunk_size %
            ctx->cfg.flash_program_unit) != 0u ||
        ctx->cfg.app_max_size > UINT32_MAX - ctx->cfg.app_base ||
        !align_up_checked(size, ctx->cfg.app_erase_unit, &erase_len) ||
        erase_len == 0u || erase_len > ctx->cfg.app_max_size) {
        return BL_RESULT_FLASH_ERROR;
    }

    if (!meta_put_u8(ctx, STM32_EEP_BOOT_APP_VALID, 0u) ||
        !meta_put_u32(
            ctx,
            STM32_EEP_BOOT_LAST_UPDATE_RESULT,
            BL_UPDATE_RESULT_IN_PROGRESS)) {
        return BL_RESULT_FLASH_ERROR;
    }

    if (!ctx->cfg.erase(ctx->cfg.app_base, erase_len, ctx->cfg.user)) {
        (void)meta_put_u32(ctx, STM32_EEP_BOOT_LAST_UPDATE_RESULT, BL_UPDATE_RESULT_FAILED);
        return BL_RESULT_FLASH_ERROR;
    }

    ctx->expected_size = size;
    ctx->expected_crc32 = crc;
    ctx->expected_version = version;
    ctx->update_started = true;
    ctx->verified = false;
    return BL_RESULT_OK;
}

static uint8_t handle_write(bl_context_t *ctx, const uint8_t *params, uint16_t params_len)
{
    if (!ctx->update_started || ctx->verified) {
        return BL_RESULT_BUSY;
    }
    if (params_len < 10u) {
        return BL_RESULT_BAD_LENGTH;
    }

    uint32_t offset = read_le32(&params[0]);
    uint16_t chunk_len = read_le16(&params[4]);
    uint32_t chunk_crc = read_le32(&params[6]);
    const uint8_t *payload = &params[10];

    if (chunk_len == 0u ||
        chunk_len > BL_MAX_CHUNK_SIZE ||
        params_len != (uint16_t)(10u + chunk_len)) {
        return BL_RESULT_BAD_LENGTH;
    }
    if (ctx->cfg.flash_program_unit == 0u) {
        return BL_RESULT_FLASH_ERROR;
    }
    if ((offset % ctx->cfg.flash_program_unit) != 0u ||
        offset >= ctx->expected_size ||
        chunk_len > ctx->expected_size - offset) {
        return BL_RESULT_BAD_ADDRESS;
    }
    if ((chunk_len % ctx->cfg.flash_program_unit) != 0u &&
        chunk_len != ctx->expected_size - offset) {
        return BL_RESULT_BAD_LENGTH;
    }
    if (bl_crc32(payload, chunk_len) != chunk_crc) {
        return BL_RESULT_BAD_CRC;
    }

    uint32_t program_len;
    if (!align_up_checked(
            chunk_len,
            ctx->cfg.flash_program_unit,
            &program_len) ||
        program_len > sizeof(ctx->chunk_buf)) {
        return BL_RESULT_FLASH_ERROR;
    }
    memset(ctx->chunk_buf, 0xff, program_len);
    memcpy(ctx->chunk_buf, payload, chunk_len);

    uint32_t address = ctx->cfg.app_base + offset;
    if (!ctx->cfg.program(address, ctx->chunk_buf, program_len, ctx->cfg.user)) {
        (void)meta_put_u32(ctx, STM32_EEP_BOOT_LAST_UPDATE_RESULT, BL_UPDATE_RESULT_FAILED);
        return BL_RESULT_FLASH_ERROR;
    }
    if (ctx->cfg.invalidate_cache) {
        ctx->cfg.invalidate_cache(address, program_len, ctx->cfg.user);
    }

    return BL_RESULT_OK;
}

static uint8_t verify_image(bl_context_t *ctx)
{
    if (!ctx->update_started && !meta_get_u32(ctx, STM32_EEP_BOOT_APP_SIZE, &ctx->expected_size)) {
        return BL_RESULT_APP_INVALID;
    }
    if (!ctx->update_started && !meta_get_u32(ctx, STM32_EEP_BOOT_APP_CRC32, &ctx->expected_crc32)) {
        return BL_RESULT_APP_INVALID;
    }
    if (ctx->expected_size == 0u ||
        ctx->expected_size > ctx->cfg.app_max_size ||
        ctx->cfg.app_max_size > UINT32_MAX - ctx->cfg.app_base) {
        return BL_RESULT_BAD_LENGTH;
    }
    if (!bl_app_vector_valid(ctx, ctx->cfg.app_base, ctx->expected_size)) {
        return BL_RESULT_APP_INVALID;
    }

    uint32_t crc = 0u;
    uint32_t remaining = ctx->expected_size;
    uint32_t address = ctx->cfg.app_base;
    while (remaining > 0u) {
        uint32_t step = (remaining > BL_CRC_WORK_SIZE) ? BL_CRC_WORK_SIZE : remaining;
        if (!ctx->cfg.read(address, ctx->crc_buf, step, ctx->cfg.user)) {
            return BL_RESULT_FLASH_ERROR;
        }
        crc = bl_crc32_update(crc, ctx->crc_buf, step);
        address += step;
        remaining -= step;
    }

    if (crc != ctx->expected_crc32) {
        (void)meta_put_u32(ctx, STM32_EEP_BOOT_LAST_UPDATE_RESULT, BL_UPDATE_RESULT_FAILED);
        return BL_RESULT_VERIFY_FAILED;
    }

    ctx->verified = true;
    return BL_RESULT_OK;
}

static uint8_t handle_commit(bl_context_t *ctx)
{
    if (!ctx->verified) {
        return BL_RESULT_VERIFY_FAILED;
    }

    if (!meta_put_u32(ctx, STM32_EEP_BOOT_APP_BASE, ctx->cfg.app_base) ||
        !meta_put_u32(ctx, STM32_EEP_BOOT_APP_SIZE, ctx->expected_size) ||
        !meta_put_u32(ctx, STM32_EEP_BOOT_APP_CRC32, ctx->expected_crc32) ||
        !meta_put_u32(ctx, STM32_EEP_BOOT_APP_VERSION, ctx->expected_version) ||
        !meta_put_u32(ctx, STM32_EEP_BOOT_LAST_UPDATE_RESULT, BL_UPDATE_RESULT_OK) ||
        !meta_put_u8(ctx, STM32_EEP_BOOT_APP_VALID, 1u)) {
        return BL_RESULT_FLASH_ERROR;
    }

    ctx->update_started = false;
    return BL_RESULT_OK;
}

uint8_t bl_process_packet(bl_context_t *ctx, const uint8_t *packet, uint16_t packet_len,
                          uint8_t *response, uint16_t *response_len, uint16_t response_size)
{
    uint8_t instruction = 0u;
    const uint8_t *params = NULL;
    uint16_t params_len = 0u;
    uint8_t extra[80];
    uint16_t extra_len = 0u;

    ctx->baud_change_pending = false;
    uint8_t result = validate_request(packet, packet_len, &instruction, &params, &params_len);
    if (result != BL_RESULT_OK) {
        *response_len = 0u;
        return result;
    }

    switch (instruction) {
    case BL_INSTR_SET_BAUD:
        if (!ctx->cfg.baud_mask || params_len != 1u ||
            params[0] >= 16u || !(ctx->cfg.baud_mask & (1u << params[0]))) {
            result = BL_RESULT_BAD_PACKET;
        } else if (ctx->update_started) {
            result = BL_RESULT_BUSY;
        } else {
            ctx->baud_change_pending = true;
            ctx->requested_baud_index = params[0];
            extra[extra_len++] = params[0];
        }
        break;
    case BL_INSTR_INFO:
        if (params_len && (!ctx->cfg.baud_mask || params_len != 4u)) {
            result = BL_RESULT_BAD_LENGTH;
            break;
        }
        if (params_len && ctx->cfg.baud_matches &&
            !ctx->cfg.baud_matches(ctx->active_baud_index, ctx->cfg.user)) {
            ctx->baud_probe_valid = false;
            result = BL_RESULT_BAD_PACKET;
            break;
        }
        result = handle_info(ctx, extra, &extra_len);
        write_le16(extra + extra_len, ctx->cfg.baud_mask);
        extra_len += 2u;
        extra[extra_len++] = ctx->active_baud_index;
        if (params_len) {
            ctx->baud_probe = read_le32(params);
            ctx->baud_probe_valid = true;
            memcpy(extra + extra_len, params, 4u);
            extra_len += 4u;
        }
        if (result == BL_RESULT_OK) {
            memcpy(extra + extra_len, ctx->cfg.device_uid, BL_UID_SIZE);
            extra_len += BL_UID_SIZE;
        }
        break;
    case BL_INSTR_BEGIN:
        /* Only the selected MCU may erase, even when two loaders share ID 1. */
        if ((params_len != 12u + BL_UID_SIZE && params_len != 16u + BL_UID_SIZE) ||
            memcmp(params + params_len - BL_UID_SIZE, ctx->cfg.device_uid, BL_UID_SIZE)) {
            result = BL_RESULT_BAD_PACKET;
            break;
        }
        params_len -= BL_UID_SIZE;
        /* A negotiated BEGIN cannot be replayed after returning to entry speed. */
        if (ctx->active_baud_index != ctx->cfg.entry_baud_index || params_len == 16u) {
            if (ctx->cfg.baud_matches &&
                !ctx->cfg.baud_matches(ctx->active_baud_index, ctx->cfg.user)) {
                ctx->baud_probe_valid = false;
            }
            if (params_len != 16u || !ctx->baud_probe_valid ||
                ctx->active_baud_index == ctx->cfg.entry_baud_index ||
                read_le32(params + 12u) != ctx->baud_probe) {
                result = BL_RESULT_BAD_PACKET;
                break;
            }
            ctx->baud_probe_valid = false;
            params_len = 12u;
        }
        result = handle_begin(ctx, params, params_len);
        break;
    case BL_INSTR_WRITE:
        result = handle_write(ctx, params, params_len);
        break;
    case BL_INSTR_VERIFY:
        result = verify_image(ctx);
        break;
    case BL_INSTR_COMMIT:
        result = handle_commit(ctx);
        break;
    case BL_INSTR_ABORT:
    {
        if (!ctx->update_started) {
            result = BL_RESULT_BUSY;
            break;
        }
        bool app_invalidated;
        bool abort_recorded;

        ctx->update_started = false;
        ctx->verified = false;
        app_invalidated =
            meta_put_u8(ctx, STM32_EEP_BOOT_APP_VALID, 0u);
        abort_recorded =
            meta_put_u32(ctx,
                         STM32_EEP_BOOT_LAST_UPDATE_RESULT,
                         BL_UPDATE_RESULT_ABORTED);
        result = (app_invalidated && abort_recorded)
                     ? BL_RESULT_OK
                     : BL_RESULT_FLASH_ERROR;
        break;
    }
    case BL_INSTR_RUN_APP:
        result = bl_app_metadata_valid(ctx) ? BL_RESULT_OK : BL_RESULT_APP_INVALID;
        if (result == BL_RESULT_OK) {
            ctx->run_requested = true;
        }
        break;
    default:
        result = BL_RESULT_BAD_PACKET;
        break;
    }

    return send_result(result, extra, extra_len, response, response_len, response_size);
}

bool bl_app_vector_valid(bl_context_t *ctx, uint32_t app_base, uint32_t app_size)
{
    uint32_t vectors[2];
    uint32_t app_end;
    uint32_t ram_end;

    if (app_size < 8u ||
        !range_end_checked(app_base, app_size, &app_end) ||
        !range_end_checked(ctx->cfg.ram_base, ctx->cfg.ram_size, &ram_end) ||
        !ctx->cfg.read ||
        !ctx->cfg.read(app_base, vectors, sizeof(vectors), ctx->cfg.user)) {
        return false;
    }

    uint32_t sp = vectors[0];
    uint32_t reset = vectors[1];
    uint32_t reset_addr = reset & ~1u;

    if (sp < ctx->cfg.ram_base || sp > ram_end) {
        return false;
    }
    if ((reset & 1u) == 0u) {
        return false;
    }
    if (reset_addr < app_base || reset_addr >= app_end) {
        return false;
    }

    return true;
}

bool bl_app_metadata_valid(bl_context_t *ctx)
{
    uint8_t app_valid = 0u;
    uint32_t app_base = 0u;
    uint32_t app_size = 0u;
    uint32_t app_crc = 0u;

    if (!meta_get_u8(ctx, STM32_EEP_BOOT_APP_VALID, &app_valid) || app_valid != 1u) {
        return false;
    }
    if (!meta_get_u32(ctx, STM32_EEP_BOOT_APP_BASE, &app_base) ||
        !meta_get_u32(ctx, STM32_EEP_BOOT_APP_SIZE, &app_size) ||
        !meta_get_u32(ctx, STM32_EEP_BOOT_APP_CRC32, &app_crc)) {
        return false;
    }
    if (app_base != ctx->cfg.app_base || app_size == 0u || app_size > ctx->cfg.app_max_size) {
        return false;
    }

    ctx->expected_size = app_size;
    ctx->expected_crc32 = app_crc;
    return verify_image(ctx) == BL_RESULT_OK;
}
