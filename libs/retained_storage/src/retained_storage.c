#include "retained_storage.h"
#include <string.h>

#define RECORD_MAGIC UINT32_C(0x31535452)
#define COMMIT_MAGIC UINT32_C(0x54494d43)

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{ for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8u * i)); }

uint32_t retained_crc32(const void *data, size_t length)
{
    const uint8_t *p = data;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= p[i];
        for (unsigned b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
    }
    return ~crc;
}

bool retained_encode(uint8_t record[RETAINED_RECORD_SIZE], uint16_t kind,
                     uint32_t generation, const void *data, uint16_t length, bool deleted)
{
    if (record == NULL || kind == 0 || length > RETAINED_PAYLOAD_SIZE ||
        (length != 0 && data == NULL) || (deleted && length != 0)) return false;
    memset(record, 255, RETAINED_RECORD_SIZE);
    memset(record, 0, 32);
    put32(record, RECORD_MAGIC);
    put16(record + 4, 1);
    put16(record + 6, kind);
    put32(record + 8, generation);
    put16(record + 12, length);
    put16(record + 14, deleted ? 1u : 0u);
    if (length != 0) memcpy(record + 32, data, length);
    put32(record + 560, retained_crc32(record, 560));
    put32(record + 564, COMMIT_MAGIC);
    put32(record + 568, ~generation);
    put32(record + 572, 0);
    return true;
}

static bool valid(const uint8_t *r, uint16_t kind)
{
    if (get32(r) != RECORD_MAGIC || get16(r + 4) != 1 || get16(r + 6) != kind ||
        get16(r + 12) > RETAINED_PAYLOAD_SIZE || get16(r + 14) > 1 ||
        (get16(r + 14) != 0 && get16(r + 12) != 0) ||
        get32(r + 560) != retained_crc32(r, 560) || get32(r + 564) != COMMIT_MAGIC ||
        get32(r + 568) != ~get32(r + 8) || get32(r + 572) != 0) return false;
    for (unsigned i = 16; i < 32; ++i) if (r[i] != 0) return false;
    for (unsigned i = 32u + get16(r + 12); i < 560; ++i) if (r[i] != 255) return false;
    return true;
}

static bool blank(const uint8_t *r)
{
    for (unsigned i = 0; i < RETAINED_RECORD_SIZE; ++i) if (r[i] != 255) return false;
    return true;
}

static bool config_valid(const retained_store_t *s)
{
    return s != NULL && s->read != NULL && s->kind != 0 &&
        s->base <= UINTPTR_MAX - RETAINED_PARTITION_SIZE && s->base % 16u == 0;
}

retained_result_t retained_read(const retained_store_t *s, void *data,
                               uint16_t capacity, retained_info_t *info)
{
    uint8_t r[2][RETAINED_RECORD_SIZE];
    bool ok[2], empty[2];
    unsigned selected;
    if (info == NULL || !config_valid(s)) return RETAINED_INVALID;
    memset(info, 0, sizeof(*info));
    for (unsigned i = 0; i < 2; ++i) {
        if (!s->read(s->base + i * RETAINED_PAGE_SIZE, r[i], sizeof(r[i]), s->user))
            return RETAINED_IO_ERROR;
        ok[i] = valid(r[i], s->kind);
        empty[i] = blank(r[i]);
        uint8_t tail[64];
        for (uint32_t offset = RETAINED_RECORD_SIZE; offset < RETAINED_PAGE_SIZE; offset += sizeof(tail)) {
            const uint32_t remaining = RETAINED_PAGE_SIZE - offset;
            const uint32_t count = remaining < sizeof(tail) ? remaining : sizeof(tail);
            if (!s->read(s->base + i * RETAINED_PAGE_SIZE + offset, tail, count, s->user))
                return RETAINED_IO_ERROR;
            for (uint32_t byte = 0; byte < count; ++byte) {
                if (tail[byte] != 255) { ok[i] = false; empty[i] = false; }
            }
        }
    }
    if (!ok[0] && !ok[1]) return empty[0] && empty[1] ? RETAINED_EMPTY : RETAINED_CORRUPT;
    if (ok[0] && ok[1]) {
        const uint32_t delta = get32(r[1] + 8) - get32(r[0] + 8);
        if (delta == UINT32_C(0x80000000) ||
            (delta == 0 && memcmp(r[0], r[1], sizeof(r[0])) != 0)) return RETAINED_CORRUPT;
        selected = delta != 0 && delta < UINT32_C(0x80000000) ? 1u : 0u;
    } else selected = ok[0] ? 0u : 1u;
    const uint8_t *record = r[selected];
    info->generation = get32(record + 8);
    info->crc32 = get32(record + 560);
    info->length = get16(record + 12);
    info->deleted = get16(record + 14) != 0;
    info->slot = (uint8_t)selected;
    if (info->length > capacity || (info->length != 0 && data == NULL)) return RETAINED_INVALID;
    if (info->length != 0) memcpy(data, record + 32, info->length);
    if (info->deleted) return RETAINED_EMPTY;
    return !ok[1u - selected] && !empty[1u - selected] ? RETAINED_RECOVERED : RETAINED_VALID;
}

retained_result_t retained_write(const retained_store_t *s, const void *data,
                                uint16_t length, bool deleted)
{
    uint8_t old[RETAINED_PAYLOAD_SIZE], record[RETAINED_RECORD_SIZE], verify[16];
    retained_info_t info;
    if (!config_valid(s) || s->erase == NULL || s->program == NULL ||
        length > RETAINED_PAYLOAD_SIZE || (length != 0 && data == NULL) ||
        (deleted && length != 0)) return RETAINED_INVALID;
    retained_result_t result = retained_read(s, old, sizeof(old), &info);
    if (result == RETAINED_CORRUPT && deleted) {
        /* Explicit clear, never automatic repair: discard both ambiguous
         * copies before committing a tombstone that suppresses legacy data. */
        if (!s->erase(s->base + RETAINED_PAGE_SIZE, RETAINED_PAGE_SIZE, s->user))
            return RETAINED_WRITE_FAILED;
        for (uint32_t offset = 0; offset < RETAINED_PAGE_SIZE; offset += sizeof(verify)) {
            if (!s->read(s->base + RETAINED_PAGE_SIZE + offset, verify, sizeof(verify), s->user))
                return RETAINED_IO_ERROR;
            for (unsigned i = 0; i < sizeof(verify); ++i)
                if (verify[i] != 255) return RETAINED_WRITE_FAILED;
        }
        memset(&info, 0, sizeof(info));
        result = RETAINED_EMPTY;
    }
    if (result != RETAINED_EMPTY && result != RETAINED_VALID && result != RETAINED_RECOVERED)
        return result;
    const bool existing = result != RETAINED_EMPTY || info.deleted;
    if (existing && result != RETAINED_RECOVERED && info.deleted == deleted &&
        info.length == length && (length == 0 || memcmp(old, data, length) == 0)) return RETAINED_VALID;
    const unsigned slot = existing ? 1u - info.slot : 0u;
    const uintptr_t address = s->base + slot * RETAINED_PAGE_SIZE;
    const uint32_t generation = existing ? info.generation + 1u : 1u;
    if (!retained_encode(record, s->kind, generation, data, length, deleted)) return RETAINED_INVALID;
    /* Never erase the selected slot. Keep it as the recovery copy even after
     * committing its replacement, including a committed clear tombstone. */
    if (!s->erase(address, RETAINED_PAGE_SIZE, s->user)) return RETAINED_WRITE_FAILED;
    for (uint32_t offset = 0; offset < RETAINED_PAGE_SIZE; offset += sizeof(verify)) {
        if (!s->read(address + offset, verify, sizeof(verify), s->user)) return RETAINED_IO_ERROR;
        for (unsigned i = 0; i < sizeof(verify); ++i)
            if (verify[i] != 255) return RETAINED_WRITE_FAILED;
    }
    for (uint32_t offset = 0; offset < sizeof(record); offset += sizeof(verify)) {
        if (!s->program(address + offset, record + offset, sizeof(verify), s->user))
            return RETAINED_WRITE_FAILED;
        if (!s->read(address + offset, verify, sizeof(verify), s->user) ||
            memcmp(verify, record + offset, sizeof(verify)) != 0) return RETAINED_WRITE_FAILED;
    }
    return RETAINED_VALID;
}
