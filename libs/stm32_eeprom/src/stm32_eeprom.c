#include "stm32_eeprom.h"
#include "stm32_eeprom_common_keys.h"

#include <string.h>

typedef struct {
    uint32_t magic;
    uint16_t format_version;
    uint16_t header_size;
    uint32_t generation;
    uint32_t header_crc32;
} stm32_eep_area_header_t;

typedef struct {
    uint16_t ns;
    uint16_t key;
    uint16_t len;
    uint16_t flags;
    uint32_t sequence;
    uintptr_t payload_addr;
} stm32_eep_found_record_t;

typedef struct {
    uintptr_t base;
    uint32_t size;
    uint32_t generation;
    bool valid;
} stm32_eep_area_t;

static stm32_eep_config_t s_cfg;
static stm32_eep_area_t s_active;
static uint32_t s_next_sequence;
/* Compaction scratch only. Offsets are relative to the active area. */
typedef struct {
    uint32_t id;
    uint32_t offset;
} compact_entry_t;

#define COMPACT_BATCH_SIZE 64u
static compact_entry_t s_batch[COMPACT_BATCH_SIZE];
static stm32_eep_scan_diagnostics_t s_scan_diagnostics;

#define DXL_SETTINGS_SLOT_MAGIC          0x31535844u
#define DXL_SETTINGS_COMMIT_MAGIC        0x31435844u
#define DXL_SETTINGS_PAYLOAD_SIZE        20u
#define DXL_SETTINGS_SLOT_A              0u
#define DXL_SETTINGS_SLOT_B              1u

#define DXL_SETTINGS_OFFSET_MAGIC        0u
#define DXL_SETTINGS_OFFSET_VERSION      4u
#define DXL_SETTINGS_OFFSET_SIZE         6u
#define DXL_SETTINGS_OFFSET_GENERATION   8u
#define DXL_SETTINGS_OFFSET_VALUES       12u
#define DXL_SETTINGS_OFFSET_SLOT         12u
#define DXL_SETTINGS_OFFSET_CRC          16u

static uint32_t crc32_update(uint32_t crc, const void *data, uint32_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;

    while (len-- > 0u) {
        crc ^= *bytes++;
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            uint32_t mask = 0u - (crc & 1u);
            crc = (crc >> 1u) ^ (0xedb88320u & mask);
        }
    }

    return crc;
}

static uint32_t crc32_calc(const void *data, uint32_t len)
{
    return crc32_update(0xffffffffu, data, len) ^ 0xffffffffu;
}

static uint32_t align_up_u32(uint32_t value, uint32_t align)
{
    return (value + align - 1u) / align * align;
}

static bool is_erased(const void *data, uint32_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;

    while (len-- > 0u) {
        if (*bytes++ != 0xffu) {
            return false;
        }
    }

    return true;
}

static uint32_t area_record_start(void)
{
    return align_up_u32((uint32_t)sizeof(stm32_eep_area_header_t), s_cfg.flash_program_unit);
}

static uint32_t record_total_size(uint16_t payload_len)
{
    return align_up_u32((uint32_t)sizeof(stm32_eep_record_header_t) + payload_len,
                        s_cfg.flash_program_unit);
}

static uint32_t header_crc(const stm32_eep_record_header_t *header)
{
    stm32_eep_record_header_t temp = *header;

    temp.header_crc32 = 0u;
    return crc32_calc(&temp, sizeof(temp));
}

static uint32_t area_header_crc(const stm32_eep_area_header_t *header)
{
    stm32_eep_area_header_t temp = *header;

    temp.header_crc32 = 0u;
    return crc32_calc(&temp, sizeof(temp));
}

static bool read_record_header(uintptr_t addr, stm32_eep_record_header_t *header)
{
    memcpy(header, (const void *)addr, sizeof(*header));
    return !is_erased(header, sizeof(*header));
}

static bool record_header_is_valid(const stm32_eep_record_header_t *header)
{
    if (header->magic != STM32_EEP_RECORD_MAGIC) {
        return false;
    }
    if (header->format_version != STM32_EEP_FORMAT_VERSION) {
        return false;
    }
    if (header->header_size != sizeof(stm32_eep_record_header_t)) {
        return false;
    }
    if (header->payload_len > STM32_EEP_MAX_PAYLOAD_SIZE) {
        return false;
    }
    return header_crc(header) == header->header_crc32;
}

static bool record_payload_is_valid(uintptr_t payload_addr, const stm32_eep_record_header_t *header)
{
    if (header->payload_len == 0u) {
        return header->payload_crc32 == crc32_calc("", 0u);
    }

    return crc32_calc((const void *)payload_addr, header->payload_len) == header->payload_crc32;
}

static bool record_flags_are_valid(
    const stm32_eep_record_header_t *header)
{
    if (header == NULL ||
        (header->flags & (uint16_t)~STM32_EEP_FLAG_DELETED) != 0u) {
        return false;
    }

    /*
     * A tombstone never has a payload. Empty, non-deleted values remain legal
     * because stm32_eep_put() intentionally accepts len == 0.
     */
    return (header->flags & STM32_EEP_FLAG_DELETED) == 0u ||
           header->payload_len == 0u;
}

static bool scan_area_header(uintptr_t base, uint32_t size, stm32_eep_area_t *area)
{
    stm32_eep_area_header_t header;

    area->base = base;
    area->size = size;
    area->generation = 0u;
    area->valid = false;

    if (size < area_record_start() + s_cfg.flash_program_unit) {
        return false;
    }

    memcpy(&header, (const void *)base, sizeof(header));
    if (header.magic != STM32_EEP_AREA_MAGIC) {
        return false;
    }
    if (header.format_version != STM32_EEP_FORMAT_VERSION) {
        return false;
    }
    if (header.header_size != sizeof(stm32_eep_area_header_t)) {
        return false;
    }
    if (area_header_crc(&header) != header.header_crc32) {
        return false;
    }

    area->generation = header.generation;
    area->valid = true;
    return true;
}

static stm32_eep_area_header_t make_header(uint32_t generation)
{
    stm32_eep_area_header_t header = {
        .magic = STM32_EEP_AREA_MAGIC, .format_version = STM32_EEP_FORMAT_VERSION,
        .header_size = sizeof(header), .generation = generation
    };
    header.header_crc32 = area_header_crc(&header);
    return header;
}

/* Retry only an interrupted first header. Never erase unknown data or
 * records from an area whose header was damaged after provisioning. */
static bool can_seed_storage(void)
{
    const stm32_eep_area_header_t expected = make_header(1u);
    const uint8_t *bytes = (const uint8_t *)&expected;
    const uint8_t *area = (const uint8_t *)s_cfg.area0_base;
    for (size_t i = 0; i < sizeof(expected); ++i) {
        if ((area[i] & bytes[i]) != bytes[i]) return false;
    }
    return is_erased(area + sizeof(expected), s_cfg.area0_size - sizeof(expected)) &&
           is_erased((const void *)s_cfg.area1_base, s_cfg.area1_size);
}

static bool write_area_header(uintptr_t base, uint32_t generation)
{
    uint8_t unit[64u];
    const stm32_eep_area_header_t header = make_header(generation);
    uint32_t header_len;

    if (s_cfg.flash_program_unit > sizeof(unit)) {
        return false;
    }
    header_len = align_up_u32((uint32_t)sizeof(header), s_cfg.flash_program_unit);
    if (header_len > sizeof(unit)) {
        return false;
    }

    memset(unit, 0xff, header_len);
    memcpy(unit, &header, sizeof(header));

    if (!s_cfg.program(base, unit, header_len)) {
        return false;
    }
    if (s_cfg.invalidate_cache != NULL) {
        s_cfg.invalidate_cache(base, header_len);
    }
    if (memcmp((const void *)base, unit, header_len) != 0) {
        return false;
    }
    return true;
}

static bool ensure_area_erased(uintptr_t base, uint32_t size)
{
    if (is_erased((const void *)base, size)) {
        return true;
    }
    if (!s_cfg.erase(base, size)) {
        return false;
    }
    if (s_cfg.invalidate_cache != NULL) {
        s_cfg.invalidate_cache(base, size);
    }
    return is_erased((const void *)base, size);
}

static uintptr_t find_append_address(const stm32_eep_area_t *area)
{
    uintptr_t addr = area->base + area_record_start();
    uintptr_t end = area->base + area->size;

    while (addr + sizeof(stm32_eep_record_header_t) <= end) {
        stm32_eep_record_header_t header;

        if (!read_record_header(addr, &header)) {
            return addr;
        }

        if (!record_header_is_valid(&header)) {
            addr += s_cfg.flash_program_unit;
            continue;
        }

        addr += record_total_size(header.payload_len);
    }

    return end;
}

static bool find_latest(uint16_t ns, uint16_t key, stm32_eep_found_record_t *found)
{
    uintptr_t addr = s_active.base + area_record_start();
    uintptr_t end = s_active.base + s_active.size;
    bool have = false;

    while (addr + sizeof(stm32_eep_record_header_t) <= end) {
        stm32_eep_record_header_t header;
        uintptr_t payload_addr = addr + sizeof(header);

        if (!read_record_header(addr, &header)) {
            break;
        }

        if (!record_header_is_valid(&header)) {
            addr += s_cfg.flash_program_unit;
            continue;
        }

        if (addr + record_total_size(header.payload_len) > end) {
            break;
        }

        if (record_flags_are_valid(&header) &&
            record_payload_is_valid(payload_addr, &header) &&
            header.namespace_id == ns &&
            header.key_id == key &&
            (!have || header.sequence >= found->sequence)) {
            found->ns = header.namespace_id;
            found->key = header.key_id;
            found->len = header.payload_len;
            found->flags = header.flags;
            found->sequence = header.sequence;
            found->payload_addr = payload_addr;
            have = true;
        }

        addr += record_total_size(header.payload_len);
    }

    return have && ((found->flags & STM32_EEP_FLAG_DELETED) == 0u);
}

static bool put_record_to_area(const stm32_eep_area_t *area,
                               uintptr_t *append_addr,
                               uint16_t ns,
                               uint16_t key,
                               const void *data,
                               uint16_t len,
                               uint16_t flags,
                               uint32_t sequence)
{
    uint8_t record[sizeof(stm32_eep_record_header_t) +
                   STM32_EEP_MAX_PAYLOAD_SIZE + 64u];
    stm32_eep_record_header_t header;
    uint32_t total = record_total_size(len);

    if (s_cfg.flash_program_unit > 64u) {
        return false;
    }
    if (len > STM32_EEP_MAX_PAYLOAD_SIZE) {
        return false;
    }
    if (*append_addr + total > area->base + area->size) {
        return false;
    }

    memset(record, 0xff, total);
    header.magic = STM32_EEP_RECORD_MAGIC;
    header.format_version = STM32_EEP_FORMAT_VERSION;
    header.header_size = sizeof(header);
    header.sequence = sequence;
    header.namespace_id = ns;
    header.key_id = key;
    header.payload_len = len;
    header.flags = flags;
    header.payload_crc32 = crc32_calc(data != NULL ? data : "", len);
    header.header_crc32 = 0u;
    header.header_crc32 = header_crc(&header);

    memcpy(record, &header, sizeof(header));
    if (len > 0u && data != NULL) {
        memcpy(record + sizeof(header), data, len);
    }

    /* An error can leave a fully programmed record behind. */
    const bool programmed = s_cfg.program(*append_addr, record, total);
    if (s_cfg.invalidate_cache != NULL) {
        s_cfg.invalidate_cache(*append_addr, total);
    }

    if (!programmed) return false;
    *append_addr += total;
    return true;
}

/* Keep the smallest remaining IDs in sorted order. Once an ID is displaced,
 * it cannot re-enter this batch. The next scan includes its entire history. */
static bool index_record(uint32_t id, uint32_t offset, uint32_t sequence, size_t *count)
{
    size_t pos = 0;
    while (pos < *count && s_batch[pos].id < id) {
        ++pos;
    }
    if (pos < *count && s_batch[pos].id == id) {
        stm32_eep_record_header_t previous;
        memcpy(&previous, (const void *)(s_active.base + s_batch[pos].offset), sizeof(previous));
        if (sequence >= previous.sequence) {
            s_batch[pos].offset = offset;
        }
        return true;
    }

    bool fits = *count < COMPACT_BATCH_SIZE;
    if (fits) {
        (*count)++;
    }
    if (pos < *count) {
        for (size_t i = *count - 1u; i > pos; --i) {
            s_batch[i] = s_batch[i - 1u];
        }
        s_batch[pos].id = id;
        s_batch[pos].offset = offset;
    }
    return fits;
}

static bool copy_record(const stm32_eep_area_t *target, uintptr_t *append_addr,
                        uintptr_t source)
{
    stm32_eep_record_header_t header;
    stm32_eep_record_header_t written;
    const void *payload = (const void *)(source + sizeof(header));
    uintptr_t dest = *append_addr;

    memcpy(&header, (const void *)source, sizeof(header));
    if (header.flags & STM32_EEP_FLAG_DELETED) {
        return true;
    }
    /* put_record_to_area stages the payload in RAM before programming. */
    if (!put_record_to_area(target, append_addr, header.namespace_id, header.key_id,
                            payload, header.payload_len, 0u, header.sequence)) {
        return false;
    }

    memcpy(&written, (const void *)dest, sizeof(written));
    return memcmp(&written, &header, sizeof(header)) == 0 &&
           record_header_is_valid(&written) &&
           record_payload_is_valid(dest + sizeof(written), &written) &&
           memcmp((const void *)(dest + sizeof(written)), payload, header.payload_len) == 0;
}

static bool copy_latest_records(const stm32_eep_area_t *target, uint16_t skip_ns)
{
    uintptr_t append_addr = target->base + area_record_start();
    uintptr_t end = s_active.base + s_active.size;
    uint32_t first_id = 0u;
    bool more;

    do {
        uintptr_t addr = s_active.base + area_record_start();
        size_t count = 0;
        more = false;
        while (addr + sizeof(stm32_eep_record_header_t) <= end) {
            stm32_eep_record_header_t header;
            if (!read_record_header(addr, &header)) {
                break;
            }
            if (!record_header_is_valid(&header)) {
                addr += s_cfg.flash_program_unit;
                continue;
            }
            uint32_t size = record_total_size(header.payload_len);
            if (size > end - addr) {
                break;
            }
            uint32_t id = ((uint32_t)header.namespace_id << 16) | header.key_id;
            if (id >= first_id &&
                (skip_ns == STM32_EEP_NS_ALL || header.namespace_id != skip_ns) &&
                record_flags_are_valid(&header) &&
                record_payload_is_valid(addr + sizeof(header), &header)) {
                uint32_t offset = (uint32_t)(addr - s_active.base);
                if (!index_record(id, offset, header.sequence, &count)) {
                    more = true;
                }
            }
            addr += size;
        }

        for (size_t i = 0; i < count; ++i) {
            if (!copy_record(target, &append_addr, s_active.base + s_batch[i].offset)) {
                return false;
            }
        }
        if (more) {
            first_id = s_batch[count - 1u].id + 1u;
        }
    } while (more);
    return true;
}

static bool compact_to_other_area_skipping(uint16_t skip_ns)
{
    stm32_eep_area_t target;
    uint32_t next_generation = s_active.generation + 1u;
    bool old_area_erased;

    if (s_active.base == s_cfg.area0_base) {
        target.base = s_cfg.area1_base;
        target.size = s_cfg.area1_size;
    } else {
        target.base = s_cfg.area0_base;
        target.size = s_cfg.area0_size;
    }
    target.generation = next_generation;
    target.valid = true;

    if (!ensure_area_erased(target.base, target.size)) {
        return false;
    }

    if (!copy_latest_records(&target, skip_ns)) {
        return false;
    }

    if (!write_area_header(target.base, next_generation)) {
        return false;
    }

    old_area_erased = s_cfg.erase(s_active.base, s_active.size);
    if (s_cfg.invalidate_cache != NULL) {
        s_cfg.invalidate_cache(s_active.base, s_active.size);
    }
    if (old_area_erased) {
        old_area_erased = is_erased((const void *)s_active.base, s_active.size);
    }

    /*
     * The verified target header is the compaction commit point.  Keep using
     * that newer area even when obsolete-area cleanup fails, but propagate the
     * failure so the caller cannot mistake degraded storage for full success.
     */
    s_active = target;
    return old_area_erased;
}

static bool compact_to_other_area(void)
{
    return compact_to_other_area_skipping(STM32_EEP_NS_ALL);
}

static bool append_record(uint16_t ns, uint16_t key, const void *data, uint16_t len, uint16_t flags)
{
    uintptr_t append_addr;
    uint32_t sequence = s_next_sequence++;

    if (len > STM32_EEP_MAX_PAYLOAD_SIZE) {
        return false;
    }

    append_addr = find_append_address(&s_active);
    if (append_addr + record_total_size(len) > s_active.base + s_active.size) {
        if (!compact_to_other_area()) {
            return false;
        }
        append_addr = find_append_address(&s_active);
    }

    return put_record_to_area(&s_active, &append_addr, ns, key, data, len, flags, sequence);
}

static bool seed_empty_storage(void)
{
    if (!ensure_area_erased(s_cfg.area0_base, s_cfg.area0_size)) {
        return false;
    }
    if (!ensure_area_erased(s_cfg.area1_base, s_cfg.area1_size)) {
        return false;
    }
    if (!write_area_header(s_cfg.area0_base, 1u)) {
        return false;
    }

    s_active.base = s_cfg.area0_base;
    s_active.size = s_cfg.area0_size;
    s_active.generation = 1u;
    s_active.valid = true;
    s_next_sequence = 1u;
    return true;
}

bool stm32_eep_init(const stm32_eep_config_t *cfg)
{
    stm32_eep_area_t area0;
    stm32_eep_area_t area1;
    uintptr_t addr;
    uintptr_t end;

    memset(&s_scan_diagnostics, 0, sizeof(s_scan_diagnostics));
    if (cfg == NULL || cfg->erase == NULL || cfg->program == NULL) {
        return false;
    }
    if (cfg->flash_program_unit == 0u || cfg->flash_program_unit > 64u) {
        return false;
    }
    if ((cfg->flash_program_unit & (cfg->flash_program_unit - 1u)) != 0u) {
        return false;
    }
    if ((cfg->area0_base % cfg->flash_program_unit) != 0u ||
        (cfg->area1_base % cfg->flash_program_unit) != 0u ||
        (cfg->area0_size % cfg->flash_program_unit) != 0u ||
        (cfg->area1_size % cfg->flash_program_unit) != 0u) {
        return false;
    }

    if (cfg->area0_size < sizeof(stm32_eep_area_header_t) ||
        cfg->area1_size < sizeof(stm32_eep_area_header_t)) return false;
    s_cfg = *cfg;
    (void)scan_area_header(s_cfg.area0_base, s_cfg.area0_size, &area0);
    (void)scan_area_header(s_cfg.area1_base, s_cfg.area1_size, &area1);
    if (!area0.valid &&
        !is_erased((const void *)s_cfg.area0_base, s_cfg.area0_size)) {
        s_scan_diagnostics.invalid_area_header_count++;
    }
    if (!area1.valid &&
        !is_erased((const void *)s_cfg.area1_base, s_cfg.area1_size)) {
        s_scan_diagnostics.invalid_area_header_count++;
    }
    if (area0.valid && area1.valid) {
        /*
         * A newer valid area remains authoritative, but two valid headers mean
         * obsolete-area cleanup did not complete before reset/failure.
         */
        s_scan_diagnostics.simultaneous_valid_area_count++;
    }

    if (!area0.valid && !area1.valid) {
        if (can_seed_storage()) {
            return seed_empty_storage();
        }
        return false;
    }

    s_active = area0.valid && (!area1.valid || area0.generation >= area1.generation) ? area0 : area1;
    s_next_sequence = 1u;

    addr = s_active.base + area_record_start();
    end = s_active.base + s_active.size;
    while (addr + sizeof(stm32_eep_record_header_t) <= end) {
        stm32_eep_record_header_t header;

        if (!read_record_header(addr, &header)) {
            break;
        }
        if (!record_header_is_valid(&header)) {
            s_scan_diagnostics.invalid_record_header_count++;
            addr += s_cfg.flash_program_unit;
            continue;
        }
        if (record_total_size(header.payload_len) > end - addr) {
            s_scan_diagnostics.truncated_record_count++;
            break;
        }
        if (!record_flags_are_valid(&header)) {
            s_scan_diagnostics.invalid_record_flags_count++;
        }
        if (!record_payload_is_valid(addr + sizeof(header), &header)) {
            s_scan_diagnostics.invalid_record_payload_count++;
        } else if (header.sequence >= s_next_sequence) {
            s_next_sequence = header.sequence + 1u;
        }
        addr += record_total_size(header.payload_len);
    }

    return true;
}

void stm32_eep_get_scan_diagnostics(
    stm32_eep_scan_diagnostics_t *diagnostics)
{
    if (diagnostics != NULL) {
        *diagnostics = s_scan_diagnostics;
    }
}

bool stm32_eep_get(uint16_t ns, uint16_t key, void *out, uint16_t out_len, uint16_t *actual_len)
{
    stm32_eep_found_record_t found;

    if (out == NULL || !s_active.valid) {
        return false;
    }
    if (!find_latest(ns, key, &found)) {
        return false;
    }
    if (actual_len != NULL) {
        *actual_len = found.len;
    }
    if (out_len < found.len) {
        return false;
    }

    memcpy(out, (const void *)found.payload_addr, found.len);
    return true;
}

bool stm32_eep_put(uint16_t ns, uint16_t key, const void *data, uint16_t len)
{
    if ((len > 0u && data == NULL) || !s_active.valid) {
        return false;
    }

    return append_record(ns, key, data, len, 0u);
}

bool stm32_eep_get_u8(uint16_t ns, uint16_t key, uint8_t *out)
{
    uint16_t len = 0u;

    if (!stm32_eep_get(ns, key, out, sizeof(*out), &len)) {
        return false;
    }
    return len == sizeof(*out);
}

bool stm32_eep_put_u8(uint16_t ns, uint16_t key, uint8_t value)
{
    return stm32_eep_put(ns, key, &value, sizeof(value));
}

bool stm32_eep_delete(uint16_t ns, uint16_t key)
{
    return append_record(ns, key, NULL, 0u, STM32_EEP_FLAG_DELETED);
}

bool stm32_eep_repair(void)
{
    if (!s_active.valid) {
        return false;
    }

    return compact_to_other_area();
}

bool stm32_eep_factory_reset(uint16_t ns)
{
    if (!s_active.valid) {
        return false;
    }

    if (ns == STM32_EEP_NS_ALL) {
        return seed_empty_storage();
    }

    return compact_to_other_area_skipping(ns);
}

static void write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8u);
}

static void write_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8u);
    dst[2] = (uint8_t)(value >> 16u);
    dst[3] = (uint8_t)(value >> 24u);
}

static uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8u));
}

static uint32_t read_u32_le(const uint8_t *src)
{
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8u) |
           ((uint32_t)src[2] << 16u) |
           ((uint32_t)src[3] << 24u);
}

static bool dxl_settings_are_valid(const stm32_eep_dxl_settings_t *settings)
{
    return settings != NULL &&
           settings->id <= STM32_EEP_DXL_MAX_ID &&
           settings->baud_rate <= STM32_EEP_DXL_MAX_BAUD_INDEX &&
           settings->return_delay <= STM32_EEP_DXL_MAX_RETURN_DELAY &&
           settings->status_return_level <= STM32_EEP_DXL_MAX_STATUS_RETURN_LEVEL;
}

static bool dxl_settings_are_equal(const stm32_eep_dxl_settings_t *left,
                                   const stm32_eep_dxl_settings_t *right)
{
    return left->id == right->id &&
           left->baud_rate == right->baud_rate &&
           left->return_delay == right->return_delay &&
           left->status_return_level == right->status_return_level;
}

static uint32_t dxl_settings_crc(const stm32_eep_dxl_settings_t *settings)
{
    uint8_t values[4u];

    values[0] = settings->id;
    values[1] = settings->baud_rate;
    values[2] = settings->return_delay;
    values[3] = settings->status_return_level;
    return crc32_calc(values, sizeof(values));
}

static void encode_dxl_settings_slot(uint8_t payload[DXL_SETTINGS_PAYLOAD_SIZE],
                                     uint32_t generation,
                                     const stm32_eep_dxl_settings_t *settings)
{
    memset(payload, 0, DXL_SETTINGS_PAYLOAD_SIZE);
    write_u32_le(payload + DXL_SETTINGS_OFFSET_MAGIC, DXL_SETTINGS_SLOT_MAGIC);
    write_u16_le(payload + DXL_SETTINGS_OFFSET_VERSION,
                 STM32_EEP_DXL_SETTINGS_FORMAT_VERSION);
    write_u16_le(payload + DXL_SETTINGS_OFFSET_SIZE, DXL_SETTINGS_PAYLOAD_SIZE);
    write_u32_le(payload + DXL_SETTINGS_OFFSET_GENERATION, generation);
    payload[DXL_SETTINGS_OFFSET_VALUES + 0u] = settings->id;
    payload[DXL_SETTINGS_OFFSET_VALUES + 1u] = settings->baud_rate;
    payload[DXL_SETTINGS_OFFSET_VALUES + 2u] = settings->return_delay;
    payload[DXL_SETTINGS_OFFSET_VALUES + 3u] = settings->status_return_level;
    write_u32_le(payload + DXL_SETTINGS_OFFSET_CRC, dxl_settings_crc(settings));
}

static bool decode_dxl_settings_slot(const uint8_t payload[DXL_SETTINGS_PAYLOAD_SIZE],
                                     uint32_t *generation,
                                     stm32_eep_dxl_settings_t *settings,
                                     uint32_t *settings_crc)
{
    stm32_eep_dxl_settings_t decoded;
    uint32_t decoded_crc;

    if (read_u32_le(payload + DXL_SETTINGS_OFFSET_MAGIC) != DXL_SETTINGS_SLOT_MAGIC ||
        read_u16_le(payload + DXL_SETTINGS_OFFSET_VERSION) !=
            STM32_EEP_DXL_SETTINGS_FORMAT_VERSION ||
        read_u16_le(payload + DXL_SETTINGS_OFFSET_SIZE) != DXL_SETTINGS_PAYLOAD_SIZE) {
        return false;
    }

    decoded.id = payload[DXL_SETTINGS_OFFSET_VALUES + 0u];
    decoded.baud_rate = payload[DXL_SETTINGS_OFFSET_VALUES + 1u];
    decoded.return_delay = payload[DXL_SETTINGS_OFFSET_VALUES + 2u];
    decoded.status_return_level = payload[DXL_SETTINGS_OFFSET_VALUES + 3u];
    decoded_crc = read_u32_le(payload + DXL_SETTINGS_OFFSET_CRC);
    if (!dxl_settings_are_valid(&decoded) || decoded_crc != dxl_settings_crc(&decoded)) {
        return false;
    }

    *generation = read_u32_le(payload + DXL_SETTINGS_OFFSET_GENERATION);
    if (*generation == 0u) {
        return false;
    }
    *settings = decoded;
    *settings_crc = decoded_crc;
    return true;
}

static void encode_dxl_settings_commit(uint8_t payload[DXL_SETTINGS_PAYLOAD_SIZE],
                                       uint32_t generation,
                                       uint8_t slot,
                                       uint32_t settings_crc)
{
    memset(payload, 0, DXL_SETTINGS_PAYLOAD_SIZE);
    write_u32_le(payload + DXL_SETTINGS_OFFSET_MAGIC, DXL_SETTINGS_COMMIT_MAGIC);
    write_u16_le(payload + DXL_SETTINGS_OFFSET_VERSION,
                 STM32_EEP_DXL_SETTINGS_FORMAT_VERSION);
    write_u16_le(payload + DXL_SETTINGS_OFFSET_SIZE, DXL_SETTINGS_PAYLOAD_SIZE);
    write_u32_le(payload + DXL_SETTINGS_OFFSET_GENERATION, generation);
    payload[DXL_SETTINGS_OFFSET_SLOT] = slot;
    write_u32_le(payload + DXL_SETTINGS_OFFSET_CRC, settings_crc);
}

static bool decode_dxl_settings_commit(const uint8_t payload[DXL_SETTINGS_PAYLOAD_SIZE],
                                       uint32_t *generation,
                                       uint8_t *slot,
                                       uint32_t *settings_crc)
{
    if (read_u32_le(payload + DXL_SETTINGS_OFFSET_MAGIC) != DXL_SETTINGS_COMMIT_MAGIC ||
        read_u16_le(payload + DXL_SETTINGS_OFFSET_VERSION) !=
            STM32_EEP_DXL_SETTINGS_FORMAT_VERSION ||
        read_u16_le(payload + DXL_SETTINGS_OFFSET_SIZE) != DXL_SETTINGS_PAYLOAD_SIZE) {
        return false;
    }

    *generation = read_u32_le(payload + DXL_SETTINGS_OFFSET_GENERATION);
    *slot = payload[DXL_SETTINGS_OFFSET_SLOT];
    *settings_crc = read_u32_le(payload + DXL_SETTINGS_OFFSET_CRC);
    if (*generation == 0u || (*slot != DXL_SETTINGS_SLOT_A && *slot != DXL_SETTINGS_SLOT_B)) {
        return false;
    }
    if (payload[13u] != 0u || payload[14u] != 0u || payload[15u] != 0u) {
        return false;
    }
    return true;
}

static bool get_dxl_transaction_payload(uint16_t key,
                                        uint8_t payload[DXL_SETTINGS_PAYLOAD_SIZE],
                                        bool *present)
{
    stm32_eep_found_record_t found;

    *present = false;
    if (!s_active.valid || !find_latest(STM32_EEP_NS_COMMON, key, &found)) {
        return true;
    }

    *present = true;
    if (found.len != DXL_SETTINGS_PAYLOAD_SIZE) {
        return false;
    }
    memcpy(payload, (const void *)found.payload_addr, DXL_SETTINGS_PAYLOAD_SIZE);
    return true;
}

typedef struct {
    bool slot_present;
    bool commit_present;
    bool valid;
    uint8_t slot;
    uint32_t generation;
    stm32_eep_dxl_settings_t settings;
} dxl_settings_pair_t;

static dxl_settings_pair_t load_dxl_settings_pair(uint8_t slot)
{
    uint8_t slot_payload[DXL_SETTINGS_PAYLOAD_SIZE] = {0u};
    uint8_t commit_payload[DXL_SETTINGS_PAYLOAD_SIZE] = {0u};
    dxl_settings_pair_t pair;
    uint16_t slot_key;
    uint16_t commit_key;
    uint32_t slot_generation = 0u;
    uint32_t commit_generation = 0u;
    uint32_t slot_crc = 0u;
    uint32_t commit_crc = 0u;
    uint8_t committed_slot = 0xffu;
    bool slot_record_ok;
    bool commit_record_ok;

    memset(&pair, 0, sizeof(pair));
    pair.slot = slot;
    slot_key = (slot == DXL_SETTINGS_SLOT_A) ?
        STM32_EEP_KEY_DXL_SETTINGS_SLOT_A : STM32_EEP_KEY_DXL_SETTINGS_SLOT_B;
    commit_key = (slot == DXL_SETTINGS_SLOT_A) ?
        STM32_EEP_KEY_DXL_SETTINGS_COMMIT_A : STM32_EEP_KEY_DXL_SETTINGS_COMMIT_B;

    slot_record_ok = get_dxl_transaction_payload(slot_key,
                                                 slot_payload,
                                                 &pair.slot_present);
    commit_record_ok = get_dxl_transaction_payload(commit_key,
                                                   commit_payload,
                                                   &pair.commit_present);
    if (!slot_record_ok || !commit_record_ok ||
        !pair.slot_present || !pair.commit_present) {
        return pair;
    }

    if (!decode_dxl_settings_slot(slot_payload,
                                  &slot_generation,
                                  &pair.settings,
                                  &slot_crc) ||
        !decode_dxl_settings_commit(commit_payload,
                                    &commit_generation,
                                    &committed_slot,
                                    &commit_crc)) {
        return pair;
    }

    if (committed_slot != slot ||
        slot_generation != commit_generation ||
        slot_crc != commit_crc) {
        return pair;
    }

    pair.generation = slot_generation;
    pair.valid = true;
    return pair;
}

static bool generation_is_newer(uint32_t candidate, uint32_t reference)
{
    uint32_t difference = candidate - reference;

    return candidate != reference && difference < 0x80000000u;
}

static stm32_eep_dxl_settings_result_t load_dxl_settings_internal(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out,
    uint8_t *slot_out)
{
    dxl_settings_pair_t pair_a;
    dxl_settings_pair_t pair_b;
    const dxl_settings_pair_t *selected;
    bool recovered = false;

    if (out == NULL || !s_active.valid) {
        return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
    }

    pair_a = load_dxl_settings_pair(DXL_SETTINGS_SLOT_A);
    pair_b = load_dxl_settings_pair(DXL_SETTINGS_SLOT_B);
    if (!pair_a.valid && !pair_b.valid) {
        if (pair_a.slot_present || pair_a.commit_present ||
            pair_b.slot_present || pair_b.commit_present) {
            return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
        }
        return STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND;
    }

    if (pair_a.valid && pair_b.valid) {
        if (pair_a.generation == pair_b.generation) {
            return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
        }
        selected = generation_is_newer(pair_a.generation, pair_b.generation) ?
            &pair_a : &pair_b;
    } else {
        selected = pair_a.valid ? &pair_a : &pair_b;
    }

    if (((pair_a.slot_present || pair_a.commit_present) && !pair_a.valid) ||
        ((pair_b.slot_present || pair_b.commit_present) && !pair_b.valid)) {
        recovered = true;
    }

    *out = selected->settings;
    if (generation_out != NULL) {
        *generation_out = selected->generation;
    }
    if (slot_out != NULL) {
        *slot_out = selected->slot;
    }
    return recovered ? STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED :
                       STM32_EEP_DXL_SETTINGS_RESULT_LOADED;
}

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out)
{
    if (generation_out != NULL) {
        *generation_out = 0u;
    }
    return load_dxl_settings_internal(out, generation_out, NULL);
}

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_commit(
    const stm32_eep_dxl_settings_t *settings,
    uint32_t *generation_out)
{
    stm32_eep_dxl_settings_t current;
    stm32_eep_dxl_settings_t verified;
    stm32_eep_dxl_settings_result_t load_result;
    uint8_t slot_payload[DXL_SETTINGS_PAYLOAD_SIZE];
    uint8_t commit_payload[DXL_SETTINGS_PAYLOAD_SIZE];
    uint8_t readback[DXL_SETTINGS_PAYLOAD_SIZE];
    uint8_t active_slot = DXL_SETTINGS_SLOT_B;
    uint8_t target_slot;
    uint8_t verified_slot = 0xffu;
    uint16_t slot_key;
    uint16_t commit_key;
    uint16_t actual_len = 0u;
    uint32_t current_generation = 0u;
    uint32_t next_generation;
    uint32_t verified_generation = 0u;
    uint32_t settings_crc;

    if (generation_out != NULL) {
        *generation_out = 0u;
    }
    if (!dxl_settings_are_valid(settings) || !s_active.valid) {
        return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
    }

    load_result = load_dxl_settings_internal(&current,
                                             &current_generation,
                                             &active_slot);
    if (load_result == STM32_EEP_DXL_SETTINGS_RESULT_LOADED ||
        load_result == STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED) {
        if (generation_out != NULL) {
            *generation_out = current_generation;
        }
        if (load_result == STM32_EEP_DXL_SETTINGS_RESULT_LOADED &&
            dxl_settings_are_equal(&current, settings)) {
            return STM32_EEP_DXL_SETTINGS_RESULT_UNCHANGED;
        }
    } else if (load_result != STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND) {
        return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
    }

    next_generation = current_generation + 1u;
    if (next_generation == 0u) {
        next_generation = 1u;
    }
    target_slot = (active_slot == DXL_SETTINGS_SLOT_A) ?
        DXL_SETTINGS_SLOT_B : DXL_SETTINGS_SLOT_A;
    slot_key = (target_slot == DXL_SETTINGS_SLOT_A) ?
        STM32_EEP_KEY_DXL_SETTINGS_SLOT_A : STM32_EEP_KEY_DXL_SETTINGS_SLOT_B;
    commit_key = (target_slot == DXL_SETTINGS_SLOT_A) ?
        STM32_EEP_KEY_DXL_SETTINGS_COMMIT_A : STM32_EEP_KEY_DXL_SETTINGS_COMMIT_B;
    settings_crc = dxl_settings_crc(settings);

    encode_dxl_settings_slot(slot_payload, next_generation, settings);
    if (!stm32_eep_put(STM32_EEP_NS_COMMON,
                       slot_key,
                       slot_payload,
                       sizeof(slot_payload))) {
        return STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED;
    }
    if (!stm32_eep_get(STM32_EEP_NS_COMMON,
                       slot_key,
                       readback,
                       sizeof(readback),
                       &actual_len) ||
        actual_len != sizeof(slot_payload) ||
        memcmp(readback, slot_payload, sizeof(slot_payload)) != 0) {
        return STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED;
    }

    encode_dxl_settings_commit(commit_payload,
                               next_generation,
                               target_slot,
                               settings_crc);
    if (!stm32_eep_put(STM32_EEP_NS_COMMON,
                       commit_key,
                       commit_payload,
                       sizeof(commit_payload))) {
        return STM32_EEP_DXL_SETTINGS_RESULT_WRITE_FAILED;
    }
    actual_len = 0u;
    if (!stm32_eep_get(STM32_EEP_NS_COMMON,
                       commit_key,
                       readback,
                       sizeof(readback),
                       &actual_len) ||
        actual_len != sizeof(commit_payload) ||
        memcmp(readback, commit_payload, sizeof(commit_payload)) != 0) {
        return STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED;
    }

    load_result = load_dxl_settings_internal(&verified,
                                             &verified_generation,
                                             &verified_slot);
    if ((load_result != STM32_EEP_DXL_SETTINGS_RESULT_LOADED &&
         load_result != STM32_EEP_DXL_SETTINGS_RESULT_RECOVERED) ||
        verified_generation != next_generation ||
        verified_slot != target_slot ||
        !dxl_settings_are_equal(&verified, settings)) {
        return STM32_EEP_DXL_SETTINGS_RESULT_READBACK_FAILED;
    }

    if (generation_out != NULL) {
        *generation_out = next_generation;
    }
    return STM32_EEP_DXL_SETTINGS_RESULT_COMMITTED;
}

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load_legacy(
    stm32_eep_dxl_settings_t *out)
{
    stm32_eep_dxl_settings_t legacy;
    bool have_id;
    bool have_baud;
    bool have_return_delay;
    bool have_status;
    uint8_t present_count;

    if (out == NULL || !s_active.valid) {
        return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
    }

    have_id = stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                               STM32_EEP_KEY_DXL_ID,
                               &legacy.id);
    have_baud = stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                                 STM32_EEP_KEY_DXL_BAUD_RATE,
                                 &legacy.baud_rate);
    have_return_delay = stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                                         STM32_EEP_KEY_RETURN_DELAY,
                                         &legacy.return_delay);
    have_status = stm32_eep_get_u8(STM32_EEP_NS_COMMON,
                                   STM32_EEP_KEY_STATUS_RETURN_LEVEL,
                                   &legacy.status_return_level);
    present_count = (uint8_t)((have_id ? 1u : 0u) +
                              (have_baud ? 1u : 0u) +
                              (have_return_delay ? 1u : 0u) +
                              (have_status ? 1u : 0u));
    if (present_count == 0u) {
        return STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND;
    }
    if (present_count != 4u || !dxl_settings_are_valid(&legacy)) {
        return STM32_EEP_DXL_SETTINGS_RESULT_INVALID;
    }

    *out = legacy;
    return STM32_EEP_DXL_SETTINGS_RESULT_LEGACY_LOADED;
}

stm32_eep_dxl_settings_result_t stm32_eep_dxl_settings_load_or_legacy(
    stm32_eep_dxl_settings_t *out,
    uint32_t *generation_out)
{
    stm32_eep_dxl_settings_result_t result;

    if (generation_out != NULL) {
        *generation_out = 0u;
    }
    result = load_dxl_settings_internal(out, generation_out, NULL);
    if (result != STM32_EEP_DXL_SETTINGS_RESULT_NOT_FOUND) {
        return result;
    }
    return stm32_eep_dxl_settings_load_legacy(out);
}
