/**
 * @file dxl_control_table.c
 * @brief Control Table implementation for Dynamixel Slave
 */

#include "dxl_ct_internal.h"
#include "dxl_protocol.h"
#include "dxl_packet_bytes.h"
#include <string.h>

static uint8_t get_access_permission(const dxl_control_table_t *ct, uint16_t address);

/*============================================================================*/
/* Initialization                                                             */
/*============================================================================*/

bool dxl_ct_init(dxl_control_table_t *ct, uint8_t *data, uint16_t size)
{
    if (ct == NULL || data == NULL || size == 0) {
        return false;
    }
    
    ct->data = data;
    ct->size = size;
    ct->access_map = NULL;
    ct->access_map_all_readable = 1u;
    ct->access_map_all_writable = 1u;
    ct->read_cb = NULL;
    ct->write_cb = NULL;
    ct->notify_cb = NULL;
    ct->user_data = NULL;
    ct->reg_data = NULL;
    ct->reg_address = 0;
    ct->reg_length = 0;
    ct->reg_pending = false;
    ct->indirect_address_base = 0;
    ct->indirect_address_count = 0;
    ct->indirect_data_base = 0;
    ct->indirect_data_count = 0;
    ct->indirect_map = NULL;
    ct->indirect_map_count = 0;
    ct->indirect_update_cb = NULL;
    ct->indirect_update_user = NULL;
    
    /* Initialize data to zero */
    memset(data, 0, size);
    
    return true;
}

/*============================================================================*/
/* Configuration                                                              */
/*============================================================================*/

void dxl_ct_set_access_map(dxl_control_table_t *ct, const uint8_t *access_map)
{
    if (ct != NULL) {
        ct->access_map = access_map;
        dxl_ct_refresh_access_cache(ct);
    }
}

void dxl_ct_refresh_access_cache(dxl_control_table_t *ct)
{
    uint8_t all_readable = 1u;
    uint8_t all_writable = 1u;

    if (ct == NULL) {
        return;
    }

    if (ct->access_map == NULL) {
        ct->access_map_all_readable = 1u;
        ct->access_map_all_writable = 1u;
        dxl_ct_rebuild_indirect_map(ct);
        return;
    }

    for (uint16_t i = 0u; i < ct->size; i++) {
        const uint8_t access = ct->access_map[i];
        if ((access & DXL_ACCESS_R) == 0u) {
            all_readable = 0u;
        }
        if ((access & DXL_ACCESS_W) == 0u) {
            all_writable = 0u;
        }
        if (all_readable == 0u && all_writable == 0u) {
            break;
        }
    }

    ct->access_map_all_readable = all_readable;
    ct->access_map_all_writable = all_writable;
    /* Cached target permissions/runs are another view of the same map. The
     * documented refresh operation must invalidate both permission caches. */
    dxl_ct_rebuild_indirect_map(ct);
}

void dxl_ct_set_read_callback(dxl_control_table_t *ct, dxl_ct_read_cb_t cb, void *user_data)
{
    if (ct != NULL) {
        ct->read_cb = cb;
        ct->user_data = user_data;
    }
}

void dxl_ct_set_write_callback(dxl_control_table_t *ct, dxl_ct_write_cb_t cb, void *user_data)
{
    if (ct != NULL) {
        ct->write_cb = cb;
        ct->user_data = user_data;
    }
}

void dxl_ct_set_notify_callback(dxl_control_table_t *ct, dxl_ct_write_notify_cb_t cb, void *user_data)
{
    if (ct != NULL) {
        ct->notify_cb = cb;
        /* Note: user_data is shared with read/write callbacks */
        if (user_data != NULL) {
            ct->user_data = user_data;
        }
    }
}

void dxl_ct_configure_indirect(dxl_control_table_t *ct,
                               uint16_t address_base,
                               uint16_t address_count,
                               uint16_t data_base,
                               uint16_t data_count)
{
    if (ct == NULL || ct->data == NULL) {
        return;
    }

    if ((uint32_t)address_base + ((uint32_t)address_count * 2u) > ct->size ||
        (uint32_t)data_base + data_count > ct->size ||
        data_count > address_count) {
        ct->indirect_address_base = 0;
        ct->indirect_address_count = 0;
        ct->indirect_data_base = 0;
        ct->indirect_data_count = 0;
        return;
    }

    ct->indirect_address_base = address_base;
    ct->indirect_address_count = address_count;
    ct->indirect_data_base = data_base;
    ct->indirect_data_count = data_count;
    dxl_ct_rebuild_indirect_map(ct);
}

void dxl_ct_configure_indirect_map_cache(dxl_control_table_t *ct,
                                         dxl_ct_indirect_map_entry_t *map,
                                         uint16_t count)
{
    if (ct == NULL) {
        return;
    }

    if (map == NULL ||
        count == 0u ||
        (ct->indirect_data_count > 0u && count < ct->indirect_data_count)) {
        ct->indirect_map = NULL;
        ct->indirect_map_count = 0u;
        return;
    }

    ct->indirect_map = map;
    ct->indirect_map_count = count;
    dxl_ct_rebuild_indirect_map(ct);
}

static bool ct_indirect_enabled(const dxl_control_table_t *ct)
{
    return ct != NULL &&
           ct->data != NULL &&
           ct->indirect_address_count > 0u &&
           ct->indirect_data_count > 0u;
}

static bool ct_indirect_windows_overlap(const dxl_control_table_t *ct)
{
    const uint32_t address_end = (uint32_t)ct->indirect_address_base +
                                2u * ct->indirect_address_count;
    const uint32_t data_end = (uint32_t)ct->indirect_data_base + ct->indirect_data_count;
    return ct_indirect_enabled(ct) &&
           (uint32_t)ct->indirect_address_base < data_end &&
           (uint32_t)ct->indirect_data_base < address_end;
}

static bool ct_indirect_map_enabled(const dxl_control_table_t *ct)
{
    return ct_indirect_enabled(ct) &&
           ct->indirect_map != NULL &&
           ct->indirect_map_count >= ct->indirect_data_count;
}

static bool ct_in_data_window(const dxl_control_table_t *ct, uint16_t address)
{
    return address >= ct->indirect_data_base &&
           address < ct->indirect_data_base + ct->indirect_data_count;
}

bool dxl_ct_range_overlaps_indirect_address(const dxl_control_table_t *ct,
                                            uint16_t address,
                                            uint16_t length)
{
    uint32_t end;
    uint32_t indirect_end;

    if (!ct_indirect_enabled(ct) || length == 0u) {
        return false;
    }

    end = (uint32_t)address + length;
    indirect_end = (uint32_t)ct->indirect_address_base +
                   ((uint32_t)ct->indirect_address_count * 2u);
    return (uint32_t)address < indirect_end && (uint32_t)ct->indirect_address_base < end;
}

/* A slot can point at a direct register only. Zero means unmapped. */
static uint16_t ct_checked_target(const dxl_control_table_t *ct, uint16_t target)
{
    if (target >= ct->indirect_address_base || target >= ct->size ||
        ct_in_data_window(ct, target)) return 0u;
    return target;
}

static uint16_t ct_decode_target(const dxl_control_table_t *ct, uint16_t index)
{
    const uint8_t *slot = ct->data + ct->indirect_address_base + 2u * index;
    return ct_checked_target(ct, DXL_MAKEWORD(slot[0], slot[1]));
}

static void ct_notify_indirect_update(dxl_control_table_t *ct, uint16_t first, uint16_t count)
{
    if (ct->indirect_update_cb != NULL && count != 0u) {
        ct->indirect_update_cb(ct->indirect_map, first, count, ct->indirect_update_user);
    }
}

/* Each readable run depends only on this slot and its right neighbor.
 * Decode [first, stop) in reverse order. Earlier targets cannot have changed,
 * but their run lengths may need repair up to the first unchanged length. */
static void ct_update_indirect_entries(dxl_control_table_t *ct, uint16_t first, uint16_t stop)
{
    for (uint16_t i = stop; i != 0u;) {
        --i;
        dxl_ct_indirect_map_entry_t *entry = &ct->indirect_map[i];
        if (i >= first) {
            const uint16_t target = ct_decode_target(ct, i);
            entry->target = target;
            entry->valid = target != 0u;
            entry->access = target ? get_access_permission(ct, target) : 0u;
        }

        uint16_t run = 0u;
        if (entry->access & DXL_ACCESS_R) {
            run = 1u;
            if (i + 1u < ct->indirect_data_count) {
                const dxl_ct_indirect_map_entry_t *next = entry + 1;
                if (next->target == entry->target + 1u) run += next->contiguous_run;
            }
        }
        if (i < first && entry->contiguous_run == run) break;
        entry->contiguous_run = run;
    }

    /* Observers track changed mappings. The complete run cache is ready now. */
    ct_notify_indirect_update(ct, first, stop - first);
}

void dxl_ct_observe_indirect_map(dxl_control_table_t *ct, dxl_ct_indirect_update_cb_t cb,
                                 void *user)
{
    if (ct == NULL) {
        return;
    }
    ct->indirect_update_cb = cb;
    ct->indirect_update_user = user;
    if (ct_indirect_map_enabled(ct)) {
        ct_notify_indirect_update(ct, 0u, ct->indirect_data_count);
    }
}

void dxl_ct_rebuild_indirect_map(dxl_control_table_t *ct)
{
    if (ct_indirect_map_enabled(ct)) {
        ct_update_indirect_entries(ct, 0u, ct->indirect_data_count);
    }
}

static void ct_rebuild_indirect_range(dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    if (!ct_indirect_map_enabled(ct) ||
        !dxl_ct_range_overlaps_indirect_address(ct, address, length)) {
        return;
    }

    /* A change to either half of a little-endian address affects that slot.
     * There can be more address registers than active data slots. */
    const uint16_t base = ct->indirect_address_base;
    const uint16_t first = address > base ? (address - base) / 2u : 0u;
    const uint32_t end = (uint32_t)address + length;
    const uint32_t past = (end - base + 1u) / 2u;
    const uint16_t stop = past < ct->indirect_data_count ? past : ct->indirect_data_count;
    if (first < stop) ct_update_indirect_entries(ct, first, stop);
}

bool dxl_ct_range_overlaps_indirect_data(const dxl_control_table_t *ct,
                                         uint16_t address,
                                         uint16_t length)
{
    uint32_t end;
    uint32_t indirect_end;

    if (!ct_indirect_enabled(ct) || length == 0u) {
        return false;
    }

    end = (uint32_t)address + length;
    indirect_end = (uint32_t)ct->indirect_data_base + ct->indirect_data_count;
    return (uint32_t)address < indirect_end && (uint32_t)ct->indirect_data_base < end;
}

bool dxl_ct_indirect_data_contiguous_source(const dxl_control_table_t *ct,
                                            uint16_t address,
                                            uint16_t length,
                                            uint16_t *source_address)
{
    uint16_t source;
    uint32_t indirect_end;

    if (source_address == NULL || !ct_indirect_enabled(ct) || length == 0u) {
        return false;
    }

    indirect_end = (uint32_t)ct->indirect_data_base + ct->indirect_data_count;
    if (address < ct->indirect_data_base ||
        (uint32_t)address + length > indirect_end ||
        length > ct->indirect_data_count) {
        return false;
    }

    const uint16_t index = address - ct->indirect_data_base;
    if (ct_indirect_map_enabled(ct)) {
        const dxl_ct_indirect_map_entry_t *entry = &ct->indirect_map[index];

        if (entry->valid != 0u &&
            (entry->access & DXL_ACCESS_R) != 0u &&
            entry->contiguous_run >= length &&
            (uint32_t)entry->target + length <= ct->size) {
            *source_address = entry->target;
            return true;
        }
        return false;
    }

    source = ct_decode_target(ct, index);
    if (source == 0u || (uint32_t)source + length > ct->size ||
        (get_access_permission(ct, source) & DXL_ACCESS_R) == 0u) {
        return false;
    }
    for (uint16_t i = 1u; i < length; ++i) {
        const uint16_t target = ct_decode_target(ct, index + i);
        if (target != source + i || (get_access_permission(ct, target) & DXL_ACCESS_R) == 0u) {
            return false;
        }
    }

    *source_address = source;
    return true;
}

/* The shadow mirrors all valid targets, including write-only ones. Read
 * permissions bound cached runs, so handle unreadable slots individually. */
static void ct_refresh_cached_shadow(dxl_control_table_t *ct, uint16_t index, uint16_t stop)
{
    while (index < stop) {
        const dxl_ct_indirect_map_entry_t *entry = ct->indirect_map + index;
        uint8_t *dst = ct->data + ct->indirect_data_base + index;
        if (!entry->valid) {
            /* Unconfigured slots are common after reset. Clear only stale bytes. */
            do {
                if (*dst) *dst = 0u;
                ++dst;
                ++index;
            } while (index < stop && !ct->indirect_map[index].valid);
            continue;
        }
        const uint16_t remaining = stop - index;
        uint16_t run = entry->contiguous_run;
        if (run > remaining) run = remaining;
        if (run > 1u) {
            const uint8_t *src = ct->data + entry->target;
            if (memcmp(dst, src, run) != 0) memcpy(dst, src, run);
            index += run;
        } else {
            const uint8_t value = ct->data[entry->target];
            if (*dst != value) *dst = value;
            ++index;
        }
    }
}

bool dxl_ct_refresh_indirect_shadow(dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    if (!ct_indirect_enabled(ct) || !length) return true;
    const uint32_t end = (uint32_t)address + length;
    if (end > ct->size) return false;

    const uint16_t base = ct->indirect_data_base;
    const uint16_t limit = base + ct->indirect_data_count;
    if (address >= limit || end <= base) return true;
    const uint16_t first = address > base ? (uint16_t)(address - base) : 0u;
    const uint16_t stop = end < limit ? end - base : ct->indirect_data_count;
    if (ct_indirect_map_enabled(ct)) {
        ct_refresh_cached_shadow(ct, first, stop);
    } else {
        for (uint16_t i = first; i < stop; ++i) {
            const uint16_t target = ct_decode_target(ct, i);
            const uint8_t value = target ? ct->data[target] : 0u;
            if (ct->data[base + i] != value) ct->data[base + i] = value;
        }
    }
    return true;
}

/*============================================================================*/
/* Access Permission Checking                                                 */
/*============================================================================*/

/**
 * @brief Get access permission for a single address
 */
static uint8_t get_access_permission(const dxl_control_table_t *ct, uint16_t address)
{
    if (ct->access_map != NULL && address < ct->size) {
        return ct->access_map[address];
    }
    /* Default: read-write access for all addresses */
    return DXL_ACCESS_RW;
}

/* Constant-size copies allow unaligned maps without aliasing or overreads. */
static uint32_t ct_access_word(const uint8_t *map)
{
    uint32_t word;
    memcpy(&word, map, sizeof(word));
    return word;
}

/* The bit must be set in every byte. AND preserves that condition across
 * words regardless of byte order. Check only full blocks, then the tail. */
static bool ct_plain_access(const uint8_t *map, uint16_t length, uint8_t bit)
{
    const uint32_t mask = UINT32_C(0x01010101) * bit;
    if (length == 1u) return (*map & bit) != 0u;
    while (length >= 16u) {
        const uint32_t allowed = ct_access_word(map) & ct_access_word(map + 4u) &
                                 ct_access_word(map + 8u) & ct_access_word(map + 12u);
        if ((allowed & mask) != mask) return false;
        map += 16u;
        length -= 16u;
    }
    while (length >= 4u) {
        if ((ct_access_word(map) & mask) != mask) return false;
        map += 4u;
        length -= 4u;
    }
    while (length != 0u) {
        if ((*map++ & bit) == 0u) return false;
        --length;
    }
    return true;
}

/* A missing target reads a zero shadow with the data byte's local
 * permission. It must remain unwritable, even on an all-writable table. */
static uint8_t ct_slot_permissions(const dxl_control_table_t *ct,
                                   const dxl_ct_indirect_map_entry_t *cache,
                                   uint16_t index)
{
    if (cache) {
        if (cache[index].valid) return cache[index].access;
    } else {
        const uint16_t target = ct_decode_target(ct, index);
        if (target != 0u) return get_access_permission(ct, target);
    }
    return get_access_permission(ct, ct->indirect_data_base + index) & DXL_ACCESS_R;
}

/* Resolve only the intersection of the request and the indirect data. */
static bool ct_mixed_access(const dxl_control_table_t *ct, uint16_t address,
                            uint16_t length, uint8_t bit)
{
    const uint16_t base = ct->indirect_data_base;
    const uint16_t end = address + length;
    const uint16_t first = address < base ? base : address;
    const uint16_t limit = base + ct->indirect_data_count;
    const uint16_t stop = end < limit ? end : limit;
    const uint8_t *map = ct->access_map;
    if (bit == DXL_ACCESS_W && ct_indirect_windows_overlap(ct)) return false;
    if (map && address < first && !ct_plain_access(map + address, first - address, bit)) {
        return false;
    }

    const dxl_ct_indirect_map_entry_t *cache = ct_indirect_map_enabled(ct) ?
                                              ct->indirect_map : NULL;
    for (uint16_t at = first; at < stop; ++at) {
        if ((ct_slot_permissions(ct, cache, at - base) & bit) == 0u) return false;
    }
    return !map || stop == end || ct_plain_access(map + stop, end - stop, bit);
}

static bool ct_valid_range(const dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    return ct && ct->data && address <= ct->size && length <= ct->size - address;
}

bool dxl_ct_can_read(const dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    if (!ct_valid_range(ct, address, length)) return false;
    if (!ct->access_map || ct->access_map_all_readable) return true;
    if (dxl_ct_range_overlaps_indirect_data(ct, address, length)) {
        return ct_mixed_access(ct, address, length, DXL_ACCESS_R);
    }
    return ct_plain_access(ct->access_map + address, length, DXL_ACCESS_R);
}

static bool ct_plain_writable(const dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    return !ct->access_map || ct->access_map_all_writable ||
           ct_plain_access(ct->access_map + address, length, DXL_ACCESS_W);
}

bool dxl_ct_can_write(const dxl_control_table_t *ct, uint16_t address, uint16_t length)
{
    if (!ct_valid_range(ct, address, length)) return false;
    /* An all-writable table may still have holes in its indirect mapping. */
    if (dxl_ct_range_overlaps_indirect_data(ct, address, length)) {
        return ct_mixed_access(ct, address, length, DXL_ACCESS_W);
    }
    return ct_plain_writable(ct, address, length);
}

bool dxl_ct_prepare_read_view(dxl_control_table_t *ct,
                              uint16_t address,
                              uint16_t length,
                              const uint8_t **data_ptr)
{
    if (!data_ptr || !length || !dxl_ct_can_read(ct, address, length)) return false;
    if (!dxl_ct_refresh_indirect_shadow(ct, address, length)) return false;

    *data_ptr = &ct->data[address];
    return true;
}

bool dxl_ct_prepare_status_read_view(dxl_control_table_t *ct,
                                     uint16_t address,
                                     uint16_t length,
                                     uint8_t status_error,
                                     const uint8_t **data_ptr,
                                     bool *needs_stuffing)
{
    if (needs_stuffing == NULL) {
        return false;
    }
    *needs_stuffing = true;

    if (!dxl_ct_prepare_read_view(ct, address, length, data_ptr)) {
        return false;
    }

    *needs_stuffing = dxl_status_needs_stuffing(status_error, *data_ptr, length);
    return true;
}

/*============================================================================*/
/* Read/Write Operations                                                      */
/*============================================================================*/

int16_t dxl_ct_read(dxl_control_table_t *ct, uint16_t address, uint8_t *data, uint16_t length)
{
    if (ct == NULL || data == NULL || length == 0) {
        return -1;
    }
    
    /* Check bounds */
    if (address > ct->size || length > (uint16_t)(ct->size - address)) {
        return -1;
    }
    
    if (!dxl_ct_refresh_indirect_shadow(ct, address, length)) {
        return -1;
    }

    /* Use custom callback if provided */
    if (ct->read_cb != NULL) {
        return ct->read_cb(address, data, length, ct->user_data);
    }
    
    /* Check access permissions */
    if (!dxl_ct_can_read(ct, address, length)) {
        return -1;
    }
    
    /* Direct memory read */
    memcpy(data, &ct->data[address], length);
    
    return (int16_t)length;
}

/* A mixed mapping/data write must also validate the mappings it is about to
 * install. Otherwise its direct prefix can invalidate a later indirect byte
 * after the initial permission check. This preflight has no callbacks/mutation.
 * Custom write callbacks still own their value validation and failure semantics.
 */
static bool ct_indirect_write_preflight(const dxl_control_table_t *ct,
                                         uint16_t address,
                                         const uint8_t *data,
                                         uint16_t length)
{
    if (!dxl_ct_can_write(ct, address, length)) {
        return false;
    }
    if (!dxl_ct_range_overlaps_indirect_address(ct, address, length)) {
        return true;
    }
    const uint16_t end = address + length;
    const uint16_t base = ct->indirect_data_base;
    const uint16_t limit = base + ct->indirect_data_count;
    const uint16_t first = address < base ? base : address;
    const uint16_t stop = end < limit ? end : limit;
    for (uint16_t at = first; at < stop; ++at) {
        const uint16_t lo = ct->indirect_address_base + 2u * (at - base);
        const uint16_t hi = lo + 1u;
        const uint8_t low = lo >= address && lo < end ? data[lo - address] : ct->data[lo];
        const uint8_t high = hi >= address && hi < end ? data[hi - address] : ct->data[hi];
        const uint16_t target = DXL_MAKEWORD(low, high);
        if (ct_checked_target(ct, target) == 0u ||
            (get_access_permission(ct, target) & DXL_ACCESS_W) == 0u) return false;
    }
    return true;
}

bool dxl_ct_commit_bytes(dxl_control_table_t *ct, uint16_t address, const uint8_t *data,
                         uint16_t length, bool notify)
{
    if (memcmp(&ct->data[address], data, length) == 0) return false;
    memcpy(&ct->data[address], data, length);
    ct_rebuild_indirect_range(ct, address, length);
    if (notify && ct->notify_cb != NULL) ct->notify_cb(address, length, ct->user_data);
    return true;
}

/* Direct addresses and resolved targets use the same board callback and
 * change notifications. A direct write may update the mapping itself. */
static int16_t ct_write_direct(dxl_control_table_t *ct, uint16_t address,
                               const uint8_t *data, uint16_t length, bool notify)
{
    if (ct->write_cb) {
        const int16_t result = ct->write_cb(address, data, length, ct->user_data);
        if (result > 0) {
            ct_rebuild_indirect_range(ct, address, (uint16_t)result);
            if (notify && ct->notify_cb) ct->notify_cb(address, (uint16_t)result, ct->user_data);
        }
        return result;
    }
    if (!ct_plain_writable(ct, address, length)) return -1;
    dxl_ct_commit_bytes(ct, address, data, length, notify);
    return (int16_t)length;
}

static int16_t ct_write_impl(dxl_control_table_t *ct, uint16_t address,
                             const uint8_t *data, uint16_t length, bool notify)
{
    if (!data || !length || !ct_valid_range(ct, address, length)) return -1;
    if (!dxl_ct_range_overlaps_indirect_data(ct, address, length)) {
        return ct_write_direct(ct, address, data, length, notify);
    }
    if (!ct_indirect_write_preflight(ct, address, data, length)) return -1;

    /* Keep one callback per byte and resolve each alias after earlier writes.
     * The preflight already rejected invalid current and proposed mappings. */
    for (uint16_t i = 0u; i < length; ++i) {
        const uint16_t current = address + i;
        const bool indirect = ct_in_data_window(ct, current);
        uint16_t target = current;
        if (indirect) {
            const uint16_t index = current - ct->indirect_data_base;
            if (ct_indirect_map_enabled(ct)) {
                const dxl_ct_indirect_map_entry_t *slot = &ct->indirect_map[index];
                target = slot->valid ? ct_checked_target(ct, slot->target) : 0u;
            } else {
                target = ct_decode_target(ct, index);
            }
            if (!target) return -1;
        }
        if (ct_write_direct(ct, target, data + i, 1u, notify) != 1) return -1;
        if (indirect) ct->data[current] = data[i];
    }
    if (notify && ct->notify_cb) ct->notify_cb(address, length, ct->user_data);
    return (int16_t)length;
}

int16_t dxl_ct_write(dxl_control_table_t *ct, uint16_t address,
                     const uint8_t *data, uint16_t length)
{
    return ct_write_impl(ct, address, data, length, true);
}

int16_t dxl_ct_write_without_notify(dxl_control_table_t *ct, uint16_t address,
                                    const uint8_t *data, uint16_t length)
{
    return ct_write_impl(ct, address, data, length, false);
}

/*============================================================================*/
/* Registered Write (Reg Write / Action)                                      */
/*============================================================================*/

bool dxl_ct_reg_write(dxl_control_table_t *ct, uint16_t address, const uint8_t *data, uint16_t length)
{
    if (!ct || !ct->reg_data || !data || !length || !dxl_ct_can_write(ct, address, length)) {
        return false;
    }

    /* Store the pending write */
    memcpy(ct->reg_data, data, length);
    ct->reg_address = address;
    ct->reg_length = length;
    ct->reg_pending = true;
    
    return true;
}

bool dxl_ct_action(dxl_control_table_t *ct)
{
    if (ct == NULL || !ct->reg_pending) {
        return false;
    }
    
    /* Execute the registered write */
    int16_t result = dxl_ct_write(ct, ct->reg_address, ct->reg_data, ct->reg_length);
    
    /* Clear pending flag regardless of result */
    ct->reg_pending = false;
    
    return (result > 0);
}

/*============================================================================*/
/* Factory Reset Support                                                      */
/*============================================================================*/

/**
 * @brief Reset control table to default values
 * @param ct Pointer to control table
 * @param defaults Pointer to default values array
 * @param preserve_id If true, preserve the device ID
 * @param preserve_baud If true, preserve the baud rate
 * @return true on success, false on failure
 */
bool dxl_ct_factory_reset(dxl_control_table_t *ct, const uint8_t *defaults,
                          bool preserve_id, bool preserve_baud)
{
    if (ct == NULL || defaults == NULL) {
        return false;
    }
    
    uint8_t saved_id = 0;
    uint8_t saved_baud = 0;
    
    /* Save values to preserve */
    if (preserve_id && DXL_ADDR_ID < ct->size) {
        saved_id = ct->data[DXL_ADDR_ID];
    }
    if (preserve_baud && DXL_ADDR_BAUD_RATE < ct->size) {
        saved_baud = ct->data[DXL_ADDR_BAUD_RATE];
    }
    
    /* Copy defaults */
    memcpy(ct->data, defaults, ct->size);
    
    /* Restore preserved values */
    if (preserve_id && DXL_ADDR_ID < ct->size) {
        ct->data[DXL_ADDR_ID] = saved_id;
    }
    if (preserve_baud && DXL_ADDR_BAUD_RATE < ct->size) {
        ct->data[DXL_ADDR_BAUD_RATE] = saved_baud;
    }
    
    /* Clear any pending registered write */
    ct->reg_pending = false;
    
    return true;
}
