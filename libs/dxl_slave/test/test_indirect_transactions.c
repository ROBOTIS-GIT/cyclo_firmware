/* SPDX-License-Identifier: Apache-2.0 */
#include "dxl_control_table.h"

/* This test evaluates setup, transactions and checks inside assert(). */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

static dxl_control_table_t ct;
static dxl_ct_indirect_map_entry_t mapping[4];
static uint8_t bytes[256], access[256];
static unsigned notifications, custom_writes, cases;
static void notified(uint16_t address, uint16_t length, void *user)
{ (void)address; (void)length; (void)user; ++notifications; }
static int16_t write_callback(uint16_t address, const uint8_t *data, uint16_t length, void *user)
{ (void)user; ++custom_writes; memcpy(bytes + address, data, length); return (int16_t)length; }
static void fixture(unsigned access_mode, bool cached, uint16_t data_base)
{
    memset(bytes, 0, sizeof(bytes)); memset(access, DXL_ACCESS_RW, sizeof(access));
    assert(dxl_ct_init(&ct, bytes, sizeof(bytes)));
    if (access_mode == 2u) {
        memset(access, DXL_ACCESS_R, sizeof(access));
        memset(access + 32u, DXL_ACCESS_RW, 8u);
        memset(access + 128u, DXL_ACCESS_RW, 8u);
        memset(access + data_base, DXL_ACCESS_RW, 4u);
    }
    if (access_mode != 0u) dxl_ct_set_access_map(&ct, access);
    for (unsigned i = 0u; i < 4u; ++i) {
        bytes[128u + 2u*i] = (uint8_t)(32u + i);
        bytes[32u + i] = (uint8_t)(0x10u + i);
    }
    dxl_ct_configure_indirect(&ct, 128u, 4u, data_base, 4u);
    if (cached) dxl_ct_configure_indirect_map_cache(&ct, mapping, 4u);
    dxl_ct_set_notify_callback(&ct, notified, NULL);
    notifications = custom_writes = 0u;
}
static void map_target(unsigned index, uint16_t target)
{
    bytes[128u + 2u*index] = (uint8_t)target;
    bytes[129u + 2u*index] = (uint8_t)(target >> 8);
    dxl_ct_rebuild_indirect_map(&ct);
}
static void invalid_suffixes(void)
{
    const uint16_t invalid[] = {0u, 128u, 192u, 256u, 65535u};
    const uint8_t values[] = {0x77u, 0x78u};
    for (unsigned mode = 0u; mode < 3u; ++mode) {
        for (unsigned cached = 0u; cached < 2u; ++cached) {
            for (unsigned value = 0u; value < sizeof(invalid)/sizeof(invalid[0]); ++value) {
                for (unsigned callback = 0u; callback < 2u; ++callback) {
                    fixture(mode, cached != 0u, 192u); map_target(1u, invalid[value]);
                    if (callback) dxl_ct_set_write_callback(&ct, write_callback, NULL);
                    uint8_t before[256]; memcpy(before, bytes, sizeof(before));
                    assert(!dxl_ct_can_write(&ct, 192u, 2u));
                    assert(dxl_ct_write(&ct, 192u, values, 2u) < 0);
                    assert(memcmp(before, bytes, sizeof(before)) == 0);
                    assert(dxl_ct_write_without_notify(&ct, 192u, values, 2u) < 0);
                    assert(memcmp(before, bytes, sizeof(before)) == 0);
                    assert(notifications == 0u && custom_writes == 0u);
                    /* Preserve the existing readable-zero invalid-shadow policy. */
                    uint8_t out[2] = {99u, 99u};
                    assert(dxl_ct_read(&ct, 192u, out, 2u) == 2);
                    assert(out[0] == 0x10u && out[1] == 0u);
                    ++cases;
                }
            }
        }
    }
}
static void denied_suffix_and_direct_prefix(void)
{
    const uint8_t values[] = {0x55u, 0x66u, 0x77u};
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(1u, cached != 0u, 192u);
        access[33u] = DXL_ACCESS_R;
        dxl_ct_refresh_access_cache(&ct); dxl_ct_rebuild_indirect_map(&ct);
        uint8_t before[256]; memcpy(before, bytes, sizeof(before));
        assert(!dxl_ct_can_write(&ct, 191u, 3u));
        assert(dxl_ct_write(&ct, 191u, values, 3u) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        assert(dxl_ct_write_without_notify(&ct, 191u, values, 3u) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        ++cases;
    }
}
static void combined_mapping_write_preflight(void)
{
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(1u, cached != 0u, 192u);
        uint8_t transaction[66], before[256];
        memcpy(transaction, bytes + 128u, sizeof(transaction));
        transaction[2u] = 0xffu; transaction[3u] = 0xffu;
        transaction[64u] = 0x77u; transaction[65u] = 0x78u;
        memcpy(before, bytes, sizeof(before));
        assert(dxl_ct_can_write(&ct, 128u, sizeof(transaction)));
        assert(dxl_ct_write(&ct, 128u, transaction, sizeof(transaction)) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        assert(dxl_ct_write_without_notify(&ct, 128u, transaction, sizeof(transaction)) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        /* Valid combined updates retain support when both mappings grant access. */
        transaction[0u] = 34u; transaction[2u] = 35u; transaction[3u] = 0u;
        assert(dxl_ct_write(&ct, 128u, transaction, sizeof(transaction)) == (int16_t)sizeof(transaction));
        assert(bytes[32u] == 0x10u && bytes[33u] == 0x11u);
        assert(bytes[34u] == 0x77u && bytes[35u] == 0x78u);
        ++cases;
    }
}
static void no_recursive_data_targets(void)
{
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(0u, cached != 0u, 64u);
        map_target(0u, 64u); /* Lower data window used to permit recursive alias. */
        assert(!dxl_ct_can_write(&ct, 64u, 1u));
        uint8_t value = 1u, before[256]; memcpy(before, bytes, sizeof(before));
        assert(dxl_ct_write(&ct, 64u, &value, 1u) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        ++cases;
    }
}
static void access_refresh_keeps_indirect_permissions_coherent(void)
{
    const uint8_t values[] = {0x77u, 0x78u};
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(1u, cached != 0u, 192u);
        access[33u] = DXL_ACCESS_R;
        dxl_ct_refresh_access_cache(&ct); /* No undocumented separate rebuild. */
        uint8_t before[256]; memcpy(before, bytes, sizeof(before));
        assert(!dxl_ct_can_write(&ct, 192u, 2u));
        assert(dxl_ct_write(&ct, 192u, values, 2u) < 0);
        assert(memcmp(before, bytes, sizeof(before)) == 0 && notifications == 0u);
        access[33u] = DXL_ACCESS_RW;
        dxl_ct_refresh_access_cache(&ct);
        assert(dxl_ct_can_write(&ct, 192u, 2u));
        assert(dxl_ct_write_without_notify(&ct, 192u, values, 2u) == 2);
        assert(bytes[32u] == 0x77u && bytes[33u] == 0x78u && notifications == 0u);
        /* Replacing the whole access map also refreshes cached target policy. */
        access[33u] = DXL_ACCESS_R;
        dxl_ct_set_access_map(&ct, access);
        assert(!dxl_ct_can_write(&ct, 192u, 2u));
        dxl_ct_set_access_map(&ct, NULL);
        assert(dxl_ct_can_write(&ct, 192u, 2u));
        ++cases;
    }
}
static void overlapping_mapping_data_rejected_before_mutation(void)
{
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        dxl_control_table_t overlap;
        uint8_t storage[1200], before[1200];
        dxl_ct_indirect_map_entry_t cache[1];
        assert(dxl_ct_init(&overlap, storage, sizeof(storage)));
        storage[1024u] = 32u; storage[32u] = 0x55u;
        dxl_ct_configure_indirect(&overlap, 1024u, 1u, 1025u, 1u);
        if (cached) dxl_ct_configure_indirect_map_cache(&overlap, cache, 1u);
        dxl_ct_set_notify_callback(&overlap, notified, NULL); notifications = 0u;
        const uint8_t values[] = {0u, 1u}; memcpy(before, storage, sizeof(before));
        assert(!dxl_ct_can_write(&overlap, 1024u, 2u));
        assert(dxl_ct_write(&overlap, 1024u, values, 2u) < 0);
        assert(dxl_ct_write_without_notify(&overlap, 1024u, values, 2u) < 0);
        assert(memcmp(before, storage, sizeof(before)) == 0 && notifications == 0u);
        ++cases;
    }
}

/* Move the only denied byte through every word and tail position, including
 * immediately outside a request. Other flags must not grant access. */
static void direct_permission_boundaries(void)
{
    dxl_control_table_t local;
    uint8_t data[65], permissions[sizeof(data) + 3u];
    assert(dxl_ct_init(&local, data, sizeof(data)));
    for (unsigned offset = 0; offset < 4u; ++offset) {
        uint8_t *map = permissions + offset;
        for (unsigned blocked = 0; blocked < sizeof(data); ++blocked) {
            memset(map, DXL_ACCESS_RW | DXL_ACCESS_RAM, sizeof(data));
            map[blocked] = DXL_ACCESS_EEPROM;
            dxl_ct_set_access_map(&local, map);
            for (unsigned start = 0; start <= sizeof(data); ++start) {
                for (unsigned end = start; end <= sizeof(data); ++end) {
                    const bool allowed = blocked < start || blocked >= end;
                    assert(dxl_ct_can_read(&local, start, end - start) == allowed);
                    assert(dxl_ct_can_write(&local, start, end - start) == allowed);
                    ++cases;
                }
                assert(!dxl_ct_can_read(&local, start, sizeof(data) + 1u - start));
                assert(!dxl_ct_can_write(&local, start, UINT16_MAX));
            }
        }
    }
}

static void mixed_permission_boundaries(void)
{
    /* 17 direct bytes, four aliases, then 17 direct bytes. */
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(1u, cached, 192u);
        for (unsigned i = 175u; i < 213u; ++i) {
            const unsigned target = (i >= 192u && i < 196u) ? 32u + i - 192u : i;
            access[target] = DXL_ACCESS_R;
            dxl_ct_refresh_access_cache(&ct);
            assert(dxl_ct_can_read(&ct, 175u, 38u));
            assert(!dxl_ct_can_write(&ct, 175u, 38u));
            access[target] = DXL_ACCESS_W;
            dxl_ct_refresh_access_cache(&ct);
            assert(!dxl_ct_can_read(&ct, 175u, 38u));
            assert(dxl_ct_can_write(&ct, 175u, 38u));
            access[target] = DXL_ACCESS_RW;
            ++cases;
        }
        dxl_ct_refresh_access_cache(&ct);
        map_target(2u, 0u);
        assert(dxl_ct_can_read(&ct, 175u, 38u));
        assert(!dxl_ct_can_write(&ct, 175u, 38u));
        access[194u] = DXL_ACCESS_W;
        dxl_ct_refresh_access_cache(&ct);
        assert(!dxl_ct_can_read(&ct, 175u, 38u));
        assert(!dxl_ct_can_write(&ct, 175u, 38u));
    }
}

static unsigned updates, first_changed, slots_changed, published_run;

static void observe(const dxl_ct_indirect_map_entry_t *entries, uint16_t first,
                    uint16_t count, void *user)
{
    (void)user;
    ++updates;
    first_changed = first;
    slots_changed = count;
    published_run = entries[0].contiguous_run;
}

static void mapping_run_repair(void)
{
    fixture(1u, true, 192u);
    /* Five address registers back four data slots. */
    dxl_ct_configure_indirect(&ct, 128u, 5u, 192u, 4u);
    dxl_ct_observe_indirect_map(&ct, observe, NULL);
    assert(updates == 1u && first_changed == 0u && slots_changed == 4u && published_run == 4u);

    /* Changing just the high byte invalidates the last slot. Every earlier
     * length must be repaired before the callback sees the changed slot. */
    const uint8_t high = 1u, zero = 0u;
    assert(dxl_ct_write(&ct, 135u, &high, 1u) == 1);
    assert(updates == 2u && first_changed == 3u && slots_changed == 1u && published_run == 3u);
    assert(mapping[2].contiguous_run == 1u && !mapping[3].valid);
    assert(dxl_ct_write_without_notify(&ct, 135u, &zero, 1u) == 1);
    assert(updates == 3u && published_run == 4u);

    const uint8_t split[] = {0u, 37u};
    assert(dxl_ct_write(&ct, 129u, split, sizeof(split)) == 2);
    assert(updates == 4u && first_changed == 0u && slots_changed == 2u && published_run == 1u);
    assert(mapping[2].contiguous_run == 2u);
    const uint8_t restore = 33u;
    assert(dxl_ct_write(&ct, 130u, &restore, 1u) == 1);
    assert(updates == 5u && published_run == 4u);
    assert(dxl_ct_write(&ct, 136u, &high, 1u) == 1);
    assert(updates == 5u && mapping[0].contiguous_run == 4u);

    access[34u] = DXL_ACCESS_W;
    dxl_ct_refresh_access_cache(&ct);
    assert(updates == 6u && first_changed == 0u && slots_changed == 4u && published_run == 2u);
    assert(mapping[2].valid && mapping[2].contiguous_run == 0u);
    assert(mapping[3].contiguous_run == 1u);
    ++cases;
}

static void partial_shadow_refresh(void)
{
    for (unsigned cached = 0; cached < 2u; ++cached) {
        fixture(1u, cached, 192u);
        memset(bytes + 192u, 0xa5, 4u);
        assert(dxl_ct_refresh_indirect_shadow(&ct, 193u, 2u));
        const uint8_t partial[] = {0xa5, 0x11, 0x12, 0xa5};
        assert(memcmp(bytes + 192u, partial, sizeof(partial)) == 0);

        /* Shadow maintenance mirrors write-only slots. A read still fails. */
        access[33u] = DXL_ACCESS_W;
        dxl_ct_refresh_access_cache(&ct);
        bytes[33u] = 0x71;
        map_target(2u, 0u);
        map_target(3u, 0u);
        assert(dxl_ct_refresh_indirect_shadow(&ct, 191u, 6u));
        const uint8_t mixed[] = {0x10, 0x71, 0, 0};
        assert(memcmp(bytes + 192u, mixed, sizeof(mixed)) == 0);
        assert(!dxl_ct_can_read(&ct, 192u, 4u));
        ++cases;
    }
}

static void mixed_write_notifications(void)
{
    /* Repeated targets are ordered, including both direct neighbors. */
    const uint8_t values[] = {0x81, 0x82, 0x83, 0x84, 0x85, 0x86};
    for (unsigned cached = 0u; cached < 2u; ++cached) {
        fixture(1u, cached, 192u);
        map_target(3u, 32u);
        dxl_ct_set_write_callback(&ct, write_callback, NULL);
        assert(dxl_ct_write(&ct, 191u, values, sizeof(values)) == 6);
        assert(memcmp(bytes + 191u, values, sizeof(values)) == 0);
        assert(bytes[32u] == 0x85 && bytes[33u] == 0x83 && bytes[34u] == 0x84);
        assert(custom_writes == 6u && notifications == 7u);

        /* Refreshing both aliases must reflect the final write. */
        uint8_t out[4];
        assert(dxl_ct_read(&ct, 192u, out, sizeof(out)) == 4);
        assert(out[0] == 0x85 && out[3] == 0x85);
        assert(dxl_ct_write_without_notify(&ct, 191u, values, sizeof(values)) == 6);
        assert(custom_writes == 12u && notifications == 7u);
        ++cases;
    }
}

int main(void)
{
    mixed_write_notifications();
    partial_shadow_refresh();
    mapping_run_repair();
    direct_permission_boundaries();
    mixed_permission_boundaries();
    invalid_suffixes(); denied_suffix_and_direct_prefix();
    combined_mapping_write_preflight(); no_recursive_data_targets();
    access_refresh_keeps_indirect_permissions_coherent();
    overlapping_mapping_data_rejected_before_mutation();
    printf("Indirect transactions: %u cached/uncached permission and no-partial-write cases passed\n", cases);
    return 0;
}
