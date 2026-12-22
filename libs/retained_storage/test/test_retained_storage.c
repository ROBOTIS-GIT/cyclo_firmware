#include "factory_data.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static _Alignas(16) uint8_t flash[RETAINED_PARTITION_SIZE], saved[sizeof(flash)];
static unsigned writes, fail_at, erases;
static bool read_bytes(uintptr_t a, void *p, uint32_t n, void *u)
{ (void)u; assert(a >= (uintptr_t)flash && a + n <= (uintptr_t)flash + sizeof(flash)); memcpy(p, (void *)a, n); return true; }
static bool erase_bytes(uintptr_t a, uint32_t n, void *u)
{ (void)u; assert(n == RETAINED_PAGE_SIZE); ++erases; memset((void *)a, 255, n); return true; }
static bool program(uintptr_t a, const void *p, uint32_t n, void *u)
{
    (void)u; assert(n == 16 && a % 16 == 0);
    bool cut = ++writes == fail_at;
    for (unsigned i = 0; i < (cut ? 8u : n); ++i) {
        uint8_t v = ((const uint8_t *)p)[i];
        assert((((uint8_t *)a)[i] & v) == v);
        ((uint8_t *)a)[i] &= v;
    }
    return !cut;
}
static retained_store_t store = {.kind = RETAINED_KIND_CALIBRATION,
    .read = read_bytes, .erase = erase_bytes, .program = program};

static void test_factory_snapshot(uint8_t board, uint16_t model)
{
    uint8_t data[FACTORY_DATA_SIZE] = {1, 0, board, 0, (uint8_t)model, (uint8_t)(model >> 8)};
    uint8_t ct[FACTORY_DATA_CT_SIZE];
    const uint8_t wrong_uid[12] = {1};
    const uint8_t empty[FACTORY_DATA_SIZE] = {0};
    const unsigned initial_writes = writes, initial_erases = erases;
    for (unsigned i = 0; i < 12; ++i) data[12 + i] = (uint8_t)(i + 1);
    if (board == 1u) memset(data + 24, 0x42, 12); /* HAT also records its C5 UID. */
    memcpy(data + 36, "UNIT-001", 8);
    memcpy(data + 68, "REV07", 5);
    memcpy(data + 84, "LOT-1", 5);
    assert(factory_data_valid(data));
    memset(flash, 255, sizeof(flash));
    assert(retained_encode(flash, store.kind, 1, data, sizeof(data), false));
    factory_data_snapshot(&store, data + 12, model, ct);
    assert(ct[0] == 1 && ct[1] == 1 && ct[2] == sizeof(data));
    assert(memcmp(ct + 32, data, sizeof(data)) == 0);
    factory_data_snapshot(&store, wrong_uid, model, ct);
    assert(ct[1] == 4);
    factory_data_snapshot(&store, data + 12, 213u, ct);
    assert(ct[1] == 6 && ct[2] == 0);

    /* Matching UID and valid CRC cannot authorize an unrelated model. */
    data[4] = 0xff;
    data[5] = 0xff;
    assert(!factory_data_valid(data));
    assert(retained_encode(flash, store.kind, 2, data, sizeof(data), false));
    memcpy(saved, flash, sizeof(flash));
    factory_data_snapshot(&store, data + 12, model, ct);
    assert(ct[1] == 6 && ct[2] == 0 && memcmp(ct + 32, empty, sizeof(empty)) == 0);
    assert(ct[4] == 2 && memcmp(ct + 12, data + 12, 12) == 0);
    assert(memcmp(saved, flash, sizeof(flash)) == 0);
    data[4] = (uint8_t)model;
    data[5] = (uint8_t)(model >> 8);
    memset(data + 24, board == 1u ? 0 : 0x42, 12);
    assert(!factory_data_valid(data));
    data[2] = board == 1u ? 2u : 1u;
    assert(!factory_data_valid(data)); /* Valid UID layout, wrong board for this model. */
    data[2] = board;
    memset(data + 24, board == 1u ? 0x42 : 0, 12);
    data[108] = 1;
    assert(!factory_data_valid(data));
    assert(retained_encode(flash, store.kind, 3, NULL, 0, true));
    factory_data_snapshot(&store, data + 12, model, ct);
    assert(ct[1] == 3); /* No deletion marker is valid Factory Data. */
    assert(writes == initial_writes && erases == initial_erases);
}

int main(void)
{
    store.base = (uintptr_t)flash;
    retained_info_t info;
    uint8_t out[512], a[208], b[208];
    memset(a, 1, sizeof(a)); memset(b, 2, sizeof(b));
    memset(flash, 255, sizeof(flash));
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_EMPTY);
    assert(writes == 0 && erases == 0);
    /* A torn first-ever save is not silently formatted. Explicit clear is
     * allowed to discard it and commits a tombstone before reuse. */
    for (unsigned cut = 1; cut <= RETAINED_RECORD_SIZE / 16; ++cut) {
        memset(flash, 255, sizeof(flash)); writes = 0; fail_at = cut;
        assert(retained_write(&store, a, sizeof(a), false) == RETAINED_WRITE_FAILED);
        assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_CORRUPT);
        fail_at = 0;
        assert(retained_write(&store, NULL, 0, true) == RETAINED_VALID);
        assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_EMPTY && info.deleted);
    }
    memset(flash, 255, sizeof(flash));
    assert(retained_write(&store, a, sizeof(a), false) == RETAINED_VALID);
    memcpy(saved, flash, sizeof(flash));
    /* Interrupt every 16-byte program unit, including the commit unit. */
    for (unsigned cut = 1; cut <= RETAINED_RECORD_SIZE / 16; ++cut) {
        memcpy(flash, saved, sizeof(flash)); writes = 0; fail_at = cut;
        assert(retained_write(&store, b, sizeof(b), false) == RETAINED_WRITE_FAILED);
        retained_result_t r = retained_read(&store, out, sizeof(out), &info);
        assert(r == RETAINED_VALID || r == RETAINED_RECOVERED);
        assert(info.length == sizeof(a) && memcmp(out, a, sizeof(a)) == 0);
    }
    fail_at = 0;
    assert(retained_write(&store, b, sizeof(b), false) == RETAINED_VALID);
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_VALID);
    assert(memcmp(out, b, sizeof(b)) == 0);
    unsigned before = writes;
    assert(retained_write(&store, b, sizeof(b), false) == RETAINED_VALID);
    assert(writes == before);
    assert(retained_write(&store, NULL, 0, true) == RETAINED_VALID);
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_EMPTY && info.deleted);
    /* Sequence wrap selects 0 after UINT32_MAX. */
    assert(retained_encode(flash, store.kind, UINT32_MAX, a, sizeof(a), false));
    assert(retained_encode(flash + RETAINED_PAGE_SIZE, store.kind, 0, b, sizeof(b), false));
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_VALID && info.slot == 1);
    flash[RETAINED_PAGE_SIZE + 32] ^= 1;
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_RECOVERED && info.slot == 0);
    flash[32] ^= 1;
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_CORRUPT);
    before = erases;
    assert(retained_write(&store, b, sizeof(b), false) == RETAINED_CORRUPT && erases == before);
    store.kind = RETAINED_KIND_FACTORY;
    test_factory_snapshot(1u, 210u);
    test_factory_snapshot(2u, 6040u);
    memset(flash, 255, sizeof(flash));
    flash[RETAINED_RECORD_SIZE + 32] = 0;
    assert(retained_read(&store, out, sizeof(out), &info) == RETAINED_CORRUPT);
    puts("retained storage: 36 torn-write stages, rotation, wrap, tombstone, corruption, factory snapshot passed");
    return 0;
}
