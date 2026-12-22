#include "factory_data.h"
#include <string.h>

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static void put32(uint8_t *p, uint32_t v)
{ for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8u * i)); }
static bool uid_valid(const uint8_t *p)
{
    bool zero = true, erased = true;
    for (unsigned i = 0; i < 12; ++i) { zero &= p[i] == 0; erased &= p[i] == 255; }
    return !zero && !erased;
}
static bool text_valid(const uint8_t *p, unsigned size)
{
    unsigned end = 0;
    while (end < size && p[end] != 0) {
        if (p[end] < 32 || p[end] > 126) return false;
        ++end;
    }
    if (end == 0 || end == size) return false;
    for (; end < size; ++end) if (p[end] != 0) return false;
    return true;
}
bool factory_data_valid(const uint8_t data[FACTORY_DATA_SIZE])
{
    if (data == NULL) return false;
    if (get16(data) != 1 || data[3] != 0 || get16(data + 6) != 0 ||
        !uid_valid(data + 12) || !text_valid(data + 36, 32) ||
        !text_valid(data + 68, 16) || !text_valid(data + 84, 24)) return false;
    if (data[2] == 1) {
        if (get16(data + 4) != 210u || !uid_valid(data + 24)) return false;
    } else if (data[2] == 2) {
        if (get16(data + 4) != 6040u) return false;
        for (unsigned i = 24; i < 36; ++i) if (data[i] != 0) return false;
    } else return false;
    for (unsigned i = 108; i < FACTORY_DATA_SIZE; ++i) if (data[i] != 0) return false;
    return true;
}

void factory_data_snapshot(const retained_store_t *store, const uint8_t uid[12],
                           uint16_t model, uint8_t ct[FACTORY_DATA_CT_SIZE])
{
    uint8_t payload[RETAINED_PAYLOAD_SIZE];
    retained_info_t info;
    memset(ct, 0, FACTORY_DATA_CT_SIZE);
    ct[0] = 1;
    memcpy(ct + 12, uid, 12);
    retained_result_t result = retained_read(store, payload, sizeof(payload), &info);
    if (result == RETAINED_EMPTY) {
        if (info.deleted) ct[1] = 3; /* Factory identity has no delete operation. */
        return;
    }
    if (result != RETAINED_VALID && result != RETAINED_RECOVERED) {
        ct[1] = result == RETAINED_IO_ERROR ? 5u : 3u;
        return;
    }
    put32(ct + 4, info.generation);
    put32(ct + 8, info.crc32);
    if (info.length != FACTORY_DATA_SIZE || !factory_data_valid(payload) ||
        get16(payload + 4) != model) { ct[1] = 6; return; }
    ct[2] = FACTORY_DATA_SIZE;
    memcpy(ct + 32, payload, FACTORY_DATA_SIZE);
    ct[1] = memcmp(uid, payload + 12, 12) != 0 ? 4u :
        result == RETAINED_RECOVERED ? 2u : 1u;
}
