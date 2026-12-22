#ifndef TEST_MX_CRC_H
#define TEST_MX_CRC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t initial;
    uint16_t value;
} dxl_fake_crc_t;

extern dxl_fake_crc_t dxl_fake_crc;
extern bool dxl_fake_crc_corrupt_output;
extern uint32_t dxl_fake_crc_set_initial_count;
extern uint32_t dxl_fake_crc_reset_count;
extern uint32_t dxl_fake_crc_feed_count;
extern uint32_t dxl_fake_crc_read_count;

#define CRC (&dxl_fake_crc)

static inline uint16_t dxl_fake_crc_update(uint16_t crc, uint8_t data)
{
    crc ^= (uint16_t)data << 8;
    for (uint8_t bit = 0u; bit < 8u; bit++) {
        crc = (crc & 0x8000u) != 0u
                  ? (uint16_t)((crc << 1) ^ 0x8005u)
                  : (uint16_t)(crc << 1);
    }
    return crc;
}

static inline void LL_CRC_SetInitialData(dxl_fake_crc_t *instance,
                                         uint32_t initial)
{
    dxl_fake_crc_set_initial_count++;
    instance->initial = (uint16_t)initial;
}

static inline void LL_CRC_ResetCRCCalculationUnit(dxl_fake_crc_t *instance)
{
    dxl_fake_crc_reset_count++;
    instance->value = instance->initial;
}

static inline void LL_CRC_FeedData8(dxl_fake_crc_t *instance, uint8_t data)
{
    dxl_fake_crc_feed_count++;
    instance->value = dxl_fake_crc_update(instance->value, data);
}

static inline void LL_CRC_FeedData16(dxl_fake_crc_t *instance, uint16_t data)
{
    dxl_fake_crc_feed_count++;
    instance->value = dxl_fake_crc_update(instance->value, (uint8_t)(data >> 8));
    instance->value = dxl_fake_crc_update(instance->value, (uint8_t)data);
}

static inline void LL_CRC_FeedData32(dxl_fake_crc_t *instance, uint32_t data)
{
    dxl_fake_crc_feed_count++;
    for (int shift = 24; shift >= 0; shift -= 8) {
        instance->value = dxl_fake_crc_update(instance->value, (uint8_t)(data >> shift));
    }
}

static inline uint16_t LL_CRC_ReadData16(const dxl_fake_crc_t *instance)
{
    dxl_fake_crc_read_count++;
    return dxl_fake_crc_corrupt_output
               ? (uint16_t)(instance->value ^ 1u)
               : instance->value;
}

#endif
