/* Internal byte operations for Protocol 2.0. All lengths exclude padding. */
#ifndef DXL_PACKET_BYTES_H
#define DXL_PACKET_BYTES_H

#include "dxl_protocol.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#if defined(__ARM_FEATURE_SIMD32)
#include <arm_acle.h>
#endif

/* Nonzero if a byte is FF. Saturated subtraction gives exactly 0 or 1
 * per lane on Arm DSP. The portable zero-byte test only promises a bool. */
static inline uint32_t dxl_has_ff(uint32_t word)
{
#if defined(__ARM_FEATURE_SIMD32)
    return __uqsub8(word, UINT32_C(0xfefefefe));
#else
    return (~word - UINT32_C(0x01010101)) & word & UINT32_C(0x80808080);
#endif
}

static inline uint32_t dxl_has_fd(const uint8_t *p)
{
    uint32_t word;
    memcpy(&word, p, sizeof(word));
    return dxl_has_ff(word ^ UINT32_C(0x02020202));
}

/* Four possible starts, six valid bytes. A lane is FF only when both
 * leading bytes are FF and the third byte is FD. No alignment assumption. */
static inline bool dxl_marker_in_four(const uint8_t *p)
{
    uint32_t a, b, c;
    memcpy(&a, p,     sizeof(a));
    memcpy(&b, p + 1, sizeof(b));
    memcpy(&c, p + 2, sizeof(c));
    return dxl_has_ff(a & b & (c ^ UINT32_C(0x02020202))) != 0u;
}

/* i is the possible FD index. Check the first two words exactly so short
 * frames and runs of markers avoid a wide probe on every new span. Then
 * skip 16 bytes at a time only while no FD is present. At the first FD,
 * resume exact matching, including the two bytes before the block. */
static inline unsigned dxl_marker_block(const uint8_t *data, unsigned end)
{
    unsigned i = 2u;
    for (; i < 10u; i += 4u) {
        if (i + 4u > end || dxl_marker_in_four(data + i - 2u)) return i;
    }
    while (i + 16u <= end) {
        const uint8_t *p = data + i;
        if (dxl_has_fd(p) | dxl_has_fd(p + 4u) | dxl_has_fd(p + 8u) | dxl_has_fd(p + 12u)) break;
        i += 16u;
    }
    while (i + 4u <= end && !dxl_marker_in_four(data + i - 2u)) i += 4u;
    return i;
}

/* Return the first FD offset of FF FF FD (TX) or FF FF FD FD (RX). */
static inline uint16_t dxl_find_marker(const uint8_t *data, uint16_t length, bool stuffed)
{
    if (length < (stuffed ? 4u : 3u)) return length;
    const unsigned end = length - (unsigned)stuffed;
    for (unsigned i = dxl_marker_block(data, end); i < end; ++i) {
        if (data[i] == 0xfdu && data[i - 2u] == 0xffu && data[i - 1u] == 0xffu &&
            (!stuffed || data[i + 1u] == 0xfdu)) return (uint16_t)i;
    }
    return length;
}

/* The preceding two bytes are already in the output packet. This also
 * covers markers split across capture spans or across scheduler calls. */
static inline uint16_t dxl_status_marker(uint8_t prev2, uint8_t prev1,
                                         const uint8_t *data, uint16_t length)
{
    if (prev1 == 0xffu) {
        if (length && prev2 == 0xffu && data[0] == 0xfdu) return 0u;
        if (length >= 2u && data[0] == 0xffu && data[1] == 0xfdu) return 1u;
    }
    return dxl_find_marker(data, length, false);
}

static inline bool dxl_status_needs_stuffing(uint8_t error, const uint8_t *data, uint16_t length)
{
    return dxl_status_marker(DXL_INST_STATUS, error, data, length) != length;
}

#endif
