/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "icm_fast_packet.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

static const uint8_t golden[ICM_FAST_PACKET_SIZE] = {
    0x67, 0x45, 0x23, 0x01, 0xef, 0xcd, 0xab, 0x89,
    0x67, 0x45, 0x23, 0x01, 0x40, 0x30, 0x20, 0x10,
    0x04, 0x03, 0x02, 0x01, 0xfe, 0xff, 0xff, 0xff,
    0x00, 0x00, 0x00, 0x80, 0xff, 0xff, 0xff, 0x7f,
    0xfc, 0xfc, 0xfd, 0xfe, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0xe0,
    0x78, 0x56, 0x34, 0x12, 0xff, 0xff, 0xff, 0xff,
    0xdf, 0x01, 0x00, 0x00, 0x55, 0x00, 0x00, 0x00,
};

int main(void)
{
    const icm_fast_packet_t packet = {
        .sequence = UINT32_C(0x01234567),
        .integration_end_time_us = UINT64_C(0x0123456789abcdef),
        .integration_dt_ns = UINT32_C(0x10203040),
        .delta_angle_q30 = {
            INT32_C(0x01020304), -INT32_C(2), INT32_MIN
        },
        .delta_velocity_q24 = {
            INT32_MAX, -INT32_C(0x01020304), INT32_C(0)
        },
        .quaternion_wb_q30 = {
            INT32_C(0x40000000), -INT32_C(0x20000000),
            INT32_C(0x12345678), -INT32_C(1)
        },
        .validity_flags = UINT32_C(0x000001df),
        .latched_fault_flags = UINT32_C(0x00000055),
    };
    icm_fast_packet_t decoded;
    uint8_t encoded[ICM_FAST_PACKET_SIZE];

    assert(icm_fast_packet_encode(&packet, encoded, sizeof(encoded)));
    assert(memcmp(encoded, golden, sizeof(golden)) == 0);
    assert(icm_fast_packet_decode(golden, sizeof(golden), &decoded));
    assert(memcmp(&decoded, &packet, sizeof(packet)) == 0);

    assert(!icm_fast_packet_encode(NULL, encoded, sizeof(encoded)));
    assert(!icm_fast_packet_encode(&packet, NULL, sizeof(encoded)));
    assert(!icm_fast_packet_encode(&packet, encoded, sizeof(encoded) - 1u));
    assert(!icm_fast_packet_decode(NULL, sizeof(golden), &decoded));
    assert(!icm_fast_packet_decode(golden, sizeof(golden), NULL));
    assert(!icm_fast_packet_decode(golden, sizeof(golden) - 1u, &decoded));
    return 0;
}
