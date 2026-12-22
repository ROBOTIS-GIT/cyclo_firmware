/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Canonical, alignment-safe v47 controller packet codec.
 */

#ifndef ICM_FAST_PACKET_H
#define ICM_FAST_PACKET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "icm_dxl_ct.h"

#ifdef __cplusplus
extern "C" {
#endif

bool icm_fast_packet_encode(const icm_fast_packet_t *packet,
                            uint8_t *output,
                            size_t output_length);
bool icm_fast_packet_decode(const uint8_t *input,
                            size_t input_length,
                            icm_fast_packet_t *packet);

#ifdef __cplusplus
}
#endif

#endif
