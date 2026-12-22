/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * libFuzzer entry point for the allocation-free ICM-42688 FIFO codec.
 */

#include "icm42688_fifo_codec.h"

#include <stddef.h>
#include <stdint.h>

int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
    icm42688_fifo_packet_t decoded;
    size_t offset;

    if (data == NULL) {
        return 0;
    }

    /*
     * Exercise every complete packet in a bounded-size input.  The production
     * caller caps one raw batch at 32 packets (640 bytes).
     */
    for (offset = 0u;
         offset + ICM42688_FIFO_PACKET_SIZE <= size &&
         offset < (32u * ICM42688_FIFO_PACKET_SIZE);
         offset += ICM42688_FIFO_PACKET_SIZE) {
        (void)icm42688_fifo_decode_packet(data + offset,
                                          ICM42688_FIFO_PACKET_SIZE,
                                          &decoded);
    }

    /* Exact-length validation must also be safe for every possible size. */
    (void)icm42688_fifo_decode_packet(data, size, &decoded);
    return 0;
}
