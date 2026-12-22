// SPDX-License-Identifier: Apache-2.0
#ifndef HAT_MAC_H
#define HAT_MAC_H
#include <stdint.h>

/* Same locally administered unicast address in the app and UDP loader.
 * Fold all 96 UID bits once at startup, independent of the configured IP. */
static inline void hat_mac_from_uid(uint8_t mac[6], const uint8_t uid[12])
{
    uint64_t hash = UINT64_C(14695981039346656037);
    for (unsigned i = 0; i < 12; ++i)
        hash = (hash ^ uid[i]) * UINT64_C(1099511628211);
    for (unsigned i = 0; i < 6; ++i)
        mac[i] = (uint8_t)(hash >> (8u * i));
    mac[0] = (mac[0] & 0xfcu) | 2u;
}
#endif
