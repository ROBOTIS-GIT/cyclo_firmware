#ifndef HAT_TRANSPORT_TIMING_H_
#define HAT_TRANSPORT_TIMING_H_

#include <stdint.h>

/* Both HAT H5 boards run the DWT counter at the 250 MHz core clock. */
#define HAT_CYCLES_PER_US 250u

/* A cold UDP peer can require ARP before SENDOK. Keep the W5300's full
 * retry window and leave room for the caller's polling margin. An initial
 * attempt plus 255 retries at the largest RTR still fits in uint32_t
 * microseconds. Clamp before converting to a signed wrap-safe DWT delta. */
static inline uint32_t hat_send_timeout_cycles(uint16_t retry_100us,
                                                uint8_t retries,
                                                uint16_t guard_us)
{
    const uint32_t retry_us = (uint32_t)retry_100us * 100u;
    const uint32_t attempts = (uint32_t)retries + 1u;
    const uint32_t us = retry_us * attempts + guard_us;
    const uint32_t max_us = INT32_MAX / HAT_CYCLES_PER_US;
    return (us > max_us ? max_us : us) * HAT_CYCLES_PER_US;
}

#endif
