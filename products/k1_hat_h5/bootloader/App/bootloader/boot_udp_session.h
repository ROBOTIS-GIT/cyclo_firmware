#pragma once
#include "bootloader.h"

typedef struct {
    uint64_t peer;
    uint32_t next;
    uint16_t last_size;
    uint8_t last_header[18];
    bool draining;
    bool locked;
} boot_udp_session_t;

/* One bootloader packet per datagram. A zero return means no reply. */
uint16_t boot_udp_packet(boot_udp_session_t *session, bl_context_t *bl, uint64_t peer,
                         const uint8_t *rx, uint16_t size, uint16_t remaining, uint8_t *tx);
