#pragma once
#include "bootloader.h"

/* True requests a reset into a valid application. False selects USB. */
bool boot_udp_service(bl_context_t *bl, uint8_t *rx, uint8_t *tx);
