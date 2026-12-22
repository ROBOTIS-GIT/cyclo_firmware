// SPDX-License-Identifier: Apache-2.0
#ifndef STM32_EEPROM_VERIFIED_H
#define STM32_EEPROM_VERIFIED_H

#include "stm32_eeprom.h"
#include <string.h>

typedef struct {
    bool write_ok;
    bool read_ok;
    bool matched;
    uint16_t length;
} stm32_eep_verification_t;

/* A program error may occur after the record became durable. Always read
 * the latest CRC-valid record. Callers supply separate scratch space of
 * at least size bytes and own any semantic validation or quarantine policy. */
static inline stm32_eep_verification_t stm32_eep_put_verified(
    uint16_t ns, uint16_t key, const void *data, uint16_t size, void *readback)
{
    stm32_eep_verification_t result = {false, false, false, 0u};
    if (!data || !readback || data == readback ||
        size == 0u || size > STM32_EEP_MAX_PAYLOAD_SIZE) return result;
    result.write_ok = stm32_eep_put(ns, key, data, size);
    result.read_ok = stm32_eep_get(ns, key, readback, size, &result.length);
    result.matched = result.read_ok && result.length == size &&
                     memcmp(data, readback, size) == 0;
    return result;
}
#endif
