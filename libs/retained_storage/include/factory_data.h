#ifndef FACTORY_DATA_H
#define FACTORY_DATA_H

#include "retained_storage.h"

#define FACTORY_DATA_SIZE 128u
#define FACTORY_DATA_CT_BASE 2816u
#define FACTORY_DATA_CT_SIZE 160u
/* CT offset: schema 0, state 1, length 2, generation 4, CRC 8,
 * observed MCU UID 12..23, reserved 24..31, payload 32..159.
 * State: 0 absent, 1 valid, 2 recovered, 3 corrupt, 4 UID mismatch,
 * 5 I/O failure, 6 unsupported/invalid payload. This is not authentication. */
bool factory_data_valid(const uint8_t data[FACTORY_DATA_SIZE]);
void factory_data_snapshot(const retained_store_t *, const uint8_t uid[12],
                           uint16_t model, uint8_t ct[FACTORY_DATA_CT_SIZE]);

#endif
