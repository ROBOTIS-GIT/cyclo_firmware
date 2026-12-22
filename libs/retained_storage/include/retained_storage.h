#ifndef RETAINED_STORAGE_H
#define RETAINED_STORAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RETAINED_PAGE_SIZE 8192u
#define RETAINED_RECORD_SIZE 576u
#define RETAINED_PAYLOAD_SIZE 512u
#define RETAINED_FACTORY_BASE UINT32_C(0x080d6000)
#define RETAINED_CAL_BASE UINT32_C(0x080da000)
#define RETAINED_PARTITION_SIZE (2u * RETAINED_PAGE_SIZE)
#define RETAINED_KIND_FACTORY 1u
#define RETAINED_KIND_CALIBRATION 2u

typedef enum {
    RETAINED_EMPTY = 0, RETAINED_VALID, RETAINED_RECOVERED,
    RETAINED_CORRUPT, RETAINED_IO_ERROR, RETAINED_INVALID,
    RETAINED_WRITE_FAILED
} retained_result_t;

typedef struct {
    uintptr_t base;
    uint16_t kind;
    bool (*read)(uintptr_t, void *, uint32_t, void *);
    bool (*erase)(uintptr_t, uint32_t, void *);
    bool (*program)(uintptr_t, const void *, uint32_t, void *);
    void *user;
} retained_store_t;

typedef struct {
    uint32_t generation;
    uint32_t crc32;
    uint16_t length;
    uint8_t slot;
    bool deleted;
} retained_info_t;

/* Fixed little-endian format; the final 16-byte unit is the commit point.
 * EMPTY also represents a committed tombstone (info.generation != 0).
 * No read, initialization or failed scan erases any Flash. */
uint32_t retained_crc32(const void *data, size_t length);
bool retained_encode(uint8_t record[RETAINED_RECORD_SIZE], uint16_t kind,
                     uint32_t generation, const void *data, uint16_t length,
                     bool deleted);
retained_result_t retained_read(const retained_store_t *, void *data,
                               uint16_t capacity, retained_info_t *);
retained_result_t retained_write(const retained_store_t *, const void *data,
                                uint16_t length, bool deleted);

#endif
