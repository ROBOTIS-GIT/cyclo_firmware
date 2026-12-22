#ifndef CYCLO_IMAGE_IDENTITY_H
#define CYCLO_IMAGE_IDENTITY_H

#include <stdint.h>

typedef struct {
    uint32_t magic;
    uint16_t schema_version;
    uint16_t size;
    uint32_t app_base;
    uint32_t app_max_size;
    uint16_t firmware_version;
    uint16_t model_number;
    char board_id[32];
    uint8_t reserved[12];
} cyclo_image_identity_t;

_Static_assert(sizeof(cyclo_image_identity_t) == 64u, "image identity size");

#define CYCLO_IMAGE_IDENTITY(board, base, length, firmware, model) \
    static const cyclo_image_identity_t cyclo_image_identity \
        __attribute__((used, section(".cyclo_image_identity"), aligned(4))) = { \
            .magic = 0x43594249u, .schema_version = 1u, .size = 64u, \
            .app_base = (base), .app_max_size = (length), \
            .firmware_version = (firmware), .model_number = (model), \
            .board_id = (board), .reserved = {0u} }

#endif
