#ifndef BOOTLOADER_ENTRY_H_
#define BOOTLOADER_ENTRY_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BL_ENTRY_REQUEST_MAGIC              0x424c4452u
#define BL_ENTRY_REQUEST_COMMAND_BOOTLOADER 0x000000a0u

#define BL_ENTRY_REQUEST_ADDR_H5           0x2003fff0u
#define BL_ENTRY_REQUEST_ADDR_C5           0x2000fff0u

typedef struct {
    volatile uint32_t magic;
    volatile uint32_t command;
    volatile uint32_t magic_xor;
    volatile uint32_t command_xor;
} bl_entry_request_t;

static inline volatile bl_entry_request_t *bl_entry_request_at(uintptr_t address)
{
    return (volatile bl_entry_request_t *)address;
}

static inline void bl_entry_request_write(uintptr_t address, uint32_t command)
{
    volatile bl_entry_request_t *request = bl_entry_request_at(address);
    request->command = command;
    request->command_xor = ~command;
    request->magic = BL_ENTRY_REQUEST_MAGIC;
    request->magic_xor = ~BL_ENTRY_REQUEST_MAGIC;
}

static inline void bl_entry_request_clear(uintptr_t address)
{
    volatile bl_entry_request_t *request = bl_entry_request_at(address);
    request->magic = 0u;
    request->command = 0u;
    request->magic_xor = 0u;
    request->command_xor = 0u;
}

static inline bool bl_entry_request_is_valid(uintptr_t address, uint32_t command)
{
    volatile bl_entry_request_t *request = bl_entry_request_at(address);
    return request->magic == BL_ENTRY_REQUEST_MAGIC &&
           request->command == command &&
           request->magic_xor == ~BL_ENTRY_REQUEST_MAGIC &&
           request->command_xor == ~command;
}

static inline bool bl_entry_request_consume(uintptr_t address, uint32_t command)
{
    bool valid = bl_entry_request_is_valid(address, command);
    if (valid) {
        bl_entry_request_clear(address);
    }
    return valid;
}

#ifdef __cplusplus
}
#endif

#endif
