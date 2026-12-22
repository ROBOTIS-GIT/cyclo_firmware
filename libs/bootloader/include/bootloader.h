#ifndef BOOTLOADER_H_
#define BOOTLOADER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BL_BOOTLOADER_VERSION     1u
#define BL_PROTOCOL_VERSION       1u
#define BL_RECOVERY_ID            1u
#define BL_UID_SIZE               12u
#define BL_RESERVED_BYTE          0x0bu
#define BL_BROADCAST_ID           0xfeu
#define BL_ENTRY_BYTE             'O'

#define BL_INSTR_INFO             0x40u
#define BL_INSTR_BEGIN            0x41u
#define BL_INSTR_WRITE            0x42u
#define BL_INSTR_VERIFY           0x43u
#define BL_INSTR_COMMIT           0x44u
#define BL_INSTR_ABORT            0x45u
#define BL_INSTR_RUN_APP          0x46u
#define BL_INSTR_SET_BAUD         0x47u
#define BL_INSTR_STATUS           0x55u

#define BL_RESULT_OK              0x00u
#define BL_RESULT_BAD_PACKET      0x01u
#define BL_RESULT_BAD_CRC         0x02u
#define BL_RESULT_BAD_ADDRESS     0x03u
#define BL_RESULT_BAD_LENGTH      0x04u
#define BL_RESULT_FLASH_ERROR     0x05u
#define BL_RESULT_VERIFY_FAILED   0x06u
#define BL_RESULT_APP_INVALID     0x07u
#define BL_RESULT_BUSY            0x08u

#define BL_UPDATE_RESULT_NONE        0u
#define BL_UPDATE_RESULT_IN_PROGRESS 1u
#define BL_UPDATE_RESULT_OK          2u
#define BL_UPDATE_RESULT_FAILED      3u
#define BL_UPDATE_RESULT_ABORTED     4u

#define BL_MAX_CHUNK_SIZE         1024u
#define BL_MAX_PACKET_SIZE        1100u
#define BL_CRC_WORK_SIZE          128u

typedef bool (*bl_flash_erase_fn)(uint32_t address, uint32_t length, void *user);
typedef bool (*bl_flash_program_fn)(uint32_t address, const void *data, uint32_t length, void *user);
typedef bool (*bl_flash_read_fn)(uint32_t address, void *out, uint32_t length, void *user);
typedef void (*bl_cache_invalidate_fn)(uint32_t address, uint32_t length, void *user);
typedef bool (*bl_meta_get_u8_fn)(uint16_t key, uint8_t *out, void *user);
typedef bool (*bl_meta_put_u8_fn)(uint16_t key, uint8_t value, void *user);
typedef bool (*bl_meta_get_u32_fn)(uint16_t key, uint32_t *out, void *user);
typedef bool (*bl_meta_put_u32_fn)(uint16_t key, uint32_t value, void *user);
typedef void (*bl_run_app_fn)(void *user);

typedef struct {
    const char *board_id;
    uint8_t device_uid[BL_UID_SIZE];
    uint32_t app_base;
    uint32_t app_max_size;
    uint32_t app_erase_unit;
    uint32_t ram_base;
    uint32_t ram_size;
    uint32_t flash_program_unit;
    uint16_t preferred_chunk_size;
    bl_flash_erase_fn erase;
    bl_flash_program_fn program;
    bl_flash_read_fn read;
    bl_cache_invalidate_fn invalidate_cache;
    bl_meta_get_u8_fn meta_get_u8;
    bl_meta_put_u8_fn meta_put_u8;
    bl_meta_get_u32_fn meta_get_u32;
    bl_meta_put_u32_fn meta_put_u32;
    bl_run_app_fn run_app;
    void *user;
    /* Zero mask preserves the v1 fixed-speed wire format. */
    uint16_t baud_mask;
    uint8_t entry_baud_index;
    /* Optional check for host-controlled line coding (native USB CDC). */
    bool (*baud_matches)(uint8_t index, void *user);
    void (*set_baud)(uint8_t index, void *user);
} bl_config_t;

typedef struct {
    bl_config_t cfg;
    uint32_t expected_size;
    uint32_t expected_crc32;
    uint32_t expected_version;
    bool update_started;
    bool verified;
    bool run_requested;
    uint8_t active_baud_index;
    uint8_t requested_baud_index;
    bool baud_change_pending;
    bool baud_probe_valid;
    uint32_t baud_probe;
    uint8_t chunk_buf[BL_MAX_CHUNK_SIZE + 32u];
    uint8_t crc_buf[BL_CRC_WORK_SIZE];
} bl_context_t;

typedef struct {
    uint8_t buf[BL_MAX_PACKET_SIZE];
    uint16_t len;
} bl_stream_t;

uint16_t bl_crc16(const uint8_t *data, uint16_t length);
uint32_t bl_crc32(const void *data, uint32_t length);
uint32_t bl_crc32_update(uint32_t crc, const void *data, uint32_t length);

void bl_init(bl_context_t *ctx, const bl_config_t *cfg);
/* Call after the status packet has left the UART (TC, not TX-empty). */
void bl_baud_tx_complete(bl_context_t *ctx, bool delivered);
void bl_baud_restore(bl_context_t *ctx);
void bl_stream_init(bl_stream_t *stream);
int bl_stream_push(bl_stream_t *stream, uint8_t byte, uint8_t *packet, uint16_t *packet_len);

uint16_t bl_build_packet(uint8_t id, uint8_t instruction, const uint8_t *params,
                         uint16_t params_len, uint8_t *out, uint16_t out_size);
uint8_t bl_process_packet(bl_context_t *ctx, const uint8_t *packet, uint16_t packet_len,
                          uint8_t *response, uint16_t *response_len, uint16_t response_size);

bool bl_app_vector_valid(bl_context_t *ctx, uint32_t app_base, uint32_t app_size);
bool bl_app_metadata_valid(bl_context_t *ctx);

#ifdef __cplusplus
}
#endif

#endif
