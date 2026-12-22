#ifndef PERSISTENT_FAULT_LOG_H_
#define PERSISTENT_FAULT_LOG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PERSISTENT_FAULT_LOG_FORMAT_VERSION 1u
#define PERSISTENT_FAULT_LOG_PAGE_COUNT 3u
#define PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE 64u
#define PERSISTENT_FAULT_LOG_RECORD_SIZE 64u
#define PERSISTENT_FAULT_LOG_QUEUE_CAPACITY 16u
#define PERSISTENT_FAULT_LOG_DETAIL_COUNT 7u
#define PERSISTENT_FAULT_LOG_CLEAR_KEY 0x4c434c46u

#define PERSISTENT_FAULT_LOG_RECORD_MAGIC 0x474f4c46u
#define PERSISTENT_FAULT_LOG_PAGE_MAGIC 0x474c4650u
#define PERSISTENT_FAULT_LOG_COMMIT_MARKER 0x54494d43u
#define PERSISTENT_FAULT_LOG_CRASH_MAGIC 0x48535243u

typedef enum {
  PERSISTENT_FAULT_LOG_SEVERITY_INFO = 1,
  PERSISTENT_FAULT_LOG_SEVERITY_WARNING = 2,
  PERSISTENT_FAULT_LOG_SEVERITY_ERROR = 3,
  PERSISTENT_FAULT_LOG_SEVERITY_FATAL = 4,
} persistent_fault_log_severity_t;

typedef enum {
  PERSISTENT_FAULT_LOG_SOURCE_SYSTEM = 1,
  PERSISTENT_FAULT_LOG_SOURCE_FLASH = 2,
  PERSISTENT_FAULT_LOG_SOURCE_DXL = 3,
  PERSISTENT_FAULT_LOG_SOURCE_BMS = 4,
  PERSISTENT_FAULT_LOG_SOURCE_CRSF = 5,
  PERSISTENT_FAULT_LOG_SOURCE_PASSTHROUGH = 6,
  PERSISTENT_FAULT_LOG_SOURCE_ETHERNET = 7,
  PERSISTENT_FAULT_LOG_SOURCE_BRIDGE = 8,
  PERSISTENT_FAULT_LOG_SOURCE_USB = 9,
} persistent_fault_log_source_t;

typedef enum {
  PERSISTENT_FAULT_LOG_STATE_UNINITIALIZED = 0,
  PERSISTENT_FAULT_LOG_STATE_READY = 1,
  PERSISTENT_FAULT_LOG_STATE_WRITING = 2,
  PERSISTENT_FAULT_LOG_STATE_ERASE_PENDING = 3,
  PERSISTENT_FAULT_LOG_STATE_CLEARING = 4,
  PERSISTENT_FAULT_LOG_STATE_DEGRADED = 5,
  PERSISTENT_FAULT_LOG_STATE_FAILED = 6,
} persistent_fault_log_state_t;

typedef enum {
  PERSISTENT_FAULT_LOG_QUERY_IDLE = 0,
  PERSISTENT_FAULT_LOG_QUERY_FOUND = 1,
  PERSISTENT_FAULT_LOG_QUERY_NOT_FOUND = 2,
  PERSISTENT_FAULT_LOG_QUERY_BUSY = 3,
} persistent_fault_log_query_status_t;

enum {
  PERSISTENT_FAULT_LOG_FLAG_COALESCED = 1u << 0,
  PERSISTENT_FAULT_LOG_FLAG_CRASH_RECOVERED = 1u << 1,
  PERSISTENT_FAULT_LOG_FLAG_STACK_UNAVAILABLE = 1u << 2,
};

typedef struct {
  uint32_t magic;
  uint8_t format_version;
  uint8_t severity;
  uint8_t source;
  uint8_t flags;
  uint32_t sequence;
  uint32_t boot_id;
  uint32_t uptime_ms;
  uint16_t firmware_version;
  uint16_t event_code;
  uint32_t detail[PERSISTENT_FAULT_LOG_DETAIL_COUNT];
  uint32_t repeat_count;
  uint32_t crc32;
  uint32_t commit_marker;
} persistent_fault_log_record_t;

typedef struct {
  uint32_t magic;
  uint8_t format_version;
  uint8_t severity;
  uint8_t source;
  uint8_t flags;
  uint32_t uptime_ms;
  uint16_t firmware_version;
  uint16_t event_code;
  uint32_t detail[PERSISTENT_FAULT_LOG_DETAIL_COUNT];
  uint32_t crc32;
  uint32_t capture_count;
  uint32_t reserved[3];
} persistent_fault_log_crash_capsule_t;

typedef struct {
  uint8_t severity;
  uint8_t source;
  uint8_t flags;
  uint8_t reserved;
  uint32_t uptime_ms;
  uint16_t firmware_version;
  uint16_t event_code;
  uint32_t detail[PERSISTENT_FAULT_LOG_DETAIL_COUNT];
  uint32_t repeat_count;
} persistent_fault_log_event_t;

typedef bool (*persistent_fault_log_read_fn)(uintptr_t address,
                                             void *data,
                                             uint32_t length,
                                             void *user);
typedef bool (*persistent_fault_log_program_fn)(uintptr_t address,
                                                const void *data,
                                                uint32_t length,
                                                void *user);
typedef bool (*persistent_fault_log_erase_fn)(uintptr_t address,
                                              uint32_t length,
                                              void *user);
typedef enum {
  PERSISTENT_FAULT_LOG_FLASH_BUSY = 0,
  PERSISTENT_FAULT_LOG_FLASH_COMPLETE = 1,
  PERSISTENT_FAULT_LOG_FLASH_ERROR = 2,
} persistent_fault_log_flash_status_t;
typedef persistent_fault_log_flash_status_t
    (*persistent_fault_log_flash_status_fn)(void *user);
typedef bool (*persistent_fault_log_ready_fn)(void *user);
typedef void (*persistent_fault_log_invalidate_fn)(uintptr_t address,
                                                   uint32_t length,
                                                   void *user);

typedef struct {
  uintptr_t area_base;
  uint32_t page_size;
  uint32_t page_count;
  uint32_t program_unit;
  uint16_t firmware_version;
  persistent_fault_log_read_fn read;
  persistent_fault_log_program_fn program;
  persistent_fault_log_erase_fn erase;
  persistent_fault_log_flash_status_fn flash_status;
  persistent_fault_log_ready_fn can_program;
  persistent_fault_log_ready_fn can_erase;
  persistent_fault_log_invalidate_fn invalidate;
  void *user;
} persistent_fault_log_config_t;

typedef struct {
  uint8_t state;
  uint8_t queue_depth;
  uint8_t queue_capacity;
  uint8_t last_error;
  uint16_t record_count;
  uint16_t record_capacity;
  uint32_t oldest_sequence;
  uint32_t newest_sequence;
  uint32_t boot_id;
  uint32_t dropped_event_count;
  uint32_t corruption_count;
  uint32_t flash_error_count;
  uint32_t deferred_erase_count;
} persistent_fault_log_status_t;

/* Runtime index only. On-flash headers and records remain 64 bytes. */
typedef struct {
  uint32_t oldest;
  uint32_t newest;
  uint16_t count;
  uint16_t newest_slot;
} persistent_fault_log_page_t;

typedef struct {
  persistent_fault_log_config_t config;
  persistent_fault_log_page_t pages[PERSISTENT_FAULT_LOG_PAGE_COUNT];
  persistent_fault_log_event_t queue[PERSISTENT_FAULT_LOG_QUEUE_CAPACITY];
  uint8_t queue_head;
  uint8_t queue_tail;
  uint8_t queue_count;
  uint8_t state;
  uint8_t last_error;
  uint8_t active_page;
  uint8_t previous_page;
  uint8_t erased_mask;
  uint8_t erase_page;
  uint8_t erase_pending_mask;
  uint8_t flash_operation;
  uint8_t flash_page;
  uint8_t write_kind;
  uint8_t write_unit;
  uint8_t clear_page;
  uint8_t clear_requested;
  uint16_t active_next_slot;
  uint16_t record_count;
  uint32_t active_generation;
  uint32_t next_sequence;
  uint32_t oldest_sequence;
  uint32_t newest_sequence;
  uint32_t boot_id;
  uint32_t dropped_event_count;
  uint32_t corruption_count;
  uint32_t flash_error_count;
  uint32_t deferred_erase_count;
  uintptr_t flash_address;
  uint32_t flash_length;
  uint8_t write_buffer[PERSISTENT_FAULT_LOG_RECORD_SIZE];
  persistent_fault_log_event_t aggregate_event;
  uint32_t aggregate_started_ms;
  uint32_t aggregate_repeat_count;
  uint8_t aggregate_valid;
  persistent_fault_log_crash_capsule_t *pending_capsule;
} persistent_fault_log_t;

uint32_t persistent_fault_log_crc32(const void *data, size_t length);
bool persistent_fault_log_init(persistent_fault_log_t *log,
                               const persistent_fault_log_config_t *config);
bool persistent_fault_log_enqueue(persistent_fault_log_t *log,
                                  const persistent_fault_log_event_t *event);
void persistent_fault_log_process(persistent_fault_log_t *log,
                                  uint32_t now_ms);
bool persistent_fault_log_query(persistent_fault_log_t *log,
                                uint32_t sequence,
                                persistent_fault_log_record_t *record);
bool persistent_fault_log_request_clear(persistent_fault_log_t *log,
                                        uint32_t key);
void persistent_fault_log_get_status(const persistent_fault_log_t *log,
                                     persistent_fault_log_status_t *status);
void persistent_fault_log_capture_crash(
    persistent_fault_log_crash_capsule_t *capsule,
    const persistent_fault_log_event_t *event);
bool persistent_fault_log_recover_crash(
    persistent_fault_log_t *log,
    persistent_fault_log_crash_capsule_t *capsule);

#ifdef __cplusplus
}
#endif

#endif
