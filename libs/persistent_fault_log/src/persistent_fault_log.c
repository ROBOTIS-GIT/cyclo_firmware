#include "persistent_fault_log.h"

#include <string.h>

#define PFL_INVALID_PAGE 0xffu
#define PFL_WRITE_NONE 0u
#define PFL_WRITE_PAGE_HEADER 1u
#define PFL_WRITE_RECORD 2u
#define PFL_FLASH_NONE 0u
#define PFL_FLASH_PROGRAM 1u
#define PFL_FLASH_ERASE 2u
#define PFL_AGGREGATE_WINDOW_MS 10000u

typedef struct {
  uint32_t magic;
  uint8_t format_version;
  uint8_t reserved0[3];
  uint32_t generation;
  uint32_t first_sequence;
  uint32_t reserved1[10];
  uint32_t crc32;
  uint32_t commit_marker;
} pfl_page_header_t;

_Static_assert(sizeof(persistent_fault_log_record_t) ==
                   PERSISTENT_FAULT_LOG_RECORD_SIZE,
               "fault log record must be 64 bytes");
_Static_assert(sizeof(persistent_fault_log_crash_capsule_t) ==
                   PERSISTENT_FAULT_LOG_RECORD_SIZE,
               "fault log crash capsule must be 64 bytes");
_Static_assert(sizeof(pfl_page_header_t) ==
                   PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE,
               "fault log page header must be 64 bytes");

static bool generation_after(uint32_t left, uint32_t right)
{
  return (int32_t)(left - right) > 0;
}

static bool sequence_after(uint32_t left, uint32_t right)
{
  return (int32_t)(left - right) > 0;
}

uint32_t persistent_fault_log_crc32(const void *data, size_t length)
{
  /* Four reflected IEEE CRC-32 steps per lookup (polynomial 0xedb88320).
   * The hardware CRC unit belongs to the live DXL transport. */
  static const uint32_t nibble[16] = {
    0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
    0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
    0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
    0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu,
  };
  const uint8_t *bytes = (const uint8_t *)data;
  uint32_t crc = 0xffffffffu;
  if (bytes == NULL) return 0u;
  for (size_t i = 0u; i < length; i++) {
    crc ^= bytes[i];
    crc = (crc >> 4u) ^ nibble[crc & 15u];
    crc = (crc >> 4u) ^ nibble[crc & 15u];
  }
  return ~crc;
}

static uintptr_t page_address(const persistent_fault_log_t *log, uint8_t page)
{
  return log->config.area_base + ((uintptr_t)page * log->config.page_size);
}

static uint8_t page_mask(uint8_t page)
{
  return (uint8_t)(1u << page);
}

static uint8_t first_page(uint8_t mask)
{
  for (uint8_t page = 0u; page < PERSISTENT_FAULT_LOG_PAGE_COUNT; page++) {
    if (mask & page_mask(page)) return page;
  }
  return PFL_INVALID_PAGE;
}

/* Only boot inspection and a completed erase can mark a page available. */
static uint8_t take_erased_page(persistent_fault_log_t *log)
{
  const uint8_t page = first_page(log->erased_mask);
  if (page != PFL_INVALID_PAGE) log->erased_mask &= (uint8_t)~page_mask(page);
  return page;
}

static void schedule_page_erase(persistent_fault_log_t *log, uint8_t page)
{
  if (page >= log->config.page_count) {
    return;
  }
  log->erase_pending_mask |= page_mask(page);
  log->erase_page = first_page(log->erase_pending_mask);
}

static uint16_t slots_per_page(const persistent_fault_log_t *log)
{
  return (uint16_t)((log->config.page_size -
                     PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE) /
                    PERSISTENT_FAULT_LOG_RECORD_SIZE);
}

static uintptr_t record_address(const persistent_fault_log_t *log,
                                uint8_t page,
                                uint16_t slot)
{
  return page_address(log, page) + PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE +
         ((uintptr_t)slot * PERSISTENT_FAULT_LOG_RECORD_SIZE);
}

static bool read_bytes(const persistent_fault_log_t *log,
                       uintptr_t address,
                       void *data,
                       uint32_t length)
{
  return log->config.read(address, data, length, log->config.user);
}

static bool bytes_are_erased(const uint8_t *data, uint32_t length)
{
  for (uint32_t i = 0u; i < length; i++) {
    if (data[i] != 0xffu) {
      return false;
    }
  }
  return true;
}

static bool page_is_erased(const persistent_fault_log_t *log, uint8_t page)
{
  uint8_t unit[16];
  const uintptr_t base = page_address(log, page);

  for (uint32_t offset = 0u; offset < log->config.page_size;
       offset += sizeof(unit)) {
    if (!read_bytes(log, base + offset, unit, sizeof(unit)) ||
        !bytes_are_erased(unit, sizeof(unit))) {
      return false;
    }
  }
  return true;
}

static bool page_header_valid(const pfl_page_header_t *header)
{
  if (header->magic != PERSISTENT_FAULT_LOG_PAGE_MAGIC ||
      header->format_version != PERSISTENT_FAULT_LOG_FORMAT_VERSION ||
      header->commit_marker != PERSISTENT_FAULT_LOG_COMMIT_MARKER) {
    return false;
  }
  return header->crc32 ==
         persistent_fault_log_crc32(header, offsetof(pfl_page_header_t, crc32));
}

static bool record_valid(const persistent_fault_log_record_t *record)
{
  if (record->magic != PERSISTENT_FAULT_LOG_RECORD_MAGIC ||
      record->format_version != PERSISTENT_FAULT_LOG_FORMAT_VERSION ||
      record->commit_marker != PERSISTENT_FAULT_LOG_COMMIT_MARKER ||
      record->sequence == 0u) {
    return false;
  }
  return record->crc32 == persistent_fault_log_crc32(
      record, offsetof(persistent_fault_log_record_t, crc32));
}

static bool queue_push(persistent_fault_log_t *log,
                       const persistent_fault_log_event_t *event)
{
  if (log->queue_count >= PERSISTENT_FAULT_LOG_QUEUE_CAPACITY) {
    log->dropped_event_count++;
    return false;
  }
  log->queue[log->queue_head] = *event;
  log->queue_head = (uint8_t)((log->queue_head + 1u) %
                              PERSISTENT_FAULT_LOG_QUEUE_CAPACITY);
  log->queue_count++;
  return true;
}

static void queue_pop(persistent_fault_log_t *log)
{
  if (log->queue_count == 0u) {
    return;
  }
  log->queue_tail = (uint8_t)((log->queue_tail + 1u) %
                              PERSISTENT_FAULT_LOG_QUEUE_CAPACITY);
  log->queue_count--;
}

static bool same_event(const persistent_fault_log_event_t *left,
                       const persistent_fault_log_event_t *right)
{
  return left->severity == right->severity &&
         left->source == right->source &&
         left->event_code == right->event_code &&
         memcmp(left->detail, right->detail, sizeof(left->detail)) == 0;
}

static void flush_aggregate(persistent_fault_log_t *log)
{
  persistent_fault_log_event_t summary;

  if (!log->aggregate_valid || log->aggregate_repeat_count == 0u) {
    log->aggregate_valid = 0u;
    log->aggregate_repeat_count = 0u;
    return;
  }
  summary = log->aggregate_event;
  summary.flags |= PERSISTENT_FAULT_LOG_FLAG_COALESCED;
  summary.repeat_count = log->aggregate_repeat_count;
  (void)queue_push(log, &summary);
  log->aggregate_valid = 0u;
  log->aggregate_repeat_count = 0u;
}

bool persistent_fault_log_enqueue(persistent_fault_log_t *log,
                                  const persistent_fault_log_event_t *event)
{
  persistent_fault_log_event_t first;

  if (log == NULL || event == NULL ||
      event->severity < PERSISTENT_FAULT_LOG_SEVERITY_INFO ||
      event->severity > PERSISTENT_FAULT_LOG_SEVERITY_FATAL ||
      event->source == 0u || event->event_code == 0u) {
    return false;
  }

  if (event->severity != PERSISTENT_FAULT_LOG_SEVERITY_FATAL &&
      log->aggregate_valid && same_event(&log->aggregate_event, event) &&
      (uint32_t)(event->uptime_ms - log->aggregate_started_ms) <
          PFL_AGGREGATE_WINDOW_MS) {
    log->aggregate_repeat_count++;
    return true;
  }

  flush_aggregate(log);
  first = *event;
  if (first.repeat_count == 0u) {
    first.repeat_count = 1u;
  }
  if (!queue_push(log, &first)) {
    return false;
  }
  if (event->severity != PERSISTENT_FAULT_LOG_SEVERITY_FATAL) {
    log->aggregate_event = *event;
    log->aggregate_started_ms = event->uptime_ms;
    log->aggregate_repeat_count = 0u;
    log->aggregate_valid = 1u;
  }
  return true;
}

/* Index the same CRC-checked records we already visit at boot. A program
 * operation becomes visible only after its final write unit completes. */
static void index_record(persistent_fault_log_page_t *index, uint16_t slot,
                         uint32_t sequence)
{
  if (!index->count || sequence_after(index->oldest, sequence)) {
    index->oldest = sequence;
  }
  if (!index->count || sequence_after(sequence, index->newest)) {
    index->newest = sequence;
    index->newest_slot = slot;
  }
  index->count++;
}

static void refresh_retained_metadata(persistent_fault_log_t *log)
{
  const uint8_t pages[] = {log->previous_page, log->active_page};
  log->oldest_sequence = 0u;
  log->newest_sequence = 0u;
  log->record_count = 0u;
  for (unsigned i = 0; i < 2u; ++i) {
    if (pages[i] == PFL_INVALID_PAGE) continue;
    const persistent_fault_log_page_t *p = &log->pages[pages[i]];
    if (!p->count) continue;
    if (!log->record_count || sequence_after(log->oldest_sequence, p->oldest)) {
      log->oldest_sequence = p->oldest;
    }
    if (!log->record_count || sequence_after(p->newest, log->newest_sequence)) {
      log->newest_sequence = p->newest;
    }
    log->record_count += p->count;
  }
  log->next_sequence = log->newest_sequence + 1u;
  if (!log->next_sequence) log->next_sequence = 1u;
}

static uint16_t scan_page(persistent_fault_log_t *log, uint8_t page)
{
  persistent_fault_log_record_t record;
  uint16_t next = 0u;

  for (uint16_t slot = 0u; slot < slots_per_page(log); slot++) {
    if (!read_bytes(log, record_address(log, page, slot), &record, sizeof(record))) {
      log->flash_error_count++;
      next = (uint16_t)(slot + 1u);
      continue;
    }
    if (bytes_are_erased((const uint8_t *)&record, sizeof(record))) continue;
    next = (uint16_t)(slot + 1u);
    if (!record_valid(&record)) {
      log->corruption_count++;
      continue;
    }
    index_record(&log->pages[page], slot, record.sequence);
    if (record.boot_id > log->boot_id) log->boot_id = record.boot_id;
  }
  return next;
}

static void prepare_page_header(persistent_fault_log_t *log,
                                uint32_t generation,
                                uint32_t first_sequence)
{
  pfl_page_header_t header;

  memset(&header, 0xff, sizeof(header));
  header.magic = PERSISTENT_FAULT_LOG_PAGE_MAGIC;
  header.format_version = PERSISTENT_FAULT_LOG_FORMAT_VERSION;
  memset(header.reserved0, 0, sizeof(header.reserved0));
  header.generation = generation;
  header.first_sequence = first_sequence;
  memset(header.reserved1, 0, sizeof(header.reserved1));
  header.crc32 = 0u;
  header.commit_marker = 0u;
  header.crc32 = persistent_fault_log_crc32(
      &header, offsetof(pfl_page_header_t, crc32));
  header.commit_marker = PERSISTENT_FAULT_LOG_COMMIT_MARKER;
  memcpy(log->write_buffer, &header, sizeof(header));
  log->write_kind = PFL_WRITE_PAGE_HEADER;
  log->write_unit = 0u;
}

static void prepare_record(persistent_fault_log_t *log,
                           const persistent_fault_log_event_t *event)
{
  persistent_fault_log_record_t record;

  memset(&record, 0, sizeof(record));
  record.magic = PERSISTENT_FAULT_LOG_RECORD_MAGIC;
  record.format_version = PERSISTENT_FAULT_LOG_FORMAT_VERSION;
  record.severity = event->severity;
  record.source = event->source;
  record.flags = event->flags;
  record.sequence = log->next_sequence;
  record.boot_id = log->boot_id;
  record.uptime_ms = event->uptime_ms;
  record.firmware_version = event->firmware_version;
  record.event_code = event->event_code;
  memcpy(record.detail, event->detail, sizeof(record.detail));
  record.repeat_count = event->repeat_count == 0u ? 1u : event->repeat_count;
  record.crc32 = persistent_fault_log_crc32(
      &record, offsetof(persistent_fault_log_record_t, crc32));
  record.commit_marker = PERSISTENT_FAULT_LOG_COMMIT_MARKER;
  memcpy(log->write_buffer, &record, sizeof(record));
  log->write_kind = PFL_WRITE_RECORD;
  log->write_unit = 0u;
}

static bool config_valid(const persistent_fault_log_config_t *config)
{
  return config != NULL && config->read != NULL && config->program != NULL &&
         config->erase != NULL && config->flash_status != NULL &&
         config->page_count == PERSISTENT_FAULT_LOG_PAGE_COUNT &&
         config->page_size >=
             (PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE +
              PERSISTENT_FAULT_LOG_RECORD_SIZE) &&
         config->program_unit == 16u &&
         (config->page_size % config->program_unit) == 0u &&
         (PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE % config->program_unit) == 0u &&
         (PERSISTENT_FAULT_LOG_RECORD_SIZE % config->program_unit) == 0u;
}

bool persistent_fault_log_init(persistent_fault_log_t *log,
                               const persistent_fault_log_config_t *config)
{
  pfl_page_header_t headers[PERSISTENT_FAULT_LOG_PAGE_COUNT];
  uint8_t valid[PERSISTENT_FAULT_LOG_PAGE_COUNT] = {0u};
  uint8_t order[PERSISTENT_FAULT_LOG_PAGE_COUNT];
  uint8_t valid_count = 0u;

  if (log == NULL || !config_valid(config)) {
    return false;
  }
  memset(log, 0, sizeof(*log));
  log->config = *config;
  log->active_page = PFL_INVALID_PAGE;
  log->previous_page = PFL_INVALID_PAGE;
  log->erase_page = PFL_INVALID_PAGE;
  log->erase_pending_mask = 0u;
  log->flash_page = PFL_INVALID_PAGE;
  log->state = PERSISTENT_FAULT_LOG_STATE_UNINITIALIZED;
  log->next_sequence = 1u;

  for (uint8_t page = 0u; page < config->page_count; page++) {
    if (!read_bytes(log, page_address(log, page), &headers[page],
                    sizeof(headers[page]))) {
      log->flash_error_count++;
      continue;
    }
    if (page_header_valid(&headers[page])) {
      valid[page] = 1u;
      order[valid_count++] = page;
    } else if (page_is_erased(log, page)) {
      log->erased_mask |= page_mask(page);
    } else {
      log->corruption_count++;
    }
  }

  for (uint8_t i = 0u; i < valid_count; i++) {
    for (uint8_t j = (uint8_t)(i + 1u); j < valid_count; j++) {
      if (generation_after(headers[order[j]].generation,
                           headers[order[i]].generation)) {
        uint8_t tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
      }
    }
  }

  if (valid_count > 0u) {
    log->active_page = order[0];
    log->active_generation = headers[order[0]].generation;
    log->active_next_slot = scan_page(log, order[0]);
  }
  if (valid_count > 1u) {
    log->previous_page = order[1];
    (void)scan_page(log, order[1]);
  }
  if (valid_count > 2u) {
    schedule_page_erase(log, order[2]);
  }
  for (uint8_t page = 0u; page < config->page_count; page++) {
    if (!valid[page] && !(log->erased_mask & page_mask(page))) {
      schedule_page_erase(log, page);
    }
  }

  refresh_retained_metadata(log);
  log->boot_id++;
  if (log->boot_id == 0u) {
    log->boot_id = 1u;
  }

  if (log->active_page == PFL_INVALID_PAGE) {
    log->active_page = take_erased_page(log);
    if (log->active_page != PFL_INVALID_PAGE) {
      log->active_generation = 1u;
      prepare_page_header(log, 1u, log->next_sequence);
      log->state = PERSISTENT_FAULT_LOG_STATE_WRITING;
    } else {
      log->state = PERSISTENT_FAULT_LOG_STATE_DEGRADED;
    }
  } else if (log->erase_page != PFL_INVALID_PAGE) {
    log->state = PERSISTENT_FAULT_LOG_STATE_ERASE_PENDING;
  } else {
    log->state = PERSISTENT_FAULT_LOG_STATE_READY;
  }
  return true;
}

static bool operation_ready(persistent_fault_log_ready_fn ready, void *user)
{
  return ready == NULL || ready(user);
}

static void invalidate_after_write(persistent_fault_log_t *log,
                                   uintptr_t address,
                                   uint32_t length)
{
  if (log->config.invalidate != NULL) {
    log->config.invalidate(address, length, log->config.user);
  }
}

static void finish_page_header(persistent_fault_log_t *log)
{
  pfl_page_header_t header;

  memcpy(&header, log->write_buffer, sizeof(header));
  log->active_generation = header.generation;
  log->active_next_slot = 0u;
  log->write_kind = PFL_WRITE_NONE;
  log->write_unit = 0u;
  log->pages[log->active_page] = (persistent_fault_log_page_t){0};
  refresh_retained_metadata(log);
  log->state = log->erase_page != PFL_INVALID_PAGE ?
                   PERSISTENT_FAULT_LOG_STATE_ERASE_PENDING :
                   PERSISTENT_FAULT_LOG_STATE_READY;
}

static void finish_record(persistent_fault_log_t *log)
{
  persistent_fault_log_record_t record;

  memcpy(&record, log->write_buffer, sizeof(record));
  index_record(&log->pages[log->active_page], log->active_next_slot, record.sequence);
  refresh_retained_metadata(log);
  log->active_next_slot++;
  queue_pop(log);
  if ((record.flags & PERSISTENT_FAULT_LOG_FLAG_CRASH_RECOVERED) != 0u &&
      log->pending_capsule != NULL) {
    log->pending_capsule->magic = 0u;
    log->pending_capsule = NULL;
  }
  log->write_kind = PFL_WRITE_NONE;
  log->write_unit = 0u;
  log->state = PERSISTENT_FAULT_LOG_STATE_READY;
}

static void clear_flash_operation(persistent_fault_log_t *log)
{
  log->flash_operation = PFL_FLASH_NONE;
  log->flash_page = PFL_INVALID_PAGE;
  log->flash_address = 0u;
  log->flash_length = 0u;
}

static void fail_write(persistent_fault_log_t *log)
{
  log->flash_error_count++;
  log->last_error = 1u;
  if (log->write_kind == PFL_WRITE_RECORD) {
    log->active_next_slot++;
    log->dropped_event_count++;
    queue_pop(log);
  } else {
    schedule_page_erase(log, log->active_page);
    log->active_page = PFL_INVALID_PAGE;
  }
  log->write_kind = PFL_WRITE_NONE;
  log->write_unit = 0u;
  clear_flash_operation(log);
  log->state = PERSISTENT_FAULT_LOG_STATE_DEGRADED;
}

static void process_write(persistent_fault_log_t *log)
{
  uintptr_t address;
  const uint32_t offset = (uint32_t)log->write_unit * log->config.program_unit;

  if (log->flash_operation == PFL_FLASH_PROGRAM) {
    const persistent_fault_log_flash_status_t status =
        log->config.flash_status(log->config.user);
    if (status == PERSISTENT_FAULT_LOG_FLASH_BUSY) {
      return;
    }
    if (status != PERSISTENT_FAULT_LOG_FLASH_COMPLETE) {
      fail_write(log);
      return;
    }
    invalidate_after_write(log, log->flash_address, log->flash_length);
    clear_flash_operation(log);
    log->write_unit++;
    if ((uint32_t)log->write_unit * log->config.program_unit >=
        PERSISTENT_FAULT_LOG_RECORD_SIZE) {
      if (log->write_kind == PFL_WRITE_PAGE_HEADER) {
        finish_page_header(log);
      } else {
        finish_record(log);
      }
    }
    return;
  }

  if (!operation_ready(log->config.can_program, log->config.user)) {
    return;
  }
  address = log->write_kind == PFL_WRITE_PAGE_HEADER ?
                page_address(log, log->active_page) + offset :
                record_address(log, log->active_page, log->active_next_slot) +
                    offset;
  if (!log->config.program(address, &log->write_buffer[offset],
                           log->config.program_unit, log->config.user)) {
    fail_write(log);
    return;
  }
  log->flash_operation = PFL_FLASH_PROGRAM;
  log->flash_address = address;
  log->flash_length = log->config.program_unit;
}

static void finish_erase(persistent_fault_log_t *log, uint8_t page)
{
  log->pages[page] = (persistent_fault_log_page_t){0};
  log->erased_mask |= page_mask(page);
  if (log->clear_requested) {
    log->clear_page++;
    if (log->clear_page < log->config.page_count) {
      return;
    }
    log->queue_head = 0u;
    log->queue_tail = 0u;
    log->queue_count = 0u;
    log->aggregate_valid = 0u;
    log->aggregate_repeat_count = 0u;
    log->active_page = take_erased_page(log);
    log->previous_page = PFL_INVALID_PAGE;
    log->erase_pending_mask = 0u;
    log->erase_page = PFL_INVALID_PAGE;
    log->active_generation = 1u;
    log->active_next_slot = 0u;
    log->record_count = 0u;
    log->oldest_sequence = 0u;
    log->newest_sequence = 0u;
    log->next_sequence = 1u;
    log->dropped_event_count = 0u;
    log->corruption_count = 0u;
    log->flash_error_count = 0u;
    log->deferred_erase_count = 0u;
    log->clear_requested = 0u;
    log->clear_page = 0u;
    prepare_page_header(log, 1u, 1u);
    log->state = PERSISTENT_FAULT_LOG_STATE_WRITING;
    return;
  }

  log->erase_pending_mask &= (uint8_t)~page_mask(page);
  log->erase_page = first_page(log->erase_pending_mask);
  log->state = log->erase_page != PFL_INVALID_PAGE ?
                   PERSISTENT_FAULT_LOG_STATE_ERASE_PENDING :
                   PERSISTENT_FAULT_LOG_STATE_READY;
}

static void process_erase(persistent_fault_log_t *log)
{
  uint8_t page;

  if (log->flash_operation == PFL_FLASH_ERASE) {
    const persistent_fault_log_flash_status_t status =
        log->config.flash_status(log->config.user);
    if (status == PERSISTENT_FAULT_LOG_FLASH_BUSY) {
      return;
    }
    page = log->flash_page;
    if (status != PERSISTENT_FAULT_LOG_FLASH_COMPLETE) {
      log->flash_error_count++;
      log->last_error = 2u;
      clear_flash_operation(log);
      log->state = PERSISTENT_FAULT_LOG_STATE_DEGRADED;
      return;
    }
    invalidate_after_write(log, log->flash_address, log->flash_length);
    clear_flash_operation(log);
    finish_erase(log, page);
    return;
  }

  page = log->clear_requested ? log->clear_page : log->erase_page;
  if (page == PFL_INVALID_PAGE ||
      !operation_ready(log->config.can_erase, log->config.user)) {
    log->deferred_erase_count++;
    return;
  }
  if (!log->config.erase(page_address(log, page), log->config.page_size,
                         log->config.user)) {
    log->flash_error_count++;
    log->last_error = 2u;
    log->state = PERSISTENT_FAULT_LOG_STATE_DEGRADED;
    return;
  }
  log->flash_operation = PFL_FLASH_ERASE;
  log->flash_page = page;
  log->flash_address = page_address(log, page);
  log->flash_length = log->config.page_size;
}

static void begin_page_rotation(persistent_fault_log_t *log)
{
  const uint8_t spare = take_erased_page(log);
  if (spare == PFL_INVALID_PAGE) {
    log->state = PERSISTENT_FAULT_LOG_STATE_DEGRADED;
    return;
  }
  const uint8_t old_previous = log->previous_page;
  log->previous_page = log->active_page;
  log->active_page = spare;
  if (old_previous != PFL_INVALID_PAGE) {
    schedule_page_erase(log, old_previous);
  }
  prepare_page_header(log, log->active_generation + 1u, log->next_sequence);
  log->state = PERSISTENT_FAULT_LOG_STATE_WRITING;
}

void persistent_fault_log_process(persistent_fault_log_t *log,
                                  uint32_t now_ms)
{
  if (log == NULL) {
    return;
  }
  if (log->aggregate_valid && log->aggregate_repeat_count > 0u &&
      (uint32_t)(now_ms - log->aggregate_started_ms) >=
          PFL_AGGREGATE_WINDOW_MS) {
    flush_aggregate(log);
  }
  if (log->write_kind != PFL_WRITE_NONE) {
    process_write(log);
    return;
  }
  if (log->clear_requested) {
    log->state = PERSISTENT_FAULT_LOG_STATE_CLEARING;
    process_erase(log);
    return;
  }
  if (log->active_page == PFL_INVALID_PAGE) {
    if (log->erase_page != PFL_INVALID_PAGE) {
      process_erase(log);
      if (log->erased_mask != 0u) {
        log->active_page = take_erased_page(log);
        prepare_page_header(log, 1u, log->next_sequence);
      }
    }
    return;
  }
  if (log->active_next_slot >= slots_per_page(log)) {
    if (log->erased_mask == 0u &&
        log->erase_page != PFL_INVALID_PAGE) {
      process_erase(log);
      return;
    }
    begin_page_rotation(log);
    return;
  }
  if (log->queue_count > 0u) {
    prepare_record(log, &log->queue[log->queue_tail]);
    log->state = PERSISTENT_FAULT_LOG_STATE_WRITING;
    process_write(log);
    return;
  }
  if (log->erase_page != PFL_INVALID_PAGE) {
    log->state = PERSISTENT_FAULT_LOG_STATE_ERASE_PENDING;
    process_erase(log);
    return;
  }
  log->state = PERSISTENT_FAULT_LOG_STATE_READY;
}

/* Recovery for holes from interrupted writes, ECC faults and later damage.
 * Traverse newest slots first, checking CRC only on potential matches. */
static bool find_valid_record(persistent_fault_log_t *log, uint32_t sequence,
                              persistent_fault_log_record_t *record)
{
  const uint8_t pages[] = {log->active_page, log->previous_page};
  persistent_fault_log_record_t candidate;
  bool found = false;

  for (unsigned i = 0; i < 2u; ++i) {
    const uint8_t page = pages[i];
    if (page == PFL_INVALID_PAGE) continue;
    for (uint16_t end = slots_per_page(log); end != 0u; --end) {
      if (!read_bytes(log, record_address(log, page, end - 1u),
                      &candidate, sizeof(candidate))) continue;
      if (sequence && candidate.sequence != sequence) continue;
      if (found && !sequence_after(candidate.sequence, record->sequence)) continue;
      if (!record_valid(&candidate)) continue;
      *record = candidate;
      if (sequence) return true;
      found = true;
    }
  }
  return found;
}

bool persistent_fault_log_query(persistent_fault_log_t *log,
                                uint32_t sequence,
                                persistent_fault_log_record_t *record)
{
  if (log == NULL || record == NULL) return false;

  /* Sequence zero follows the newest committed entry. In an intact page
   * sequence distance is slot distance, except that zero is never stored.
   * The index is only a hint. Always use the guarded read and check CRC. */
  const uint32_t target = sequence ? sequence : log->newest_sequence;
  if (target == 0u) return false;
  const uint8_t pages[] = {log->active_page, log->previous_page};
  for (unsigned i = 0; i < 2u; ++i) {
    const uint8_t page = pages[i];
    if (page == PFL_INVALID_PAGE) continue;
    const persistent_fault_log_page_t *p = &log->pages[page];
    if (!p->count || sequence_after(p->oldest, target) ||
        sequence_after(target, p->newest)) continue;
    const uint32_t distance = p->newest - target - (target > p->newest);
    persistent_fault_log_record_t candidate;
    if (distance <= p->newest_slot &&
        read_bytes(log, record_address(log, page, (uint16_t)(p->newest_slot - distance)),
                   &candidate, sizeof(candidate)) &&
        candidate.sequence == target && record_valid(&candidate)) {
      *record = candidate;
      return true;
    }
    return find_valid_record(log, sequence, record);
  }
  return false;
}

bool persistent_fault_log_request_clear(persistent_fault_log_t *log,
                                        uint32_t key)
{
  if (log == NULL || key != PERSISTENT_FAULT_LOG_CLEAR_KEY ||
      log->clear_requested) {
    return false;
  }
  log->clear_requested = 1u;
  log->clear_page = 0u;
  log->state = PERSISTENT_FAULT_LOG_STATE_CLEARING;
  return true;
}

void persistent_fault_log_get_status(const persistent_fault_log_t *log,
                                     persistent_fault_log_status_t *status)
{
  if (log == NULL || status == NULL) {
    return;
  }
  memset(status, 0, sizeof(*status));
  status->state = log->state;
  status->queue_depth = log->queue_count;
  status->queue_capacity = PERSISTENT_FAULT_LOG_QUEUE_CAPACITY;
  status->last_error = log->last_error;
  status->record_count = log->record_count;
  status->record_capacity = (uint16_t)(slots_per_page(log) * 2u);
  status->oldest_sequence = log->oldest_sequence;
  status->newest_sequence = log->newest_sequence;
  status->boot_id = log->boot_id;
  status->dropped_event_count = log->dropped_event_count;
  status->corruption_count = log->corruption_count;
  status->flash_error_count = log->flash_error_count;
  status->deferred_erase_count = log->deferred_erase_count;
}

static uint32_t crash_capsule_crc(
    const persistent_fault_log_crash_capsule_t *capsule)
{
  persistent_fault_log_crash_capsule_t copy = *capsule;
  copy.magic = 0u;
  copy.crc32 = 0u;
  return persistent_fault_log_crc32(&copy, sizeof(copy));
}

void persistent_fault_log_capture_crash(
    persistent_fault_log_crash_capsule_t *capsule,
    const persistent_fault_log_event_t *event)
{
  uint32_t capture_count;

  if (capsule == NULL || event == NULL) {
    return;
  }
  capture_count = capsule->magic == PERSISTENT_FAULT_LOG_CRASH_MAGIC ?
                      capsule->capture_count + 1u : 1u;
  capsule->magic = 0u;
  capsule->format_version = PERSISTENT_FAULT_LOG_FORMAT_VERSION;
  capsule->severity = event->severity;
  capsule->source = event->source;
  capsule->flags = event->flags;
  capsule->uptime_ms = event->uptime_ms;
  capsule->firmware_version = event->firmware_version;
  capsule->event_code = event->event_code;
  memcpy(capsule->detail, event->detail, sizeof(capsule->detail));
  capsule->capture_count = capture_count;
  memset(capsule->reserved, 0, sizeof(capsule->reserved));
  capsule->crc32 = crash_capsule_crc(capsule);
  __asm volatile("" ::: "memory");
  capsule->magic = PERSISTENT_FAULT_LOG_CRASH_MAGIC;
  __asm volatile("" ::: "memory");
}

bool persistent_fault_log_recover_crash(
    persistent_fault_log_t *log,
    persistent_fault_log_crash_capsule_t *capsule)
{
  persistent_fault_log_event_t event;

  if (log == NULL || capsule == NULL ||
      capsule->magic != PERSISTENT_FAULT_LOG_CRASH_MAGIC ||
      capsule->format_version != PERSISTENT_FAULT_LOG_FORMAT_VERSION ||
      capsule->crc32 != crash_capsule_crc(capsule)) {
    return false;
  }
  memset(&event, 0, sizeof(event));
  event.severity = capsule->severity;
  event.source = capsule->source;
  event.flags = capsule->flags | PERSISTENT_FAULT_LOG_FLAG_CRASH_RECOVERED;
  event.uptime_ms = capsule->uptime_ms;
  event.firmware_version = capsule->firmware_version;
  event.event_code = capsule->event_code;
  memcpy(event.detail, capsule->detail, sizeof(event.detail));
  event.repeat_count = capsule->capture_count;
  if (!persistent_fault_log_enqueue(log, &event)) {
    return false;
  }
  log->pending_capsule = capsule;
  return true;
}
