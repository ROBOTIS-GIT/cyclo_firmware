#include "persistent_fault_log.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define PAGE_SIZE 8192u
#define FLASH_SIZE (PAGE_SIZE * PERSISTENT_FAULT_LOG_PAGE_COUNT)

typedef struct {
  uint8_t bytes[FLASH_SIZE];
  int32_t programs_before_cut;
  int32_t erases_before_cut;
  uint32_t read_count;
  uint32_t program_count;
  uint32_t erase_count;
  uint32_t status_busy_polls;
  uint8_t allow_program;
  uint8_t allow_erase;
  uint8_t status_error_once;
} fake_flash_t;

static bool fake_read(uintptr_t address, void *data, uint32_t length, void *user)
{
  fake_flash_t *flash = (fake_flash_t *)user;
  if (address + length > FLASH_SIZE) {
    return false;
  }
  flash->read_count++;
  memcpy(data, &flash->bytes[address], length);
  return true;
}

static bool fake_program(uintptr_t address, const void *data, uint32_t length,
                         void *user)
{
  fake_flash_t *flash = (fake_flash_t *)user;
  const uint8_t *src = (const uint8_t *)data;
  if (address + length > FLASH_SIZE || length != 16u ||
      (address % 16u) != 0u || flash->programs_before_cut == 0) {
    return false;
  }
  if (flash->programs_before_cut > 0) {
    flash->programs_before_cut--;
  }
  for (uint32_t i = 0u; i < length; i++) {
    if ((flash->bytes[address + i] & src[i]) != src[i]) {
      return false;
    }
    flash->bytes[address + i] &= src[i];
  }
  flash->program_count++;
  return true;
}

static bool fake_erase(uintptr_t address, uint32_t length, void *user)
{
  fake_flash_t *flash = (fake_flash_t *)user;
  if (!flash->allow_erase || address + length > FLASH_SIZE ||
      length != PAGE_SIZE || (address % PAGE_SIZE) != 0u ||
      flash->erases_before_cut == 0) {
    return false;
  }
  if (flash->erases_before_cut > 0) {
    flash->erases_before_cut--;
  }
  memset(&flash->bytes[address], 0xff, length);
  flash->erase_count++;
  return true;
}

static bool fake_can_program(void *user)
{
  return ((fake_flash_t *)user)->allow_program != 0u;
}

static bool fake_can_erase(void *user)
{
  return ((fake_flash_t *)user)->allow_erase != 0u;
}

static persistent_fault_log_flash_status_t fake_flash_status(void *user)
{
  fake_flash_t *flash = (fake_flash_t *)user;
  if (flash->status_busy_polls != 0u) {
    flash->status_busy_polls--;
    return PERSISTENT_FAULT_LOG_FLASH_BUSY;
  }
  if (flash->status_error_once != 0u) {
    flash->status_error_once = 0u;
    return PERSISTENT_FAULT_LOG_FLASH_ERROR;
  }
  return PERSISTENT_FAULT_LOG_FLASH_COMPLETE;
}

static persistent_fault_log_config_t make_config(fake_flash_t *flash)
{
  const persistent_fault_log_config_t config = {
      .area_base = 0u,
      .page_size = PAGE_SIZE,
      .page_count = PERSISTENT_FAULT_LOG_PAGE_COUNT,
      .program_unit = 16u,
      .firmware_version = 22u,
      .read = fake_read,
      .program = fake_program,
      .erase = fake_erase,
      .flash_status = fake_flash_status,
      .can_program = fake_can_program,
      .can_erase = fake_can_erase,
      .invalidate = NULL,
      .user = flash,
  };
  return config;
}

static void fake_flash_init(fake_flash_t *flash)
{
  memset(flash, 0, sizeof(*flash));
  memset(flash->bytes, 0xff, sizeof(flash->bytes));
  flash->programs_before_cut = -1;
  flash->erases_before_cut = -1;
  flash->allow_program = 1u;
  flash->allow_erase = 1u;
}

static persistent_fault_log_event_t make_event(uint16_t code, uint32_t now)
{
  persistent_fault_log_event_t event;
  memset(&event, 0, sizeof(event));
  event.severity = PERSISTENT_FAULT_LOG_SEVERITY_ERROR;
  event.source = PERSISTENT_FAULT_LOG_SOURCE_SYSTEM;
  event.uptime_ms = now;
  event.firmware_version = 22u;
  event.event_code = code;
  event.detail[0] = code * 10u;
  return event;
}

static void run_until_idle(persistent_fault_log_t *log, uint32_t now)
{
  for (uint32_t i = 0u; i < 20000u; i++) {
    persistent_fault_log_process(log, now + i);
    if (log->queue_count == 0u && log->write_kind == 0u &&
        !log->clear_requested && log->erase_page == 0xffu &&
        log->state == PERSISTENT_FAULT_LOG_STATE_READY) {
      return;
    }
  }
  fprintf(stderr,
          "not idle: state=%u queue=%u write=%u clear=%u erase=%u "
          "active=%u previous=%u erased_mask=%u slot=%u records=%u\n",
          log->state, log->queue_count, log->write_kind,
          log->clear_requested, log->erase_page, log->active_page,
          log->previous_page, log->erased_mask, log->active_next_slot,
          log->record_count);
  assert(!"logger did not become idle");
}

static void test_basic_persistence(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_t rebooted;
  persistent_fault_log_record_t record;
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t event;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  event = make_event(7u, 100u);
  assert(persistent_fault_log_enqueue(&log, &event));
  run_until_idle(&log, 100u);
  memset(&record, 0, sizeof(record));
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.event_code == 7u);
  assert(record.detail[0] == 70u);

  assert(persistent_fault_log_init(&rebooted, &config));
  memset(&record, 0, sizeof(record));
  assert(persistent_fault_log_query(&rebooted, 0u, &record));
  assert(record.event_code == 7u);
}

static void test_power_cut_each_program_unit(void)
{
  for (int32_t cut = 0; cut < 8; cut++) {
    fake_flash_t flash;
    persistent_fault_log_t log;
    persistent_fault_log_t rebooted;
    persistent_fault_log_config_t config;
    persistent_fault_log_event_t event;

    fake_flash_init(&flash);
    config = make_config(&flash);
    assert(persistent_fault_log_init(&log, &config));
    run_until_idle(&log, 0u);
    event = make_event(10u, 10u);
    assert(persistent_fault_log_enqueue(&log, &event));
    flash.programs_before_cut = cut;
    for (int i = 0; i < 8; i++) {
      persistent_fault_log_process(&log, 10u + (uint32_t)i);
      if (flash.programs_before_cut == 0) {
        break;
      }
    }
    flash.programs_before_cut = -1;
    assert(persistent_fault_log_init(&rebooted, &config));
    for (uint32_t i = 0u; i < 64u; i++) {
      persistent_fault_log_process(&rebooted, 100u + i);
    }
    assert(rebooted.state != PERSISTENT_FAULT_LOG_STATE_FAILED);
  }
}

static void test_rotation_and_query(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_record_t record;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  for (uint16_t code = 1u; code <= 270u; code++) {
    persistent_fault_log_event_t event = make_event(code, code * 20u);
    assert(persistent_fault_log_enqueue(&log, &event));
    run_until_idle(&log, code * 20u);
  }
  memset(&record, 0, sizeof(record));
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.event_code == 270u);
  assert(log.record_count <= 254u);
  assert(flash.erase_count > 0u);
}

static void fill_records(persistent_fault_log_t *log, uint16_t count)
{
  for (uint16_t code = 1u; code <= count; code++) {
    persistent_fault_log_event_t event = make_event(code, code * 20u);
    assert(persistent_fault_log_enqueue(log, &event));
    run_until_idle(log, code * 20u);
  }
}

static void test_index_across_pages_and_restart(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_record_t record;
  fake_flash_init(&flash);
  persistent_fault_log_config_t config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  flash.read_count = 0;
  fill_records(&log, 300u);
  /* No second scan on commit or after either page rotation. */
  assert(flash.read_count == 0);
  for (unsigned pass = 0; pass < 2; ++pass) {
    assert(log.oldest_sequence == 128u && log.newest_sequence == 300u);
    assert(log.record_count == 173u);
    flash.read_count = 0;
    for (uint32_t i = 128u; i <= 300u; ++i) {
      assert(persistent_fault_log_query(&log, i, &record));
      assert(record.sequence == i && record.event_code == i);
    }
    assert(persistent_fault_log_query(&log, 0u, &record));
    assert(record.sequence == 300u);
    assert(!persistent_fault_log_query(&log, 127u, &record));
    assert(!persistent_fault_log_query(&log, 301u, &record));
    assert(flash.read_count == 174u);
    assert(persistent_fault_log_init(&log, &config));
  }
  /* A record damaged after startup must not be returned from RAM. */
  flash.bytes[log.active_page * PAGE_SIZE + log.active_next_slot * 64u + 24u] ^= 1u;
  assert(!persistent_fault_log_query(&log, 300u, &record));
  assert(persistent_fault_log_query(&log, 0u, &record) && record.sequence == 299u);
  assert(persistent_fault_log_init(&log, &config));
  assert(log.newest_sequence == 299u && log.record_count == 172u);
}

static void test_index_skips_torn_slots(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_record_t record;
  fake_flash_init(&flash);
  persistent_fault_log_config_t config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  fill_records(&log, 3u);
  flash.programs_before_cut = 2;
  persistent_fault_log_event_t event = make_event(4u, 100u);
  assert(persistent_fault_log_enqueue(&log, &event));
  run_until_idle(&log, 100u);
  flash.programs_before_cut = -1;
  event = make_event(5u, 200u);
  assert(persistent_fault_log_enqueue(&log, &event));
  run_until_idle(&log, 200u);
  for (unsigned pass = 0; pass < 2; ++pass) {
    assert(log.active_next_slot == 5u && log.record_count == 4u);
    flash.read_count = 0u;
    assert(persistent_fault_log_query(&log, 0, &record));
    assert(record.sequence == 4u && record.event_code == 5u && flash.read_count == 1u);
    assert(persistent_fault_log_query(&log, 3, &record) && record.event_code == 3u);
    assert(persistent_fault_log_query(&log, 1, &record) && record.event_code == 1u);
    assert(persistent_fault_log_init(&log, &config));
  }
}

static void test_rotation_header_power_cut(void)
{
  fake_flash_t baseline;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;

  fake_flash_init(&baseline);
  config = make_config(&baseline);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  fill_records(&log, 254u);

  for (int32_t cut = 0; cut <= 4; cut++) {
    fake_flash_t flash = baseline;
    persistent_fault_log_t active;
    persistent_fault_log_t rebooted;
    persistent_fault_log_event_t event = make_event(255u, 6000u);

    config = make_config(&flash);
    assert(persistent_fault_log_init(&active, &config));
    assert(persistent_fault_log_enqueue(&active, &event));
    flash.programs_before_cut = cut;
    for (uint32_t step = 0u; step < 8u; step++) {
      persistent_fault_log_process(&active, 6000u + step);
      if (flash.programs_before_cut == 0) break;
    }
    flash.programs_before_cut = -1;
    assert(persistent_fault_log_init(&rebooted, &config));
    run_until_idle(&rebooted, 7000u);
    assert(rebooted.state == PERSISTENT_FAULT_LOG_STATE_READY);
    assert(rebooted.record_count <= 254u);
  }
}

static void test_three_valid_pages_recovery(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_t rebooted;
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t event;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  fill_records(&log, 254u);
  event = make_event(255u, 6000u);
  assert(persistent_fault_log_enqueue(&log, &event));
  flash.allow_erase = 0u;
  for (uint32_t step = 0u; step < 8u; step++) {
    persistent_fault_log_process(&log, 6000u + step);
  }
  flash.allow_erase = 1u;
  assert(persistent_fault_log_init(&rebooted, &config));
  run_until_idle(&rebooted, 7000u);
  assert(rebooted.record_count <= 254u);
  assert(flash.erase_count > 0u);
}

static void test_sequence_wrap(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_record_t record;
  persistent_fault_log_event_t first;
  persistent_fault_log_event_t second;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  log.next_sequence = UINT32_MAX;
  first = make_event(1u, 10u);
  second = make_event(2u, 20u);
  first.severity = PERSISTENT_FAULT_LOG_SEVERITY_FATAL;
  second.severity = PERSISTENT_FAULT_LOG_SEVERITY_FATAL;
  assert(persistent_fault_log_enqueue(&log, &first));
  run_until_idle(&log, 10u);
  assert(persistent_fault_log_enqueue(&log, &second));
  run_until_idle(&log, 20u);
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.sequence == 1u);
  assert(record.event_code == 2u);
  assert(persistent_fault_log_query(&log, UINT32_MAX, &record));
  assert(record.event_code == 1u);
  assert(persistent_fault_log_init(&log, &config));
  assert(persistent_fault_log_query(&log, UINT32_MAX, &record));
  assert(record.event_code == 1u);
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.event_code == 2u);
}

static void test_queue_and_clear(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_status_t status;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  flash.allow_program = 0u;
  for (uint16_t i = 1u; i <= 24u; i++) {
    persistent_fault_log_event_t event = make_event(i, i * 20u);
    (void)persistent_fault_log_enqueue(&log, &event);
  }
  persistent_fault_log_get_status(&log, &status);
  assert(status.queue_depth == PERSISTENT_FAULT_LOG_QUEUE_CAPACITY);
  assert(status.dropped_event_count > 0u);
  flash.allow_program = 1u;
  run_until_idle(&log, 1000u);
  assert(!persistent_fault_log_request_clear(&log, 0u));
  assert(persistent_fault_log_request_clear(
      &log, PERSISTENT_FAULT_LOG_CLEAR_KEY));
  run_until_idle(&log, 2000u);
  persistent_fault_log_get_status(&log, &status);
  assert(status.record_count == 0u);
}

static void test_clear_power_cut(void)
{
  for (int32_t cut = 0; cut <= 3; cut++) {
    fake_flash_t flash;
    persistent_fault_log_t log;
    persistent_fault_log_t rebooted;
    persistent_fault_log_config_t config;

    fake_flash_init(&flash);
    config = make_config(&flash);
    assert(persistent_fault_log_init(&log, &config));
    run_until_idle(&log, 0u);
    fill_records(&log, 4u);
    assert(persistent_fault_log_request_clear(
        &log, PERSISTENT_FAULT_LOG_CLEAR_KEY));
    flash.erases_before_cut = cut;
    for (uint32_t step = 0u; step < 4u; step++) {
      persistent_fault_log_process(&log, 1000u + step);
      if (flash.erases_before_cut == 0) break;
    }
    flash.erases_before_cut = -1;
    assert(persistent_fault_log_init(&rebooted, &config));
    run_until_idle(&rebooted, 2000u);
    assert(rebooted.state == PERSISTENT_FAULT_LOG_STATE_READY);
    assert(rebooted.record_count <= 4u);
  }
}

static void test_corruption_recovery(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_t rebooted;
  persistent_fault_log_config_t config;
  persistent_fault_log_status_t status;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  fill_records(&log, 2u);
  flash.bytes[PERSISTENT_FAULT_LOG_PAGE_HEADER_SIZE + 24u] ^= 0x01u;
  assert(persistent_fault_log_init(&rebooted, &config));
  persistent_fault_log_get_status(&rebooted, &status);
  assert(status.corruption_count > 0u);
  run_until_idle(&rebooted, 100u);
  assert(rebooted.state == PERSISTENT_FAULT_LOG_STATE_READY);
}

static void test_all_pages_corrupt_recovery(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_t rebooted;
  persistent_fault_log_config_t config;
  persistent_fault_log_status_t status;

  fake_flash_init(&flash);
  memset(flash.bytes, 0x5au, sizeof(flash.bytes));
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  assert(log.erase_pending_mask == 0x07u);
  run_until_idle(&log, 0u);
  assert(flash.erase_count == PERSISTENT_FAULT_LOG_PAGE_COUNT);
  fill_records(&log, 300u);

  assert(persistent_fault_log_init(&rebooted, &config));
  run_until_idle(&rebooted, 10000u);
  persistent_fault_log_get_status(&rebooted, &status);
  assert(status.record_count == 173u);
  assert(status.oldest_sequence == 128u);
  assert(status.newest_sequence == 300u);
  assert(rebooted.erase_pending_mask == 0u);
}

static void test_all_pages_corrupt_power_cut_recovery(void)
{
  for (int32_t cut = 0; cut <= 3; cut++) {
    fake_flash_t flash;
    persistent_fault_log_t log;
    persistent_fault_log_t rebooted;
    persistent_fault_log_config_t config;

    fake_flash_init(&flash);
    memset(flash.bytes, 0xa5u, sizeof(flash.bytes));
    config = make_config(&flash);
    assert(persistent_fault_log_init(&log, &config));
    flash.erases_before_cut = cut;
    for (uint32_t step = 0u; step < 8u; step++) {
      persistent_fault_log_process(&log, step);
      if (flash.erases_before_cut == 0) {
        break;
      }
    }

    flash.erases_before_cut = -1;
    assert(persistent_fault_log_init(&rebooted, &config));
    run_until_idle(&rebooted, 100u);
    assert(rebooted.state == PERSISTENT_FAULT_LOG_STATE_READY);
    assert(rebooted.erase_pending_mask == 0u);
  }
}

static void test_crash_capsule(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_crash_capsule_t capsule;
  persistent_fault_log_record_t record;
  persistent_fault_log_event_t event;

  fake_flash_init(&flash);
  memset(&capsule, 0, sizeof(capsule));
  config = make_config(&flash);
  event = make_event(99u, 55u);
  event.severity = PERSISTENT_FAULT_LOG_SEVERITY_FATAL;
  event.detail[0] = 0x12345678u;
  persistent_fault_log_capture_crash(&capsule, &event);
  assert(persistent_fault_log_init(&log, &config));
  assert(persistent_fault_log_recover_crash(&log, &capsule));
  run_until_idle(&log, 100u);
  assert(capsule.magic == 0u);
  memset(&record, 0, sizeof(record));
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.event_code == 99u);
  assert((record.flags & PERSISTENT_FAULT_LOG_FLAG_CRASH_RECOVERED) != 0u);
}

static void test_async_program_completion(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t event;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  event = make_event(77u, 100u);
  assert(persistent_fault_log_enqueue(&log, &event));
  flash.status_busy_polls = 3u;

  persistent_fault_log_process(&log, 100u);
  assert(log.flash_operation != 0u);
  assert(log.write_unit == 0u);
  for (uint32_t poll = 0u; poll < 3u; poll++) {
    persistent_fault_log_process(&log, 101u + poll);
    assert(log.flash_operation != 0u);
    assert(log.write_unit == 0u);
  }
  persistent_fault_log_process(&log, 104u);
  assert(log.flash_operation == 0u);
  assert(log.write_unit == 1u);
  run_until_idle(&log, 200u);
}

static void test_async_program_error_recovery(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;
  persistent_fault_log_event_t failed;
  persistent_fault_log_event_t recovered;
  persistent_fault_log_record_t record;

  fake_flash_init(&flash);
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  run_until_idle(&log, 0u);
  failed = make_event(88u, 100u);
  assert(persistent_fault_log_enqueue(&log, &failed));
  flash.status_error_once = 1u;
  persistent_fault_log_process(&log, 100u);
  persistent_fault_log_process(&log, 101u);
  assert(log.flash_operation == 0u);
  assert(log.flash_error_count == 1u);
  assert(log.dropped_event_count == 1u);
  assert(log.queue_count == 0u);

  recovered = make_event(89u, 200u);
  assert(persistent_fault_log_enqueue(&log, &recovered));
  run_until_idle(&log, 200u);
  assert(persistent_fault_log_query(&log, 0u, &record));
  assert(record.event_code == 89u);
}

static void test_async_erase_completion(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;

  fake_flash_init(&flash);
  memset(flash.bytes, 0x3cu, sizeof(flash.bytes));
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  assert(log.erase_pending_mask == 0x07u);
  flash.status_busy_polls = 2u;

  persistent_fault_log_process(&log, 0u);
  assert(log.flash_operation != 0u);
  assert(log.erase_pending_mask == 0x07u);
  persistent_fault_log_process(&log, 1u);
  persistent_fault_log_process(&log, 2u);
  assert(log.flash_operation != 0u);
  assert(log.erase_pending_mask == 0x07u);
  persistent_fault_log_process(&log, 3u);
  assert(log.flash_operation == 0u);
  assert(log.erase_pending_mask == 0x06u);

  run_until_idle(&log, 100u);
  assert(log.erase_pending_mask == 0u);
  assert(log.state == PERSISTENT_FAULT_LOG_STATE_READY);
}

static void test_async_erase_error_recovery(void)
{
  fake_flash_t flash;
  persistent_fault_log_t log;
  persistent_fault_log_config_t config;

  fake_flash_init(&flash);
  memset(flash.bytes, 0x69u, sizeof(flash.bytes));
  config = make_config(&flash);
  assert(persistent_fault_log_init(&log, &config));
  assert(log.erase_pending_mask == 0x07u);
  flash.status_error_once = 1u;

  persistent_fault_log_process(&log, 0u);
  assert(log.flash_operation != 0u);
  persistent_fault_log_process(&log, 1u);
  assert(log.flash_operation == 0u);
  assert(log.flash_error_count == 1u);
  assert(log.erase_pending_mask == 0x07u);
  assert(log.state == PERSISTENT_FAULT_LOG_STATE_DEGRADED);

  run_until_idle(&log, 100u);
  assert(log.erase_pending_mask == 0u);
  assert(log.state == PERSISTENT_FAULT_LOG_STATE_READY);
}

int main(void)
{
  assert(persistent_fault_log_crc32("123456789", 9) == 0xcbf43926u);
  test_basic_persistence();
  test_power_cut_each_program_unit();
  test_rotation_and_query();
  test_index_across_pages_and_restart();
  test_index_skips_torn_slots();
  test_rotation_header_power_cut();
  test_three_valid_pages_recovery();
  test_sequence_wrap();
  test_queue_and_clear();
  test_clear_power_cut();
  test_corruption_recovery();
  test_all_pages_corrupt_recovery();
  test_all_pages_corrupt_power_cut_recovery();
  test_crash_capsule();
  test_async_program_completion();
  test_async_program_error_recovery();
  test_async_erase_completion();
  test_async_erase_error_recovery();
  puts("persistent_fault_log tests passed");
  return 0;
}
