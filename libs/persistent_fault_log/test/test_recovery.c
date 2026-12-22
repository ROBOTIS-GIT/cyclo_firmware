#include "persistent_fault_log.h"
#include "persistent_fault_log_recovery.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash_bytes[24u * 1024u];
static persistent_fault_log_read_guard_t guard;
static uintptr_t bad_address;
static unsigned ecc_interrupts;

static bool read_flash(uintptr_t address, void *data, uint32_t length, void *user)
{
  (void)user;
  if (!persistent_fault_log_read_begin(&guard, address, length)) return false;
  if (bad_address >= address && bad_address < address + length) {
    assert(persistent_fault_log_read_ecc(&guard, bad_address));
    ++ecc_interrupts;
  }
  memcpy(data, (const void *)address, length);
  return persistent_fault_log_read_end(&guard);
}
static bool program_flash(uintptr_t address, const void *data, uint32_t length, void *user)
{
  (void)user;
  uint8_t *dst = (uint8_t *)address;
  const uint8_t *src = data;
  for (uint32_t i = 0; i < length; ++i) dst[i] &= src[i];
  return true;
}
static bool erase_flash(uintptr_t address, uint32_t length, void *user)
{
  (void)user;
  memset((void *)address, 255, length);
  if (bad_address >= address && bad_address < address + length) bad_address = 0;
  persistent_fault_log_read_erased(&guard, address, length);
  return true;
}
static persistent_fault_log_flash_status_t status_flash(void *user)
{ (void)user; return PERSISTENT_FAULT_LOG_FLASH_COMPLETE; }
static void reset_flash(void)
{
  memset(flash_bytes, 255, sizeof(flash_bytes));
  memset(&guard, 0, sizeof(guard));
  guard.base = (uintptr_t)flash_bytes;
  guard.size = sizeof(flash_bytes);
  ecc_interrupts = 0;
  bad_address = 0;
}
static persistent_fault_log_config_t config(void)
{
  const persistent_fault_log_config_t c = {
    .area_base = (uintptr_t)flash_bytes, .page_size = 8192, .page_count = 3,
    .program_unit = 16, .read = read_flash, .program = program_flash,
    .erase = erase_flash, .flash_status = status_flash,
  };
  return c;
}
static void test_guard_boundaries(void)
{
  reset_flash();
  const uintptr_t base = guard.base;
  assert(!persistent_fault_log_read_ecc(&guard, base));
  assert(!persistent_fault_log_read_begin(&guard, base - 1, 16));
  assert(!persistent_fault_log_read_begin(&guard, UINTPTR_MAX - 7, 16));
  assert(persistent_fault_log_read_begin(&guard, base + 20, 4));
  assert(!persistent_fault_log_read_begin(&guard, base, 16));
  assert(!persistent_fault_log_read_ecc(&guard, base + 64));
  assert(persistent_fault_log_read_ecc(&guard, base + 16));
  assert(!persistent_fault_log_read_end(&guard));
  assert(!persistent_fault_log_read_begin(&guard, base, 64));
  assert(persistent_fault_log_read_begin(&guard, base + 64, 64));
  assert(persistent_fault_log_read_end(&guard));
  persistent_fault_log_read_erased(&guard, base, 8192);
  assert(persistent_fault_log_read_begin(&guard, base, 64));
  assert(persistent_fault_log_read_end(&guard));
}
static void test_journal_ecc_boot_recovery(void)
{
  reset_flash();
  persistent_fault_log_t log;
  persistent_fault_log_config_t c = config();
  bad_address = guard.base;
  assert(persistent_fault_log_init(&log, &c));
  assert(ecc_interrupts == 1 && log.flash_error_count > 0);
  const persistent_fault_log_event_t event = { .severity = 3, .source = 1, .event_code = 10 };
  assert(persistent_fault_log_enqueue(&log, &event));
  for (unsigned i = 0; i < 100; ++i) persistent_fault_log_process(&log, i);
  persistent_fault_log_record_t record;
  assert(persistent_fault_log_query(&log, 0, &record));
  assert(record.event_code == 10 && ecc_interrupts == 1);
  assert(bad_address == 0);
  assert(persistent_fault_log_init(&log, &c));
  assert(persistent_fault_log_query(&log, 0, &record));
}
static void test_bad_record_preserves_other_records(void)
{
  reset_flash();
  persistent_fault_log_t log;
  persistent_fault_log_config_t c = config();
  assert(persistent_fault_log_init(&log, &c));
  for (unsigned n = 1; n <= 3; ++n) {
    const persistent_fault_log_event_t event = { .severity = 4, .source = 1, .event_code = (uint16_t)n };
    assert(persistent_fault_log_enqueue(&log, &event));
    for (unsigned i = 0; i < 20; ++i) persistent_fault_log_process(&log, i);
  }
  bad_address = c.area_base + log.active_page * c.page_size + 64u * 2u;
  assert(persistent_fault_log_init(&log, &c));
  persistent_fault_log_record_t record;
  assert(!persistent_fault_log_query(&log, 2, &record));
  assert(persistent_fault_log_query(&log, 1, &record));
  assert(persistent_fault_log_query(&log, 3, &record));
  assert(ecc_interrupts == 1);
}
static void test_exception_frames(void)
{
  uint32_t words[26] = {0};
  words[5] = 0x08020101; words[6] = 0x08020201; words[7] = 1u << 24;
  const uintptr_t start = (uintptr_t)words, end = start + sizeof(words);
  persistent_fault_log_exception_frame_t frame;
  assert(persistent_fault_log_exception_frame_read(&frame, start, 0xfffffff9u, 0, start, end));
  assert(frame.pc == words[6] && frame.lr == words[5]);
  assert(persistent_fault_log_exception_frame_read(&frame, start, 0xffffffe9u, 0, start, end));
  assert(!persistent_fault_log_exception_frame_read(&frame, start - 4, 0xfffffff9u, 0, start, end));
  assert(!persistent_fault_log_exception_frame_read(&frame, end - 16, 0xfffffff9u, 0, start, end));
  assert(!persistent_fault_log_exception_frame_read(&frame, start + 1, 0xfffffff9u, 0, start, end));
  assert(!persistent_fault_log_exception_frame_read(&frame, 1, 0xfffffff9u, PFL_CFSR_BAD_STACK, start, end));
  assert(frame.pc == UINT32_MAX && frame.lr == UINT32_MAX && frame.xpsr == UINT32_MAX);
  assert(!persistent_fault_log_exception_frame_read(&frame, start, 0, 0, start, end));
  words[7] = 0;
  assert(!persistent_fault_log_exception_frame_read(&frame, start, 0xfffffff9u, 0, start, end));
}
int main(void)
{
  test_guard_boundaries();
  test_journal_ecc_boot_recovery();
  test_bad_record_preserves_other_records();
  test_exception_frames();
  puts("Fault recovery: guarded ECC, journal boot/erase, record preservation and invalid stack tests passed");
  return 0;
}
