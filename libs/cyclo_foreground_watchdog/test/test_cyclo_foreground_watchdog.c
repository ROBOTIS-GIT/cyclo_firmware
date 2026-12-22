#include "cyclo_foreground_watchdog.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static void test_complete_cycle_is_accepted(void)
{
  cyclo_foreground_watchdog_t watchdog;
  cyclo_foreground_watchdog_init(&watchdog);
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x07u));
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x01u);
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x06u);
  assert(cyclo_foreground_watchdog_complete(&watchdog));
  assert(watchdog.completed_cycles == 1u);
  assert(watchdog.rejected_cycles == 0u);
  assert(watchdog.last_missing_mask == 0u);
}

static void test_missing_service_rejects_cycle(void)
{
  cyclo_foreground_watchdog_t watchdog;
  cyclo_foreground_watchdog_init(&watchdog);
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x07u));
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x03u);
  assert(!cyclo_foreground_watchdog_complete(&watchdog));
  assert(watchdog.completed_cycles == 0u);
  assert(watchdog.rejected_cycles == 1u);
  assert(watchdog.last_missing_mask == 0x04u);
}

static void test_heartbeats_do_not_leak_between_cycles(void)
{
  cyclo_foreground_watchdog_t watchdog;
  cyclo_foreground_watchdog_init(&watchdog);
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x03u));
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x03u);
  assert(cyclo_foreground_watchdog_complete(&watchdog));
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x03u));
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x01u);
  assert(!cyclo_foreground_watchdog_complete(&watchdog));
  assert(watchdog.last_missing_mask == 0x02u);
}

static void test_restarting_open_cycle_records_failure(void)
{
  cyclo_foreground_watchdog_t watchdog;
  cyclo_foreground_watchdog_init(&watchdog);
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x0fu));
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x03u);
  assert(cyclo_foreground_watchdog_begin(&watchdog, 0x30u));
  assert(watchdog.rejected_cycles == 1u);
  assert(watchdog.last_missing_mask == 0x0cu);
  cyclo_foreground_watchdog_heartbeat(&watchdog, 0x30u);
  assert(cyclo_foreground_watchdog_complete(&watchdog));
}

static void test_invalid_calls_are_safe(void)
{
  cyclo_foreground_watchdog_t watchdog;
  cyclo_foreground_watchdog_init(&watchdog);
  assert(!cyclo_foreground_watchdog_begin(NULL, 1u));
  assert(!cyclo_foreground_watchdog_begin(&watchdog, 0u));
  cyclo_foreground_watchdog_heartbeat(NULL, 1u);
  cyclo_foreground_watchdog_heartbeat(&watchdog, 1u);
  assert(!cyclo_foreground_watchdog_complete(NULL));
  assert(!cyclo_foreground_watchdog_complete(&watchdog));
}

int main(void)
{
  test_complete_cycle_is_accepted();
  test_missing_service_rejects_cycle();
  test_heartbeats_do_not_leak_between_cycles();
  test_restarting_open_cycle_records_failure();
  test_invalid_calls_are_safe();
  puts("cyclo_foreground_watchdog tests passed");
  return 0;
}
