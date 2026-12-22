#include "cyclo_startup_wait.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
  uint32_t now;
  uint32_t ready_at;
  uint32_t ready_calls;
  bool advance_time;
} fake_clock_t;

static bool fake_ready(void *context)
{
  fake_clock_t *clock = context;
  clock->ready_calls++;
  return clock->ready_calls >= clock->ready_at;
}

static uint32_t fake_now(void *context)
{
  fake_clock_t *clock = context;
  uint32_t now = clock->now;
  if (clock->advance_time) {
    clock->now++;
  }
  return now;
}

static cyclo_startup_wait_config_t make_config(fake_clock_t *clock)
{
  cyclo_startup_wait_config_t config = {
      .ready = fake_ready,
      .ready_context = clock,
      .now = fake_now,
      .now_context = clock,
      .timeout_ticks = 10u,
      .max_polls = 100u,
  };
  return config;
}

static void test_ready_immediately(void)
{
  fake_clock_t clock = {.ready_at = 1u, .advance_time = true};
  cyclo_startup_wait_config_t config = make_config(&clock);
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_READY);
  assert(clock.ready_calls == 1u);
}

static void test_ready_before_deadline(void)
{
  fake_clock_t clock = {.ready_at = 5u, .advance_time = true};
  cyclo_startup_wait_config_t config = make_config(&clock);
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_READY);
  assert(clock.ready_calls == 5u);
}

static void test_tick_timeout(void)
{
  fake_clock_t clock = {.ready_at = UINT32_MAX, .advance_time = true};
  cyclo_startup_wait_config_t config = make_config(&clock);
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_TIMEOUT);
  assert(clock.ready_calls < config.max_polls);
}

static void test_poll_limit_when_clock_stalls(void)
{
  fake_clock_t clock = {.ready_at = UINT32_MAX, .advance_time = false};
  cyclo_startup_wait_config_t config = make_config(&clock);
  config.max_polls = 7u;
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_TIMEOUT);
  assert(clock.ready_calls == 7u);
}

static void test_tick_wrap(void)
{
  fake_clock_t clock = {
      .now = UINT32_MAX - 2u,
      .ready_at = 6u,
      .advance_time = true,
  };
  cyclo_startup_wait_config_t config = make_config(&clock);
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_READY);
}

static void test_invalid_config(void)
{
  fake_clock_t clock = {.ready_at = 1u, .advance_time = true};
  cyclo_startup_wait_config_t config = make_config(&clock);
  assert(cyclo_startup_wait_until(NULL) == CYCLO_STARTUP_WAIT_INVALID);
  config.ready = NULL;
  assert(cyclo_startup_wait_until(&config) == CYCLO_STARTUP_WAIT_INVALID);
}

int main(void)
{
  test_ready_immediately();
  test_ready_before_deadline();
  test_tick_timeout();
  test_poll_limit_when_clock_stalls();
  test_tick_wrap();
  test_invalid_config();
  puts("cyclo_startup_wait tests passed");
  return 0;
}
