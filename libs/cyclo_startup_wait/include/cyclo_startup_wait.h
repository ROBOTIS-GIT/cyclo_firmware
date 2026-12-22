#ifndef CYCLO_STARTUP_WAIT_H_
#define CYCLO_STARTUP_WAIT_H_

#include <stdbool.h>
#include <stdint.h>

typedef bool (*cyclo_startup_ready_fn)(void *context);
typedef uint32_t (*cyclo_startup_now_fn)(void *context);

typedef enum {
  CYCLO_STARTUP_WAIT_READY = 0,
  CYCLO_STARTUP_WAIT_TIMEOUT,
  CYCLO_STARTUP_WAIT_INVALID,
} cyclo_startup_wait_result_t;

typedef struct {
  cyclo_startup_ready_fn ready;
  void *ready_context;
  cyclo_startup_now_fn now;
  void *now_context;
  uint32_t timeout_ticks;
  uint32_t max_polls;
} cyclo_startup_wait_config_t;

cyclo_startup_wait_result_t cyclo_startup_wait_until(
    const cyclo_startup_wait_config_t *config);

#endif
