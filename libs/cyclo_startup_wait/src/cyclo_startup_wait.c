#include "cyclo_startup_wait.h"

#include <stddef.h>

cyclo_startup_wait_result_t cyclo_startup_wait_until(
    const cyclo_startup_wait_config_t *config)
{
  uint32_t started;

  if (config == NULL || config->ready == NULL || config->now == NULL ||
      config->timeout_ticks == 0u || config->max_polls == 0u) {
    return CYCLO_STARTUP_WAIT_INVALID;
  }

  started = config->now(config->now_context);
  for (uint32_t polls = 0u; polls < config->max_polls; polls++) {
    if (config->ready(config->ready_context)) {
      return CYCLO_STARTUP_WAIT_READY;
    }
    if ((uint32_t)(config->now(config->now_context) - started) >=
        config->timeout_ticks) {
      return CYCLO_STARTUP_WAIT_TIMEOUT;
    }
  }

  return CYCLO_STARTUP_WAIT_TIMEOUT;
}
