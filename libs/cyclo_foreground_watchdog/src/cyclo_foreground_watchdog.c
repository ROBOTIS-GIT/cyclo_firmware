#include "cyclo_foreground_watchdog.h"

#include <stddef.h>
#include <string.h>

void cyclo_foreground_watchdog_init(cyclo_foreground_watchdog_t *watchdog)
{
  if (watchdog != NULL) {
    memset(watchdog, 0, sizeof(*watchdog));
  }
}

bool cyclo_foreground_watchdog_begin(cyclo_foreground_watchdog_t *watchdog,
                                     uint32_t required_mask)
{
  if (watchdog == NULL || required_mask == 0u) {
    return false;
  }

  if (watchdog->cycle_open) {
    watchdog->last_missing_mask =
        watchdog->required_mask & ~watchdog->completed_mask;
    watchdog->rejected_cycles++;
  }

  watchdog->required_mask = required_mask;
  watchdog->completed_mask = 0u;
  watchdog->cycle_open = true;
  return true;
}

void cyclo_foreground_watchdog_heartbeat(
    cyclo_foreground_watchdog_t *watchdog, uint32_t service_mask)
{
  if (watchdog == NULL || !watchdog->cycle_open) {
    return;
  }
  watchdog->completed_mask |= service_mask & watchdog->required_mask;
}

bool cyclo_foreground_watchdog_complete(
    cyclo_foreground_watchdog_t *watchdog)
{
  uint32_t missing;

  if (watchdog == NULL || !watchdog->cycle_open) {
    return false;
  }

  missing = watchdog->required_mask & ~watchdog->completed_mask;
  watchdog->cycle_open = false;
  watchdog->last_missing_mask = missing;
  if (missing != 0u) {
    watchdog->rejected_cycles++;
    return false;
  }

  watchdog->completed_cycles++;
  return true;
}
