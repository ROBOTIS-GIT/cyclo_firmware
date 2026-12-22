#ifndef CYCLO_FOREGROUND_WATCHDOG_H_
#define CYCLO_FOREGROUND_WATCHDOG_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t required_mask;
  uint32_t completed_mask;
  uint32_t completed_cycles;
  uint32_t rejected_cycles;
  uint32_t last_missing_mask;
  bool cycle_open;
} cyclo_foreground_watchdog_t;

void cyclo_foreground_watchdog_init(cyclo_foreground_watchdog_t *watchdog);
bool cyclo_foreground_watchdog_begin(cyclo_foreground_watchdog_t *watchdog,
                                     uint32_t required_mask);
void cyclo_foreground_watchdog_heartbeat(
    cyclo_foreground_watchdog_t *watchdog, uint32_t service_mask);
bool cyclo_foreground_watchdog_complete(
    cyclo_foreground_watchdog_t *watchdog);

#endif
