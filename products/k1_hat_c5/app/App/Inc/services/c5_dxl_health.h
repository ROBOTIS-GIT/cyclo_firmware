#ifndef K1_HAT_C5_DXL_HEALTH_H
#define K1_HAT_C5_DXL_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C5_DXL_HEALTH_ERROR_THRESHOLD 3u
#define C5_DXL_HEALTH_ERROR_WINDOW_MS 1000u
#define C5_DXL_HEALTH_RECOVERY_PACKETS 3u

/* Start zeroed. Only an accepted master request can restore activity. */
typedef struct {
  uint32_t last_request_ms;
  uint32_t age_ms;
  uint8_t seen;
  uint8_t active;
} c5_dxl_master_t;

static inline void c5_dxl_master_request(c5_dxl_master_t *master, uint32_t now_ms)
{
  master->last_request_ms = now_ms;
  master->age_ms = 0u;
  master->seen = 1u;
  master->active = 1u;
}

static inline uint32_t c5_dxl_master_age_ms(c5_dxl_master_t *master,
                                            uint32_t now_ms)
{
  if (master->seen == 0u) {
    return UINT32_MAX;
  }

  /* A full tick wrap without a new packet must never make it look newer. */
  const uint32_t elapsed = now_ms - master->last_request_ms;
  if (elapsed > master->age_ms) {
    master->age_ms = elapsed;
  }
  return master->age_ms;
}

typedef struct {
  uint32_t rx_packet_count;
  uint32_t rx_error_count;
  uint32_t tx_abort_count;
  uint32_t tx_patch_error_count;
  uint32_t rx_overflow_count;
} c5_dxl_health_sample_t;

typedef struct {
  c5_dxl_health_sample_t previous;
  uint32_t error_window_started_ms;
  uint16_t error_count;
  uint16_t recovery_packet_count;
  uint8_t initialized;
  uint8_t fault_active;
} c5_dxl_health_t;

void c5_dxl_health_init(c5_dxl_health_t *health);
void c5_dxl_health_update(c5_dxl_health_t *health,
                          const c5_dxl_health_sample_t *sample,
                          uint32_t now_ms);
bool c5_dxl_health_fault_active(const c5_dxl_health_t *health);

#ifdef __cplusplus
}
#endif

#endif
