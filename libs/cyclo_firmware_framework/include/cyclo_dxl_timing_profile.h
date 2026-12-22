#ifndef CYCLO_DXL_TIMING_PROFILE_H_
#define CYCLO_DXL_TIMING_PROFILE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  CYCLO_RUNTIME_DXL_FAST_FIRST = 0,
  CYCLO_RUNTIME_DXL_GENERIC_FIRST = 1,
} cyclo_runtime_dxl_process_order_t;

typedef struct {
  uint16_t process_byte_budget;
  uint16_t fast_packet_max;
  uint8_t idle_drain_iterations;
  uint8_t service_drain_iterations;
  cyclo_runtime_dxl_process_order_t process_order;
} cyclo_dxl_timing_profile_t;

#define CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION 2u
#define CYCLO_DXL_RUNTIME_PROFILE_DEFER_PERSIST_UNTIL_IDLE 0x01u

typedef enum {
  CYCLO_DXL_DEFERRED_RESPONSE_SNOOP = 0,
  CYCLO_DXL_DEFERRED_RESPONSE_TIMED_SLOT = 1,
} cyclo_dxl_deferred_response_policy_t;

typedef enum {
  CYCLO_DXL_DIAGNOSTICS_LEVEL_NONE = 0,
  CYCLO_DXL_DIAGNOSTICS_LEVEL_BASIC = 1,
  CYCLO_DXL_DIAGNOSTICS_LEVEL_TIMING = 2,
  CYCLO_DXL_DIAGNOSTICS_LEVEL_FULL = 3,
} cyclo_dxl_diagnostics_level_t;

typedef struct {
  uint16_t schema_version;
  uint16_t profile_id;
  cyclo_dxl_timing_profile_t timing;
  uint16_t normal_status_build_byte_budget;
  uint32_t normal_status_build_cycle_budget;
  uint16_t streaming_process_chunk_byte_budget;
  uint32_t streaming_process_cycle_budget;
  uint8_t realtime_drain_iterations;
  uint16_t default_return_delay_us;
  uint32_t reset_guard_us;
  uint32_t persist_idle_ms;
  uint32_t persist_max_pending_ms;
  uint8_t persist_flags;
  cyclo_dxl_deferred_response_policy_t deferred_response_policy;
  uint32_t deferred_slot_us;
  cyclo_dxl_diagnostics_level_t diagnostics_level;
  uint16_t normal_status_crc_byte_budget;
} cyclo_dxl_runtime_profile_t;

#ifdef __cplusplus
}
#endif

#endif
