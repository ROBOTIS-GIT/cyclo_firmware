#ifndef CYCLO_RUNTIME_H_
#define CYCLO_RUNTIME_H_

#include <stdbool.h>
#include <stdint.h>

#include "cyclo_deferred_notify.h"
#include "cyclo_dxl_device.h"
#include "cyclo_dxl_timing_profile.h"
#include "dxl_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  dxl_slave_t *slave;
  uint16_t (*process_dxl)(void *user);
  uint16_t (*process_background_dxl)(void *user);
  void (*begin_dxl_budget)(uint16_t byte_budget, void *user);
  bool (*has_pending_dxl)(void *user);
  bool (*has_pending_background_dxl)(void *user);
  bool (*should_yield)(void *user);
  void (*service_slice)(void *user);
  uint32_t (*cycle_now)(void *user);
  void (*observe_background_cycles)(uint32_t cycles, void *user);
  uint16_t process_byte_budget;
  uint16_t normal_status_build_byte_budget;
  uint32_t normal_status_build_cycle_budget;
  uint8_t idle_drain_iterations;
  uint8_t service_drain_iterations;
  void *user;
  uint16_t normal_status_crc_byte_budget;
} cyclo_runtime_config_t;

typedef struct {
  cyclo_runtime_config_t cfg;
  uint8_t initialized;
} cyclo_runtime_t;

typedef struct {
  dxl_slave_t *slave;
  uint16_t (*rx_pending)(void *user);
  void (*begin_dxl_budget)(uint16_t byte_budget, void *user);
  uint32_t (*cycle_now)(void *user);
  bool (*should_yield)(void *user);
  uint16_t process_byte_budget;
  uint16_t process_chunk_byte_budget;
  uint32_t process_cycle_budget;
  uint16_t fast_packet_max;
  cyclo_runtime_dxl_process_order_t order;
  void *user;
} cyclo_runtime_dxl_fast_config_t;

typedef struct {
  uint16_t pending_before;
  uint16_t pending_after;
  uint16_t generic_processed;
  dxl_fast_result_t fast_result;
  uint8_t fast_attempted;
  uint8_t generic_attempted;
  uint8_t held_for_fast_packet;
  uint8_t budget_exhausted;
  uint8_t yielded;
  uint8_t chunk_count;
} cyclo_runtime_dxl_fast_result_t;

typedef void (*cyclo_runtime_dxl_streaming_observer_t)(
    dxl_dispatch_context_t context,
    uint16_t processed,
    const cyclo_runtime_dxl_fast_result_t *result,
    void *user);

typedef struct {
  dxl_slave_t *slave;
  const cyclo_dxl_runtime_profile_t *profile;
  uint16_t (*rx_pending)(void *user);
  void (*begin_dxl_budget)(uint16_t byte_budget, void *user);
  uint32_t (*cycle_now)(void *user);
  bool (*should_yield)(void *user);
  cyclo_runtime_dxl_streaming_observer_t observe;
  void *user;
} cyclo_runtime_dxl_streaming_service_t;

typedef struct {
  uint8_t iterations;
  uint8_t processed_any;
  uint8_t yielded;
  uint8_t pending_status_progressed;
  uint8_t pending_status_still_active;
  uint8_t pending_status_budget_exhausted;
  uint8_t deferred_instruction_processed;
  uint8_t side_effect_processed;
  uint8_t deferred_response_progressed;
  uint8_t deferred_response_still_active;
  uint16_t deferred_response_rx_processed;
  uint16_t background_rx_processed;
} cyclo_runtime_dxl_background_result_t;

typedef void (*cyclo_runtime_deferred_notify_cb_t)(uint16_t address,
                                                   uint16_t length,
                                                   void *user);

typedef struct {
  cyclo_runtime_t *runtime;
  cyclo_deferred_notify_t *deferred_notify;
  cyclo_runtime_deferred_notify_cb_t notify;
  cyclo_dxl_device_t *device;
  bool (*should_yield)(void *user);
  void *user;
} cyclo_runtime_slow_service_config_t;

typedef struct {
  cyclo_runtime_dxl_streaming_service_t *streaming_service;
  cyclo_runtime_t *runtime;
  cyclo_runtime_slow_service_config_t *slow_service;
  dxl_slave_t *slave;
  const cyclo_dxl_runtime_profile_t *profile;
  uint16_t (*rx_pending)(void *user);
  void (*begin_dxl_budget)(uint16_t byte_budget, void *user);
  uint32_t (*cycle_now)(void *user);
  bool (*should_yield)(void *user);
  cyclo_runtime_dxl_streaming_observer_t observe_streaming;
  void (*observe_background_cycles)(uint32_t cycles, void *user);
  cyclo_deferred_notify_t *deferred_notify;
  cyclo_runtime_deferred_notify_cb_t notify;
  cyclo_dxl_device_t *device;
  void *user;
} cyclo_runtime_dxl_stack_config_t;

typedef struct {
  cyclo_runtime_dxl_background_result_t background;
  uint8_t processed_any;
  uint8_t yielded;
  uint8_t background_processed;
  uint8_t deferred_notify_processed;
  uint8_t device_pending_checked;
} cyclo_runtime_slow_service_result_t;

typedef enum {
  CYCLO_RUNTIME_REALTIME_DRAIN_PRE_DXL = 0,
  CYCLO_RUNTIME_REALTIME_DRAIN_URGENT_STATUS,
  CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL,
  CYCLO_RUNTIME_REALTIME_DRAIN_BACKGROUND_STATUS,
  CYCLO_RUNTIME_REALTIME_DRAIN_SLOW,
} cyclo_runtime_realtime_drain_phase_t;

typedef struct {
  bool (*dxl_realtime_pending)(void *user);
  bool (*dxl_response_pending)(void *user);
  bool (*realtime_work_ready)(void *user);
  uint16_t (*process_dxl_realtime)(bool realtime_ready_before, void *user);
  void (*process_dxl_response_slice)(void *user);
  void (*drain_realtime_work)(cyclo_runtime_realtime_drain_phase_t phase,
                              void *user);
  void (*service_housekeeping)(void *user);
  void (*process_slow_service)(void *user);
  void *user;
} cyclo_runtime_realtime_loop_config_t;

typedef struct {
  uint16_t dxl_realtime_processed;
  uint8_t pre_dxl_drain;
  uint8_t urgent_status_drain;
  uint8_t post_dxl_drain;
  uint8_t background_status_drain;
  uint8_t slow_drain;
  uint8_t response_slice_processed;
  uint8_t slow_service_processed;
  uint8_t housekeeping_runs;
  uint8_t yielded;
} cyclo_runtime_realtime_loop_result_t;

typedef struct {
  bool (*work_ready)(void *user);
  bool (*run_once)(void *user);
  bool (*stop_requested)(void *user);
  void *user;
} cyclo_runtime_realtime_drain_config_t;

typedef struct {
  bool (*work_ready)(void *user);
  bool (*run_once)(void *user);
  bool (*preempt_requested)(void *user);
  uint8_t max_iterations;
  uint8_t preempt_max_iterations;
  void *user;
} cyclo_runtime_realtime_work_service_t;

typedef struct {
  cyclo_runtime_realtime_work_service_t *work_service;
  cyclo_runtime_realtime_loop_config_t *loop_config;
  bool (*work_ready)(void *user);
  bool (*run_once)(void *user);
  bool (*preempt_requested)(void *user);
  uint8_t max_iterations;
  uint8_t preempt_max_iterations;
  void *work_user;
  bool (*dxl_realtime_pending)(void *user);
  bool (*dxl_response_pending)(void *user);
  bool (*realtime_work_ready)(void *user);
  uint16_t (*process_dxl_realtime)(bool realtime_ready_before, void *user);
  void (*process_dxl_response_slice)(void *user);
  void (*drain_realtime_work)(cyclo_runtime_realtime_drain_phase_t phase,
                              void *user);
  void (*service_housekeeping)(void *user);
  void (*process_slow_service)(void *user);
  void *loop_user;
} cyclo_runtime_realtime_stack_config_t;

typedef struct {
  uint8_t iterations;
  uint8_t ran;
  uint8_t stopped;
  uint8_t no_work;
  uint8_t run_returned_false;
} cyclo_runtime_realtime_drain_result_t;

bool cyclo_runtime_init(cyclo_runtime_t *runtime,
                        const cyclo_runtime_config_t *config);
void cyclo_runtime_apply_defaults(cyclo_runtime_config_t *config);
void cyclo_runtime_apply_timing_profile(
    cyclo_runtime_config_t *config,
    const cyclo_dxl_timing_profile_t *profile);
void cyclo_runtime_apply_dxl_runtime_profile(
    cyclo_runtime_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile);
bool cyclo_runtime_apply_dxl_slave_profile(
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile);
void cyclo_runtime_dxl_streaming_service_init(
    cyclo_runtime_dxl_streaming_service_t *service,
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile,
    uint16_t (*rx_pending)(void *user),
    void (*begin_dxl_budget)(uint16_t byte_budget, void *user),
    uint32_t (*cycle_now)(void *user),
    bool (*should_yield)(void *user),
    cyclo_runtime_dxl_streaming_observer_t observe,
    void *user);
void cyclo_runtime_config_init_dxl_streaming_service(
    cyclo_runtime_config_t *config,
    cyclo_runtime_dxl_streaming_service_t *service);
bool cyclo_runtime_process_dxl_once(cyclo_runtime_t *runtime);
uint16_t cyclo_runtime_drain_dxl(cyclo_runtime_t *runtime,
                                 uint8_t max_iterations);
uint16_t cyclo_runtime_drain_dxl_idle(cyclo_runtime_t *runtime);
uint16_t cyclo_runtime_drain_dxl_service(cyclo_runtime_t *runtime);
uint8_t cyclo_runtime_process_dxl_background(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result);
/*
 * Advance only response-ordered work already owned by the protocol engine.
 * Raw/new RX remains buffered. This is the response fence used before an
 * acknowledged control-table write is committed in foreground context.
 */
uint8_t cyclo_runtime_process_dxl_response_work(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result);
bool cyclo_runtime_process_ready_side_effect(cyclo_runtime_t *runtime);
bool cyclo_runtime_has_dxl_response_work(const cyclo_runtime_t *runtime);
bool cyclo_runtime_has_dxl_realtime_work(const cyclo_runtime_t *runtime,
                                         bool irq_event_pending);
void cyclo_runtime_slow_service_config_init(
    cyclo_runtime_slow_service_config_t *config,
    cyclo_runtime_t *runtime,
    cyclo_deferred_notify_t *deferred_notify,
    cyclo_runtime_deferred_notify_cb_t notify,
    cyclo_dxl_device_t *device,
    bool (*should_yield)(void *user),
    void *user);
void cyclo_runtime_dxl_stack_config_init(
    cyclo_runtime_dxl_stack_config_t *config,
    cyclo_runtime_dxl_streaming_service_t *streaming_service,
    cyclo_runtime_t *runtime,
    cyclo_runtime_slow_service_config_t *slow_service,
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile,
    uint16_t (*rx_pending)(void *user),
    void (*begin_dxl_budget)(uint16_t byte_budget, void *user),
    uint32_t (*cycle_now)(void *user),
    bool (*should_yield)(void *user),
    cyclo_runtime_dxl_streaming_observer_t observe_streaming,
    void (*observe_background_cycles)(uint32_t cycles, void *user),
    cyclo_deferred_notify_t *deferred_notify,
    cyclo_runtime_deferred_notify_cb_t notify,
    cyclo_dxl_device_t *device,
    void *user);
bool cyclo_runtime_dxl_stack_init(
    const cyclo_runtime_dxl_stack_config_t *config);
uint8_t cyclo_runtime_process_slow_service(
    const cyclo_runtime_slow_service_config_t *config,
    cyclo_runtime_slow_service_result_t *result);
/*
 * Execute one control transaction without dispatching newer RX. The caller
 * must sample its physical-TX fence and pass it explicitly; runtime-owned
 * response work is checked again inside the helper. Earlier device follow-up
 * retains ordering priority; otherwise one deferred notification is consumed,
 * followed by its single defer step.
 */
uint8_t cyclo_runtime_process_committed_control(
    const cyclo_runtime_slow_service_config_t *config,
    bool response_and_tx_fence_clear,
    cyclo_runtime_slow_service_result_t *result);
void cyclo_runtime_process_idle(cyclo_runtime_t *runtime);
void cyclo_runtime_dxl_fast_apply_timing_profile(
    cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_timing_profile_t *profile);
void cyclo_runtime_dxl_fast_apply_runtime_profile(
    cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile);
uint16_t cyclo_runtime_process_dxl_fast_guarded(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result);
uint16_t cyclo_runtime_process_dxl_streaming_guarded(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result);
uint16_t cyclo_runtime_process_dxl_streaming_with_context(
    const cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile,
    dxl_dispatch_context_t context,
    cyclo_runtime_dxl_fast_result_t *result);
uint16_t cyclo_runtime_dxl_streaming_service_process(
    const cyclo_runtime_dxl_streaming_service_t *service,
    dxl_dispatch_context_t context,
    cyclo_runtime_dxl_fast_result_t *result);
uint16_t cyclo_runtime_dxl_streaming_service_process_realtime(void *user);
uint16_t cyclo_runtime_dxl_streaming_service_process_background(void *user);
bool cyclo_runtime_dxl_streaming_service_has_pending(void *user);
void cyclo_runtime_realtime_loop_config_init(
    cyclo_runtime_realtime_loop_config_t *config,
    bool (*dxl_realtime_pending)(void *user),
    bool (*dxl_response_pending)(void *user),
    bool (*realtime_work_ready)(void *user),
    uint16_t (*process_dxl_realtime)(bool realtime_ready_before, void *user),
    void (*process_dxl_response_slice)(void *user),
    void (*drain_realtime_work)(cyclo_runtime_realtime_drain_phase_t phase,
                                void *user),
    void (*service_housekeeping)(void *user),
    void (*process_slow_service)(void *user),
    void *user);
void cyclo_runtime_process_realtime_loop_once(
    const cyclo_runtime_realtime_loop_config_t *config,
    cyclo_runtime_realtime_loop_result_t *result);
void cyclo_runtime_realtime_work_service_init(
    cyclo_runtime_realtime_work_service_t *service,
    bool (*work_ready)(void *user),
    bool (*run_once)(void *user),
    bool (*preempt_requested)(void *user),
    uint8_t max_iterations,
    uint8_t preempt_max_iterations,
    void *user);
void cyclo_runtime_realtime_stack_config_init(
    cyclo_runtime_realtime_stack_config_t *config,
    cyclo_runtime_realtime_work_service_t *work_service,
    cyclo_runtime_realtime_loop_config_t *loop_config,
    bool (*work_ready)(void *user),
    bool (*run_once)(void *user),
    bool (*preempt_requested)(void *user),
    uint8_t max_iterations,
    uint8_t preempt_max_iterations,
    void *work_user,
    bool (*dxl_realtime_pending)(void *user),
    bool (*dxl_response_pending)(void *user),
    bool (*realtime_work_ready)(void *user),
    uint16_t (*process_dxl_realtime)(bool realtime_ready_before, void *user),
    void (*process_dxl_response_slice)(void *user),
    void (*drain_realtime_work)(cyclo_runtime_realtime_drain_phase_t phase,
                                void *user),
    void (*service_housekeeping)(void *user),
    void (*process_slow_service)(void *user),
    void *loop_user);
bool cyclo_runtime_realtime_stack_init(
    const cyclo_runtime_realtime_stack_config_t *config);
uint8_t cyclo_runtime_drain_realtime_work_service(
    const cyclo_runtime_realtime_work_service_t *service,
    cyclo_runtime_realtime_drain_result_t *result);
uint8_t cyclo_runtime_drain_realtime_work_limited(
    const cyclo_runtime_realtime_drain_config_t *config,
    uint8_t max_iterations,
    bool stop_between_iterations,
    cyclo_runtime_realtime_drain_result_t *result);

#ifdef __cplusplus
}
#endif

#endif
