#include "cyclo_runtime.h"

#include <string.h>

#include "cyclo_dxl_device.h"

void cyclo_runtime_apply_defaults(cyclo_runtime_config_t *config)
{
  if (config == NULL) {
    return;
  }
  if (config->process_byte_budget == 0u) {
    config->process_byte_budget = CYCLO_DXL_DEFAULT_PROCESS_BYTE_BUDGET;
  }
  if (config->idle_drain_iterations == 0u) {
    config->idle_drain_iterations = CYCLO_DXL_DEFAULT_IDLE_DRAIN_ITERATIONS;
  }
  if (config->service_drain_iterations == 0u) {
    config->service_drain_iterations = CYCLO_DXL_DEFAULT_SERVICE_DRAIN_ITERATIONS;
  }
}

void cyclo_runtime_apply_timing_profile(
    cyclo_runtime_config_t *config,
    const cyclo_dxl_timing_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  config->process_byte_budget = profile->process_byte_budget;
  config->idle_drain_iterations = profile->idle_drain_iterations;
  config->service_drain_iterations = profile->service_drain_iterations;
}

void cyclo_runtime_apply_dxl_runtime_profile(
    cyclo_runtime_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  cyclo_runtime_apply_timing_profile(config, &profile->timing);
  config->normal_status_build_byte_budget =
      profile->normal_status_build_byte_budget;
  config->normal_status_build_cycle_budget =
      profile->normal_status_build_cycle_budget;
  config->normal_status_crc_byte_budget = profile->normal_status_crc_byte_budget;
}

bool cyclo_runtime_apply_dxl_slave_profile(
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile)
{
  return cyclo_dxl_device_apply_slave_runtime_profile(slave, profile);
}

void cyclo_runtime_dxl_streaming_service_init(
    cyclo_runtime_dxl_streaming_service_t *service,
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile,
    uint16_t (*rx_pending)(void *user),
    void (*begin_dxl_budget)(uint16_t byte_budget, void *user),
    uint32_t (*cycle_now)(void *user),
    bool (*should_yield)(void *user),
    cyclo_runtime_dxl_streaming_observer_t observe,
    void *user)
{
  if (service == NULL) {
    return;
  }

  memset(service, 0, sizeof(*service));
  service->slave = slave;
  service->profile = profile;
  service->rx_pending = rx_pending;
  service->begin_dxl_budget = begin_dxl_budget;
  service->cycle_now = cycle_now;
  service->should_yield = should_yield;
  service->observe = observe;
  service->user = user;
}

void cyclo_runtime_config_init_dxl_streaming_service(
    cyclo_runtime_config_t *config,
    cyclo_runtime_dxl_streaming_service_t *service)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  if (service == NULL) {
    return;
  }

  config->slave = service->slave;
  config->process_dxl = cyclo_runtime_dxl_streaming_service_process_realtime;
  config->process_background_dxl =
      cyclo_runtime_dxl_streaming_service_process_background;
  config->has_pending_dxl = cyclo_runtime_dxl_streaming_service_has_pending;
  config->has_pending_background_dxl =
      cyclo_runtime_dxl_streaming_service_has_pending;
  config->should_yield = service->should_yield;
  config->cycle_now = service->cycle_now;
  config->user = service;
  cyclo_runtime_apply_dxl_runtime_profile(config, service->profile);
}

bool cyclo_runtime_init(cyclo_runtime_t *runtime,
                        const cyclo_runtime_config_t *config)
{
  cyclo_runtime_config_t local;

  if (runtime == NULL || config == NULL || config->slave == NULL) {
    return false;
  }

  local = *config;
  cyclo_runtime_apply_defaults(&local);
  if (local.normal_status_build_byte_budget != 0u) {
    dxl_slave_set_normal_status_build_budget(
        local.slave,
        local.normal_status_build_byte_budget);
  }
  memset(runtime, 0, sizeof(*runtime));
  runtime->cfg = local;
  runtime->initialized = 1u;
  return true;
}

bool cyclo_runtime_process_dxl_once(cyclo_runtime_t *runtime)
{
  uint16_t processed;

  if (runtime == NULL || runtime->initialized == 0u) {
    return false;
  }
  if (runtime->cfg.process_dxl != NULL) {
    processed = runtime->cfg.process_dxl(runtime->cfg.user);
  } else {
    if (runtime->cfg.begin_dxl_budget != NULL) {
      runtime->cfg.begin_dxl_budget(runtime->cfg.process_byte_budget,
                                    runtime->cfg.user);
    }
    processed = dxl_slave_process(runtime->cfg.slave);
  }
  dxl_slave_process_deferred_side_effects(runtime->cfg.slave);
  return processed != 0u;
}

uint16_t cyclo_runtime_drain_dxl(cyclo_runtime_t *runtime,
                                 uint8_t max_iterations)
{
  uint16_t total = 0u;

  if (runtime == NULL || runtime->initialized == 0u || max_iterations == 0u) {
    return 0u;
  }

  for (uint8_t i = 0u; i < max_iterations; i++) {
    const bool pending_before = (runtime->cfg.has_pending_dxl == NULL) ?
                                true :
                                runtime->cfg.has_pending_dxl(runtime->cfg.user);
    const bool processed = cyclo_runtime_process_dxl_once(runtime);

    if (processed) {
      total++;
    }

    if (runtime->cfg.has_pending_dxl != NULL &&
        !runtime->cfg.has_pending_dxl(runtime->cfg.user)) {
      break;
    }

    if (!processed && !pending_before) {
      break;
    }
  }

  dxl_slave_process_deferred_side_effects(runtime->cfg.slave);
  return total;
}

uint16_t cyclo_runtime_drain_dxl_idle(cyclo_runtime_t *runtime)
{
  if (runtime == NULL || runtime->initialized == 0u) {
    return 0u;
  }

  return cyclo_runtime_drain_dxl(runtime, runtime->cfg.idle_drain_iterations);
}

uint16_t cyclo_runtime_drain_dxl_service(cyclo_runtime_t *runtime)
{
  if (runtime == NULL || runtime->initialized == 0u) {
    return 0u;
  }

  return cyclo_runtime_drain_dxl(runtime, runtime->cfg.service_drain_iterations);
}

static bool cyclo_runtime_background_should_yield(
    const cyclo_runtime_t *runtime)
{
  return runtime->cfg.should_yield != NULL &&
         runtime->cfg.should_yield(runtime->cfg.user);
}

static void cyclo_runtime_observe_background_cycles(
    const cyclo_runtime_t *runtime,
    uint32_t start_cycle)
{
  if (runtime->cfg.observe_background_cycles != NULL &&
      runtime->cfg.cycle_now != NULL) {
    runtime->cfg.observe_background_cycles(
        runtime->cfg.cycle_now(runtime->cfg.user) - start_cycle,
        runtime->cfg.user);
  }
}

bool cyclo_runtime_process_ready_side_effect(cyclo_runtime_t *runtime)
{
  if (runtime == NULL || runtime->initialized == 0u ||
      runtime->cfg.slave == NULL ||
      !dxl_slave_side_effect_ready(runtime->cfg.slave)) {
    return false;
  }

  dxl_slave_process_deferred_side_effects(runtime->cfg.slave);
  return true;
}

static bool cyclo_runtime_process_background_rx(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result)
{
  bool has_background = true;
  uint16_t processed;

  if (runtime->cfg.process_background_dxl == NULL) {
    return false;
  }

  if (runtime->cfg.has_pending_background_dxl != NULL) {
    has_background =
        runtime->cfg.has_pending_background_dxl(runtime->cfg.user);
  } else if (runtime->cfg.has_pending_dxl != NULL) {
    has_background = runtime->cfg.has_pending_dxl(runtime->cfg.user);
  }

  if (!has_background) {
    return false;
  }

  processed = runtime->cfg.process_background_dxl(runtime->cfg.user);
  if (processed == 0u) {
    return false;
  }

  result->background_rx_processed =
      (uint16_t)(result->background_rx_processed + processed);
  return true;
}

static bool cyclo_runtime_process_deferred_response(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result)
{
  dxl_slave_t *slave;
  bool pending_before;
  bool pending_after;
  bool status_before;
  bool status_after;
  uint16_t processed;

  if (runtime == NULL || result == NULL ||
      runtime->cfg.slave == NULL) {
    return false;
  }

  slave = runtime->cfg.slave;
  pending_before = dxl_slave_has_deferred_response(slave);
  if (!pending_before) {
    return false;
  }
  status_before = dxl_slave_has_pending_status(slave);
  if (runtime->cfg.begin_dxl_budget != NULL) {
    runtime->cfg.begin_dxl_budget(runtime->cfg.process_byte_budget,
                                  runtime->cfg.user);
  }
  processed = dxl_slave_process_deferred_response_streaming(
      slave, runtime->cfg.process_byte_budget);
  pending_after = dxl_slave_has_deferred_response(slave);
  status_after = dxl_slave_has_pending_status(slave);
  result->deferred_response_rx_processed =
      (uint16_t)(result->deferred_response_rx_processed + processed);
  result->deferred_response_still_active = pending_after ? 1u : 0u;
  if (processed != 0u ||
      pending_before != pending_after ||
      status_before != status_after) {
    result->deferred_response_progressed = 1u;
    return true;
  }
  return false;
}

static uint8_t cyclo_runtime_process_dxl_background_mode(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result,
    bool allow_background_rx)
{
  cyclo_runtime_dxl_background_result_t local_result;
  uint8_t processed_total = 0u;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (runtime == NULL || runtime->initialized == 0u) {
    return 0u;
  }

  for (uint8_t i = 0u; i < runtime->cfg.idle_drain_iterations; i++) {
    uint8_t processed_any = 0u;

    result->iterations++;
    if (cyclo_runtime_process_ready_side_effect(runtime)) {
      result->side_effect_processed = 1u;
      processed_total++;
      break;
    }
    if (processed_total != 0u &&
        cyclo_runtime_background_should_yield(runtime)) {
      result->yielded = 1u;
      break;
    }

    if (dxl_slave_has_pending_status(runtime->cfg.slave)) {
      uint32_t start_cycle = 0u;
      dxl_status_build_budget_t status_budget;

      memset(&status_budget, 0, sizeof(status_budget));
      status_budget.byte_budget = runtime->cfg.normal_status_build_byte_budget;
      status_budget.crc_byte_budget = runtime->cfg.normal_status_crc_byte_budget;
      if (runtime->cfg.cycle_now != NULL &&
          (runtime->cfg.normal_status_build_cycle_budget != 0u ||
           runtime->cfg.observe_background_cycles != NULL)) {
        start_cycle = runtime->cfg.cycle_now(runtime->cfg.user);
      }
      if (runtime->cfg.cycle_now != NULL &&
          runtime->cfg.normal_status_build_cycle_budget != 0u) {
        status_budget.start_cycle = start_cycle;
        status_budget.cycle_budget =
            runtime->cfg.normal_status_build_cycle_budget;
        status_budget.cycle_now = runtime->cfg.cycle_now;
        status_budget.user = runtime->cfg.user;
      }
      if (dxl_slave_process_pending_status_budgeted(runtime->cfg.slave,
                                                    &status_budget)) {
        cyclo_runtime_observe_background_cycles(runtime, start_cycle);
        result->pending_status_progressed = 1u;
        processed_any = 1u;
      }
      if (status_budget.cycle_budget_exhausted != 0u) {
        result->pending_status_budget_exhausted = 1u;
        result->yielded = 1u;
      }
      if (dxl_slave_has_pending_status(runtime->cfg.slave)) {
        result->pending_status_still_active = 1u;
        if (status_budget.cycle_budget_exhausted != 0u) {
          result->yielded = 1u;
        } else if (dxl_slave_has_pending_deferred_status(
                       runtime->cfg.slave)) {
          if (cyclo_runtime_background_should_yield(runtime)) {
            result->yielded = 1u;
          } else if (allow_background_rx) {
            if (cyclo_runtime_process_background_rx(runtime, result)) {
              processed_any = 1u;
            }
          } else if (cyclo_runtime_process_deferred_response(runtime,
                                                              result)) {
            processed_any = 1u;
          }
        }
        processed_total = (uint8_t)(processed_total + processed_any);
        break;
      }
      if (status_budget.cycle_budget_exhausted != 0u) {
        processed_total = (uint8_t)(processed_total + processed_any);
        break;
      }
    }

    if (dxl_slave_has_deferred_response(runtime->cfg.slave)) {
      if (cyclo_runtime_background_should_yield(runtime)) {
        result->yielded = 1u;
      } else if (cyclo_runtime_process_deferred_response(runtime,
                                                          result)) {
        processed_any = 1u;
      }
      processed_total = (uint8_t)(processed_total + processed_any);
      break;
    }

    if (cyclo_runtime_process_ready_side_effect(runtime)) {
      result->side_effect_processed = 1u;
      processed_any = 1u;
      processed_total++;
      break;
    }

    if (processed_total != 0u &&
        cyclo_runtime_background_should_yield(runtime)) {
      result->yielded = 1u;
      break;
    }

    if (dxl_slave_has_deferred_instruction(runtime->cfg.slave)) {
      uint32_t start_cycle = 0u;
      if (runtime->cfg.cycle_now != NULL &&
          runtime->cfg.observe_background_cycles != NULL) {
        start_cycle = runtime->cfg.cycle_now(runtime->cfg.user);
      }
      if (dxl_slave_process_deferred_instruction(runtime->cfg.slave)) {
        cyclo_runtime_observe_background_cycles(runtime, start_cycle);
        result->deferred_instruction_processed = 1u;
        processed_any = 1u;
        processed_total++;
        break;
      }
    }

    if (processed_total != 0u &&
        cyclo_runtime_background_should_yield(runtime)) {
      result->yielded = 1u;
      break;
    }

    if (allow_background_rx &&
        cyclo_runtime_process_background_rx(runtime, result)) {
      processed_any = 1u;
    }

    if (cyclo_runtime_background_should_yield(runtime)) {
      result->yielded = 1u;
      if (processed_any != 0u) {
        processed_total++;
      }
      break;
    }

    if (processed_any == 0u) {
      break;
    }
    processed_total++;
  }

  result->processed_any = processed_total != 0u ? 1u : 0u;
  return processed_total;
}

uint8_t cyclo_runtime_process_dxl_background(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result)
{
  return cyclo_runtime_process_dxl_background_mode(
      runtime, result, true);
}

uint8_t cyclo_runtime_process_dxl_response_work(
    cyclo_runtime_t *runtime,
    cyclo_runtime_dxl_background_result_t *result)
{
  return cyclo_runtime_process_dxl_background_mode(
      runtime, result, false);
}

bool cyclo_runtime_has_dxl_response_work(const cyclo_runtime_t *runtime)
{
  if (runtime == NULL || runtime->initialized == 0u ||
      runtime->cfg.slave == NULL) {
    return false;
  }
  return dxl_slave_has_pending_status(runtime->cfg.slave) ||
         dxl_slave_has_deferred_response(runtime->cfg.slave) ||
         dxl_slave_has_deferred_instruction(runtime->cfg.slave) ||
         dxl_slave_side_effect_ready(runtime->cfg.slave);
}

bool cyclo_runtime_has_dxl_realtime_work(const cyclo_runtime_t *runtime,
                                         bool irq_event_pending)
{
  if (irq_event_pending) {
    return true;
  }
  if (runtime == NULL || runtime->initialized == 0u) {
    return false;
  }
  if (runtime->cfg.has_pending_dxl != NULL &&
      runtime->cfg.has_pending_dxl(runtime->cfg.user)) {
    return true;
  }
  return cyclo_runtime_has_dxl_response_work(runtime);
}

void cyclo_runtime_slow_service_config_init(
    cyclo_runtime_slow_service_config_t *config,
    cyclo_runtime_t *runtime,
    cyclo_deferred_notify_t *deferred_notify,
    cyclo_runtime_deferred_notify_cb_t notify,
    cyclo_dxl_device_t *device,
    bool (*should_yield)(void *user),
    void *user)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->runtime = runtime;
  config->deferred_notify = deferred_notify;
  config->notify = notify;
  config->device = device;
  config->should_yield = should_yield;
  config->user = user;
}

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
    void *user)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->streaming_service = streaming_service;
  config->runtime = runtime;
  config->slow_service = slow_service;
  config->slave = slave;
  config->profile = profile;
  config->rx_pending = rx_pending;
  config->begin_dxl_budget = begin_dxl_budget;
  config->cycle_now = cycle_now;
  config->should_yield = should_yield;
  config->observe_streaming = observe_streaming;
  config->observe_background_cycles = observe_background_cycles;
  config->deferred_notify = deferred_notify;
  config->notify = notify;
  config->device = device;
  config->user = user;
}

bool cyclo_runtime_dxl_stack_init(
    const cyclo_runtime_dxl_stack_config_t *config)
{
  cyclo_runtime_config_t runtime_config;

  if (config == NULL ||
      config->streaming_service == NULL ||
      config->runtime == NULL ||
      config->slow_service == NULL ||
      config->slave == NULL ||
      config->rx_pending == NULL) {
    return false;
  }

  cyclo_runtime_dxl_streaming_service_init(
      config->streaming_service,
      config->slave,
      config->profile,
      config->rx_pending,
      config->begin_dxl_budget,
      config->cycle_now,
      config->should_yield,
      config->observe_streaming,
      config->user);

  cyclo_runtime_config_init_dxl_streaming_service(
      &runtime_config,
      config->streaming_service);
  runtime_config.observe_background_cycles =
      config->observe_background_cycles;
  if (!cyclo_runtime_init(config->runtime, &runtime_config)) {
    return false;
  }

  cyclo_runtime_slow_service_config_init(config->slow_service,
                                         config->runtime,
                                         config->deferred_notify,
                                         config->notify,
                                         config->device,
                                         config->should_yield,
                                         config->user);
  return true;
}

static bool cyclo_runtime_slow_service_should_yield(
    const cyclo_runtime_slow_service_config_t *config)
{
  return config->should_yield != NULL && config->should_yield(config->user);
}

uint8_t cyclo_runtime_process_slow_service(
    const cyclo_runtime_slow_service_config_t *config,
    cyclo_runtime_slow_service_result_t *result)
{
  cyclo_runtime_slow_service_result_t local_result;
  bool notification_processed = false;
  uint8_t processed_any;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (config == NULL) {
    return 0u;
  }

  processed_any = 0u;
  /*
   * Realtime work can become ready between the scheduler's safe-tail check
   * and this service entry. Do not start background DXL or a potentially
   * blocking persistence hook after that race.
   */
  if (cyclo_runtime_slow_service_should_yield(config)) {
    result->yielded = 1u;
    return 0u;
  }

  /*
   * Advance an already-latched configuration change before accepting more
   * background traffic. In particular, once the old-ID status TX is idle,
   * this prevents a stream of requests to the old ID from perpetually
   * starting another TX before the pending ID can be applied.
   */
  if (config->device != NULL) {
    cyclo_dxl_device_process_pending(config->device);
    result->device_pending_checked = 1u;
    processed_any = 1u;
  }

  if (cyclo_runtime_slow_service_should_yield(config)) {
    result->yielded = 1u;
    result->processed_any = processed_any;
    return processed_any;
  }

  if (config->runtime != NULL) {
    uint8_t background_processed =
        cyclo_runtime_process_dxl_background(config->runtime,
                                             &result->background);
    if (background_processed != 0u) {
      result->background_processed = 1u;
      processed_any = 1u;
    }
    if (result->background.yielded != 0u) {
      result->yielded = 1u;
      result->processed_any = processed_any;
      return processed_any;
    }
  }

  if (cyclo_runtime_slow_service_should_yield(config)) {
    result->yielded = 1u;
    result->processed_any = processed_any;
    return processed_any;
  }

  if (config->deferred_notify != NULL && config->notify != NULL) {
    uint16_t address;
    uint16_t length;

    if (cyclo_deferred_notify_take(config->deferred_notify,
                                   &address,
                                   &length)) {
      config->notify(address, length, config->user);
      result->deferred_notify_processed = 1u;
      notification_processed = true;
      processed_any = 1u;
    }
  }

  if (cyclo_runtime_slow_service_should_yield(config)) {
    result->yielded = 1u;
    result->processed_any = processed_any;
    return processed_any;
  }

  /*
   * Give work created by this notification exactly one state-machine step.
   * This preserves post-write defer semantics: the next service opportunity,
   * rather than a second call in this same phase, applies the new ID/baud
   * after the response TX is safely out of the way.
   */
  if (notification_processed && config->device != NULL) {
    cyclo_dxl_device_process_pending(config->device);
    result->device_pending_checked = 1u;
    processed_any = 1u;
  }

  result->processed_any = processed_any;
  return processed_any;
}

uint8_t cyclo_runtime_process_committed_control(
    const cyclo_runtime_slow_service_config_t *config,
    bool response_and_tx_fence_clear,
    cyclo_runtime_slow_service_result_t *result)
{
  cyclo_runtime_slow_service_result_t local_result;
  bool device_pending;
  uint8_t processed_any = 0u;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (config == NULL) {
    return 0u;
  }
  if (!response_and_tx_fence_clear ||
      (config->runtime != NULL &&
       cyclo_runtime_has_dxl_response_work(config->runtime))) {
    result->yielded = 1u;
    return 0u;
  }
  if (cyclo_runtime_slow_service_should_yield(config)) {
    result->yielded = 1u;
    return 0u;
  }

  /*
   * Preserve ordering across adjacent accepted writes. A prior notification's
   * post-response link/configuration follow-up must advance before a newer
   * notification can mutate the same live state.
   */
  device_pending =
      config->device != NULL &&
      cyclo_dxl_device_has_pending_control_work(config->device);
  if (device_pending) {
    cyclo_dxl_device_process_pending(config->device);
    result->device_pending_checked = 1u;
    result->processed_any = 1u;
    return 1u;
  }

  if (config->deferred_notify != NULL &&
      config->notify != NULL) {
    uint16_t address;
    uint16_t length;

    if (cyclo_deferred_notify_take(config->deferred_notify,
                                   &address,
                                   &length)) {
      config->notify(address, length, config->user);
      result->deferred_notify_processed = 1u;
      processed_any = 1u;
    }
  }

  /*
   * Match ordinary slow-service response ordering: consume only the one-step
   * defer created by this notification. Live ID/baud application remains for
   * a later control transaction after the required fairness turn.
   */
  if (processed_any != 0u &&
      config->device != NULL) {
    const bool yield_after_notify =
        cyclo_runtime_slow_service_should_yield(config);

    if (!yield_after_notify) {
      cyclo_dxl_device_process_pending(config->device);
      result->device_pending_checked = 1u;
    } else {
      result->yielded = 1u;
    }
  }

  result->processed_any = processed_any;
  return processed_any;
}

void cyclo_runtime_process_idle(cyclo_runtime_t *runtime)
{
  uint8_t i;

  if (runtime == NULL || runtime->initialized == 0u) {
    return;
  }

  (void)cyclo_runtime_drain_dxl_idle(runtime);

  for (i = 0u; i < runtime->cfg.service_drain_iterations; i++) {
    if (runtime->cfg.service_slice != NULL) {
      runtime->cfg.service_slice(runtime->cfg.user);
    }
  }
}

void cyclo_runtime_dxl_fast_apply_timing_profile(
    cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_timing_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  config->process_byte_budget = profile->process_byte_budget;
  config->fast_packet_max = profile->fast_packet_max;
  config->order = profile->process_order;
}

void cyclo_runtime_dxl_fast_apply_runtime_profile(
    cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  cyclo_runtime_dxl_fast_apply_timing_profile(config, &profile->timing);
  config->process_chunk_byte_budget =
      profile->streaming_process_chunk_byte_budget;
  config->process_cycle_budget =
      profile->streaming_process_cycle_budget;
}

static uint16_t cyclo_runtime_process_dxl_generic(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result)
{
  uint16_t processed;

  if (config->begin_dxl_budget != NULL) {
    config->begin_dxl_budget(config->process_byte_budget, config->user);
  }
  if (result != NULL) {
    result->generic_attempted = 1u;
  }
  processed = dxl_slave_process(config->slave);
  if (result != NULL) {
    result->generic_processed = processed;
  }
  return processed;
}

static uint16_t cyclo_runtime_streaming_chunk_budget(
    const cyclo_runtime_dxl_fast_config_t *config)
{
  if (config->process_chunk_byte_budget != 0u) {
    return config->process_chunk_byte_budget;
  }
  return config->process_byte_budget;
}

static bool cyclo_runtime_cycle_budget_expired(
    const cyclo_runtime_dxl_fast_config_t *config,
    uint32_t start_cycle)
{
  if (config->cycle_now == NULL || config->process_cycle_budget == 0u) {
    return false;
  }
  return (uint32_t)(config->cycle_now(config->user) - start_cycle) >=
         config->process_cycle_budget;
}

static bool cyclo_runtime_should_yield(
    const cyclo_runtime_dxl_fast_config_t *config)
{
  return config->should_yield != NULL && config->should_yield(config->user);
}

static uint16_t cyclo_runtime_process_dxl_fast(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result,
    uint16_t *consumed_bytes)
{
  dxl_fast_result_t fast_result;

  if (result != NULL) {
    result->fast_attempted = 1u;
  }
  fast_result = dxl_slave_process_fast_counted(config->slave, config->fast_packet_max, consumed_bytes);
  if (result != NULL) {
    result->fast_result = fast_result;
  }
  return (fast_result == DXL_FAST_RESULT_HANDLED ||
          fast_result == DXL_FAST_RESULT_ERROR) ? 1u : 0u;
}

uint16_t cyclo_runtime_process_dxl_fast_guarded(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result)
{
  uint16_t pending;
  uint16_t processed;
  cyclo_runtime_dxl_fast_result_t local_result;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));
  result->fast_result = DXL_FAST_RESULT_IDLE;

  if (config == NULL ||
      config->slave == NULL ||
      config->rx_pending == NULL ||
      config->fast_packet_max == 0u) {
    return 0u;
  }

  pending = config->rx_pending(config->user);
  result->pending_before = pending;
  if (pending == 0u) {
    return 0u;
  }

  if (config->order == CYCLO_RUNTIME_DXL_GENERIC_FIRST) {
    processed = cyclo_runtime_process_dxl_generic(config, result);
    if (processed != 0u) {
      result->pending_after = config->rx_pending(config->user);
      return processed;
    }

    pending = config->rx_pending(config->user);
    result->pending_after = pending;
    if (pending == 0u) {
      return 0u;
    }
  }

  processed = cyclo_runtime_process_dxl_fast(config, result, NULL);
  if (result->fast_result == DXL_FAST_RESULT_WAITING) {
    result->held_for_fast_packet = 1u;
  }
  if (processed != 0u ||
      result->fast_result == DXL_FAST_RESULT_WAITING ||
      result->fast_result == DXL_FAST_RESULT_IDLE) {
    result->pending_after = config->rx_pending(config->user);
    return processed;
  }

  processed = cyclo_runtime_process_dxl_generic(config, result);
  result->pending_after = config->rx_pending(config->user);
  return processed;
}

uint16_t cyclo_runtime_process_dxl_streaming_guarded(
    const cyclo_runtime_dxl_fast_config_t *config,
    cyclo_runtime_dxl_fast_result_t *result)
{
  uint16_t pending;
  uint16_t pending_after;
  uint16_t consumed_bytes;
  uint16_t processed;
  uint16_t total_processed = 0u;
  uint16_t chunk_budget;
  uint32_t start_cycle = 0u;
  cyclo_runtime_dxl_fast_result_t local_result;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));
  result->fast_result = DXL_FAST_RESULT_IDLE;

  if (config == NULL ||
      config->slave == NULL ||
      config->rx_pending == NULL) {
    return 0u;
  }

  pending = config->rx_pending(config->user);
  result->pending_before = pending;
  if (pending == 0u) {
    return 0u;
  }

  /*
   * A complete packet already resident in the DMA ring should take the
   * contiguous fast-engine path before falling back to bounded streaming reads.
   * The fast engine returns WAITING without consuming a partial packet and
   * FALLBACK without consuming unsupported/stuffed/parser-resume traffic, so
   * the existing bounded streaming path remains authoritative for both cases.
   */
  if (config->order == CYCLO_RUNTIME_DXL_FAST_FIRST &&
      config->fast_packet_max != 0u) {
    cyclo_runtime_process_dxl_fast(config, result, &consumed_bytes);
    pending_after = config->rx_pending(config->user);
    result->pending_after = pending_after;

    if (result->fast_result == DXL_FAST_RESULT_HANDLED ||
        result->fast_result == DXL_FAST_RESULT_ERROR) {
      result->chunk_count = 1u;
      return consumed_bytes;
    }
    if (result->fast_result == DXL_FAST_RESULT_WAITING) {
      result->held_for_fast_packet = 1u;
      return 0u;
    }
    if (result->fast_result == DXL_FAST_RESULT_IDLE) {
      return 0u;
    }

    pending = pending_after;
    if (pending == 0u) {
      return 0u;
    }
  }

  if (config->cycle_now == NULL || config->process_cycle_budget == 0u) {
    if (config->begin_dxl_budget != NULL) {
      config->begin_dxl_budget(config->process_byte_budget, config->user);
    }

    result->generic_attempted = 1u;
    processed = dxl_slave_process_streaming(config->slave,
                                            config->process_byte_budget);
    result->generic_processed = processed;
    result->pending_after = config->rx_pending(config->user);
    result->fast_result = processed != 0u ?
                          DXL_FAST_RESULT_HANDLED :
                          DXL_FAST_RESULT_IDLE;
    result->chunk_count = processed != 0u ? 1u : 0u;
    return processed;
  }

  start_cycle = config->cycle_now(config->user);
  chunk_budget = cyclo_runtime_streaming_chunk_budget(config);
  result->generic_attempted = 1u;

  while (pending != 0u &&
         !cyclo_runtime_cycle_budget_expired(config, start_cycle)) {
    if (total_processed != 0u && cyclo_runtime_should_yield(config)) {
      result->yielded = 1u;
      break;
    }
    if (config->begin_dxl_budget != NULL) {
      config->begin_dxl_budget(chunk_budget, config->user);
    }
    processed = dxl_slave_process_streaming(config->slave, chunk_budget);
    if (processed == 0u) {
      break;
    }
    total_processed = (uint16_t)(total_processed + processed);
    if (result->chunk_count < UINT8_MAX) {
      result->chunk_count++;
    }
    pending = config->rx_pending(config->user);
  }

  result->generic_processed = total_processed;
  result->pending_after = config->rx_pending(config->user);
  if (result->pending_after != 0u &&
      cyclo_runtime_cycle_budget_expired(config, start_cycle)) {
    result->budget_exhausted = 1u;
  }
  result->fast_result = total_processed != 0u ?
                        DXL_FAST_RESULT_HANDLED :
                        DXL_FAST_RESULT_IDLE;
  return total_processed;
}

uint16_t cyclo_runtime_process_dxl_streaming_with_context(
    const cyclo_runtime_dxl_fast_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile,
    dxl_dispatch_context_t context,
    cyclo_runtime_dxl_fast_result_t *result)
{
  cyclo_runtime_dxl_fast_config_t local_config;
  dxl_dispatch_context_t previous_context;
  uint16_t processed;

  if (config == NULL || config->slave == NULL) {
    return cyclo_runtime_process_dxl_streaming_guarded(config, result);
  }

  local_config = *config;
  cyclo_runtime_dxl_fast_apply_runtime_profile(&local_config, profile);
  previous_context = dxl_slave_get_dispatch_context(local_config.slave);
  dxl_slave_set_dispatch_context(local_config.slave, context);
  processed = cyclo_runtime_process_dxl_streaming_guarded(&local_config,
                                                          result);
  dxl_slave_set_dispatch_context(local_config.slave, previous_context);
  return processed;
}

uint16_t cyclo_runtime_dxl_streaming_service_process(
    const cyclo_runtime_dxl_streaming_service_t *service,
    dxl_dispatch_context_t context,
    cyclo_runtime_dxl_fast_result_t *result)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t local_result;
  uint16_t processed;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));
  result->fast_result = DXL_FAST_RESULT_IDLE;

  if (service == NULL || service->slave == NULL ||
      service->rx_pending == NULL) {
    return 0u;
  }

  memset(&config, 0, sizeof(config));
  config.slave = service->slave;
  config.rx_pending = service->rx_pending;
  config.begin_dxl_budget = service->begin_dxl_budget;
  config.cycle_now = service->cycle_now;
  config.should_yield = service->should_yield;
  config.user = service->user;

  processed = cyclo_runtime_process_dxl_streaming_with_context(
      &config,
      service->profile,
      context,
      result);
  if (service->observe != NULL) {
    service->observe(context, processed, result, service->user);
  }
  return processed;
}

uint16_t cyclo_runtime_dxl_streaming_service_process_realtime(void *user)
{
  return cyclo_runtime_dxl_streaming_service_process(
      (const cyclo_runtime_dxl_streaming_service_t *)user,
      DXL_DISPATCH_CONTEXT_REALTIME,
      NULL);
}

uint16_t cyclo_runtime_dxl_streaming_service_process_background(void *user)
{
  return cyclo_runtime_dxl_streaming_service_process(
      (const cyclo_runtime_dxl_streaming_service_t *)user,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      NULL);
}

bool cyclo_runtime_dxl_streaming_service_has_pending(void *user)
{
  const cyclo_runtime_dxl_streaming_service_t *service =
      (const cyclo_runtime_dxl_streaming_service_t *)user;

  if (service == NULL || service->rx_pending == NULL) {
    return false;
  }
  return service->rx_pending(service->user) != 0u;
}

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
    void *user)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->dxl_realtime_pending = dxl_realtime_pending;
  config->dxl_response_pending = dxl_response_pending;
  config->realtime_work_ready = realtime_work_ready;
  config->process_dxl_realtime = process_dxl_realtime;
  config->process_dxl_response_slice = process_dxl_response_slice;
  config->drain_realtime_work = drain_realtime_work;
  config->service_housekeeping = service_housekeeping;
  config->process_slow_service = process_slow_service;
  config->user = user;
}

static bool cyclo_runtime_realtime_loop_dxl_pending(
    const cyclo_runtime_realtime_loop_config_t *config)
{
  return config->dxl_realtime_pending != NULL &&
         config->dxl_realtime_pending(config->user);
}

static bool cyclo_runtime_realtime_loop_response_pending(
    const cyclo_runtime_realtime_loop_config_t *config)
{
  return config->dxl_response_pending != NULL &&
         config->dxl_response_pending(config->user);
}

static bool cyclo_runtime_realtime_loop_work_ready(
    const cyclo_runtime_realtime_loop_config_t *config)
{
  return config->realtime_work_ready != NULL &&
         config->realtime_work_ready(config->user);
}

static uint16_t cyclo_runtime_realtime_loop_process_dxl(
    const cyclo_runtime_realtime_loop_config_t *config,
    bool realtime_ready_before)
{
  if (config->process_dxl_realtime == NULL) {
    return 0u;
  }
  return config->process_dxl_realtime(realtime_ready_before, config->user);
}

static void cyclo_runtime_realtime_loop_drain(
    const cyclo_runtime_realtime_loop_config_t *config,
    cyclo_runtime_realtime_loop_result_t *result,
    cyclo_runtime_realtime_drain_phase_t phase)
{
  if (config->drain_realtime_work != NULL) {
    config->drain_realtime_work(phase, config->user);
  }

  switch (phase) {
    case CYCLO_RUNTIME_REALTIME_DRAIN_PRE_DXL:
      result->pre_dxl_drain = 1u;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_URGENT_STATUS:
      result->urgent_status_drain = 1u;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL:
      result->post_dxl_drain = 1u;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_BACKGROUND_STATUS:
      result->background_status_drain = 1u;
      break;
    case CYCLO_RUNTIME_REALTIME_DRAIN_SLOW:
      result->slow_drain = 1u;
      break;
    default:
      break;
  }
}

static void cyclo_runtime_realtime_loop_housekeeping(
    const cyclo_runtime_realtime_loop_config_t *config,
    cyclo_runtime_realtime_loop_result_t *result)
{
  if (config->service_housekeeping != NULL) {
    config->service_housekeeping(config->user);
  }
  if (result->housekeeping_runs < UINT8_MAX) {
    result->housekeeping_runs++;
  }
}

static void cyclo_runtime_realtime_loop_try_slow_service(
    const cyclo_runtime_realtime_loop_config_t *config,
    cyclo_runtime_realtime_loop_result_t *result)
{
  if (config->process_slow_service == NULL ||
      cyclo_runtime_realtime_loop_work_ready(config) ||
      cyclo_runtime_realtime_loop_response_pending(config) ||
      cyclo_runtime_realtime_loop_dxl_pending(config)) {
    return;
  }

  config->process_slow_service(config->user);
  result->slow_service_processed = 1u;
  if (cyclo_runtime_realtime_loop_work_ready(config)) {
    cyclo_runtime_realtime_loop_drain(
        config,
        result,
        CYCLO_RUNTIME_REALTIME_DRAIN_SLOW);
  }
}

void cyclo_runtime_process_realtime_loop_once(
    const cyclo_runtime_realtime_loop_config_t *config,
    cyclo_runtime_realtime_loop_result_t *result)
{
  cyclo_runtime_realtime_loop_result_t local_result;
  uint16_t dxl_realtime_processed = 0u;
  bool dxl_pending_before;
  bool realtime_ready_before_dxl;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (config == NULL) {
    return;
  }

  dxl_pending_before = cyclo_runtime_realtime_loop_dxl_pending(config);
  realtime_ready_before_dxl =
      cyclo_runtime_realtime_loop_work_ready(config);

  if (dxl_pending_before) {
    dxl_realtime_processed =
        cyclo_runtime_realtime_loop_process_dxl(config,
                                                realtime_ready_before_dxl);
  }

  if (realtime_ready_before_dxl) {
    cyclo_runtime_realtime_loop_drain(
        config,
        result,
        CYCLO_RUNTIME_REALTIME_DRAIN_PRE_DXL);
    cyclo_runtime_realtime_loop_housekeeping(config, result);
  }

  dxl_pending_before = cyclo_runtime_realtime_loop_dxl_pending(config);
  realtime_ready_before_dxl =
      cyclo_runtime_realtime_loop_work_ready(config);
  if (dxl_pending_before && dxl_realtime_processed == 0u) {
    dxl_realtime_processed =
        cyclo_runtime_realtime_loop_process_dxl(config,
                                                realtime_ready_before_dxl);
  }

  if (cyclo_runtime_realtime_loop_response_pending(config)) {
    if (config->process_dxl_response_slice != NULL) {
      config->process_dxl_response_slice(config->user);
    }
    result->response_slice_processed = 1u;
    if (cyclo_runtime_realtime_loop_work_ready(config)) {
      cyclo_runtime_realtime_loop_drain(
          config,
          result,
          CYCLO_RUNTIME_REALTIME_DRAIN_URGENT_STATUS);
    }
    cyclo_runtime_realtime_loop_housekeeping(config, result);
    cyclo_runtime_realtime_loop_try_slow_service(config, result);
    result->dxl_realtime_processed = dxl_realtime_processed;
    result->yielded = 1u;
    return;
  }

  if (cyclo_runtime_realtime_loop_work_ready(config)) {
    cyclo_runtime_realtime_loop_drain(
        config,
        result,
        CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL);
    cyclo_runtime_realtime_loop_housekeeping(config, result);
    cyclo_runtime_realtime_loop_try_slow_service(config, result);
    result->dxl_realtime_processed = dxl_realtime_processed;
    result->yielded = 1u;
    return;
  }

  if (!dxl_pending_before) {
    dxl_realtime_processed =
        cyclo_runtime_realtime_loop_process_dxl(config, false);
    if (cyclo_runtime_realtime_loop_response_pending(config)) {
      if (config->process_dxl_response_slice != NULL) {
        config->process_dxl_response_slice(config->user);
      }
      result->response_slice_processed = 1u;
      if (cyclo_runtime_realtime_loop_work_ready(config)) {
        cyclo_runtime_realtime_loop_drain(
            config,
            result,
            CYCLO_RUNTIME_REALTIME_DRAIN_BACKGROUND_STATUS);
      }
      cyclo_runtime_realtime_loop_housekeeping(config, result);
      cyclo_runtime_realtime_loop_try_slow_service(config, result);
      result->dxl_realtime_processed = dxl_realtime_processed;
      result->yielded = 1u;
      return;
    }
  }

  if (cyclo_runtime_realtime_loop_dxl_pending(config)) {
    result->dxl_realtime_processed = dxl_realtime_processed;
    result->yielded = 1u;
    return;
  }

  if (dxl_realtime_processed != 0u) {
    result->dxl_realtime_processed = dxl_realtime_processed;
    result->yielded = 1u;
    return;
  }

  cyclo_runtime_realtime_loop_housekeeping(config, result);
  cyclo_runtime_realtime_loop_try_slow_service(config, result);
  result->dxl_realtime_processed = dxl_realtime_processed;
}

void cyclo_runtime_realtime_work_service_init(
    cyclo_runtime_realtime_work_service_t *service,
    bool (*work_ready)(void *user),
    bool (*run_once)(void *user),
    bool (*preempt_requested)(void *user),
    uint8_t max_iterations,
    uint8_t preempt_max_iterations,
    void *user)
{
  if (service == NULL) {
    return;
  }

  memset(service, 0, sizeof(*service));
  service->work_ready = work_ready;
  service->run_once = run_once;
  service->preempt_requested = preempt_requested;
  service->max_iterations = max_iterations;
  service->preempt_max_iterations = preempt_max_iterations;
  service->user = user;
}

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
    void *loop_user)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->work_service = work_service;
  config->loop_config = loop_config;
  config->work_ready = work_ready;
  config->run_once = run_once;
  config->preempt_requested = preempt_requested;
  config->max_iterations = max_iterations;
  config->preempt_max_iterations = preempt_max_iterations;
  config->work_user = work_user;
  config->dxl_realtime_pending = dxl_realtime_pending;
  config->dxl_response_pending = dxl_response_pending;
  config->realtime_work_ready = realtime_work_ready;
  config->process_dxl_realtime = process_dxl_realtime;
  config->process_dxl_response_slice = process_dxl_response_slice;
  config->drain_realtime_work = drain_realtime_work;
  config->service_housekeeping = service_housekeeping;
  config->process_slow_service = process_slow_service;
  config->loop_user = loop_user;
}

bool cyclo_runtime_realtime_stack_init(
    const cyclo_runtime_realtime_stack_config_t *config)
{
  if (config == NULL ||
      config->work_service == NULL ||
      config->loop_config == NULL ||
      config->work_ready == NULL ||
      config->run_once == NULL ||
      config->realtime_work_ready == NULL) {
    return false;
  }

  cyclo_runtime_realtime_work_service_init(config->work_service,
                                           config->work_ready,
                                           config->run_once,
                                           config->preempt_requested,
                                           config->max_iterations,
                                           config->preempt_max_iterations,
                                           config->work_user);
  cyclo_runtime_realtime_loop_config_init(
      config->loop_config,
      config->dxl_realtime_pending,
      config->dxl_response_pending,
      config->realtime_work_ready,
      config->process_dxl_realtime,
      config->process_dxl_response_slice,
      config->drain_realtime_work,
      config->service_housekeeping,
      config->process_slow_service,
      config->loop_user);
  return true;
}

static bool cyclo_runtime_realtime_drain_work_ready(
    const cyclo_runtime_realtime_drain_config_t *config)
{
  return config->work_ready != NULL && config->work_ready(config->user);
}

static bool cyclo_runtime_realtime_drain_stop_requested(
    const cyclo_runtime_realtime_drain_config_t *config)
{
  return config->stop_requested != NULL &&
         config->stop_requested(config->user);
}

uint8_t cyclo_runtime_drain_realtime_work_limited(
    const cyclo_runtime_realtime_drain_config_t *config,
    uint8_t max_iterations,
    bool stop_between_iterations,
    cyclo_runtime_realtime_drain_result_t *result)
{
  cyclo_runtime_realtime_drain_result_t local_result;
  uint8_t ran = 0u;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (config == NULL || config->run_once == NULL || max_iterations == 0u) {
    return 0u;
  }

  for (uint8_t i = 0u; i < max_iterations; i++) {
    if (!cyclo_runtime_realtime_drain_work_ready(config)) {
      result->no_work = 1u;
      break;
    }
    if (stop_between_iterations && i != 0u &&
        cyclo_runtime_realtime_drain_stop_requested(config)) {
      result->stopped = 1u;
      break;
    }
    result->iterations++;
    if (!config->run_once(config->user)) {
      result->run_returned_false = 1u;
      break;
    }
    ran++;
    if (stop_between_iterations &&
        cyclo_runtime_realtime_drain_stop_requested(config)) {
      result->stopped = 1u;
      break;
    }
  }

  result->ran = ran;
  return ran;
}

uint8_t cyclo_runtime_drain_realtime_work_service(
    const cyclo_runtime_realtime_work_service_t *service,
    cyclo_runtime_realtime_drain_result_t *result)
{
  cyclo_runtime_realtime_drain_config_t config;
  cyclo_runtime_realtime_drain_result_t local_result;
  uint8_t max_iterations;

  if (result == NULL) {
    result = &local_result;
  }
  memset(result, 0, sizeof(*result));

  if (service == NULL) {
    return 0u;
  }

  max_iterations = service->max_iterations;
  if (service->preempt_requested != NULL &&
      service->preempt_max_iterations != 0u &&
      service->preempt_requested(service->user)) {
    max_iterations = service->preempt_max_iterations;
  }

  memset(&config, 0, sizeof(config));
  config.work_ready = service->work_ready;
  config.run_once = service->run_once;
  config.stop_requested = service->preempt_requested;
  config.user = service->user;
  return cyclo_runtime_drain_realtime_work_limited(&config,
                                                   max_iterations,
                                                   true,
                                                   result);
}
