#include "cyclo_dxl_device.h"

#include <string.h>

#include "cyclo_boot_policy.h"

static void increment_saturating_u32(uint32_t *value)
{
  if (value != NULL && *value != UINT32_MAX) {
    (*value)++;
  }
}

static bool time_reached(uint32_t now, uint32_t deadline)
{
  return (int32_t)(now - deadline) >= 0;
}

static bool persistence_uses_hook(cyclo_dxl_persistence_mode_t mode)
{
  return mode == CYCLO_DXL_PERSISTENCE_HOOK;
}

static bool persistence_can_reconcile(cyclo_dxl_persistence_mode_t mode)
{
  return mode == CYCLO_DXL_PERSISTENCE_HOOK ||
         mode == CYCLO_DXL_PERSISTENCE_EXTERNAL;
}

static bool range_contains(uint16_t address, uint16_t length, uint16_t target)
{
  if (length == 0u || address > target) {
    return false;
  }
  return (uint32_t)target < ((uint32_t)address + length);
}

static uint32_t device_now_ms(cyclo_dxl_device_t *device)
{
  const cyclo_dxl_device_hooks_t *hooks;

  if (device == NULL) {
    return 0u;
  }
  hooks = device->cfg.hooks;
  if (hooks != NULL && hooks->now_ms != NULL) {
    return hooks->now_ms(device->cfg.user);
  }
  return 0u;
}

static bool device_bus_idle(cyclo_dxl_device_t *device, uint32_t now_ms)
{
  uint32_t rx_count;
  uint32_t tx_count;

  if (device == NULL || device->initialized == 0u) {
    return false;
  }

  if (device->cfg.hal != NULL) {
    if (device->cfg.hal->tx_busy != NULL &&
        device->cfg.hal->tx_busy(device->cfg.hal)) {
      return false;
    }
    if (device->cfg.hal->rx_pending != NULL &&
        device->cfg.hal->rx_pending(device->cfg.hal) != 0u) {
      return false;
    }
  }

  rx_count = device->cfg.slave->rx_packet_count;
  tx_count = device->cfg.slave->tx_packet_count;
  if (rx_count != device->persist_last_rx_packet_count ||
      tx_count != device->persist_last_tx_packet_count) {
    device->persist_last_rx_packet_count = rx_count;
    device->persist_last_tx_packet_count = tx_count;
    device->persist_last_activity_ms = now_ms;
    return false;
  }

  return (uint32_t)(now_ms - device->persist_last_activity_ms) >= device->cfg.persist_idle_ms;
}

static bool schedule_persist(cyclo_dxl_device_t *device)
{
  bool first_request;
  uint32_t now_ms;

  if (device == NULL ||
      device->initialized == 0u ||
      !persistence_uses_hook(device->cfg.persistence_mode)) {
    return false;
  }

  first_request = device->persist_pending == 0u;
  now_ms = device_now_ms(device);
  device->persist_pending = 1u;
  increment_saturating_u32(&device->persist_request_count);
  if (first_request) {
    device->persist_requested_ms = now_ms;
    device->persist_deadline_ms =
        now_ms + device->cfg.persist_max_pending_ms;
    device->persist_state = CYCLO_DXL_PERSIST_STATE_PENDING;
  } else if (device->persist_state != CYCLO_DXL_PERSIST_STATE_STARVED) {
    device->persist_state = CYCLO_DXL_PERSIST_STATE_PENDING;
  }

  if (!device->cfg.defer_persist_until_idle || device->cfg.persist_idle_ms == 0u) {
    return true;
  }

  device->persist_not_before_ms = now_ms + device->cfg.persist_idle_ms;
  device->persist_last_activity_ms = now_ms;
  device->persist_last_rx_packet_count = device->cfg.slave->rx_packet_count;
  device->persist_last_tx_packet_count = device->cfg.slave->tx_packet_count;
  return true;
}

static void mark_persist_starved(cyclo_dxl_device_t *device)
{
  if (device == NULL ||
      device->persist_state == CYCLO_DXL_PERSIST_STATE_STARVED) {
    return;
  }

  device->persist_state = CYCLO_DXL_PERSIST_STATE_STARVED;
  device->persist_last_error = CYCLO_DXL_PERSIST_ERROR_DEADLINE;
  increment_saturating_u32(&device->persist_starvation_count);
}

static void mark_persist_failed(cyclo_dxl_device_t *device,
                                cyclo_dxl_persist_error_t error)
{
  if (device == NULL) {
    return;
  }

  device->persist_state = CYCLO_DXL_PERSIST_STATE_FAILED;
  device->persist_last_error = error;
  increment_saturating_u32(&device->persist_failure_count);
}

static bool commit_persist_now(cyclo_dxl_device_t *device)
{
  const cyclo_dxl_device_hooks_t *hooks;

  if (device == NULL || device->persist_pending == 0u) {
    return false;
  }

  hooks = device->cfg.hooks;
  if (hooks == NULL || hooks->persist_now == NULL) {
    mark_persist_failed(device,
                        CYCLO_DXL_PERSIST_ERROR_MISSING_HOOK);
    return false;
  }

  device->persist_state = CYCLO_DXL_PERSIST_STATE_COMMITTING;
  increment_saturating_u32(&device->persist_attempt_count);
  if (!hooks->persist_now(device->cfg.user)) {
    mark_persist_failed(device,
                        CYCLO_DXL_PERSIST_ERROR_COMMIT_FAILED);
    return false;
  }

  device->persist_pending = 0u;
  device->persist_state = CYCLO_DXL_PERSIST_STATE_VERIFIED;
  device->persist_last_error = CYCLO_DXL_PERSIST_ERROR_NONE;
  increment_saturating_u32(&device->persist_success_count);
  increment_saturating_u32(&device->persist_generation);
  return true;
}

static bool build_boot_policy(cyclo_dxl_device_t *device,
                              cyclo_boot_policy_t *policy)
{
  const cyclo_dxl_device_hooks_t *hooks;

  if (device == NULL || device->initialized == 0u || policy == NULL) {
    return false;
  }

  hooks = device->cfg.hooks;
  memset(policy, 0, sizeof(*policy));
  policy->hal = device->cfg.hal;
  policy->guard_us = device->cfg.reset_guard_us;
  policy->user = device->cfg.user;
  if (hooks != NULL) {
    policy->delay_us = hooks->delay_us;
    policy->request_reboot = hooks->request_reboot;
    policy->request_bootloader = hooks->request_bootloader;
  }
  cyclo_boot_policy_apply_defaults(policy);
  return true;
}

static bool device_range_valid(const cyclo_dxl_device_t *device,
                               uint16_t address,
                               uint16_t length)
{
  return device != NULL &&
         length != 0u &&
         address < device->cfg.ct_size &&
         length <= (device->cfg.ct_size - address);
}

static void device_refresh_dynamic_ct(cyclo_dxl_device_t *device,
                                      uint16_t address,
                                      uint16_t length)
{
  const cyclo_dxl_device_hooks_t *hooks;

  hooks = device->cfg.hooks;
  if (hooks != NULL && hooks->refresh_dynamic_ct != NULL) {
    hooks->refresh_dynamic_ct(address, length, device->cfg.user);
  }
}

static bool device_read_capture_enabled(const cyclo_dxl_device_t *device)
{
  return device != NULL &&
         device->cfg.slave != NULL &&
         device->cfg.read_capture_gate != NULL &&
         device->cfg.read_capture_release_state != NULL &&
         dxl_slave_get_dispatch_context(device->cfg.slave) ==
             DXL_DISPATCH_CONTEXT_BACKGROUND;
}

static bool device_read_capture_begin(cyclo_dxl_device_t *device,
                                      bool *capture_acquired)
{
  if (capture_acquired != NULL) {
    *capture_acquired = false;
  }
  if (!device_read_capture_enabled(device)) {
    return true;
  }

  if (!cyclo_ct_snapshot_dxl_capture_begin(
          device->cfg.read_capture_gate,
          device->cfg.read_capture_release_state)) {
    return false;
  }
  if (capture_acquired != NULL) {
    *capture_acquired = true;
  }
  return true;
}

static void device_read_capture_abort(cyclo_dxl_device_t *device,
                                      bool capture_acquired)
{
  if (!capture_acquired || device == NULL ||
      device->cfg.read_capture_release_state == NULL) {
    return;
  }

  cyclo_ct_snapshot_dxl_capture_release(
      device->cfg.read_capture_release_state);
}

static void device_read_capture_mark_view(cyclo_dxl_device_t *device,
                                          dxl_fast_read_view_t *view,
                                          bool capture_acquired)
{
  dxl_fast_read_view_release_cb_t next_release_cb;
  void *next_release_user_data;

  if (!capture_acquired || device == NULL || view == NULL ||
      device->cfg.read_capture_release_state == NULL) {
    return;
  }

  next_release_cb = view->release_cb;
  next_release_user_data = view->release_user_data;
  cyclo_ct_snapshot_dxl_capture_attach_view(
      device->cfg.read_capture_release_state,
      view,
      next_release_cb,
      next_release_user_data);
}

bool cyclo_dxl_device_validate_config(const cyclo_dxl_device_config_t *config)
{
  if (config == NULL ||
      config->slave == NULL ||
      config->hal == NULL ||
      config->ct == NULL ||
      config->ct_data == NULL ||
      config->ct_size == 0u) {
    return false;
  }
  if (config->id_addr >= config->ct_size ||
      config->baud_addr >= config->ct_size ||
      config->return_delay_addr >= config->ct_size) {
    return false;
  }
  if (config->status_return_level_addr != CYCLO_DXL_DEVICE_UNUSED_ADDR &&
      config->status_return_level_addr >= config->ct_size) {
    return false;
  }
  if ((config->read_capture_gate == NULL) !=
      (config->read_capture_release_state == NULL)) {
    return false;
  }
  if (config->persistence_mode != CYCLO_DXL_PERSISTENCE_HOOK &&
      config->persistence_mode != CYCLO_DXL_PERSISTENCE_EXTERNAL &&
      config->persistence_mode != CYCLO_DXL_PERSISTENCE_VOLATILE) {
    return false;
  }
  if (persistence_uses_hook(config->persistence_mode) &&
      (config->hooks == NULL || config->hooks->persist_now == NULL)) {
    return false;
  }
  if (config->defer_persist_until_idle) {
    if (config->persistence_mode != CYCLO_DXL_PERSISTENCE_HOOK ||
        config->hooks == NULL ||
        config->hooks->now_ms == NULL ||
        config->persist_idle_ms == 0u ||
        config->persist_max_pending_ms < config->persist_idle_ms ||
        config->persist_max_pending_ms > INT32_MAX) {
      return false;
    }
  }
  return true;
}

bool cyclo_dxl_device_apply_slave_runtime_profile(
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile)
{
  if (slave == NULL) {
    return false;
  }
  if (profile == NULL) {
    return true;
  }
  if (profile->deferred_response_policy !=
      CYCLO_DXL_DEFERRED_RESPONSE_SNOOP) {
    return false;
  }
  return dxl_slave_set_deferred_response_mode(
             slave,
             DXL_DEFERRED_MODE_SNOOP) &&
         dxl_slave_set_deferred_slot_us(slave, 0u);
}

bool cyclo_dxl_device_setup_slave(
    const cyclo_dxl_slave_setup_config_t *config)
{
  if (config == NULL ||
      config->slave == NULL ||
      config->hal == NULL ||
      config->ct == NULL ||
      !dxl_hal_is_valid(config->hal) ||
      config->id > DXL_MAX_ID) {
    return false;
  }

  if (!dxl_slave_init(config->slave,
                      config->id,
                      config->model_number,
                      config->firmware_version)) {
    return false;
  }
  if (!dxl_slave_attach_hal(config->slave, config->hal)) {
    return false;
  }
  if (!dxl_slave_attach_control_table(config->slave, config->ct)) {
    return false;
  }

  dxl_slave_set_status_return_level(config->slave,
                                    config->status_return_level);
  dxl_slave_set_return_delay(config->slave, config->return_delay_us);
  if (!cyclo_dxl_device_apply_slave_runtime_profile(
          config->slave, config->runtime_profile)) {
    return false;
  }
  dxl_slave_set_reboot_callback(config->slave, config->reboot_cb);
  dxl_slave_set_bootloader_entry_callback(config->slave,
                                          config->bootloader_entry_cb);
  dxl_slave_set_reset_prepare_callback(config->slave,
                                       config->reset_prepare_cb);
  dxl_slave_set_reset_callback(config->slave, config->reset_cb);
  dxl_slave_set_fast_callbacks(config->slave,
                               config->fast_read_cb,
                               config->fast_write_notify_cb,
                               config->fast_user_data);
  dxl_slave_set_dispatch_policy(config->slave,
                                config->dispatch_policy_cb,
                                config->dispatch_policy_user_data);
  return true;
}

void cyclo_dxl_device_config_init(cyclo_dxl_device_config_t *config,
                                  dxl_slave_t *slave,
                                  dxl_hal_t *hal,
                                  dxl_control_table_t *ct,
                                  uint8_t *ct_data,
                                  uint16_t ct_size,
                                  uint16_t id_addr,
                                  uint16_t baud_addr,
                                  uint16_t return_delay_addr,
                                  uint16_t status_return_level_addr)
{
  if (config == NULL) {
    return;
  }

  memset(config, 0, sizeof(*config));
  config->slave = slave;
  config->hal = hal;
  config->ct = ct;
  config->ct_data = ct_data;
  config->ct_size = ct_size;
  config->id_addr = id_addr;
  config->baud_addr = baud_addr;
  config->return_delay_addr = return_delay_addr;
  config->status_return_level_addr = status_return_level_addr;
}

void cyclo_dxl_device_apply_defaults(cyclo_dxl_device_config_t *config)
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
  if (config->reset_guard_us == 0u) {
    config->reset_guard_us = CYCLO_DXL_DEFAULT_RESET_GUARD_US;
  }
}

void cyclo_dxl_device_apply_timing_profile(
    cyclo_dxl_device_config_t *config,
    const cyclo_dxl_timing_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  config->process_byte_budget = profile->process_byte_budget;
  config->idle_drain_iterations = profile->idle_drain_iterations;
  config->service_drain_iterations = profile->service_drain_iterations;
}

void cyclo_dxl_device_apply_runtime_profile(
    cyclo_dxl_device_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile)
{
  if (config == NULL || profile == NULL) {
    return;
  }

  cyclo_dxl_device_apply_timing_profile(config, &profile->timing);
  if (profile->reset_guard_us != 0u) {
    config->reset_guard_us = profile->reset_guard_us;
  }
  config->persist_idle_ms = profile->persist_idle_ms;
  config->persist_max_pending_ms = profile->persist_max_pending_ms;
  config->defer_persist_until_idle =
      (profile->persist_flags &
       CYCLO_DXL_RUNTIME_PROFILE_DEFER_PERSIST_UNTIL_IDLE) != 0u;
}

bool cyclo_dxl_device_init(cyclo_dxl_device_t *device,
                           const cyclo_dxl_device_config_t *config)
{
  cyclo_dxl_device_config_t local;

  if (device == NULL || config == NULL) {
    return false;
  }

  local = *config;
  cyclo_dxl_device_apply_defaults(&local);
  if (!cyclo_dxl_device_validate_config(&local)) {
    memset(device, 0, sizeof(*device));
    return false;
  }

  memset(device, 0, sizeof(*device));
  device->cfg = local;
  device->persist_state = CYCLO_DXL_PERSIST_STATE_CLEAN;
  device->persist_last_error = CYCLO_DXL_PERSIST_ERROR_NONE;
  device->initialized = 1u;
  return true;
}

void cyclo_dxl_device_notify_write(cyclo_dxl_device_t *device,
                                   uint16_t address,
                                   uint16_t length)
{
  const cyclo_dxl_device_hooks_t *hooks;
  bool persist_changed = false;

  if (device == NULL || device->initialized == 0u || length == 0u) {
    return;
  }

  device->post_write_defer_count = 1u;
  hooks = device->cfg.hooks;
  if (range_contains(address, length, device->cfg.id_addr)) {
    device->id_apply_pending = 1u;
    persist_changed = true;
  }
  if (range_contains(address, length, device->cfg.baud_addr)) {
    device->baud_apply_pending = 1u;
    device->baud_apply_failed = 0u;
    persist_changed = true;
  }
  if (range_contains(address, length, device->cfg.return_delay_addr)) {
    device->return_delay_apply_pending = 1u;
    persist_changed = true;
  }
  if (device->cfg.status_return_level_addr != CYCLO_DXL_DEVICE_UNUSED_ADDR &&
      range_contains(address, length, device->cfg.status_return_level_addr)) {
    device->status_return_level_apply_pending = 1u;
    persist_changed = true;
  }
  if (hooks != NULL && hooks->on_fast_write != NULL) {
    hooks->on_fast_write(address, length, device->cfg.user);
  }
  if (hooks != NULL && hooks->on_control_write != NULL) {
    hooks->on_control_write(address, length, device->cfg.user);
  }
  if (persist_changed) {
    if (persistence_uses_hook(device->cfg.persistence_mode)) {
      (void)schedule_persist(device);
    }
  }
}

void cyclo_dxl_device_notify_write_cb(uint16_t address,
                                      uint16_t length,
                                      void *user_data)
{
  cyclo_dxl_device_notify_write((cyclo_dxl_device_t *)user_data,
                                address,
                                length);
}

bool cyclo_dxl_device_request_persist(cyclo_dxl_device_t *device)
{
  if (!schedule_persist(device)) {
    return false;
  }
  return true;
}

void cyclo_dxl_device_process_pending(cyclo_dxl_device_t *device)
{
  const cyclo_dxl_device_hooks_t *hooks;
  dxl_control_table_t *ct;
  uint8_t value;

  if (device == NULL || device->initialized == 0u) {
    return;
  }

  hooks = device->cfg.hooks;
  ct = device->cfg.ct;

  if (device->post_write_defer_count != 0u) {
    device->post_write_defer_count--;
    return;
  }

  if (device->cfg.hal != NULL &&
      device->cfg.hal->tx_busy != NULL &&
      device->cfg.hal->tx_busy(device->cfg.hal)) {
    return;
  }

  /*
   * Hook-owned persistence is the durability gate for live control-table side
   * effects.  In particular, never move the UART to a new ID/baud and only
   * later discover that flash retained the previous endpoint.
   *
   * The maximum-pending deadline is a real bound, not just a diagnostic: once
   * reached, bypass the optional bus-idle coalescing policy and attempt the
   * commit at the first instant where no status packet is transmitting.
   */
  if (device->persist_pending != 0u &&
      persistence_uses_hook(device->cfg.persistence_mode)) {
    bool deadline_reached = false;

    if (device->persist_state == CYCLO_DXL_PERSIST_STATE_FAILED) {
      return;
    }
    if (device->cfg.defer_persist_until_idle &&
        device->cfg.persist_idle_ms != 0u) {
      uint32_t now_ms = device_now_ms(device);

      deadline_reached = time_reached(now_ms, device->persist_deadline_ms);
      if (deadline_reached) {
        mark_persist_starved(device);
      }
      if (!deadline_reached) {
        bool bus_idle =
            time_reached(now_ms, device->persist_not_before_ms) &&
            device_bus_idle(device, now_ms);

        if (!bus_idle) {
          return;
        }
      }
    }

    if (!commit_persist_now(device)) {
      return;
    }
  }

  /*
   * Apply the only fallible link mutation before the infallible ID change.
   * A failed baud transition must not also move the device to a new ID and
   * create a half-applied link transaction.
   */
  if (device->baud_apply_pending != 0u) {
    if (device->baud_apply_failed != 0u) {
      return;
    }
    value = dxl_ct_read8(ct, device->cfg.baud_addr);
    increment_saturating_u32(&device->baud_apply_attempt_count);
    if (hooks != NULL && hooks->apply_baud != NULL) {
      if (!hooks->apply_baud(value, device->cfg.user)) {
        device->baud_apply_failed = 1u;
        increment_saturating_u32(&device->baud_apply_failure_count);
        return;
      }
    } else {
      device->baud_apply_failed = 1u;
      increment_saturating_u32(&device->baud_apply_failure_count);
      return;
    }
    device->baud_apply_failed = 0u;
    device->baud_apply_pending = 0u;
  }
  if (device->id_apply_pending != 0u) {
    device->id_apply_pending = 0u;
    value = dxl_ct_read8(ct, device->cfg.id_addr);
    dxl_slave_set_id(device->cfg.slave, value);
    if (hooks != NULL && hooks->apply_id != NULL) {
      hooks->apply_id(value, device->cfg.user);
    }
  }
  if (device->return_delay_apply_pending != 0u) {
    device->return_delay_apply_pending = 0u;
    value = dxl_ct_read8(ct, device->cfg.return_delay_addr);
    dxl_slave_set_return_delay(device->cfg.slave, (uint16_t)value * 2u);
    if (hooks != NULL && hooks->apply_return_delay != NULL) {
      hooks->apply_return_delay(value, device->cfg.user);
    }
  }
  if (device->status_return_level_apply_pending != 0u &&
      device->cfg.status_return_level_addr != CYCLO_DXL_DEVICE_UNUSED_ADDR) {
    device->status_return_level_apply_pending = 0u;
    value = dxl_ct_read8(ct, device->cfg.status_return_level_addr);
    dxl_slave_set_status_return_level(device->cfg.slave, value);
    if (hooks != NULL && hooks->apply_status_return_level != NULL) {
      hooks->apply_status_return_level(value, device->cfg.user);
    }
  }
}

bool cyclo_dxl_device_has_pending_control_work(
    const cyclo_dxl_device_t *device)
{
  bool terminal_persist_failure;
  bool terminal_baud_failure;

  if (device == NULL || device->initialized == 0u) {
    return false;
  }

  /*
   * The defer counter is always actionable because process_pending() consumes
   * it before inspecting a previously latched terminal failure.
   */
  if (device->post_write_defer_count != 0u) {
    return true;
  }

  terminal_persist_failure =
      device->persist_pending != 0u &&
      device->persist_state == CYCLO_DXL_PERSIST_STATE_FAILED;
  terminal_baud_failure =
      device->baud_apply_pending != 0u &&
      device->baud_apply_failed != 0u;
  if (terminal_persist_failure || terminal_baud_failure) {
    /*
     * process_pending() deliberately will not retry either failure until a
     * new request or explicit reconciliation changes the state. Reporting it
     * as runnable work would turn a latched fault into an infinite foreground
     * scheduling loop.
     */
    return false;
  }

  return device->persist_pending != 0u ||
         device->id_apply_pending != 0u ||
         device->baud_apply_pending != 0u ||
         device->return_delay_apply_pending != 0u ||
         device->status_return_level_apply_pending != 0u;
}

bool cyclo_dxl_device_persistence_is_resolved(
    const cyclo_dxl_device_t *device)
{
  if (device == NULL || device->initialized == 0u) {
    return false;
  }
  if (!persistence_uses_hook(device->cfg.persistence_mode)) {
    return true;
  }
  return device->persist_pending == 0u &&
         device->id_apply_pending == 0u &&
         device->baud_apply_pending == 0u &&
         device->return_delay_apply_pending == 0u &&
         device->status_return_level_apply_pending == 0u &&
         device->baud_apply_failed == 0u &&
         (device->persist_state == CYCLO_DXL_PERSIST_STATE_CLEAN ||
          device->persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
}

bool cyclo_dxl_device_reconcile_persisted_live_state(
    cyclo_dxl_device_t *device)
{
  if (device == NULL ||
      device->initialized == 0u ||
      !persistence_can_reconcile(device->cfg.persistence_mode)) {
    return false;
  }

  device->id_apply_pending = 0u;
  device->baud_apply_pending = 0u;
  device->return_delay_apply_pending = 0u;
  device->status_return_level_apply_pending = 0u;
  device->baud_apply_failed = 0u;
  device->persist_pending = 0u;
  device->post_write_defer_count = 0u;
  device->persist_state = CYCLO_DXL_PERSIST_STATE_VERIFIED;
  device->persist_last_error = CYCLO_DXL_PERSIST_ERROR_NONE;
  return true;
}

bool cyclo_dxl_device_prepare_read_view(cyclo_dxl_device_t *device,
                                        uint16_t address,
                                        uint16_t length,
                                        const uint8_t **data_ptr)
{
  if (device == NULL || device->initialized == 0u) {
    return false;
  }

  device_refresh_dynamic_ct(device, address, length);

  return dxl_ct_prepare_read_view(device->cfg.ct, address, length, data_ptr);
}

bool cyclo_dxl_device_prepare_fast_read_view(cyclo_dxl_device_t *device,
                                             uint16_t address,
                                             uint16_t length,
                                             uint8_t status_error,
                                             dxl_fast_read_view_t *view)
{
  bool capture_acquired = false;
  bool needs_stuffing = true;

  if (device == NULL || device->initialized == 0u || view == NULL) {
    return false;
  }

  view->data = NULL;
  view->length = 0u;
  view->flags = 0u;
  view->release_cb = NULL;
  view->release_user_data = NULL;
  if (!device_read_capture_begin(device, &capture_acquired)) {
    return false;
  }
  device_refresh_dynamic_ct(device, address, length);
  if (capture_acquired) {
    if (!dxl_ct_prepare_read_view(device->cfg.ct,
                                  address,
                                  length,
                                  &view->data)) {
      device_read_capture_abort(device, capture_acquired);
      return false;
    }
  } else if (!dxl_ct_prepare_status_read_view(device->cfg.ct,
                                              address,
                                              length,
                                              status_error,
                                              &view->data,
                                              &needs_stuffing)) {
    device_read_capture_abort(device, capture_acquired);
    return false;
  }

  view->length = length;
  if (!capture_acquired && !needs_stuffing) {
    view->flags |= DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
  }
  device_read_capture_mark_view(device, view, capture_acquired);
  return true;
}

bool cyclo_dxl_device_prepare_unstuffed_fast_read_view(cyclo_dxl_device_t *device,
                                                       uint16_t address,
                                                       uint16_t length,
                                                       dxl_fast_read_view_t *view)
{
  const uint8_t *data_ptr = NULL;
  bool capture_acquired = false;

  if (view == NULL) {
    return false;
  }

  view->data = NULL;
  view->length = 0u;
  view->flags = 0u;
  view->release_cb = NULL;
  view->release_user_data = NULL;
  if (device == NULL || device->initialized == 0u) {
    return false;
  }
  if (!device_read_capture_begin(device, &capture_acquired)) {
    return false;
  }
  device_refresh_dynamic_ct(device, address, length);
  if (!dxl_ct_prepare_read_view(device->cfg.ct, address, length, &data_ptr)) {
    device_read_capture_abort(device, capture_acquired);
    return false;
  }

  view->data = data_ptr;
  view->length = length;
  view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
  device_read_capture_mark_view(device, view, capture_acquired);
  return true;
}

bool cyclo_dxl_device_prepare_indirect_fast_read_view(cyclo_dxl_device_t *device,
                                                      uint16_t address,
                                                      uint16_t length,
                                                      uint8_t status_error,
                                                      dxl_fast_read_view_t *view)
{
  bool capture_acquired = false;
  uint16_t source_address;
  const uint8_t *data = NULL;
  bool needs_stuffing = true;

  if (device == NULL || device->initialized == 0u ||
      view == NULL || !device_range_valid(device, address, length)) {
    return false;
  }

  if (dxl_ct_indirect_data_contiguous_source(device->cfg.ct,
                                             address,
                                             length,
                                             &source_address)) {
    if (!device_read_capture_begin(device, &capture_acquired)) {
      return false;
    }
    device_refresh_dynamic_ct(device, source_address, length);
    if (capture_acquired) {
      if (!dxl_ct_prepare_read_view(device->cfg.ct,
                                    source_address,
                                    length,
                                    &data)) {
        device_read_capture_abort(device, capture_acquired);
        return false;
      }
    } else if (!dxl_ct_prepare_status_read_view(device->cfg.ct,
                                                source_address,
                                                length,
                                                status_error,
                                                &data,
                                                &needs_stuffing)) {
      device_read_capture_abort(device, capture_acquired);
      return false;
    }
    view->data = data;
    view->length = length;
    view->flags = (!capture_acquired && !needs_stuffing) ?
        DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u;
    view->release_cb = NULL;
    view->release_user_data = NULL;
    device_read_capture_mark_view(device, view, capture_acquired);
    return true;
  }

  return cyclo_dxl_device_prepare_fast_read_view(device,
                                                 address,
                                                 length,
                                                 status_error,
                                                 view);
}

bool cyclo_dxl_device_prepare_indirect_unstuffed_fast_read_view(cyclo_dxl_device_t *device,
                                                                uint16_t address,
                                                                uint16_t length,
                                                                dxl_fast_read_view_t *view)
{
  bool capture_acquired = false;
  uint16_t source_address;
  const uint8_t *data = NULL;

  if (device == NULL || device->initialized == 0u ||
      view == NULL || !device_range_valid(device, address, length)) {
    return false;
  }

  if (dxl_ct_indirect_data_contiguous_source(device->cfg.ct,
                                             address,
                                             length,
                                             &source_address)) {
    if (!device_read_capture_begin(device, &capture_acquired)) {
      return false;
    }
    device_refresh_dynamic_ct(device, source_address, length);
    if (!dxl_ct_prepare_read_view(device->cfg.ct, source_address, length, &data)) {
      device_read_capture_abort(device, capture_acquired);
      return false;
    }
    view->data = data;
    view->length = length;
    view->flags = DXL_FAST_READ_VIEW_FLAG_NO_STUFFING;
    view->release_cb = NULL;
    view->release_user_data = NULL;
    device_read_capture_mark_view(device, view, capture_acquired);
    return true;
  }

  return cyclo_dxl_device_prepare_unstuffed_fast_read_view(device,
                                                           address,
                                                           length,
                                                           view);
}

void cyclo_dxl_read_view_chain_init(
    cyclo_dxl_read_view_chain_t *chain,
    cyclo_dxl_device_t *device,
    cyclo_dxl_read_view_provider_cb_t primary_provider,
    void *primary_user,
    cyclo_dxl_read_view_observer_cb_t observer,
    void *observer_user)
{
  if (chain == NULL) {
    return;
  }

  memset(chain, 0, sizeof(*chain));
  chain->device = device;
  chain->primary_provider = primary_provider;
  chain->primary_user = primary_user;
  chain->observer = observer;
  chain->observer_user = observer_user;
}

void cyclo_dxl_device_attach_read_view_chain(
    dxl_slave_t *slave,
    cyclo_dxl_read_view_chain_t *chain,
    cyclo_dxl_device_t *device,
    cyclo_dxl_read_view_provider_cb_t primary_provider,
    void *primary_user,
    cyclo_dxl_read_view_observer_cb_t observer,
    void *observer_user)
{
  if (chain == NULL) {
    return;
  }

  cyclo_dxl_read_view_chain_init(chain,
                                 device,
                                 primary_provider,
                                 primary_user,
                                 observer,
                                 observer_user);
  if (slave == NULL) {
    return;
  }

  dxl_slave_set_fast_read_view_callback(slave,
                                        cyclo_dxl_device_fast_read_view_cb,
                                        (void *)chain);
  dxl_slave_set_fast_unstuffed_read_view_callback(
      slave,
      cyclo_dxl_device_fast_unstuffed_read_view_cb,
      (void *)chain);
}

bool cyclo_dxl_device_prepare_chained_read_view(
    const cyclo_dxl_read_view_chain_t *chain,
    dxl_slave_t *slave,
    uint16_t address,
    uint16_t length,
    uint8_t status_error,
    bool force_unstuffed,
    dxl_fast_read_view_t *view)
{
  dxl_dispatch_context_t context;

  if (chain == NULL || chain->device == NULL || view == NULL) {
    return false;
  }

  context = dxl_slave_get_dispatch_context(slave);
  if (chain->observer != NULL) {
    chain->observer(address, length, chain->observer_user);
  }
  if (chain->primary_provider != NULL &&
      chain->primary_provider(address,
                              length,
                              force_unstuffed,
                              context,
                              view,
                              chain->primary_user)) {
    return true;
  }

  if (force_unstuffed) {
    return cyclo_dxl_device_prepare_indirect_unstuffed_fast_read_view(
        chain->device, address, length, view);
  }

  return cyclo_dxl_device_prepare_indirect_fast_read_view(
      chain->device, address, length, status_error, view);
}

bool cyclo_dxl_device_fast_read_view_cb(dxl_slave_t *slave,
                                        uint16_t address,
                                        uint16_t length,
                                        uint8_t status_error,
                                        dxl_fast_read_view_t *view,
                                        void *user_data)
{
  return cyclo_dxl_device_prepare_chained_read_view(
      (const cyclo_dxl_read_view_chain_t *)user_data,
      slave,
      address,
      length,
      status_error,
      false,
      view);
}

bool cyclo_dxl_device_fast_unstuffed_read_view_cb(dxl_slave_t *slave,
                                                  uint16_t address,
                                                  uint16_t length,
                                                  uint8_t status_error,
                                                  dxl_fast_read_view_t *view,
                                                  void *user_data)
{
  return cyclo_dxl_device_prepare_chained_read_view(
      (const cyclo_dxl_read_view_chain_t *)user_data,
      slave,
      address,
      length,
      status_error,
      true,
      view);
}

dxl_dispatch_decision_t cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
    dxl_slave_t *slave,
    dxl_dispatch_context_t context,
    uint8_t packet_id,
    uint8_t instruction,
    const uint8_t *packet,
    uint16_t packet_length,
    uint16_t total_length,
    void *user_data)
{
  (void)slave;
  (void)packet_id;
  (void)packet;
  (void)packet_length;
  (void)total_length;
  (void)user_data;

  if (context != DXL_DISPATCH_CONTEXT_REALTIME) {
    return DXL_DISPATCH_DECISION_ALLOW;
  }

  switch (instruction) {
    case DXL_INST_PING:
    case DXL_INST_FAST_SYNC_READ:
    case DXL_INST_FAST_BULK_READ:
      return DXL_DISPATCH_DECISION_ALLOW;
    default:
      return DXL_DISPATCH_DECISION_DEFER;
  }
}

void cyclo_dxl_device_guarded_reboot(cyclo_dxl_device_t *device)
{
  cyclo_boot_policy_t policy;

  if (!cyclo_dxl_device_persistence_is_resolved(device) ||
      !build_boot_policy(device, &policy)) {
    return;
  }
  cyclo_boot_policy_request_reboot(&policy);
}

void cyclo_dxl_device_guarded_bootloader_entry(cyclo_dxl_device_t *device)
{
  cyclo_boot_policy_t policy;

  if (!cyclo_dxl_device_persistence_is_resolved(device) ||
      !build_boot_policy(device, &policy)) {
    return;
  }
  cyclo_boot_policy_request_bootloader(&policy);
}
