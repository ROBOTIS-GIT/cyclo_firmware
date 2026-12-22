#ifndef CYCLO_DXL_DEVICE_H_
#define CYCLO_DXL_DEVICE_H_

#include <stdbool.h>
#include <stdint.h>

#include "cyclo_dxl_timing_profile.h"
#include "cyclo_ct_snapshot.h"
#include "dxl_control_table.h"
#include "dxl_hal.h"
#include "dxl_slave.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CYCLO_DXL_DEFAULT_PROCESS_BYTE_BUDGET 1024u
#define CYCLO_DXL_DEFAULT_IDLE_DRAIN_ITERATIONS 1u
#define CYCLO_DXL_DEFAULT_SERVICE_DRAIN_ITERATIONS 1u
#define CYCLO_DXL_DEFAULT_RESET_GUARD_US 2000u
#define CYCLO_DXL_DEVICE_UNUSED_ADDR 0xFFFFu

typedef enum {
  CYCLO_DXL_PERSISTENCE_UNSPECIFIED = 0,
  /* Commit later from the bounded foreground slow-service path. */
  CYCLO_DXL_PERSISTENCE_HOOK = 1,
  CYCLO_DXL_PERSISTENCE_EXTERNAL = 2,
  CYCLO_DXL_PERSISTENCE_VOLATILE = 3,
} cyclo_dxl_persistence_mode_t;

typedef enum {
  CYCLO_DXL_PERSIST_STATE_CLEAN = 0,
  CYCLO_DXL_PERSIST_STATE_PENDING = 1,
  CYCLO_DXL_PERSIST_STATE_COMMITTING = 2,
  CYCLO_DXL_PERSIST_STATE_VERIFIED = 3,
  CYCLO_DXL_PERSIST_STATE_STARVED = 4,
  CYCLO_DXL_PERSIST_STATE_FAILED = 5,
} cyclo_dxl_persist_state_t;

typedef enum {
  CYCLO_DXL_PERSIST_ERROR_NONE = 0,
  CYCLO_DXL_PERSIST_ERROR_DEADLINE = 1,
  CYCLO_DXL_PERSIST_ERROR_MISSING_HOOK = 2,
  CYCLO_DXL_PERSIST_ERROR_COMMIT_FAILED = 3,
} cyclo_dxl_persist_error_t;

typedef struct {
  void (*refresh_dynamic_ct)(uint16_t address, uint16_t length, void *user);
  void (*on_fast_write)(uint16_t address, uint16_t length, void *user);
  void (*on_control_write)(uint16_t address, uint16_t length, void *user);
  void (*apply_id)(uint8_t id, void *user);
  bool (*apply_baud)(uint8_t baud_index, void *user);
  void (*apply_return_delay)(uint8_t return_delay, void *user);
  void (*apply_status_return_level)(uint8_t level, void *user);
  bool (*persist_now)(void *user);
  bool (*factory_defaults)(uint8_t option, void *user);
  void (*request_reboot)(void *user);
  void (*request_bootloader)(void *user);
  uint32_t (*now_ms)(void *user);
  void (*delay_us)(uint32_t us, void *user);
} cyclo_dxl_device_hooks_t;

typedef struct {
  dxl_slave_t *slave;
  dxl_hal_t *hal;
  dxl_control_table_t *ct;
  uint8_t *ct_data;
  uint16_t ct_size;

  uint16_t id_addr;
  uint16_t baud_addr;
  uint16_t return_delay_addr;
  uint16_t status_return_level_addr;

  uint16_t process_byte_budget;
  uint8_t idle_drain_iterations;
  uint8_t service_drain_iterations;
  uint32_t reset_guard_us;
  uint32_t persist_idle_ms;
  uint32_t persist_max_pending_ms;
  bool defer_persist_until_idle;
  cyclo_dxl_persistence_mode_t persistence_mode;
  cyclo_ct_publish_gate_t *read_capture_gate;
  cyclo_ct_snapshot_dxl_capture_release_t *read_capture_release_state;

  const cyclo_dxl_device_hooks_t *hooks;
  void *user;
} cyclo_dxl_device_config_t;

typedef struct {
  cyclo_dxl_device_config_t cfg;
  uint8_t initialized;
  uint8_t id_apply_pending;
  uint8_t baud_apply_pending;
  uint8_t return_delay_apply_pending;
  uint8_t status_return_level_apply_pending;
  uint8_t baud_apply_failed;
  uint8_t persist_pending;
  uint8_t post_write_defer_count;
  cyclo_dxl_persist_state_t persist_state;
  cyclo_dxl_persist_error_t persist_last_error;
  uint32_t persist_not_before_ms;
  uint32_t persist_requested_ms;
  uint32_t persist_deadline_ms;
  uint32_t persist_last_activity_ms;
  uint32_t persist_last_rx_packet_count;
  uint32_t persist_last_tx_packet_count;
  uint32_t persist_request_count;
  uint32_t persist_attempt_count;
  uint32_t persist_success_count;
  uint32_t persist_failure_count;
  uint32_t persist_starvation_count;
  uint32_t persist_generation;
  uint32_t baud_apply_attempt_count;
  uint32_t baud_apply_failure_count;
} cyclo_dxl_device_t;

typedef bool (*cyclo_dxl_read_view_provider_cb_t)(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    dxl_fast_read_view_t *view,
    void *user);

typedef void (*cyclo_dxl_read_view_observer_cb_t)(uint16_t address,
                                                  uint16_t length,
                                                  void *user);

typedef struct {
  cyclo_dxl_device_t *device;
  cyclo_dxl_read_view_provider_cb_t primary_provider;
  void *primary_user;
  cyclo_dxl_read_view_observer_cb_t observer;
  void *observer_user;
} cyclo_dxl_read_view_chain_t;

typedef struct {
  dxl_slave_t *slave;
  dxl_hal_t *hal;
  dxl_control_table_t *ct;
  uint8_t id;
  uint16_t model_number;
  uint8_t firmware_version;
  uint8_t status_return_level;
  uint16_t return_delay_us;
  const cyclo_dxl_runtime_profile_t *runtime_profile;
  dxl_reboot_cb_t reboot_cb;
  dxl_bootloader_entry_cb_t bootloader_entry_cb;
  dxl_reset_prepare_cb_t reset_prepare_cb; /**< Optional durable pre-status reset hook */
  dxl_reset_cb_t reset_cb;
  dxl_fast_read_cb_t fast_read_cb;
  dxl_fast_write_notify_cb_t fast_write_notify_cb;
  void *fast_user_data;
  dxl_dispatch_policy_cb_t dispatch_policy_cb;
  void *dispatch_policy_user_data;
} cyclo_dxl_slave_setup_config_t;

bool cyclo_dxl_device_init(cyclo_dxl_device_t *device,
                           const cyclo_dxl_device_config_t *config);
bool cyclo_dxl_device_validate_config(const cyclo_dxl_device_config_t *config);
bool cyclo_dxl_device_apply_slave_runtime_profile(
    dxl_slave_t *slave,
    const cyclo_dxl_runtime_profile_t *profile);
bool cyclo_dxl_device_setup_slave(
    const cyclo_dxl_slave_setup_config_t *config);
void cyclo_dxl_device_config_init(cyclo_dxl_device_config_t *config,
                                  dxl_slave_t *slave,
                                  dxl_hal_t *hal,
                                  dxl_control_table_t *ct,
                                  uint8_t *ct_data,
                                  uint16_t ct_size,
                                  uint16_t id_addr,
                                  uint16_t baud_addr,
                                  uint16_t return_delay_addr,
                                  uint16_t status_return_level_addr);
void cyclo_dxl_device_apply_defaults(cyclo_dxl_device_config_t *config);
void cyclo_dxl_device_apply_timing_profile(
    cyclo_dxl_device_config_t *config,
    const cyclo_dxl_timing_profile_t *profile);
void cyclo_dxl_device_apply_runtime_profile(
    cyclo_dxl_device_config_t *config,
    const cyclo_dxl_runtime_profile_t *profile);
void cyclo_dxl_device_notify_write(cyclo_dxl_device_t *device,
                                   uint16_t address,
                                   uint16_t length);
void cyclo_dxl_device_notify_write_cb(uint16_t address,
                                      uint16_t length,
                                      void *user_data);
bool cyclo_dxl_device_request_persist(cyclo_dxl_device_t *device);
void cyclo_dxl_device_process_pending(cyclo_dxl_device_t *device);
/*
 * True while a previously notified control-table write still requires a
 * bounded foreground follow-up (post-response defer, persistence, or live
 * link/configuration apply). A latched terminal failure is not "pending."
 */
bool cyclo_dxl_device_has_pending_control_work(
    const cyclo_dxl_device_t *device);
/*
 * True only when hook-owned persistence is durable and every associated live
 * ID/baud/return-policy mutation has completed. A verified flash commit with a
 * failed or still-pending UART transition is deliberately unresolved.
 */
bool cyclo_dxl_device_persistence_is_resolved(
    const cyclo_dxl_device_t *device);
/*
 * Recovery hook for a hook- or external-persistence caller that synchronously
 * verified durable state and either applied the matching live link state or
 * will immediately reset into that state before processing more protocol work
 * (for example, factory reset). It cancels superseded deferred work; callers
 * must not use it merely to clear an error. Volatile persistence cannot be
 * reconciled as durable state.
 */
bool cyclo_dxl_device_reconcile_persisted_live_state(
    cyclo_dxl_device_t *device);
bool cyclo_dxl_device_prepare_read_view(cyclo_dxl_device_t *device,
                                        uint16_t address,
                                        uint16_t length,
                                        const uint8_t **data_ptr);
bool cyclo_dxl_device_prepare_fast_read_view(cyclo_dxl_device_t *device,
                                             uint16_t address,
                                             uint16_t length,
                                             uint8_t status_error,
                                             dxl_fast_read_view_t *view);
bool cyclo_dxl_device_prepare_unstuffed_fast_read_view(cyclo_dxl_device_t *device,
                                                       uint16_t address,
                                                       uint16_t length,
                                                       dxl_fast_read_view_t *view);
bool cyclo_dxl_device_prepare_indirect_fast_read_view(cyclo_dxl_device_t *device,
                                                      uint16_t address,
                                                      uint16_t length,
                                                      uint8_t status_error,
                                                      dxl_fast_read_view_t *view);
bool cyclo_dxl_device_prepare_indirect_unstuffed_fast_read_view(cyclo_dxl_device_t *device,
                                                                uint16_t address,
                                                                uint16_t length,
                                                                dxl_fast_read_view_t *view);
void cyclo_dxl_read_view_chain_init(
    cyclo_dxl_read_view_chain_t *chain,
    cyclo_dxl_device_t *device,
    cyclo_dxl_read_view_provider_cb_t primary_provider,
    void *primary_user,
    cyclo_dxl_read_view_observer_cb_t observer,
    void *observer_user);
void cyclo_dxl_device_attach_read_view_chain(
    dxl_slave_t *slave,
    cyclo_dxl_read_view_chain_t *chain,
    cyclo_dxl_device_t *device,
    cyclo_dxl_read_view_provider_cb_t primary_provider,
    void *primary_user,
    cyclo_dxl_read_view_observer_cb_t observer,
    void *observer_user);
bool cyclo_dxl_device_prepare_chained_read_view(
    const cyclo_dxl_read_view_chain_t *chain,
    dxl_slave_t *slave,
    uint16_t address,
    uint16_t length,
    uint8_t status_error,
    bool force_unstuffed,
    dxl_fast_read_view_t *view);
bool cyclo_dxl_device_fast_read_view_cb(dxl_slave_t *slave,
                                        uint16_t address,
                                        uint16_t length,
                                        uint8_t status_error,
                                        dxl_fast_read_view_t *view,
                                        void *user_data);
bool cyclo_dxl_device_fast_unstuffed_read_view_cb(dxl_slave_t *slave,
                                                  uint16_t address,
                                                  uint16_t length,
                                                  uint8_t status_error,
                                                  dxl_fast_read_view_t *view,
                                                  void *user_data);
dxl_dispatch_decision_t cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
    dxl_slave_t *slave,
    dxl_dispatch_context_t context,
    uint8_t packet_id,
    uint8_t instruction,
    const uint8_t *packet,
    uint16_t packet_length,
    uint16_t total_length,
    void *user_data);
void cyclo_dxl_device_guarded_reboot(cyclo_dxl_device_t *device);
void cyclo_dxl_device_guarded_bootloader_entry(cyclo_dxl_device_t *device);

#ifdef __cplusplus
}
#endif

#endif
