#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "services/c5_dxl_health.h"
#include "dxl/k1_dxl_table.h"
#include "services/bms_modbus_protocol.h"
#include "services/k1_status_policy.h"

uint8_t led_service_get_mode(void) { return K1_LED_MODE_STATUS_AUTO; }
uint8_t led_service_get_user_brightness(void) { return 255u; }
uint8_t led_service_get_user_red(void) { return 0u; }
uint8_t led_service_get_user_green(void) { return 96u; }
uint8_t led_service_get_user_blue(void) { return 255u; }
uint8_t led_service_get_policy(void) { return K1_STATUS_LED_POLICY_AUTO; }
uint8_t led_service_get_count(void) { return 14u; }

static k1_dxl_table_runtime_t normal_runtime(void)
{
  const k1_dxl_table_runtime_t runtime = {
    .master_seen = 1u,
    .master_active = 1u,
    .master_last_packet_age_ms = 1u,
    .crsf_signal_known = 1u,
    .crsf_seen = 1u,
    .crsf_failsafe = 0u,
  };
  return runtime;
}

static void test_bms_led_status_priority(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_NORMAL);

  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_ONLINE);
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 1u);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 0u);
  k1_dxl_table_write16(K1_CT_BMS_VALID_MASK, 1u);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE, 1u);
  runtime.crsf_failsafe = 1u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_FAULT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_BMS_FAULT) != 0u);

  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_STALE);
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_FAULT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_BMS_COMM_ERROR) != 0u);

  /* Only another valid snapshot may clear the latched battery fault. */
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE, 0u);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_ELRS_FAILSAFE);

  runtime.crsf_failsafe = 0u;
  runtime.crsf_seen = 0u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_COMM_ERROR);

  runtime.crsf_seen = 1u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_COMM_ERROR);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_BMS_COMM_ERROR) != 0u);
}

static void test_transport_fault_and_passthrough_priority(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  runtime.dxl_transport_fault = 1u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_FAULT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_DXL_TRANSPORT_FAULT) != 0u);

  runtime.dxl_transport_fault = 0u;
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE,
                      K1_PASSTHROUGH_STATE_PENDING);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_PASSTHROUGH_PENDING);

  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE,
                      K1_PASSTHROUGH_STATE_ACTIVE);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE);
}

static void test_led_safety_override_policy(void)
{
  assert(k1_status_policy_select(K1_STATUS_FLAG_BMS_FAULT |
                                 K1_STATUS_FLAG_DXL_TRANSPORT_FAULT,
                                 K1_PASSTHROUGH_STATE_DXL) ==
         K1_SYSTEM_STATUS_BMS_FAULT);
  assert(k1_status_policy_is_safety(K1_SYSTEM_STATUS_BMS_FAULT));
  assert(k1_status_policy_is_safety(K1_SYSTEM_STATUS_FAULT));
  assert(k1_status_policy_is_safety(K1_SYSTEM_STATUS_ELRS_FAILSAFE));
  assert(!k1_status_policy_is_safety(K1_SYSTEM_STATUS_BMS_COMM_ERROR));
  assert(k1_status_policy_overrides_user(K1_SYSTEM_STATUS_BMS_FAULT));
  assert(k1_status_policy_brightness(K1_SYSTEM_STATUS_BMS_FAULT, 0u, 0u) ==
         32u);
  assert(k1_status_policy_brightness(K1_SYSTEM_STATUS_NORMAL, 0u, 0u) == 0u);
  assert(k1_status_policy_brightness(K1_SYSTEM_STATUS_NORMAL, 1u, 0u) == 32u);
}

static void test_bms_persistent_loss_policy(void)
{
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_DISABLED));
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_IDLE));
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_POLLING));
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_ONLINE));
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_DEGRADED));
  assert(!k1_status_policy_bms_comm_lost(K1_BMS_STATE_PASSTHROUGH));
  assert(k1_status_policy_bms_comm_lost(K1_BMS_STATE_STALE));
  assert(k1_status_policy_bms_comm_lost(K1_BMS_STATE_ERROR));
}

static void test_overcurrent_led_requires_one_continuous_second(void)
{
  k1_bms_fault_led_gate_t gate = {0};

  assert(!k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 1000u));
  assert(!k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 1999u));
  assert(k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 2000u));
  assert(!k1_bms_fault_led_gate_update(
    &gate, false, K1_BMS_FAULT_CODE_OVERCURRENT, 2001u));
  assert(!k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 2500u));
  assert(!k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 3000u));
  assert(k1_bms_fault_led_gate_update(
    &gate, true, K1_BMS_FAULT_CODE_OVERCURRENT, 3500u));
  assert(k1_bms_fault_led_gate_update(&gate, true, 0x01u, 3501u));
}

static void test_overcurrent_system_status_is_immediate(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();
  k1_bms_fault_led_gate_t gate = {0};
  uint16_t flags;

  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_ONLINE);
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 1u);
  k1_dxl_table_write16(K1_CT_BMS_VALID_MASK, 1u);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE, 1u);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_CODE,
                      K1_BMS_FAULT_CODE_OVERCURRENT);

  uint32_t now_ms = 1000u;
  k1_dxl_table_refresh_runtime(&runtime);
  flags = k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS);
  assert((flags & K1_STATUS_FLAG_BMS_FAULT) != 0u);
  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_FAULT);
  assert(k1_status_policy_select_led(
           &gate, flags, K1_PASSTHROUGH_STATE_DXL,
           K1_BMS_FAULT_CODE_OVERCURRENT, now_ms) ==
         K1_SYSTEM_STATUS_NORMAL);

  now_ms = 1999u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_status_policy_select_led(
           &gate, flags, K1_PASSTHROUGH_STATE_DXL,
           K1_BMS_FAULT_CODE_OVERCURRENT, now_ms) ==
         K1_SYSTEM_STATUS_NORMAL);

  now_ms = 2000u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_status_policy_select_led(
           &gate, flags, K1_PASSTHROUGH_STATE_DXL,
           K1_BMS_FAULT_CODE_OVERCURRENT, now_ms) ==
         K1_SYSTEM_STATUS_BMS_FAULT);
}

static void test_bms_comm_events_ignore_startup_transients(void)
{
  k1_bms_comm_event_tracker_t tracker = {0};
  k1_bms_comm_event_tracker_t missing_tracker = {0};

  assert(k1_bms_comm_event_tracker_update(&tracker, true, 650u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&tracker, false, 1000u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&tracker, false, 2000u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&tracker, true, 2500u) ==
         K1_BMS_COMM_EVENT_LOST);
  assert(k1_bms_comm_event_tracker_update(&tracker, true, 2600u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&tracker, false, 2700u) ==
         K1_BMS_COMM_EVENT_RECOVERED);

  assert(k1_bms_comm_event_tracker_update(&missing_tracker, true, 650u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&missing_tracker, true, 1999u) ==
         K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_update(&missing_tracker, true, 2000u) ==
         K1_BMS_COMM_EVENT_LOST);
}

static void test_active_status_priority_all_combinations(void)
{
  static const uint16_t ordered_flags[] = {
    K1_STATUS_FLAG_BMS_FAULT,
    K1_STATUS_FLAG_DXL_TRANSPORT_FAULT,
    K1_STATUS_FLAG_CRSF_FAILSAFE,
    K1_STATUS_FLAG_BMS_COMM_ERROR,
    K1_STATUS_FLAG_BOOTLOADER_PENDING,
    K1_STATUS_FLAG_PASSTHROUGH,
    K1_STATUS_FLAG_ELRS_NO_SIGNAL,
    K1_STATUS_FLAG_MASTER_TIMEOUT,
  };
  static const uint8_t ordered_states[] = {
    K1_SYSTEM_STATUS_BMS_FAULT,
    K1_SYSTEM_STATUS_FAULT,
    K1_SYSTEM_STATUS_ELRS_FAILSAFE,
    K1_SYSTEM_STATUS_BMS_COMM_ERROR,
    K1_SYSTEM_STATUS_BOOTLOADER_PENDING,
    K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE,
    K1_SYSTEM_STATUS_ELRS_NO_SIGNAL,
    K1_SYSTEM_STATUS_MASTER_TIMEOUT,
  };

  for (uint16_t flags = 0u; flags < 1024u; ++flags) {
    uint8_t expected = K1_SYSTEM_STATUS_NORMAL;
    for (unsigned i = 0u; i < sizeof(ordered_flags) / sizeof(ordered_flags[0]); ++i) {
      if ((flags & ordered_flags[i]) != 0u) {
        expected = ordered_states[i];
        break;
      }
    }
    assert(k1_status_policy_select(flags, K1_PASSTHROUGH_STATE_ACTIVE) == expected);
    if (expected == K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE) {
      expected = K1_SYSTEM_STATUS_PASSTHROUGH_PENDING;
    }
    assert(k1_status_policy_select(flags, K1_PASSTHROUGH_STATE_PENDING) == expected);
  }
}

static void test_fault_display_follows_current_state(void)
{
  k1_status_display_t display = {0};

  k1_status_display_init(&display, K1_SYSTEM_STATUS_NORMAL, 0u);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_FAULT, 10u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_FAULT);
  assert(k1_status_display_elapsed_ms(&display, 110u) == 100u);

  assert(!k1_status_display_update(&display, K1_SYSTEM_STATUS_FAULT, 111u));
  assert(k1_status_display_elapsed_ms(&display, 111u) == 101u);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_ELRS_FAILSAFE, 112u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_ELRS_FAILSAFE);
  assert(k1_status_display_elapsed_ms(&display, 112u) == 0u);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_MASTER_TIMEOUT, 113u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_MASTER_TIMEOUT);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_NORMAL, 114u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_NORMAL);

  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_FAULT, 2000u));
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_BMS_FAULT,
                                  2010u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_BMS_FAULT);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_FAULT, 2020u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_FAULT);
  k1_status_display_init(&display, K1_SYSTEM_STATUS_FAULT, UINT32_MAX - 10u);
  assert(k1_status_display_update(&display, K1_SYSTEM_STATUS_NORMAL, 5u));
  assert(k1_status_display_state(&display) == K1_SYSTEM_STATUS_NORMAL);
  assert(k1_status_display_elapsed_ms(&display, 15u) == 10u);
}

static void test_bms_config_requests_persistence(void)
{
  uint8_t change_flags = K1_DXL_TABLE_WRITE_CHANGE_NONE;
  const uint8_t disabled = 0u;
  const uint8_t stale_timeout_ms[] = { 0xacu, 0x0du };

  assert(k1_dxl_table_write(K1_CT_BMS_ENABLE,
                            &disabled,
                            sizeof(disabled),
                            &change_flags));
  assert((change_flags & K1_DXL_TABLE_WRITE_CHANGE_PERSIST) != 0u);

  change_flags = K1_DXL_TABLE_WRITE_CHANGE_NONE;
  assert(k1_dxl_table_write(K1_CT_BMS_STALE_TIMEOUT_MS,
                            stale_timeout_ms,
                            sizeof(stale_timeout_ms),
                            &change_flags));
  assert((change_flags & K1_DXL_TABLE_WRITE_CHANGE_PERSIST) != 0u);
}

static void test_enabled_bms_initial_error_is_reported(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_ERROR);
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
  k1_dxl_table_refresh_runtime(&runtime);

  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_BMS_COMM_ERROR);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_BMS_COMM_ERROR) != 0u);
}

static void test_unknown_crsf_during_startup_keeps_master_wait_state(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  runtime.master_seen = 0u;
  runtime.master_active = 0u;
  runtime.master_last_packet_age_ms = UINT32_MAX;
  runtime.crsf_signal_known = 0u;
  runtime.crsf_seen = 0u;
  runtime.crsf_failsafe = 1u;
  k1_dxl_table_refresh_runtime(&runtime);

  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_MASTER_TIMEOUT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_ELRS_NO_SIGNAL) == 0u);
}

static void test_master_age_does_not_wrap_after_16_bit_range(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  runtime.master_last_packet_age_ms = UINT16_MAX + 1u;
  k1_dxl_table_refresh_runtime(&runtime);

  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_MASTER_TIMEOUT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_MASTER_TIMEOUT) != 0u);
  assert(k1_dxl_table_read16(K1_CT_MASTER_LAST_PACKET_AGE_MS) ==
         UINT16_MAX);
}

static uint16_t refresh_master(c5_dxl_master_t *master, uint32_t now_ms)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();
  runtime.master_seen = master->seen;
  runtime.master_active = master->active;
  runtime.master_last_packet_age_ms = c5_dxl_master_age_ms(master, now_ms);
  const uint16_t flags = k1_dxl_table_refresh_runtime(&runtime);
  assert(flags == k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS));
  if ((flags & K1_STATUS_FLAG_MASTER_TIMEOUT) != 0u) {
    master->active = 0u;
  }
  return flags & (K1_STATUS_FLAG_MASTER_SEEN | K1_STATUS_FLAG_MASTER_TIMEOUT);
}

static void test_master_deadline_and_tick_wrap(void)
{
  const uint16_t seen = K1_STATUS_FLAG_MASTER_SEEN;
  const uint16_t timeout = K1_STATUS_FLAG_MASTER_TIMEOUT;
  c5_dxl_master_t master = {0};
  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_write16(K1_CT_MASTER_TIMEOUT_MS, 0u);
  assert(refresh_master(&master, 7u) == timeout);
  assert(k1_dxl_table_read16(K1_CT_MASTER_TIMEOUT_MS) == K1_MASTER_TIMEOUT_DEFAULT_MS);
  assert(k1_dxl_table_read16(K1_CT_MASTER_LAST_PACKET_AGE_MS) == UINT16_MAX);
  k1_dxl_table_write16(K1_CT_MASTER_TIMEOUT_MS, 10u);
  c5_dxl_master_request(&master, UINT32_MAX - 5u);
  assert(refresh_master(&master, 4u) == seen);
  assert(master.age_ms == 10u);
  assert(refresh_master(&master, 5u) == (seen | timeout));
  k1_dxl_table_write16(K1_CT_MASTER_TIMEOUT_MS, 1000u);
  assert(refresh_master(&master, 6u) == (seen | timeout));
  assert(refresh_master(&master, UINT32_MAX - 6u) == (seen | timeout));
  assert(refresh_master(&master, 0u) == (seen | timeout));
  assert(master.age_ms == UINT32_MAX);
  assert(k1_dxl_table_read16(K1_CT_MASTER_LAST_PACKET_AGE_MS) == UINT16_MAX);
  c5_dxl_master_request(&master, 1u);
  assert(refresh_master(&master, 1u) == seen);
  assert(k1_dxl_table_read16(K1_CT_MASTER_LAST_PACKET_AGE_MS) == 0u);
}

static void test_inactive_master_cannot_revive_from_wrapped_age(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();

  k1_dxl_table_init(1u, 144u);
  runtime.master_active = 0u;
  runtime.master_last_packet_age_ms = 5u;
  k1_dxl_table_refresh_runtime(&runtime);

  assert(k1_dxl_table_read8(K1_CT_SYSTEM_STATUS_STATE) ==
         K1_SYSTEM_STATUS_MASTER_TIMEOUT);
  assert((k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) &
          K1_STATUS_FLAG_MASTER_TIMEOUT) != 0u);
}

static void test_clock_publication(void)
{
  const uint32_t times[] = {0u, 5u, 32767u, 32768u, UINT32_MAX, 0u, 17u};
  const k1_dxl_table_runtime_t runtime = normal_runtime();
  k1_dxl_table_init(1u, 144u);
  for (unsigned i = 0u; i < sizeof(times) / sizeof(times[0]); ++i) {
    k1_dxl_table_publish_clock(times[i]);
    k1_dxl_table_refresh_runtime(&runtime);
    assert(k1_dxl_table_read32(K1_CT_UPTIME_MS) == times[i]);
    assert(k1_dxl_table_read16(K1_CT_REALTIME_TICK_MS) == (times[i] & 0x7fffu));
  }
  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_publish_clock(17u);
  assert(k1_dxl_table_read32(K1_CT_UPTIME_MS) == 17u);
}

static void test_hardware_error_contract(void)
{
  k1_dxl_table_runtime_t runtime = normal_runtime();
  k1_dxl_table_init(1u, 144u);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == 0u);
  assert(!k1_dxl_table_range_writable(K1_CT_HW_ERROR, 1u));
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read16(K1_CT_SYSTEM_STATUS_FLAGS) == 5u);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == 0u);

  /* Communication/RC/maintenance states are not hardware faults. */
  runtime.master_active = 0u;
  runtime.crsf_failsafe = 1u;
  k1_dxl_table_write8(K1_CT_ESTOP_ACTIVE, 1u);
  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_STALE);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_ACTIVE);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == 0u);

  runtime.dxl_transport_fault = 1u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == K1_HW_ERROR_DXL_TRANSPORT);

  k1_dxl_table_write16(K1_CT_BMS_VALID_MASK, 1u);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE, 1u);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_CODE, K1_BMS_FAULT_CODE_OVERCURRENT);
  k1_dxl_table_publish_bms_fault();
  /* Real errors are immediate, including a fault retained during BMS loss. */
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) ==
         (K1_HW_ERROR_BMS_FAULT | K1_HW_ERROR_DXL_TRANSPORT));
  uint8_t value = 0u;
  assert(k1_dxl_table_read(K1_CT_HW_ERROR, &value, 1u));
  assert(value == 3u);

  runtime.dxl_transport_fault = 0u;
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == K1_HW_ERROR_BMS_FAULT);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE, 0u);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(K1_CT_HW_ERROR) == 0u);
}

static void test_soft_start_is_read_only_zero(void)
{
  const uint8_t request[3] = {1u, 0xd0u, 0x07u};
  k1_dxl_table_runtime_t runtime = normal_runtime();
  k1_dxl_table_init(1u, 144u);
  assert(k1_dxl_table_read8(303u) == 0u);
  assert(k1_dxl_table_read16(304u) == 0u);
  for (uint16_t address = 303u; address < 306u; ++address) {
    assert(!k1_dxl_table_range_writable(address, 1u));
    assert(!k1_dxl_table_write(address, request, 1u, NULL));
    /* Even a previously configured indirect slot cannot bypass protection. */
    k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE, address);
    assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_WRITE, request, 1u, NULL));
  }
  assert(!k1_dxl_table_write(303u, request, sizeof(request), NULL));
  /* Publishing status repairs even stale bytes left in the raw table. */
  k1_dxl_table_write8(K1_CT_FET_SOFT_START_ENABLE, 1u);
  k1_dxl_table_write16(K1_CT_FET_SOFT_START_RAMP_MS, UINT16_MAX);
  k1_dxl_table_refresh_runtime(&runtime);
  assert(k1_dxl_table_read8(303u) == 0u);
  assert(k1_dxl_table_read16(304u) == 0u);
}

static void test_remote2_passthrough_target(void)
{
  k1_dxl_table_init(1u, 144u);
  uint8_t changes = 0;
  const uint8_t target = 3, invalid = 4;
  assert(k1_dxl_table_write(K1_CT_PASSTHROUGH_TARGET, &target, 1, &changes));
  assert(k1_dxl_table_read8(K1_CT_PASSTHROUGH_TARGET) == 3);
  assert(!k1_dxl_table_write(K1_CT_PASSTHROUGH_TARGET, &invalid, 1, &changes));
  assert(k1_dxl_table_read8(K1_CT_PASSTHROUGH_TARGET) == 3);
}

static void test_bms_current_layout(void)
{
  enum { CURRENT32 = 278, SOC = 282, SOH = 283, TEMP = 284, TTF = 286, TTE = 288 };
  k1_dxl_table_init(1, 144);
  assert(k1_dxl_table_size() == 1864u);
  assert(K1_CT_BMS_SOC == SOC && K1_CT_BMS_SOH == SOH);
  assert(K1_CT_BMS_TEMPERATURE_DECI_C == TEMP && K1_CT_BMS_TTF_MIN == TTF);
  assert(K1_CT_BMS_TTE_MIN == TTE && K1_CT_BMS_RAW_STATUS == 294);
  k1_dxl_table_write8(K1_CT_BMS_SOC, 37);
  k1_dxl_table_write8(K1_CT_BMS_SOH, 81);
  k1_dxl_table_write32(CURRENT32, (uint32_t)-80000);
  k1_dxl_table_write16(TEMP, (uint16_t)-100);
  k1_dxl_table_write16(TTF, 123);
  k1_dxl_table_write16(TTE, 456);
  uint8_t raw[4], changes = 0;
  assert(k1_dxl_table_read(CURRENT32, raw, sizeof(raw)));
  assert(raw[0] == 0x80 && raw[1] == 0xc7 && raw[2] == 0xfe && raw[3] == 0xff);
  for (uint16_t a = CURRENT32; a < TTE + 2u; ++a) {
    assert(!k1_dxl_table_range_writable(a, 1));
    assert(!k1_dxl_table_write(a, raw, 1, &changes));
  }
  for (uint16_t i = 0; i < 4; ++i)
    k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_READ + i * 2u, CURRENT32 + i);
  assert(k1_dxl_table_read(K1_CT_INDIRECT_DATA_READ, raw, sizeof(raw)));
  assert(raw[0] == 0x80 && raw[1] == 0xc7 && raw[2] == 0xfe && raw[3] == 0xff);
  assert(k1_dxl_table_read8(K1_CT_BMS_SOC) == 37);
  assert(k1_dxl_table_read8(SOC) == 37 && k1_dxl_table_read8(SOH) == 81);
  assert((int16_t)k1_dxl_table_read16(TEMP) == -100);
  assert(k1_dxl_table_read16(TTF) == 123 && k1_dxl_table_read16(TTE) == 456);
}

static void test_missing_bms_retry_does_not_claim_recovery(void)
{
  k1_bms_comm_event_tracker_t tracker = {0};
  unsigned lost = 0, recovered = 0;
  for (uint32_t t = 0; t < 60000; t += 500) {
    k1_bms_comm_event_t event = k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_POLLING, t);
    assert(event == K1_BMS_COMM_EVENT_NONE);
    event = k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_ERROR, t + 150);
    lost += event == K1_BMS_COMM_EVENT_LOST;
    recovered += event == K1_BMS_COMM_EVENT_RECOVERED;
  }
  assert(lost == 1 && recovered == 0);
  assert(k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_ONLINE, 60000) == K1_BMS_COMM_EVENT_RECOVERED);
  assert(k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_ONLINE, 60500) == K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_ERROR, 61000) == K1_BMS_COMM_EVENT_LOST);
  assert(k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_DISABLED, 62000) == K1_BMS_COMM_EVENT_NONE);
  assert(k1_bms_comm_event_tracker_observe(&tracker, K1_BMS_STATE_PASSTHROUGH, 62500) == K1_BMS_COMM_EVENT_NONE);
}

static void test_read_across_indirect_boundaries(void)
{
  uint8_t result[K1_CT_INDIRECT_DATA_COUNT + 2u];
  k1_dxl_table_init(1, 144);
  const uint16_t last_mapping = K1_CT_INDIRECT_DATA_WRITE - 2u;
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE, K1_CT_FIRMWARE_VERSION);
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE + 2u, K1_CT_SIZE);
  k1_dxl_table_write16(last_mapping, K1_CT_REMOTE_FORMAT);
  k1_dxl_table_write8(K1_CT_INDIRECT_TABLE_END, 0xabu);
  assert(k1_dxl_table_read(K1_CT_INDIRECT_DATA_WRITE - 1u, result, sizeof(result)));
  assert(result[0] == (K1_CT_REMOTE_FORMAT >> 8));
  assert(result[1] == K1_FIRMWARE_VERSION && result[2] == 0u);
  assert(result[K1_CT_INDIRECT_DATA_COUNT] == K1_REMOTE_INTERFACE_VERSION);
  assert(result[K1_CT_INDIRECT_DATA_COUNT + 1u] == 0xabu);
}

static void test_read_view_resolves_only_requested_slots(void)
{
  const uint16_t map = K1_CT_INDIRECT_ADDRESS_READ;
  const uint16_t data = K1_CT_INDIRECT_DATA_READ;
  const uint8_t *ct = k1_dxl_table_const_data();
  k1_dxl_table_init(1, 144);
  assert(k1_dxl_table_read_view(0, 2) == ct);
  assert(!k1_dxl_table_read_view(0, 0));
  assert(!k1_dxl_table_read_view(K1_CT_SIZE - 1u, 2u));
  assert(!k1_dxl_table_read_view(UINT16_MAX, 2u));
  assert(!k1_dxl_table_read_view(1u, UINT16_MAX));

  k1_dxl_table_write8(data - 1u, 0xacu);
  k1_dxl_table_write8(data + 4u, 0xadu);
  k1_dxl_table_write8(K1_CT_SIZE - 1u, 0xabu);
  k1_dxl_table_write16(map, K1_CT_FIRMWARE_VERSION);
  k1_dxl_table_write16(map + 2u, K1_CT_REMOTE_CAPABILITIES);
  k1_dxl_table_write16(map + 4u, K1_CT_SIZE - 1u);
  k1_dxl_table_write16(map + 6u, data - 1u); /* Reject aliases to other slots. */
  const uint8_t *view = k1_dxl_table_read_view(data, 4u);
  assert(view == ct + data);
  assert(view[0] == K1_FIRMWARE_VERSION && view[1] == K1_REMOTE_CAPABILITIES_VALUE);
  assert(view[2] == 0xabu && view[3] == 0u);
  assert(ct[data - 1u] == 0xacu && ct[data + 4u] == 0xadu);

  /* A later capture must observe a remap, an unmap and a live update. */
  k1_dxl_table_write16(map, K1_CT_REMOTE_FORMAT);
  k1_dxl_table_write16(map + 2u, 0u);
  k1_dxl_table_write8(K1_CT_SIZE - 1u, 0x99u);
  view = k1_dxl_table_read_view(data, 3u);
  assert(view && view[0] == K1_REMOTE_INTERFACE_VERSION && view[1] == 0u && view[2] == 0x99u);
}

static void test_indirect_mapping_partial_and_full_writes(void)
{
  const uint16_t base = K1_CT_INDIRECT_ADDRESS_WRITE;
  uint8_t map[2u * K1_CT_INDIRECT_ADDRESS_COUNT] = {0};
  uint8_t previous[sizeof(map)];
  uint8_t changes = 0xffu;

  k1_dxl_table_init(1u, 144u);
  for (uint16_t i = 0; i < sizeof(map); i += 2u) {
    map[i] = K1_CT_STATUS_RETURN_LEVEL;
  }
  assert(k1_dxl_table_write(base, map, sizeof(map), &changes));
  assert(changes == K1_DXL_TABLE_WRITE_CHANGE_NONE);
  assert(k1_dxl_table_read(base, previous, sizeof(previous)));
  assert(!memcmp(previous, map, sizeof(map)));

  /* Both partial ends borrow the byte outside the write from the live table. */
  const uint8_t partial[] = {1u, K1_CT_ID, 0u, K1_CT_LED_MODE};
  assert(k1_dxl_table_write(base + 1u, partial, sizeof(partial), NULL));
  assert(k1_dxl_table_read16(base) == K1_CT_STATUS_RETURN_LEVEL + 256u);
  assert(k1_dxl_table_read16(base + 2u) == K1_CT_ID);
  assert(k1_dxl_table_read16(base + 4u) == K1_CT_LED_MODE);
  assert(k1_dxl_table_read(base, previous, sizeof(previous)));

  /* A bad final mapping must leave all earlier entries unchanged. */
  map[sizeof(map) - 2u] = (uint8_t)base;
  map[sizeof(map) - 1u] = (uint8_t)(base >> 8u);
  changes = 0xacu;
  assert(!k1_dxl_table_write(base, map, sizeof(map), &changes));
  assert(changes == 0xacu);
  assert(!memcmp(previous, k1_dxl_table_data() + base, sizeof(previous)));
  const uint8_t bad_high = (uint8_t)(K1_CT_INDIRECT_DATA_WRITE >> 8u);
  assert(!k1_dxl_table_write(base + sizeof(map) - 1u, &bad_high, 1u, NULL));
  assert(!memcmp(previous, k1_dxl_table_data() + base, sizeof(previous)));

  /* Zero unmaps a slot. Keep the high byte intact when replacing only the low byte. */
  const uint8_t zero[2] = {0};
  assert(k1_dxl_table_write(base, zero, 1u, NULL));
  assert(k1_dxl_table_read16(base) == 256u);
  assert(k1_dxl_table_write(base, zero, 2u, NULL));
  assert(k1_dxl_table_read16(base) == 0u);
}

static void test_same_field_rules_for_direct_and_mapped_bytes(void)
{
  const uint16_t poll = K1_CT_BMS_POLL_PERIOD_MS;
  k1_dxl_table_init(1u, 144u);
  k1_dxl_table_write16(poll, 500u);
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE, poll + 1u);

  const uint8_t too_short = 0u;
  uint8_t changes = 0xacu;
  assert(!k1_dxl_table_write(poll + 1u, &too_short, 1u, &changes));
  assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_WRITE, &too_short, 1u, &changes));
  assert(k1_dxl_table_read16(poll) == 500u && changes == 0xacu);

  const uint8_t longer = 2u;
  assert(k1_dxl_table_write(K1_CT_INDIRECT_DATA_WRITE, &longer, 1u, &changes));
  assert(k1_dxl_table_read16(poll) == 756u);
  assert(changes == K1_DXL_TABLE_WRITE_CHANGE_PERSIST);
  k1_dxl_table_write16(poll, 500u);
  assert(k1_dxl_table_write(poll + 1u, &longer, 1u, &changes));
  assert(k1_dxl_table_read16(poll) == 756u);
  assert(changes == K1_DXL_TABLE_WRITE_CHANGE_PERSIST);

  /* Different writable fields cannot be joined by a direct write. */
  const uint8_t adjacent[] = {0u, 0xf4u};
  assert(!k1_dxl_table_write(poll - 1u, adjacent, sizeof(adjacent), NULL));
  /* A read-only second target rejects the complete mapped request. */
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE + 2u, K1_CT_HW_ERROR);
  const uint8_t mixed[] = {1u, 0u};
  assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_WRITE, mixed, sizeof(mixed), NULL));
  assert(k1_dxl_table_read16(poll) == 756u);
}

int main(void)
{
  test_same_field_rules_for_direct_and_mapped_bytes();
  test_indirect_mapping_partial_and_full_writes();
  test_bms_current_layout();
  test_soft_start_is_read_only_zero();
  test_read_across_indirect_boundaries();
  test_read_view_resolves_only_requested_slots();
  test_missing_bms_retry_does_not_claim_recovery();
  assert(K1_HAT_BOARD_REVISION == 5u || K1_HAT_BOARD_REVISION == 7u);
  assert(K1_FIRMWARE_VERSION == 1u);
  test_remote2_passthrough_target();
  k1_dxl_table_init(1, 144);
  assert(k1_dxl_table_size() == 1864u);
  assert(k1_dxl_table_read16(K1_CT_MODEL_NUMBER) == K1_MODEL_NUMBER);
  assert(k1_dxl_table_read8(K1_CT_FIRMWARE_VERSION) == K1_FIRMWARE_VERSION);
  assert(k1_dxl_table_read16(K1_CT_REMOTE_FORMAT) == 1u);
  assert(k1_dxl_table_read16(K1_CT_REMOTE_CAPABILITIES) == 33u);
  assert(k1_dxl_table_read16(K1_CT_REMOTE2_BASE + K1_REMOTE_RC_AGE) == UINT16_MAX);
  assert(k1_dxl_table_read16(K1_CT_REMOTE1_BASE + K1_REMOTE_MIMIC_SLOT) == UINT16_MAX);
  for (uint16_t address = 1600; address < K1_CT_SIZE; ++address)
    assert(!k1_dxl_table_range_writable(address, 1));
  uint8_t raw[2];
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_READ, K1_CT_REMOTE_FORMAT);
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_READ + 2, K1_CT_REMOTE_FORMAT + 1);
  assert(k1_dxl_table_read(K1_CT_INDIRECT_DATA_READ, raw, 2));
  assert(raw[0] == K1_REMOTE_INTERFACE_VERSION && raw[1] == 0);
  uint8_t changes = 0;
  assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_READ, raw, 1, &changes));
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_ENABLE) == 1u);
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_SAVE_STATE) == K1_REMOTE2_SAVE_DEFAULT);
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_SAVED_ENABLE) == 1u);
  assert(k1_dxl_table_read8(K1_CT_REMOTE2_REBOOT_NEEDED) == 0u);
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_WRITE, K1_CT_REMOTE2_ENABLE);
  k1_dxl_table_write16(K1_CT_INDIRECT_ADDRESS_READ, K1_CT_REMOTE2_ENABLE);
  for (uint8_t value = 0; value <= 2; ++value) {
    assert(!k1_dxl_table_write(K1_CT_REMOTE2_ENABLE, &value, 1, &changes));
    assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_WRITE, &value, 1, &changes));
    assert(!k1_dxl_table_write(K1_CT_INDIRECT_DATA_READ, &value, 1, &changes));
    assert(changes == K1_DXL_TABLE_WRITE_CHANGE_NONE);
  }
  assert(k1_dxl_table_read(K1_CT_INDIRECT_DATA_WRITE, raw, 1));
  assert(raw[0] == 1u);
  test_clock_publication();
  test_hardware_error_contract();
  test_bms_led_status_priority();
  test_transport_fault_and_passthrough_priority();
  test_led_safety_override_policy();
  test_bms_persistent_loss_policy();
  test_overcurrent_led_requires_one_continuous_second();
  test_overcurrent_system_status_is_immediate();
  test_bms_comm_events_ignore_startup_transients();
  test_active_status_priority_all_combinations();
  test_fault_display_follows_current_state();
  test_bms_config_requests_persistence();
  test_enabled_bms_initial_error_is_reported();
  test_unknown_crsf_during_startup_keeps_master_wait_state();
  test_master_age_does_not_wrap_after_16_bit_range();
  test_master_deadline_and_tick_wrap();
  test_inactive_master_cannot_revive_from_wrapped_age();
  k1_dxl_table_init(1u, 144u);
  assert(k1_dxl_table_read16(290) == UINT16_MAX);
  assert(k1_dxl_table_read16(292) == UINT16_MAX);
  const uint8_t versions[4] = {220u, 0u, 104u, 0u};
  assert(!k1_dxl_table_range_writable(290u, sizeof(versions)));
  assert(!k1_dxl_table_write(290u, versions, sizeof(versions), &changes));
  assert(k1_dxl_table_read16(290) == UINT16_MAX);
  assert(k1_dxl_table_read16(292) == UINT16_MAX);
  puts("K1 control table BMS policy tests passed");
  return 0;
}
