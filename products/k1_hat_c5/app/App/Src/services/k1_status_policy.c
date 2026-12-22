#include "services/k1_status_policy.h"

#include "dxl/k1_dxl_ct.h"
#include "services/bms_modbus_protocol.h"

#include <stddef.h>
#include <string.h>

#define K1_STATUS_SAFETY_MIN_BRIGHTNESS 32u

uint8_t k1_status_policy_select(uint16_t flags, uint8_t passthrough_state)
{
  if ((flags & K1_STATUS_FLAG_BMS_FAULT) != 0u) {
    return K1_SYSTEM_STATUS_BMS_FAULT;
  }
  if ((flags & K1_STATUS_FLAG_DXL_TRANSPORT_FAULT) != 0u) {
    return K1_SYSTEM_STATUS_FAULT;
  }
  if ((flags & K1_STATUS_FLAG_CRSF_FAILSAFE) != 0u) {
    return K1_SYSTEM_STATUS_ELRS_FAILSAFE;
  }
  if ((flags & K1_STATUS_FLAG_BMS_COMM_ERROR) != 0u) {
    return K1_SYSTEM_STATUS_BMS_COMM_ERROR;
  }
  if ((flags & K1_STATUS_FLAG_BOOTLOADER_PENDING) != 0u) {
    return K1_SYSTEM_STATUS_BOOTLOADER_PENDING;
  }
  if ((flags & K1_STATUS_FLAG_PASSTHROUGH) != 0u) {
    return passthrough_state == K1_PASSTHROUGH_STATE_PENDING ?
             K1_SYSTEM_STATUS_PASSTHROUGH_PENDING :
             K1_SYSTEM_STATUS_PASSTHROUGH_ACTIVE;
  }
  if ((flags & K1_STATUS_FLAG_ELRS_NO_SIGNAL) != 0u) {
    return K1_SYSTEM_STATUS_ELRS_NO_SIGNAL;
  }
  if ((flags & K1_STATUS_FLAG_MASTER_TIMEOUT) != 0u) {
    return K1_SYSTEM_STATUS_MASTER_TIMEOUT;
  }
  return K1_SYSTEM_STATUS_NORMAL;
}

bool k1_status_policy_is_safety(uint8_t state)
{
  return state == K1_SYSTEM_STATUS_BMS_FAULT ||
         state == K1_SYSTEM_STATUS_FAULT ||
         state == K1_SYSTEM_STATUS_ELRS_FAILSAFE;
}

bool k1_status_policy_overrides_user(uint8_t state)
{
  return k1_status_policy_is_safety(state);
}

bool k1_status_policy_bms_comm_lost(uint8_t bms_state)
{
  return bms_state == K1_BMS_STATE_STALE ||
         bms_state == K1_BMS_STATE_ERROR;
}

void k1_bms_fault_led_gate_reset(k1_bms_fault_led_gate_t *gate)
{
  if (gate != NULL) {
    memset(gate, 0, sizeof(*gate));
  }
}

bool k1_bms_fault_led_gate_update(k1_bms_fault_led_gate_t *gate,
                                  bool fault_active,
                                  uint8_t fault_code,
                                  uint32_t now_ms)
{
  if (gate == NULL) {
    return fault_active;
  }
  if (!fault_active) {
    k1_bms_fault_led_gate_reset(gate);
    return false;
  }
  if (fault_code != K1_BMS_FAULT_CODE_OVERCURRENT) {
    k1_bms_fault_led_gate_reset(gate);
    return true;
  }
  if (gate->pending == 0u) {
    gate->asserted_ms = now_ms;
    gate->pending = 1u;
    return false;
  }
  return (uint32_t)(now_ms - gate->asserted_ms) >=
         K1_BMS_OVERCURRENT_LED_ASSERT_MS;
}

uint8_t k1_status_policy_select_led(k1_bms_fault_led_gate_t *gate,
                                    uint16_t flags,
                                    uint8_t passthrough_state,
                                    uint8_t bms_fault_code,
                                    uint32_t now_ms)
{
  uint16_t display_flags = flags;

  if (!k1_bms_fault_led_gate_update(
        gate,
        (flags & K1_STATUS_FLAG_BMS_FAULT) != 0u,
        bms_fault_code,
        now_ms)) {
    display_flags &= (uint16_t)~K1_STATUS_FLAG_BMS_FAULT;
  }
  return k1_status_policy_select(display_flags, passthrough_state);
}

void k1_bms_comm_event_tracker_reset(k1_bms_comm_event_tracker_t *tracker)
{
  if (tracker != NULL) {
    memset(tracker, 0, sizeof(*tracker));
  }
}

k1_bms_comm_event_t k1_bms_comm_event_tracker_observe(
  k1_bms_comm_event_tracker_t *tracker, uint8_t bms_state, uint32_t now_ms)
{
  if (bms_state == K1_BMS_STATE_DISABLED || bms_state == K1_BMS_STATE_PASSTHROUGH) {
    k1_bms_comm_event_tracker_reset(tracker);
    return K1_BMS_COMM_EVENT_NONE;
  }
  /* Poll/retry activity is not evidence of a valid BMS response. */
  if (bms_state != K1_BMS_STATE_ONLINE && !k1_status_policy_bms_comm_lost(bms_state))
    return K1_BMS_COMM_EVENT_NONE;
  return k1_bms_comm_event_tracker_update(tracker,
    k1_status_policy_bms_comm_lost(bms_state), now_ms);
}

k1_bms_comm_event_t k1_bms_comm_event_tracker_update(
  k1_bms_comm_event_tracker_t *tracker,
  bool communication_lost,
  uint32_t now_ms)
{
  const uint8_t lost = communication_lost ? 1u : 0u;

  if (tracker == NULL) {
    return K1_BMS_COMM_EVENT_NONE;
  }
  if (tracker->armed == 0u) {
    if (now_ms < K1_BMS_COMM_EVENT_STARTUP_GRACE_MS) {
      return K1_BMS_COMM_EVENT_NONE;
    }
    tracker->armed = 1u;
    tracker->lost = lost;
    return lost != 0u ? K1_BMS_COMM_EVENT_LOST : K1_BMS_COMM_EVENT_NONE;
  }
  if (tracker->lost == lost) {
    return K1_BMS_COMM_EVENT_NONE;
  }
  tracker->lost = lost;
  return lost != 0u ? K1_BMS_COMM_EVENT_LOST :
                      K1_BMS_COMM_EVENT_RECOVERED;
}

uint8_t k1_status_policy_brightness(uint8_t state,
                                    uint8_t estop_active,
                                    uint8_t requested_brightness)
{
  if ((estop_active != 0u || k1_status_policy_is_safety(state)) &&
      requested_brightness < K1_STATUS_SAFETY_MIN_BRIGHTNESS) {
    return K1_STATUS_SAFETY_MIN_BRIGHTNESS;
  }
  return requested_brightness;
}

void k1_status_display_init(k1_status_display_t *display,
                            uint8_t state,
                            uint32_t now_ms)
{
  if (display == NULL) {
    return;
  }
  display->entered_ms = now_ms;
  display->state = state;
  display->initialized = 1u;
}

bool k1_status_display_update(k1_status_display_t *display,
                              uint8_t requested_state,
                              uint32_t now_ms)
{
  if (display == NULL) {
    return false;
  }
  if (display->initialized == 0u) {
    k1_status_display_init(display, requested_state, now_ms);
    return true;
  }
  if (display->state == requested_state) {
    return false;
  }

  display->state = requested_state;
  display->entered_ms = now_ms;
  return true;
}

uint8_t k1_status_display_state(const k1_status_display_t *display)
{
  return (display != NULL && display->initialized != 0u) ?
           display->state : K1_SYSTEM_STATUS_NORMAL;
}

uint32_t k1_status_display_elapsed_ms(const k1_status_display_t *display,
                                      uint32_t now_ms)
{
  return (display != NULL && display->initialized != 0u) ?
           (uint32_t)(now_ms - display->entered_ms) : 0u;
}
