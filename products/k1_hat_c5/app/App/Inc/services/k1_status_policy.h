#ifndef K1_HAT_C5_STATUS_POLICY_H
#define K1_HAT_C5_STATUS_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define K1_BMS_OVERCURRENT_LED_ASSERT_MS 1000u
#define K1_BMS_COMM_EVENT_STARTUP_GRACE_MS 2000u

typedef struct {
  uint32_t asserted_ms;
  uint8_t pending;
} k1_bms_fault_led_gate_t;

typedef struct {
  uint8_t armed;
  uint8_t lost;
} k1_bms_comm_event_tracker_t;

typedef enum {
  K1_BMS_COMM_EVENT_NONE = 0,
  K1_BMS_COMM_EVENT_LOST,
  K1_BMS_COMM_EVENT_RECOVERED
} k1_bms_comm_event_t;

typedef struct {
  uint32_t entered_ms;
  uint8_t state;
  uint8_t initialized;
} k1_status_display_t;

uint8_t k1_status_policy_select(uint16_t flags, uint8_t passthrough_state);
bool k1_status_policy_is_safety(uint8_t state);
bool k1_status_policy_overrides_user(uint8_t state);
bool k1_status_policy_bms_comm_lost(uint8_t bms_state);
void k1_bms_fault_led_gate_reset(k1_bms_fault_led_gate_t *gate);
bool k1_bms_fault_led_gate_update(k1_bms_fault_led_gate_t *gate,
                                  bool fault_active,
                                  uint8_t fault_code,
                                  uint32_t now_ms);
uint8_t k1_status_policy_select_led(k1_bms_fault_led_gate_t *gate,
                                    uint16_t flags,
                                    uint8_t passthrough_state,
                                    uint8_t bms_fault_code,
                                    uint32_t now_ms);
void k1_bms_comm_event_tracker_reset(k1_bms_comm_event_tracker_t *tracker);
k1_bms_comm_event_t k1_bms_comm_event_tracker_observe(
  k1_bms_comm_event_tracker_t *tracker, uint8_t bms_state, uint32_t now_ms);
k1_bms_comm_event_t k1_bms_comm_event_tracker_update(
  k1_bms_comm_event_tracker_t *tracker,
  bool communication_lost,
  uint32_t now_ms);
uint8_t k1_status_policy_brightness(uint8_t state,
                                    uint8_t estop_active,
                                    uint8_t requested_brightness);
void k1_status_display_init(k1_status_display_t *display,
                            uint8_t state,
                            uint32_t now_ms);
bool k1_status_display_update(k1_status_display_t *display,
                              uint8_t requested_state,
                              uint32_t now_ms);
uint8_t k1_status_display_state(const k1_status_display_t *display);
uint32_t k1_status_display_elapsed_ms(const k1_status_display_t *display,
                                      uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
