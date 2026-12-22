#include "cyclo_firmware_framework.h"

#include <assert.h>
#include <string.h>

#define CT_SIZE 128u
#define CT_ID 7u
#define CT_BAUD 8u
#define CT_RETURN_DELAY 9u
#define CT_STATUS_RETURN_LEVEL 68u
#define CT_INDIRECT_ADDRESS_BASE 80u
#define CT_INDIRECT_ADDRESS_COUNT 4u
#define CT_INDIRECT_DATA_BASE 96u
#define CT_INDIRECT_DATA_COUNT 4u

typedef struct {
  uint8_t applied_id;
  uint8_t applied_baud;
  uint8_t applied_return_delay;
  uint8_t applied_status_return_level;
  uint16_t last_write_address;
  uint16_t last_write_length;
  uint16_t last_control_write_address;
  uint16_t last_control_write_length;
  uint16_t refreshed_address;
  uint16_t refreshed_length;
  uint32_t delayed_us;
  uint8_t persist_count;
  uint8_t reboot_count;
  uint8_t bootloader_count;
  uint8_t service_count;
  uint8_t budget_count;
  uint8_t process_count;
  uint8_t process_seen_id;
  uint8_t consume_count;
  uint8_t tx_count;
  uint8_t yield_call_count;
  uint8_t yield_after_calls;
  uint8_t persisted_id;
  uint16_t last_budget;
  uint32_t event_sequence;
  uint32_t persist_event;
  uint32_t apply_id_event;
  uint32_t apply_baud_event;
} hook_state_t;

typedef struct {
  uint8_t primary[2];
  uint8_t pad;
  uint8_t secondary[3];
} struct_segment_snapshot_t;

static dxl_slave_t slave;
static dxl_hal_t hal;
static dxl_control_table_t ct;
static cyclo_dxl_device_t device;
static uint8_t ct_data[CT_SIZE];
static uint8_t ct_access[CT_SIZE];
static dxl_ct_indirect_map_entry_t indirect_map[CT_INDIRECT_DATA_COUNT];
static hook_state_t hook_state;
static bool hal_tx_busy_state;
static uint16_t hal_rx_pending_state;
static uint8_t hal_stream_rx[64];
static uint16_t hal_stream_rx_len;
static uint16_t hal_stream_rx_tail;
static uint8_t hal_stream_tx[64];
static uint16_t hal_stream_tx_len;
static uint16_t hal_stream_append_on_tx;
#define HAL_TEST_RING_SIZE 32u
static uint8_t hal_ring_rx[HAL_TEST_RING_SIZE];
static uint16_t hal_ring_tail;
static uint16_t hal_ring_count;
static uint32_t profile_now_value;
static uint32_t hook_now_value;
static bool hook_baud_success;
static bool hook_persist_success;
static uint32_t service_event_lock_count;
static uint32_t service_event_unlock_count;
static const dxl_slave_t *dispatch_context_probe_slave;
static dxl_dispatch_context_t dispatch_context_probe_expected;
static dxl_dispatch_context_t dispatch_context_probe_seen;
static uint8_t dispatch_context_probe_count;
static uint8_t read_view_chain_primary_data[4];
static uint8_t read_view_chain_provider_count;
static bool read_view_chain_provider_success;
static bool read_view_chain_provider_force_unstuffed;
static dxl_dispatch_context_t read_view_chain_provider_context;
static uint16_t read_view_chain_provider_address;
static uint16_t read_view_chain_provider_length;
static uint8_t read_view_chain_observer_count;
static uint16_t read_view_chain_observer_address;
static uint16_t read_view_chain_observer_length;

static void set_access(uint16_t address, uint16_t length, uint8_t access)
{
  for (uint16_t i = 0u; i < length; i++) {
    ct_access[address + i] = access;
  }
}

static void hook_refresh(uint16_t address, uint16_t length, void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->refreshed_address = address;
  state->refreshed_length = length;
}

static bool hook_read_view_chain_provider(uint16_t address,
                                          uint16_t length,
                                          bool force_unstuffed,
                                          dxl_dispatch_context_t context,
                                          dxl_fast_read_view_t *view,
                                          void *user)
{
  (void)user;
  read_view_chain_provider_count++;
  read_view_chain_provider_force_unstuffed = force_unstuffed;
  read_view_chain_provider_context = context;
  read_view_chain_provider_address = address;
  read_view_chain_provider_length = length;
  if (!read_view_chain_provider_success || view == NULL || length > 4u) {
    return false;
  }

  view->data = read_view_chain_primary_data;
  view->length = length;
  view->flags = force_unstuffed ? DXL_FAST_READ_VIEW_FLAG_NO_STUFFING : 0u;
  view->release_cb = NULL;
  view->release_user_data = NULL;
  return true;
}

static void hook_read_view_chain_observer(uint16_t address,
                                          uint16_t length,
                                          void *user)
{
  (void)user;
  read_view_chain_observer_count++;
  read_view_chain_observer_address = address;
  read_view_chain_observer_length = length;
}

static void hook_dxl_reboot(dxl_slave_t *slave_arg)
{
  (void)slave_arg;
  hook_state.reboot_count++;
}

static void hook_dxl_bootloader(dxl_slave_t *slave_arg)
{
  (void)slave_arg;
  hook_state.bootloader_count++;
}

static void hook_dxl_reset(dxl_slave_t *slave_arg, uint8_t option)
{
  (void)slave_arg;
  hook_state.applied_status_return_level = option;
}

static uint8_t hook_dxl_reset_prepare(dxl_slave_t *slave_arg, uint8_t option)
{
  (void)slave_arg;
  (void)option;
  return DXL_ERR_NONE;
}

static bool hook_dxl_fast_read(dxl_slave_t *slave_arg,
                               uint16_t address,
                               uint16_t length,
                               const uint8_t **data_ptr,
                               void *user)
{
  (void)slave_arg;
  (void)data_ptr;
  ((hook_state_t *)user)->refreshed_address = address;
  ((hook_state_t *)user)->refreshed_length = length;
  return false;
}

static void hook_dxl_fast_write_notify(dxl_slave_t *slave_arg,
                                       uint16_t address,
                                       uint16_t length,
                                       void *user)
{
  hook_state_t *state = (hook_state_t *)user;

  (void)slave_arg;
  state->last_write_address = address;
  state->last_write_length = length;
}

static dxl_dispatch_decision_t hook_dxl_dispatch_policy(
    dxl_slave_t *slave_arg,
    dxl_dispatch_context_t context,
    uint8_t packet_id,
    uint8_t instruction,
    const uint8_t *packet,
    uint16_t packet_length,
    uint16_t total_length,
    void *user_data)
{
  (void)slave_arg;
  (void)context;
  (void)packet_id;
  (void)instruction;
  (void)packet;
  (void)packet_length;
  (void)total_length;
  (void)user_data;
  return DXL_DISPATCH_DECISION_ALLOW;
}

static void hook_fast_write(uint16_t address, uint16_t length, void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->last_write_address = address;
  state->last_write_length = length;
}

static void hook_control_write(uint16_t address, uint16_t length, void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->last_control_write_address = address;
  state->last_control_write_length = length;
}

static void hook_apply_id(uint8_t id, void *user)
{
  hook_state_t *state = (hook_state_t *)user;

  state->applied_id = id;
  state->apply_id_event = ++state->event_sequence;
}

static bool hook_apply_baud(uint8_t baud_index, void *user)
{
  hook_state_t *state = (hook_state_t *)user;

  state->applied_baud = baud_index;
  state->apply_baud_event = ++state->event_sequence;
  return hook_baud_success;
}

static void hook_apply_return_delay(uint8_t return_delay, void *user)
{
  ((hook_state_t *)user)->applied_return_delay = return_delay;
}

static void hook_apply_status_return_level(uint8_t level, void *user)
{
  ((hook_state_t *)user)->applied_status_return_level = level;
}

static bool hook_persist(void *user)
{
  hook_state_t *state = (hook_state_t *)user;

  state->persist_count++;
  state->persist_event = ++state->event_sequence;
  state->persisted_id = dxl_ct_read8(&ct, CT_ID);
  return hook_persist_success;
}

static void hook_reboot(void *user)
{
  ((hook_state_t *)user)->reboot_count++;
}

static void hook_bootloader(void *user)
{
  ((hook_state_t *)user)->bootloader_count++;
}

static void hook_delay_us(uint32_t us, void *user)
{
  ((hook_state_t *)user)->delayed_us = us;
}

static bool hook_tx_busy(dxl_hal_t *hal)
{
  (void)hal;
  return hal_tx_busy_state;
}

static void hook_set_direction(dxl_hal_t *hal, dxl_dir_t dir)
{
  (void)hal;
  (void)dir;
}

static uint16_t hook_read_none(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
  (void)hal;
  (void)buffer;
  (void)length;
  return 0u;
}

static uint16_t hook_stream_available(dxl_hal_t *hal)
{
  (void)hal;
  return (uint16_t)(hal_stream_rx_len - hal_stream_rx_tail);
}

static uint16_t hook_stream_read(dxl_hal_t *hal, uint8_t *buffer, uint16_t length)
{
  uint16_t pending;

  (void)hal;
  pending = hook_stream_available(hal);
  if (length > pending) {
    length = pending;
  }
  if (length > 0u && buffer != NULL) {
    memcpy(buffer, &hal_stream_rx[hal_stream_rx_tail], length);
    hal_stream_rx_tail = (uint16_t)(hal_stream_rx_tail + length);
  }
  hal_rx_pending_state = hook_stream_available(hal);
  return length;
}

static uint16_t hook_stream_rx_peek(dxl_hal_t *hal,
                                    uint16_t offset,
                                    uint8_t *buffer,
                                    uint16_t length)
{
  uint16_t pending;

  (void)hal;
  pending = hook_stream_available(hal);
  if (offset >= pending) {
    return 0u;
  }
  if (length > (uint16_t)(pending - offset)) {
    length = (uint16_t)(pending - offset);
  }
  if (length > 0u && buffer != NULL) {
    memcpy(buffer, &hal_stream_rx[hal_stream_rx_tail + offset], length);
  }
  return length;
}

static bool hook_stream_rx_consume(dxl_hal_t *hal, uint16_t length)
{
  uint16_t pending;

  (void)hal;
  pending = hook_stream_available(hal);
  if (length > pending) {
    return false;
  }
  hal_stream_rx_tail = (uint16_t)(hal_stream_rx_tail + length);
  hal_rx_pending_state = hook_stream_available(hal);
  hook_state.consume_count++;
  return true;
}

static uint16_t hook_write_all(dxl_hal_t *hal,
                               const uint8_t *buffer,
                               uint16_t length)
{
  (void)hal;
  (void)buffer;
  return length;
}

static uint16_t hook_stream_write(dxl_hal_t *hal,
                                  const uint8_t *buffer,
                                  uint16_t length)
{
  (void)hal;
  if (length > sizeof(hal_stream_tx)) {
    return 0u;
  }
  if (length > 0u && buffer != NULL) {
    memcpy(hal_stream_tx, buffer, length);
  }
  hal_stream_tx_len = length;
  return length;
}

static bool hook_stream_tx_start_copy(dxl_hal_t *hal,
                                      const uint8_t *buffer,
                                      uint16_t length)
{
  if (hook_stream_write(hal, buffer, length) != length) {
    return false;
  }
  if (hal_stream_append_on_tx != 0u) {
    assert((uint32_t)hal_stream_rx_len + hal_stream_append_on_tx <=
           sizeof(hal_stream_rx));
    memset(&hal_stream_rx[hal_stream_rx_len],
           0xa5,
           hal_stream_append_on_tx);
    hal_stream_rx_len =
        (uint16_t)(hal_stream_rx_len + hal_stream_append_on_tx);
    hal_rx_pending_state = hook_stream_available(hal);
  }
  hook_state.tx_count++;
  return true;
}

static uint16_t hook_ring_rx_pending(dxl_hal_t *hal)
{
  (void)hal;
  return hal_ring_count;
}

static uint16_t hook_ring_rx_pending_user(void *user)
{
  (void)user;
  return hal_ring_count;
}

static uint16_t hook_ring_rx_peek(dxl_hal_t *hal,
                                  uint16_t offset,
                                  uint8_t *buffer,
                                  uint16_t length)
{
  uint16_t copied = 0u;

  (void)hal;
  if (offset >= hal_ring_count || buffer == NULL) {
    return 0u;
  }
  if (length > (uint16_t)(hal_ring_count - offset)) {
    length = (uint16_t)(hal_ring_count - offset);
  }
  while (copied < length) {
    const uint16_t index =
        (uint16_t)((hal_ring_tail + offset + copied) % HAL_TEST_RING_SIZE);
    buffer[copied++] = hal_ring_rx[index];
  }
  return copied;
}

static bool hook_ring_rx_consume(dxl_hal_t *hal, uint16_t length)
{
  (void)hal;
  if (length > hal_ring_count) {
    return false;
  }
  hal_ring_tail =
      (uint16_t)((hal_ring_tail + length) % HAL_TEST_RING_SIZE);
  hal_ring_count = (uint16_t)(hal_ring_count - length);
  hook_state.consume_count++;
  return true;
}

static uint16_t hook_ring_read(dxl_hal_t *hal,
                               uint8_t *buffer,
                               uint16_t length)
{
  const uint16_t copied = hook_ring_rx_peek(hal, 0u, buffer, length);
  hook_ring_rx_consume(hal, copied);
  return copied;
}

static uint16_t hook_ring_available(dxl_hal_t *hal)
{
  return hook_ring_rx_pending(hal);
}

static uint32_t hook_time_us_zero(dxl_hal_t *hal)
{
  (void)hal;
  return 0u;
}

static uint32_t hook_time_us_now(dxl_hal_t *hal)
{
  (void)hal;
  return hook_now_value;
}

static uint16_t hook_rx_pending(dxl_hal_t *hal)
{
  (void)hal;
  return hal_rx_pending_state;
}

static uint16_t hook_rx_pending_user(void *user)
{
  (void)user;
  return hal_rx_pending_state;
}

static uint16_t hook_rx_pending_probe_context(void *user)
{
  (void)user;
  dispatch_context_probe_count++;
  dispatch_context_probe_seen =
      dxl_slave_get_dispatch_context(dispatch_context_probe_slave);
  assert(dispatch_context_probe_seen == dispatch_context_probe_expected);
  return hal_rx_pending_state;
}

static uint8_t streaming_observe_count;
static dxl_dispatch_context_t streaming_observe_context;
static uint16_t streaming_observe_processed;
static uint16_t streaming_observe_pending_before;
static uint16_t streaming_observe_pending_after;
static void *streaming_observe_user;

static void hook_streaming_observe(
    dxl_dispatch_context_t context,
    uint16_t processed,
    const cyclo_runtime_dxl_fast_result_t *result,
    void *user)
{
  streaming_observe_count++;
  streaming_observe_context = context;
  streaming_observe_processed = processed;
  streaming_observe_user = user;
  if (result != NULL) {
    streaming_observe_pending_before = result->pending_before;
    streaming_observe_pending_after = result->pending_after;
  }
}

static uint16_t hook_rx_peek_partial_packet(dxl_hal_t *hal,
                                            uint16_t offset,
                                            uint8_t *buffer,
                                            uint16_t length)
{
  static const uint8_t packet_header[7] = {
    DXL_HEADER_0,
    DXL_HEADER_1,
    DXL_HEADER_2,
    DXL_RESERVED,
    1u,
    6u,
    0u,
  };

  (void)hal;
  if (offset >= sizeof(packet_header)) {
    return 0u;
  }
  if (length > (uint16_t)(sizeof(packet_header) - offset)) {
    length = (uint16_t)(sizeof(packet_header) - offset);
  }
  memcpy(buffer, &packet_header[offset], length);
  return length;
}

static bool hook_rx_consume(dxl_hal_t *hal, uint16_t length)
{
  (void)hal;
  (void)length;
  hook_state.consume_count++;
  return true;
}

static bool hook_tx_start_copy(dxl_hal_t *hal,
                               const uint8_t *buffer,
                               uint16_t length)
{
  (void)hal;
  (void)buffer;
  (void)length;
  hook_state.tx_count++;
  return true;
}

static uint16_t hook_available_none(dxl_hal_t *hal)
{
  (void)hal;
  return 0u;
}

static void hook_begin_budget(uint16_t byte_budget, void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->budget_count++;
  state->last_budget = byte_budget;
}

static bool hook_should_yield_after_calls(void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->yield_call_count++;
  return state->yield_after_calls != 0u &&
         state->yield_call_count >= state->yield_after_calls;
}

static bool hook_has_pending(void *user)
{
  (void)user;
  return true;
}

static bool hook_has_rx_pending_user(void *user)
{
  (void)user;
  return hal_rx_pending_state != 0u;
}

static uint16_t hook_process_dxl(void *user)
{
  hook_state_t *state = (hook_state_t *)user;

  state->process_count++;
  state->process_seen_id = slave.id;
  return 1u;
}

static void hook_service_slice(void *user)
{
  ((hook_state_t *)user)->service_count++;
}

typedef struct {
  bool dxl_realtime_pending;
  bool dxl_response_pending;
  bool realtime_ready;
  bool dxl_process_sets_response_pending;
  bool dxl_process_sets_realtime_ready;
  bool response_slice_keeps_pending;
  bool response_slice_sets_dxl_pending;
  bool drain_keeps_realtime_ready;
  bool slow_service_sets_realtime_ready;
  uint16_t dxl_process_return;
  uint8_t dxl_pending_calls;
  uint8_t response_pending_calls;
  uint8_t realtime_ready_calls;
  uint8_t dxl_process_calls;
  uint8_t response_slice_calls;
  uint8_t drain_calls[5];
  uint8_t housekeeping_calls;
  uint8_t slow_service_calls;
  bool dxl_process_realtime_ready_seen;
} realtime_loop_probe_t;

static bool hook_loop_dxl_pending(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->dxl_pending_calls++;
  return probe->dxl_realtime_pending;
}

static bool hook_loop_response_pending(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->response_pending_calls++;
  return probe->dxl_response_pending;
}

static bool hook_loop_realtime_ready(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->realtime_ready_calls++;
  return probe->realtime_ready;
}

static uint16_t hook_loop_process_dxl(bool realtime_ready_before, void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;

  probe->dxl_process_calls++;
  probe->dxl_process_realtime_ready_seen = realtime_ready_before;
  if (probe->dxl_process_sets_response_pending) {
    probe->dxl_response_pending = true;
  }
  if (probe->dxl_process_sets_realtime_ready) {
    probe->realtime_ready = true;
  }
  probe->dxl_realtime_pending = false;
  return probe->dxl_process_return;
}

static void hook_loop_response_slice(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->response_slice_calls++;
  if (!probe->response_slice_keeps_pending) {
    probe->dxl_response_pending = false;
  }
  if (probe->response_slice_sets_dxl_pending) {
    probe->dxl_realtime_pending = true;
  }
}

static void hook_loop_drain(cyclo_runtime_realtime_drain_phase_t phase,
                            void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  if ((unsigned)phase < (sizeof(probe->drain_calls) /
                         sizeof(probe->drain_calls[0]))) {
    probe->drain_calls[(unsigned)phase]++;
  }
  if (!probe->drain_keeps_realtime_ready) {
    probe->realtime_ready = false;
  }
}

static void hook_loop_housekeeping(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->housekeeping_calls++;
}

static void hook_loop_slow_service(void *user)
{
  realtime_loop_probe_t *probe = (realtime_loop_probe_t *)user;
  probe->slow_service_calls++;
  if (probe->slow_service_sets_realtime_ready) {
    probe->realtime_ready = true;
  }
}

static void realtime_loop_probe_config(
    realtime_loop_probe_t *probe,
    cyclo_runtime_realtime_loop_config_t *config)
{
  cyclo_runtime_realtime_loop_config_init(config,
                                          hook_loop_dxl_pending,
                                          hook_loop_response_pending,
                                          hook_loop_realtime_ready,
                                          hook_loop_process_dxl,
                                          hook_loop_response_slice,
                                          hook_loop_drain,
                                          hook_loop_housekeeping,
                                          hook_loop_slow_service,
                                          probe);
}

typedef struct {
  uint8_t work_ready_calls;
  uint8_t run_once_calls;
  uint8_t stop_calls;
  uint8_t work_ready_remaining;
  uint8_t stop_after_runs;
  uint8_t fail_on_run;
  bool preempt_initially;
} realtime_drain_probe_t;

static bool hook_drain_work_ready(void *user)
{
  realtime_drain_probe_t *probe = (realtime_drain_probe_t *)user;
  probe->work_ready_calls++;
  return probe->work_ready_remaining != 0u;
}

static bool hook_drain_run_once(void *user)
{
  realtime_drain_probe_t *probe = (realtime_drain_probe_t *)user;
  probe->run_once_calls++;
  if (probe->work_ready_remaining != 0u) {
    probe->work_ready_remaining--;
  }
  return probe->fail_on_run == 0u ||
         probe->run_once_calls < probe->fail_on_run;
}

static bool hook_drain_stop_requested(void *user)
{
  realtime_drain_probe_t *probe = (realtime_drain_probe_t *)user;
  probe->stop_calls++;
  return probe->preempt_initially ||
         (probe->stop_after_runs != 0u &&
          probe->run_once_calls >= probe->stop_after_runs);
}

static void realtime_drain_probe_config(
    realtime_drain_probe_t *probe,
    cyclo_runtime_realtime_drain_config_t *config)
{
  memset(config, 0, sizeof(*config));
  config->work_ready = hook_drain_work_ready;
  config->run_once = hook_drain_run_once;
  config->stop_requested = hook_drain_stop_requested;
  config->user = probe;
}

static uint32_t hook_profile_now(void *user)
{
  (void)user;
  return ++profile_now_value;
}

static uint32_t hook_now_ms(void *user)
{
  (void)user;
  return hook_now_value;
}

static uint32_t hook_cycle_now_step(void *user)
{
  uint32_t now = hook_now_value;

  (void)user;
  hook_now_value += 100u;
  return now;
}

static uint32_t hook_cycle_now_zero(void *user)
{
  (void)user;
  return 0u;
}

static void hook_observe_background_cycles(uint32_t cycles, void *user)
{
  hook_state_t *state = (hook_state_t *)user;
  state->delayed_us = cycles;
  state->service_count++;
}

static uint16_t build_instruction_packet(uint8_t *buffer,
                                         uint8_t id,
                                         uint8_t instruction,
                                         const uint8_t *params,
                                         uint16_t param_length)
{
  uint16_t packet_length = (uint16_t)(param_length + 3u);
  uint16_t total_length = (uint16_t)(packet_length + 7u);
  uint16_t crc;

  buffer[DXL_PKT_HEADER0] = DXL_HEADER_0;
  buffer[DXL_PKT_HEADER1] = DXL_HEADER_1;
  buffer[DXL_PKT_HEADER2] = DXL_HEADER_2;
  buffer[DXL_PKT_RESERVED] = DXL_RESERVED;
  buffer[DXL_PKT_ID] = id;
  buffer[DXL_PKT_LENGTH_L] = DXL_LOBYTE(packet_length);
  buffer[DXL_PKT_LENGTH_H] = DXL_HIBYTE(packet_length);
  buffer[DXL_PKT_INSTRUCTION] = instruction;
  if (param_length > 0u && params != NULL) {
    memcpy(&buffer[DXL_PKT_PARAMETER0], params, param_length);
  }
  crc = dxl_crc16_calc(0u, buffer, (uint16_t)(total_length - 2u));
  buffer[total_length - 2u] = DXL_LOBYTE(crc);
  buffer[total_length - 1u] = DXL_HIBYTE(crc);
  return total_length;
}

static void send_optimized_setup(const uint8_t *params, uint16_t length)
{
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len = build_instruction_packet(
      hal_stream_rx, DXL_BROADCAST_ID, DXL_INST_FAST_SYNC_OPT, params, length);
  hal_rx_pending_state = hal_stream_rx_len;
  assert(dxl_slave_process_streaming(&slave, hal_stream_rx_len) == hal_stream_rx_len);
}

static uint16_t build_first_fast_status_entry(uint8_t *buffer,
                                              uint8_t responder_id,
                                              const uint8_t *data,
                                              uint16_t data_length,
                                              uint16_t combined_length)
{
  uint16_t crc;

  buffer[DXL_PKT_HEADER0] = DXL_HEADER_0;
  buffer[DXL_PKT_HEADER1] = DXL_HEADER_1;
  buffer[DXL_PKT_HEADER2] = DXL_HEADER_2;
  buffer[DXL_PKT_RESERVED] = DXL_RESERVED;
  buffer[DXL_PKT_ID] = DXL_BROADCAST_ID;
  buffer[DXL_PKT_LENGTH_L] = DXL_LOBYTE(combined_length);
  buffer[DXL_PKT_LENGTH_H] = DXL_HIBYTE(combined_length);
  buffer[DXL_PKT_INSTRUCTION] = DXL_INST_STATUS;
  buffer[DXL_PKT_ERROR] = DXL_ERR_NONE;
  buffer[DXL_PKT_STATUS_PARAM0] = responder_id;
  uint16_t crc_offset = DXL_PKT_STATUS_PARAM0 + 1u + data_length;
  if (data_length > 0u) {
    memcpy(&buffer[DXL_PKT_STATUS_PARAM0 + 1u], data, data_length);
  }
  crc = dxl_crc16_calc(0u, buffer, crc_offset);
  buffer[crc_offset] = DXL_LOBYTE(crc);
  buffer[crc_offset + 1u] = DXL_HIBYTE(crc);
  return crc_offset + 2u;
}

static uint16_t stuff_instruction_packet(uint8_t *buffer,
                                         uint16_t unstuffed_length)
{
  uint16_t stuffed_length;
  uint16_t crc;

  stuffed_length = dxl_add_stuffing(buffer, unstuffed_length);
  crc = dxl_crc16_calc(0u, buffer, (uint16_t)(stuffed_length - 2u));
  buffer[stuffed_length - 2u] = DXL_LOBYTE(crc);
  buffer[stuffed_length - 1u] = DXL_HIBYTE(crc);
  return stuffed_length;
}

static uint16_t load_single_fast_bulk_packet(uint16_t address,
                                             uint16_t data_length)
{
  const uint8_t params[5] = {
    1u,
    DXL_LOBYTE(address),
    DXL_HIBYTE(address),
    DXL_LOBYTE(data_length),
    DXL_HIBYTE(data_length),
  };

  hal_stream_rx_tail = 0u;
  hal_stream_rx_len =
      build_instruction_packet(hal_stream_rx,
                               DXL_BROADCAST_ID,
                               DXL_INST_FAST_BULK_READ,
                               params,
                               (uint16_t)sizeof(params));
  hal_rx_pending_state = hal_stream_rx_len;
  return hal_stream_rx_len;
}

static void attach_streaming_fast_hal(void)
{
  hal.rx_pending = hook_rx_pending;
  hal.rx_peek = hook_stream_rx_peek;
  hal.rx_consume = hook_stream_rx_consume;
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.tx_start_copy = hook_stream_tx_start_copy;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
}

static void load_wrapped_ring_packet(const uint8_t *packet,
                                     uint16_t packet_length,
                                     uint16_t start)
{
  assert(packet != NULL);
  assert(packet_length <= HAL_TEST_RING_SIZE);
  assert(start < HAL_TEST_RING_SIZE);

  hal_ring_tail = start;
  hal_ring_count = packet_length;
  for (uint16_t i = 0u; i < packet_length; i++) {
    hal_ring_rx[(start + i) % HAL_TEST_RING_SIZE] = packet[i];
  }
}

static void attach_ring_fast_hal(void)
{
  hal.rx_pending = hook_ring_rx_pending;
  hal.rx_peek = hook_ring_rx_peek;
  hal.rx_consume = hook_ring_rx_consume;
  hal.set_direction = hook_set_direction;
  hal.read = hook_ring_read;
  hal.write = hook_stream_write;
  hal.available = hook_ring_available;
  hal.tx_start_copy = hook_stream_tx_start_copy;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
}

static void prepare_deferred_ping_packet(void)
{
  uint16_t crc;

  slave.deferred_instruction[DXL_PKT_HEADER0] = DXL_HEADER_0;
  slave.deferred_instruction[DXL_PKT_HEADER1] = DXL_HEADER_1;
  slave.deferred_instruction[DXL_PKT_HEADER2] = DXL_HEADER_2;
  slave.deferred_instruction[DXL_PKT_RESERVED] = DXL_RESERVED;
  slave.deferred_instruction[DXL_PKT_ID] = 1u;
  slave.deferred_instruction[DXL_PKT_LENGTH_L] = 3u;
  slave.deferred_instruction[DXL_PKT_LENGTH_H] = 0u;
  slave.deferred_instruction[DXL_PKT_INSTRUCTION] = DXL_INST_PING;
  crc = dxl_crc16_calc(0u, slave.deferred_instruction, 8u);
  slave.deferred_instruction[8] = DXL_LOBYTE(crc);
  slave.deferred_instruction[9] = DXL_HIBYTE(crc);
  slave.deferred_instruction_total_length = 10u;
  slave.deferred_instruction_pending = 1u;
}

static uint8_t hook_sanitize_baud(uint8_t value, uint8_t default_value, void *user)
{
  (void)user;
  if (value == 3u || value == 8u) {
    return value;
  }
  return default_value;
}

/*
 * Mirrors boards that validate/copy through a custom control
 * table callback. Unlike the direct-memory path, an accepted same-value write
 * still reaches the post-write notification hook and can retry a failed live
 * link transition.
 */
static int16_t hook_custom_ct_write(uint16_t address,
                                    const uint8_t *data,
                                    uint16_t length,
                                    void *user_data)
{
  (void)user_data;
  if (data == NULL ||
      address > CT_SIZE ||
      length > (uint16_t)(CT_SIZE - address)) {
    return -1;
  }
  memcpy(&ct_data[address], data, length);
  return (int16_t)length;
}

static const cyclo_dxl_device_hooks_t hooks = {
  .refresh_dynamic_ct = hook_refresh,
  .on_fast_write = hook_fast_write,
  .on_control_write = hook_control_write,
  .apply_id = hook_apply_id,
  .apply_baud = hook_apply_baud,
  .apply_return_delay = hook_apply_return_delay,
  .apply_status_return_level = hook_apply_status_return_level,
  .persist_now = hook_persist,
  .factory_defaults = NULL,
  .request_reboot = hook_reboot,
  .request_bootloader = hook_bootloader,
  .now_ms = hook_now_ms,
  .delay_us = hook_delay_us,
};

static cyclo_dxl_device_config_t base_config(void)
{
  cyclo_dxl_device_config_t config;

  cyclo_dxl_device_config_init(&config,
                               &slave,
                               &hal,
                               &ct,
                               ct_data,
                               CT_SIZE,
                               CT_ID,
                               CT_BAUD,
                               CT_RETURN_DELAY,
                               CT_STATUS_RETURN_LEVEL);
  config.hooks = &hooks;
  config.persistence_mode = CYCLO_DXL_PERSISTENCE_HOOK;
  config.user = &hook_state;
  return config;
}

static void reset_fixture(void)
{
  memset(&slave, 0, sizeof(slave));
  memset(&hal, 0, sizeof(hal));
  memset(&ct, 0, sizeof(ct));
  memset(ct_data, 0, sizeof(ct_data));
  memset(ct_access, 0, sizeof(ct_access));
  memset(indirect_map, 0, sizeof(indirect_map));
  memset(&device, 0, sizeof(device));
  memset(&hook_state, 0, sizeof(hook_state));
  memset(hal_stream_rx, 0, sizeof(hal_stream_rx));
  memset(hal_stream_tx, 0, sizeof(hal_stream_tx));
  hal_tx_busy_state = false;
  hal_rx_pending_state = 0u;
  hal_stream_rx_len = 0u;
  hal_stream_rx_tail = 0u;
  hal_stream_tx_len = 0u;
  hal_stream_append_on_tx = 0u;
  memset(hal_ring_rx, 0, sizeof(hal_ring_rx));
  hal_ring_tail = 0u;
  hal_ring_count = 0u;
  profile_now_value = 0u;
  hook_now_value = 0u;
  hook_baud_success = true;
  hook_persist_success = true;
  dispatch_context_probe_slave = NULL;
  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_BACKGROUND;
  dispatch_context_probe_seen = DXL_DISPATCH_CONTEXT_BACKGROUND;
  dispatch_context_probe_count = 0u;
  memset(read_view_chain_primary_data, 0, sizeof(read_view_chain_primary_data));
  read_view_chain_provider_count = 0u;
  read_view_chain_provider_success = false;
  read_view_chain_provider_force_unstuffed = false;
  read_view_chain_provider_context = DXL_DISPATCH_CONTEXT_BACKGROUND;
  read_view_chain_provider_address = 0u;
  read_view_chain_provider_length = 0u;
  read_view_chain_observer_count = 0u;
  read_view_chain_observer_address = 0u;
  read_view_chain_observer_length = 0u;
  streaming_observe_count = 0u;
  streaming_observe_context = DXL_DISPATCH_CONTEXT_BACKGROUND;
  streaming_observe_processed = 0u;
  streaming_observe_pending_before = 0u;
  streaming_observe_pending_after = 0u;
  streaming_observe_user = NULL;

  assert(dxl_ct_init(&ct, ct_data, CT_SIZE));
  set_access(0u, CT_SIZE, DXL_ACCESS_R | DXL_ACCESS_W | DXL_ACCESS_RAM);
  dxl_ct_set_access_map(&ct, ct_access);
  dxl_ct_configure_indirect(&ct,
                            CT_INDIRECT_ADDRESS_BASE,
                            CT_INDIRECT_ADDRESS_COUNT,
                            CT_INDIRECT_DATA_BASE,
                            CT_INDIRECT_DATA_COUNT);
  dxl_ct_configure_indirect_map_cache(&ct,
                                      indirect_map,
                                      CT_INDIRECT_DATA_COUNT);
  assert(dxl_slave_init(&slave, 1u, 0x1234u, 1u));
  dxl_slave_attach_control_table(&slave, &ct);
}

static void test_device_config_init_binds_common_fields(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  memset(&config, 0xa5, sizeof(config));
  cyclo_dxl_device_config_init(&config,
                               &slave,
                               &hal,
                               &ct,
                               ct_data,
                               CT_SIZE,
                               CT_ID,
                               CT_BAUD,
                               CT_RETURN_DELAY,
                               CT_STATUS_RETURN_LEVEL);

  assert(config.slave == &slave);
  assert(config.hal == &hal);
  assert(config.ct == &ct);
  assert(config.ct_data == ct_data);
  assert(config.ct_size == CT_SIZE);
  assert(config.id_addr == CT_ID);
  assert(config.baud_addr == CT_BAUD);
  assert(config.return_delay_addr == CT_RETURN_DELAY);
  assert(config.status_return_level_addr == CT_STATUS_RETURN_LEVEL);
  assert(config.hooks == NULL);
  assert(config.user == NULL);
  assert(config.read_capture_gate == NULL);
  assert(config.read_capture_release_state == NULL);
}

static void test_defaults_are_applied(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  assert(device.cfg.process_byte_budget == CYCLO_DXL_DEFAULT_PROCESS_BYTE_BUDGET);
  assert(device.cfg.idle_drain_iterations == CYCLO_DXL_DEFAULT_IDLE_DRAIN_ITERATIONS);
  assert(device.cfg.service_drain_iterations == CYCLO_DXL_DEFAULT_SERVICE_DRAIN_ITERATIONS);
  assert(device.cfg.reset_guard_us == CYCLO_DXL_DEFAULT_RESET_GUARD_US);
}

static void test_dxl_baud_policy(void)
{
  const uint16_t fast_only_mask =
    CYCLO_DXL_BAUD_MASK(CYCLO_DXL_BAUD_1M_INDEX) |
    CYCLO_DXL_BAUD_MASK(CYCLO_DXL_BAUD_6M_INDEX);

  assert(cyclo_dxl_baud_index_supported(CYCLO_DXL_BAUD_115200_INDEX,
                                        CYCLO_DXL_BAUD_MASK_ALL_STANDARD));
  assert(cyclo_dxl_baud_sanitize_index(CYCLO_DXL_BAUD_4M5_INDEX,
                                       CYCLO_DXL_BAUD_6M_INDEX,
                                       CYCLO_DXL_BAUD_MASK_ALL_STANDARD) ==
         CYCLO_DXL_BAUD_4M5_INDEX);
  assert(cyclo_dxl_baud_sanitize_index(CYCLO_DXL_BAUD_4M5_INDEX,
                                       CYCLO_DXL_BAUD_6M_INDEX,
                                       fast_only_mask) ==
         CYCLO_DXL_BAUD_6M_INDEX);
  assert(cyclo_dxl_baudrate_from_index(CYCLO_DXL_BAUD_6M_INDEX, 115200u) ==
         6000000u);
  assert(cyclo_dxl_baudrate_from_index(99u, 115200u) == 115200u);
  assert(cyclo_dxl_effective_return_delay_us(0u,
                                             CYCLO_DXL_BAUD_9600_INDEX) ==
         0u);
  assert(cyclo_dxl_effective_return_delay_us(0u,
                                             CYCLO_DXL_BAUD_57600_INDEX) ==
         0u);
  assert(cyclo_dxl_effective_return_delay_us(0u,
                                             CYCLO_DXL_BAUD_115200_INDEX) ==
         0u);
  assert(cyclo_dxl_effective_return_delay_us(250u,
                                             CYCLO_DXL_BAUD_9600_INDEX) ==
         500u);
  assert(cyclo_dxl_effective_return_delay_us(0u,
                                             CYCLO_DXL_BAUD_1M_INDEX) ==
         0u);
}

static void test_fast_realtime_dispatch_policy_allows_fast_work_only(void)
{
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_BACKGROUND,
             1u,
             DXL_INST_READ,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_ALLOW);

  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_PING,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_ALLOW);
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_FAST_SYNC_READ,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_ALLOW);
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_FAST_BULK_READ,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_ALLOW);
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_FAST_SYNC_OPT,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_DEFER);

  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_READ,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_DEFER);
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_WRITE,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_DEFER);
  assert(cyclo_dxl_device_fast_realtime_dispatch_policy_cb(
             &slave,
             DXL_DISPATCH_CONTEXT_REALTIME,
             1u,
             DXL_INST_SYNC_READ,
             NULL,
             0u,
             0u,
             NULL) == DXL_DISPATCH_DECISION_DEFER);
}

static void test_invalid_config_is_rejected(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.slave = NULL;
  assert(!cyclo_dxl_device_init(&device, &config));
  assert(device.initialized == 0u);
}

static void test_persistence_ownership_must_be_explicit(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.persistence_mode = CYCLO_DXL_PERSISTENCE_UNSPECIFIED;
  assert(!cyclo_dxl_device_init(&device, &config));

  config = base_config();
  config.hooks = NULL;
  assert(!cyclo_dxl_device_init(&device, &config));

  config.persistence_mode = CYCLO_DXL_PERSISTENCE_EXTERNAL;
  assert(cyclo_dxl_device_init(&device, &config));
  dxl_ct_write8(&ct, CT_ID, 42u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);
  assert(slave.id == 42u);
  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_CLEAN);
}

static void test_deferred_persistence_requires_time_source(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_dxl_device_hooks_t hooks_without_time;

  reset_fixture();
  hooks_without_time = hooks;
  hooks_without_time.now_ms = NULL;
  config = base_config();
  config.hooks = &hooks_without_time;
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 10u;
  config.persist_max_pending_ms = 100u;
  assert(!cyclo_dxl_device_init(&device, &config));

  config.defer_persist_until_idle = false;
  assert(cyclo_dxl_device_init(&device, &config));
}

static void test_write_notification_applies_common_fields(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 42u);
  dxl_ct_write8(&ct, CT_BAUD, 7u);
  dxl_ct_write8(&ct, CT_RETURN_DELAY, 3u);
  dxl_ct_write8(&ct, CT_STATUS_RETURN_LEVEL, 2u);

  cyclo_dxl_device_notify_write(&device,
                                CT_ID,
                                (uint16_t)(CT_STATUS_RETURN_LEVEL - CT_ID + 1u));
  assert(device.id_apply_pending != 0u);
  assert(device.baud_apply_pending != 0u);
  assert(device.return_delay_apply_pending != 0u);
  assert(device.status_return_level_apply_pending != 0u);
  assert(hook_state.last_write_address == CT_ID);

  cyclo_dxl_device_process_pending(&device);
  assert(hook_state.applied_baud == 0u);
  assert(device.post_write_defer_count == 0u);

  cyclo_dxl_device_process_pending(&device);
  assert(slave.id == 42u);
  assert(slave.return_delay_us == 6u);
  assert(slave.status_return_level == 2u);
  assert(hook_state.applied_id == 42u);
  assert(hook_state.applied_baud == 7u);
  assert(hook_state.applied_return_delay == 3u);
  assert(hook_state.applied_status_return_level == 2u);
  assert(hook_state.persist_count == 1u);
}

static void test_write_notification_callback_applies_common_fields(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 43u);
  cyclo_dxl_device_notify_write_cb(CT_ID, 1u, &device);
  assert(device.id_apply_pending != 0u);
  assert(hook_state.last_write_address == CT_ID);
  cyclo_dxl_device_notify_write_cb(CT_ID, 1u, NULL);

  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);
  assert(slave.id == 43u);
  assert(hook_state.persist_count == 1u);
}

static void test_write_notification_waits_for_tx_idle(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  hal.tx_busy = hook_tx_busy;
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_BAUD, 2u);
  cyclo_dxl_device_notify_write(&device, CT_BAUD, 1u);

  hal_tx_busy_state = true;
  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending != 0u);
  assert(device.persist_pending != 0u);
  assert(hook_state.applied_baud == 0u);
  assert(hook_state.persist_count == 0u);

  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending != 0u);
  assert(device.persist_pending != 0u);
  assert(hook_state.applied_baud == 0u);
  assert(hook_state.persist_count == 0u);

  hal_tx_busy_state = false;
  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending == 0u);
  assert(device.persist_pending == 0u);
  assert(hook_state.applied_baud == 2u);
  assert(hook_state.persist_count == 1u);
}

static void test_deferred_persist_waits_for_bus_idle(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  hal.tx_busy = hook_tx_busy;
  hal.rx_pending = hook_rx_pending;
  config = base_config();
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 10u;
  config.persist_max_pending_ms = 100u;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_BAUD, 2u);
  cyclo_dxl_device_notify_write(&device, CT_BAUD, 1u);
  assert(hook_state.last_control_write_address == CT_BAUD);
  assert(hook_state.last_control_write_length == 1u);

  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending != 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 1u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending != 0u);
  assert(device.persist_pending != 0u);
  assert(hook_state.applied_baud == 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 20u;
  hal_rx_pending_state = 1u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending != 0u);
  assert(hook_state.persist_count == 0u);

  hal_rx_pending_state = 0u;
  slave.rx_packet_count++;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending != 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 25u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending != 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 31u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending == 0u);
  assert(device.baud_apply_pending == 0u);
  assert(hook_state.persist_count == 1u);
  assert(hook_state.applied_baud == 2u);
  assert(hook_state.persist_event < hook_state.apply_baud_event);
}

static void test_request_persist_uses_same_deferred_idle_policy(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  hal.rx_pending = hook_rx_pending;
  config = base_config();
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 5u;
  config.persist_max_pending_ms = 20u;
  assert(cyclo_dxl_device_init(&device, &config));

  assert(cyclo_dxl_device_request_persist(&device));
  hook_now_value = 4u;
  cyclo_dxl_device_process_pending(&device);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 5u;
  cyclo_dxl_device_process_pending(&device);
  assert(hook_state.persist_count == 1u);
}

static void test_deferred_persist_records_late_first_service(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 10u;
  config.persist_max_pending_ms = 30u;
  assert(cyclo_dxl_device_init(&device, &config));

  hook_now_value = 100u;
  assert(cyclo_dxl_device_request_persist(&device));
  assert(device.persist_deadline_ms == 130u);

  hook_now_value = 131u;
  cyclo_dxl_device_process_pending(&device);

  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_NONE);
  assert(device.persist_starvation_count == 1u);
  assert(device.persist_attempt_count == 1u);
  assert(device.persist_success_count == 1u);
  assert(hook_state.persist_count == 1u);
}

static void test_deferred_persist_deadline_handles_uint32_wraparound(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 10u;
  config.persist_max_pending_ms = 20u;
  assert(cyclo_dxl_device_init(&device, &config));

  hook_now_value = UINT32_MAX - 15u;
  assert(cyclo_dxl_device_request_persist(&device));
  assert(device.persist_not_before_ms == UINT32_MAX - 5u);
  assert(device.persist_deadline_ms == 4u);

  hook_now_value = UINT32_MAX - 5u;
  slave.rx_packet_count++;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending != 0u);
  assert(device.persist_starvation_count == 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 3u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending != 0u);
  assert(device.persist_starvation_count == 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 4u;
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_NONE);
  assert(device.persist_starvation_count == 1u);
  assert(device.persist_attempt_count == 1u);
  assert(device.persist_success_count == 1u);
  assert(hook_state.persist_count == 1u);
}

static void test_deferred_persist_forces_commit_at_deadline(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.defer_persist_until_idle = true;
  config.persist_idle_ms = 10u;
  config.persist_max_pending_ms = 30u;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 202u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  cyclo_dxl_device_process_pending(&device);

  for (hook_now_value = 1u; hook_now_value <= 30u; hook_now_value++) {
    slave.rx_packet_count++;
    slave.tx_packet_count++;
    cyclo_dxl_device_process_pending(&device);
  }

  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_NONE);
  assert(device.persist_starvation_count == 1u);
  assert(device.persist_attempt_count == 1u);
  assert(device.persist_success_count == 1u);
  assert(device.persist_generation == 1u);
  assert(hook_state.persist_count == 1u);
  assert(slave.id == 202u);
  assert(hook_state.applied_id == 202u);
  assert(hook_state.persist_event < hook_state.apply_id_event);
}

static void test_immediate_persist_failure_is_latched_until_new_request(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  hook_persist_success = false;
  dxl_ct_write8(&ct, CT_ID, 202u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);

  assert(slave.id == 1u);
  assert(device.id_apply_pending != 0u);
  assert(hook_state.applied_id == 0u);
  assert(device.persist_pending != 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_FAILED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_COMMIT_FAILED);
  assert(device.persist_attempt_count == 1u);
  assert(device.persist_failure_count == 1u);
  assert(hook_state.persist_count == 1u);
  assert(!cyclo_dxl_device_has_pending_control_work(&device));

  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_attempt_count == 1u);
  assert(hook_state.persist_count == 1u);

  hook_persist_success = true;
  assert(cyclo_dxl_device_request_persist(&device));
  assert(cyclo_dxl_device_has_pending_control_work(&device));
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_success_count == 1u);
  assert(device.persist_generation == 1u);
  assert(hook_state.persist_count == 2u);
  assert(slave.id == 202u);
  assert(device.id_apply_pending == 0u);
  assert(hook_state.persist_event < hook_state.apply_id_event);
}

static void test_baud_apply_failure_is_latched_after_durable_commit(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  hook_baud_success = false;
  dxl_ct_write8(&ct, CT_BAUD, 8u);
  cyclo_dxl_device_notify_write(&device, CT_BAUD, 1u);
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);

  assert(device.baud_apply_pending != 0u);
  assert(device.baud_apply_failed != 0u);
  assert(device.baud_apply_attempt_count == 1u);
  assert(device.baud_apply_failure_count == 1u);
  assert(device.persist_pending == 0u);
  assert(device.persist_attempt_count == 1u);
  assert(device.persist_success_count == 1u);
  assert(hook_state.persist_count == 1u);
  assert(hook_state.persist_event < hook_state.apply_baud_event);
  assert(!cyclo_dxl_device_persistence_is_resolved(&device));
  assert(!cyclo_dxl_device_has_pending_control_work(&device));

  cyclo_dxl_device_guarded_reboot(&device);
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.reboot_count == 0u);
  assert(hook_state.bootloader_count == 0u);

  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_attempt_count == 1u);
  assert(hook_state.persist_count == 1u);

  hook_baud_success = true;
  cyclo_dxl_device_notify_write(&device, CT_BAUD, 1u);
  assert(cyclo_dxl_device_has_pending_control_work(&device));
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending == 0u);
  assert(device.baud_apply_failed == 0u);
  assert(device.baud_apply_attempt_count == 2u);
  assert(device.persist_pending == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(hook_state.persist_count == 2u);
  assert(cyclo_dxl_device_persistence_is_resolved(&device));

  cyclo_dxl_device_guarded_reboot(&device);
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.reboot_count == 1u);
  assert(hook_state.bootloader_count == 1u);
}

static void test_baud_failure_does_not_half_apply_id(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  dxl_slave_set_id(&slave, 202u);

  hook_baud_success = false;
  dxl_ct_write8(&ct, CT_ID, 1u);
  dxl_ct_write8(&ct, CT_BAUD, 8u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 2u);
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);

  assert(device.baud_apply_failed != 0u);
  assert(device.id_apply_pending != 0u);
  assert(slave.id == 202u);
  assert(hook_state.applied_id == 0u);
  assert(hook_state.persist_count == 1u);
  assert(hook_state.persist_event < hook_state.apply_baud_event);
  assert(!cyclo_dxl_device_persistence_is_resolved(&device));

  /*
   * A same-value retry must retain the reset ID together with baud. Once the
   * fallible baud transition succeeds, the infallible ID change follows and
   * the live endpoint exactly matches the durable tuple.
   */
  {
    const uint8_t retry_tuple[2] = {1u, 8u};

    dxl_ct_set_write_callback(&ct, hook_custom_ct_write, NULL);
    dxl_ct_set_notify_callback(
        &ct, cyclo_dxl_device_notify_write_cb, &device);
    hook_baud_success = true;
    assert(dxl_ct_write(&ct, CT_ID, retry_tuple, sizeof(retry_tuple)) ==
           (int16_t)sizeof(retry_tuple));
  }
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);
  assert(device.baud_apply_pending == 0u);
  assert(device.baud_apply_failed == 0u);
  assert(device.id_apply_pending == 0u);
  assert(hook_state.applied_baud == 8u);
  assert(hook_state.applied_id == 1u);
  assert(slave.id == 1u);
  assert(cyclo_dxl_device_persistence_is_resolved(&device));
}

static void test_status_return_level_can_be_absent(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.status_return_level_addr = CYCLO_DXL_DEVICE_UNUSED_ADDR;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 43u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);

  assert(slave.id == 43u);
  assert(device.status_return_level_apply_pending == 0u);
  assert(hook_state.applied_status_return_level == 0u);
  assert(hook_state.persist_count == 1u);
}

static void test_prepare_read_view_refreshes_dynamic_ct(void)
{
  cyclo_dxl_device_config_t config;
  const uint8_t *data_ptr = NULL;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  ct_data[16] = 0x5au;

  assert(cyclo_dxl_device_prepare_read_view(&device, 16u, 1u, &data_ptr));
  assert(data_ptr == &ct_data[16]);
  assert(data_ptr[0] == 0x5au);
  assert(hook_state.refreshed_address == 16u);
  assert(hook_state.refreshed_length == 1u);
}

static void test_prepare_unstuffed_fast_read_view_marks_no_stuffing(void)
{
  cyclo_dxl_device_config_t config;
  dxl_fast_read_view_t view;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  ct_data[32] = 0xffu;
  ct_data[33] = 0xffu;
  ct_data[34] = 0xfdu;

  assert(cyclo_dxl_device_prepare_unstuffed_fast_read_view(&device, 32u, 3u, &view));
  assert(view.data == &ct_data[32]);
  assert(view.length == 3u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(hook_state.refreshed_address == 32u);
  assert(hook_state.refreshed_length == 3u);
}

static void test_prepare_indirect_fast_read_view_refreshes_source_range(void)
{
  cyclo_dxl_device_config_t config;
  dxl_fast_read_view_t view;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[32] = 0x12u;
  ct_data[33] = 0x34u;

  assert(cyclo_dxl_device_prepare_indirect_fast_read_view(&device,
                                                          CT_INDIRECT_DATA_BASE,
                                                          2u,
                                                          DXL_ERR_NONE,
                                                          &view));
  assert(view.data == &ct_data[32]);
  assert(view.length == 2u);
  assert(view.data[0] == 0x12u);
  assert(view.data[1] == 0x34u);
  assert(hook_state.refreshed_address == 32u);
  assert(hook_state.refreshed_length == 2u);
}

static void test_prepare_indirect_unstuffed_fast_read_view_refreshes_source_range(void)
{
  cyclo_dxl_device_config_t config;
  dxl_fast_read_view_t view;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 40u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 41u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[40] = 0xffu;
  ct_data[41] = 0xffu;

  assert(cyclo_dxl_device_prepare_indirect_unstuffed_fast_read_view(&device,
                                                                    CT_INDIRECT_DATA_BASE,
                                                                    2u,
                                                                    &view));
  assert(view.data == &ct_data[40]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(hook_state.refreshed_address == 40u);
  assert(hook_state.refreshed_length == 2u);
}

static void test_read_view_chain_prefers_primary_provider(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_dxl_read_view_chain_t chain;
  dxl_fast_read_view_t view;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  read_view_chain_primary_data[0] = 0xabu;
  read_view_chain_primary_data[1] = 0xcdu;
  read_view_chain_provider_success = true;
  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

  memset(&chain, 0, sizeof(chain));
  chain.device = &device;
  chain.primary_provider = hook_read_view_chain_provider;
  chain.observer = hook_read_view_chain_observer;

  assert(cyclo_dxl_device_prepare_chained_read_view(&chain,
                                                    &slave,
                                                    40u,
                                                    2u,
                                                    DXL_ERR_NONE,
                                                    true,
                                                    &view));
  assert(view.data == read_view_chain_primary_data);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(read_view_chain_provider_count == 1u);
  assert(read_view_chain_provider_force_unstuffed);
  assert(read_view_chain_provider_context == DXL_DISPATCH_CONTEXT_REALTIME);
  assert(read_view_chain_provider_address == 40u);
  assert(read_view_chain_provider_length == 2u);
  assert(read_view_chain_observer_count == 1u);
  assert(read_view_chain_observer_address == 40u);
  assert(read_view_chain_observer_length == 2u);
  assert(hook_state.refreshed_length == 0u);
}

static void test_read_view_chain_init_binds_callbacks(void)
{
  cyclo_dxl_read_view_chain_t chain;
  uint8_t primary_user = 0u;
  uint8_t observer_user = 0u;

  memset(&chain, 0xa5, sizeof(chain));
  cyclo_dxl_read_view_chain_init(&chain,
                                 &device,
                                 hook_read_view_chain_provider,
                                 &primary_user,
                                 hook_read_view_chain_observer,
                                 &observer_user);

  assert(chain.device == &device);
  assert(chain.primary_provider == hook_read_view_chain_provider);
  assert(chain.primary_user == &primary_user);
  assert(chain.observer == hook_read_view_chain_observer);
  assert(chain.observer_user == &observer_user);
}

static void test_attach_read_view_chain_binds_slave_callbacks(void)
{
  cyclo_dxl_read_view_chain_t chain;
  uint8_t primary_user = 0u;
  uint8_t observer_user = 0u;
  uint8_t fast_write_user = 0u;

  reset_fixture();
  dxl_slave_set_fast_callbacks(&slave, NULL, NULL, &fast_write_user);
  memset(&chain, 0xa5, sizeof(chain));
  cyclo_dxl_device_attach_read_view_chain(&slave,
                                          &chain,
                                          &device,
                                          hook_read_view_chain_provider,
                                          &primary_user,
                                          hook_read_view_chain_observer,
                                          &observer_user);

  assert(chain.device == &device);
  assert(chain.primary_provider == hook_read_view_chain_provider);
  assert(chain.primary_user == &primary_user);
  assert(chain.observer == hook_read_view_chain_observer);
  assert(chain.observer_user == &observer_user);
  assert(slave.fast_read_view_cb == cyclo_dxl_device_fast_read_view_cb);
  assert(slave.fast_unstuffed_read_view_cb ==
         cyclo_dxl_device_fast_unstuffed_read_view_cb);
  assert(slave.fast_read_user_data == &chain);
  assert(slave.fast_write_user_data == &fast_write_user);
}

static void test_slave_setup_configures_common_runtime_policy(void)
{
  cyclo_dxl_runtime_profile_t runtime_profile;
  cyclo_dxl_slave_setup_config_t setup;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.get_time_us = hook_time_us_zero;
  memset(&runtime_profile, 0, sizeof(runtime_profile));
  runtime_profile.deferred_response_policy =
      CYCLO_DXL_DEFERRED_RESPONSE_SNOOP;

  memset(&setup, 0, sizeof(setup));
  setup.slave = &slave;
  setup.hal = &hal;
  setup.ct = &ct;
  setup.id = 42u;
  setup.model_number = 0x4268u;
  setup.firmware_version = 9u;
  setup.status_return_level = DXL_STATUS_RETURN_READ;
  setup.return_delay_us = 11u;
  setup.runtime_profile = &runtime_profile;
  setup.reboot_cb = hook_dxl_reboot;
  setup.bootloader_entry_cb = hook_dxl_bootloader;
  setup.reset_prepare_cb = hook_dxl_reset_prepare;
  setup.reset_cb = hook_dxl_reset;
  setup.fast_read_cb = hook_dxl_fast_read;
  setup.fast_write_notify_cb = hook_dxl_fast_write_notify;
  setup.fast_user_data = &hook_state;
  setup.dispatch_policy_cb = hook_dxl_dispatch_policy;
  setup.dispatch_policy_user_data = &hook_state;

  assert(cyclo_dxl_device_setup_slave(&setup));
  assert(slave.id == 42u);
  assert(slave.model_number == 0x4268u);
  assert(slave.firmware_version == 9u);
  assert(slave.hal == &hal);
  assert(slave.control_table == &ct);
  assert(slave.status_return_level == DXL_STATUS_RETURN_READ);
  assert(slave.return_delay_us == 11u);
  assert(slave.deferred_response_mode == DXL_DEFERRED_MODE_SNOOP);
  assert(slave.deferred_slot_us == 0u);
  assert(slave.reboot_cb == hook_dxl_reboot);
  assert(slave.bootloader_entry_cb == hook_dxl_bootloader);
  assert(slave.reset_prepare_cb == hook_dxl_reset_prepare);
  assert(slave.reset_cb == hook_dxl_reset);
  assert(slave.fast_read_cb == hook_dxl_fast_read);
  assert(slave.fast_write_notify_cb == hook_dxl_fast_write_notify);
  assert(slave.fast_read_user_data == &hook_state);
  assert(slave.fast_write_user_data == &hook_state);
  assert(slave.dispatch_policy_cb == hook_dxl_dispatch_policy);
  assert(slave.dispatch_policy_user_data == &hook_state);
}

static void test_slave_setup_rejects_invalid_hal_before_mutation(void)
{
  cyclo_dxl_slave_setup_config_t setup;

  reset_fixture();
  slave.id = 5u;
  slave.model_number = 0x1111u;
  memset(&setup, 0, sizeof(setup));
  setup.slave = &slave;
  setup.hal = &hal;
  setup.ct = &ct;
  setup.id = 6u;
  setup.model_number = 0x2222u;
  setup.firmware_version = 7u;

  assert(!cyclo_dxl_device_setup_slave(&setup));
  assert(slave.id == 5u);
  assert(slave.model_number == 0x1111u);
  assert(slave.firmware_version == 1u);
  assert(slave.hal == NULL);
}

static void test_read_view_chain_falls_back_to_indirect_device_view(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_dxl_read_view_chain_t chain;
  dxl_fast_read_view_t view;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[32] = 0x12u;
  ct_data[33] = 0x34u;

  memset(&chain, 0, sizeof(chain));
  chain.device = &device;
  chain.primary_provider = hook_read_view_chain_provider;
  chain.observer = hook_read_view_chain_observer;

  assert(cyclo_dxl_device_fast_read_view_cb(&slave,
                                            CT_INDIRECT_DATA_BASE,
                                            2u,
                                            DXL_ERR_NONE,
                                            &view,
                                            &chain));
  assert(view.data == &ct_data[32]);
  assert(view.length == 2u);
  assert(view.data[0] == 0x12u);
  assert(view.data[1] == 0x34u);
  assert(read_view_chain_provider_count == 1u);
  assert(read_view_chain_observer_count == 1u);
  assert(hook_state.refreshed_address == 32u);
  assert(hook_state.refreshed_length == 2u);
}

static void test_prepare_fast_read_view_marks_background_capture_stable(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_ct_publish_gate_t gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&view, 0, sizeof(view));
  cyclo_ct_publish_gate_init(&gate);
  ct_data[32] = 0x32u;
  ct_data[33] = 0x33u;
  config = base_config();
  config.read_capture_gate = &gate;
  config.read_capture_release_state = &release_state;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(cyclo_dxl_device_prepare_fast_read_view(&device,
                                                 32u,
                                                 2u,
                                                 DXL_ERR_NONE,
                                                 &view));
  assert(view.data == &ct_data[32]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) == 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &release_state);
  assert(gate.hold_count == 1u);
  assert(gate.acquire_count == 1u);
  assert(!cyclo_ct_publish_gate_note_publish(&gate));
  assert(gate.publish_hold_skip_count == 1u);

  view.release_cb(view.release_user_data);
  assert(gate.hold_count == 0u);
  assert(gate.release_count == 1u);
}

static void test_prepare_fast_read_view_keeps_realtime_view_unheld(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_ct_publish_gate_t gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&view, 0, sizeof(view));
  cyclo_ct_publish_gate_init(&gate);
  ct_data[32] = 0x32u;
  ct_data[33] = 0x33u;
  config = base_config();
  config.read_capture_gate = &gate;
  config.read_capture_release_state = &release_state;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
  assert(cyclo_dxl_device_prepare_fast_read_view(&device,
                                                 32u,
                                                 2u,
                                                 DXL_ERR_NONE,
                                                 &view));
  assert(view.data == &ct_data[32]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) == 0u);
  assert(view.release_cb == NULL);
  assert(gate.hold_count == 0u);
  assert(gate.acquire_count == 0u);
}

static void test_prepare_indirect_fast_read_view_marks_background_capture_stable(void)
{
  cyclo_dxl_device_config_t config;
  cyclo_ct_publish_gate_t gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&view, 0, sizeof(view));
  cyclo_ct_publish_gate_init(&gate);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 40u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[32] = 0x32u;
  ct_data[40] = 0x40u;
  config = base_config();
  config.read_capture_gate = &gate;
  config.read_capture_release_state = &release_state;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(cyclo_dxl_device_prepare_indirect_fast_read_view(&device,
                                                          CT_INDIRECT_DATA_BASE,
                                                          2u,
                                                          DXL_ERR_NONE,
                                                          &view));
  assert(view.data == &ct_data[CT_INDIRECT_DATA_BASE]);
  assert(view.length == 2u);
  assert(view.data[0] == 0x32u);
  assert(view.data[1] == 0x40u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) == 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(gate.hold_count == 1u);

  view.release_cb(view.release_user_data);
  assert(gate.hold_count == 0u);
  assert(gate.release_count == 1u);
}

static void test_snapshot_writer_writes_little_endian_and_checks_bounds(void)
{
  uint8_t bytes[8];
  cyclo_ct_snapshot_writer_t writer;

  memset(bytes, 0xaau, sizeof(bytes));
  writer = cyclo_ct_snapshot_writer_init(bytes, (uint16_t)sizeof(bytes), 100u);

  assert(cyclo_ct_snapshot_writer_write_u8(&writer, 100u, 0x11u));
  assert(cyclo_ct_snapshot_writer_write_u16_le(&writer, 101u, 0x2233u));
  assert(cyclo_ct_snapshot_writer_write_u32_le(&writer, 103u, 0x44556677u));
  assert(bytes[0] == 0x11u);
  assert(bytes[1] == 0x33u);
  assert(bytes[2] == 0x22u);
  assert(bytes[3] == 0x77u);
  assert(bytes[4] == 0x66u);
  assert(bytes[5] == 0x55u);
  assert(bytes[6] == 0x44u);
  assert(bytes[7] == 0xaau);

  assert(!cyclo_ct_snapshot_writer_write_u8(&writer, 99u, 0u));
  assert(!cyclo_ct_snapshot_writer_write_u16_le(&writer, 107u, 0u));
  assert(!cyclo_ct_snapshot_writer_write_u32_le(&writer, 105u, 0u));
  assert(!cyclo_ct_snapshot_writer_write_u8(NULL, 100u, 0u));
  assert(!cyclo_ct_snapshot_write_u8(NULL, sizeof(bytes), 100u, 100u, 0u));
  assert(bytes[7] == 0xaau);
}

static void test_snapshot_copy_segments_to_ct_checks_bounds(void)
{
  uint8_t local_ct[16];
  uint8_t a[3] = {0x11u, 0x22u, 0x33u};
  uint8_t b[2] = {0x44u, 0x55u};
  cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 4u,
      .length = sizeof(a),
      .data = a,
    },
    {
      .address = 10u,
      .length = sizeof(b),
      .data = b,
    },
  };
  cyclo_ct_snapshot_segment_t invalid_null[] = {
    {
      .address = 1u,
      .length = 1u,
      .data = NULL,
    },
  };
  cyclo_ct_snapshot_segment_t invalid_bounds[] = {
    {
      .address = 15u,
      .length = 2u,
      .data = b,
    },
  };
  dxl_control_table_t local;

  memset(&local, 0, sizeof(local));
  assert(dxl_ct_init(&local, local_ct, sizeof(local_ct)));
  memset(local_ct, 0xaau, sizeof(local_ct));

  assert(cyclo_ct_snapshot_copy_segments_to_ct(&local, segments, 2u));
  assert(local_ct[3] == 0xaau);
  assert(local_ct[4] == 0x11u);
  assert(local_ct[5] == 0x22u);
  assert(local_ct[6] == 0x33u);
  assert(local_ct[10] == 0x44u);
  assert(local_ct[11] == 0x55u);
  assert(local_ct[12] == 0xaau);

  assert(cyclo_ct_snapshot_copy_segments_to_ct(&local, NULL, 0u));
  assert(!cyclo_ct_snapshot_copy_segments_to_ct(NULL, segments, 2u));
  assert(!cyclo_ct_snapshot_copy_segments_to_ct(&local, invalid_null, 1u));
  assert(!cyclo_ct_snapshot_copy_segments_to_ct(&local, invalid_bounds, 1u));
}

static void test_snapshot_publish_segments_to_ct_respects_bank_and_gate(void)
{
  uint8_t local_ct[16];
  uint8_t a[2] = {0x11u, 0x22u};
  uint8_t b[2] = {0x33u, 0x44u};
  cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 4u,
      .length = sizeof(a),
      .data = a,
    },
    {
      .address = 8u,
      .length = sizeof(b),
      .data = b,
    },
  };
  dxl_control_table_t local;
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_publish_gate_t gate;
  uint8_t flags;

  memset(&local, 0, sizeof(local));
  assert(dxl_ct_init(&local, local_ct, sizeof(local_ct)));
  memset(local_ct, 0xaau, sizeof(local_ct));
  assert(cyclo_ct_snapshot_bank_init(&bank, 3u));
  cyclo_ct_publish_gate_init(&gate);

  flags = cyclo_ct_snapshot_publish_segments_to_ct(&bank,
                                                   1u,
                                                   &gate,
                                                   &local,
                                                   segments,
                                                   2u);
  assert(flags == (CYCLO_CT_SNAPSHOT_PUBLISH_BANK |
                   CYCLO_CT_SNAPSHOT_PUBLISH_CT));
  assert(cyclo_ct_snapshot_bank_active(&bank) == 1u);
  assert(bank.publish_count == 1u);
  assert(gate.publish_count == 1u);
  assert(local_ct[4] == 0x11u);
  assert(local_ct[5] == 0x22u);
  assert(local_ct[8] == 0x33u);
  assert(local_ct[9] == 0x44u);

  a[0] = 0x55u;
  a[1] = 0x66u;
  assert(cyclo_ct_publish_gate_acquire(&gate));
  flags = cyclo_ct_snapshot_publish_segments_to_ct(&bank,
                                                   2u,
                                                   &gate,
                                                   &local,
                                                   segments,
                                                   2u);
  assert(flags == CYCLO_CT_SNAPSHOT_PUBLISH_BANK);
  assert(cyclo_ct_snapshot_bank_active(&bank) == 2u);
  assert(bank.publish_count == 2u);
  assert(gate.publish_hold_skip_count == 1u);
  assert(local_ct[4] == 0x11u);
  assert(local_ct[5] == 0x22u);
  assert(cyclo_ct_publish_gate_release(&gate));

  assert(cyclo_ct_snapshot_bank_acquire(&bank, NULL));
  flags = cyclo_ct_snapshot_publish_segments_to_ct(&bank,
                                                   1u,
                                                   &gate,
                                                   &local,
                                                   segments,
                                                   2u);
  assert(flags == 0u);
  assert(cyclo_ct_snapshot_bank_active(&bank) == 2u);
  assert(bank.publish_hold_skip_count == 1u);
  assert(gate.publish_count == 1u);
  assert(cyclo_ct_snapshot_bank_release(&bank));
}

static void test_snapshot_gather_indirect_prefers_snapshot_segments(void)
{
  static const uint8_t snapshot_bytes[2] = {0xa0u, 0xa1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_bytes),
      .data = snapshot_bytes,
    },
  };
  uint8_t out[4];

  reset_fixture();
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 6u, 50u);
  set_access(50u, 1u, DXL_ACCESS_W);
  dxl_ct_refresh_access_cache(&ct);
  dxl_ct_rebuild_indirect_map(&ct);

  ct_data[32] = 0x10u;
  ct_data[33] = 0x11u;
  ct_data[48] = 0x48u;
  ct_data[50] = 0x50u;
  memset(out, 0xff, sizeof(out));

  assert(cyclo_ct_snapshot_gather_indirect(&ct,
                                           segments,
                                           (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                           CT_INDIRECT_DATA_BASE,
                                           sizeof(out),
                                           out));
  assert(out[0] == 0xa0u);
  assert(out[1] == 0xa1u);
  assert(out[2] == 0x48u);
  assert(out[3] == 0x00u);
}

static void test_snapshot_gather_indirect_copies_contiguous_source_runs(void)
{
  static const uint8_t snapshot_bytes[2] = {0xb0u, 0xb1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_bytes),
      .data = snapshot_bytes,
    },
  };
  uint8_t out[4];

  reset_fixture();
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 6u, 49u);
  dxl_ct_rebuild_indirect_map(&ct);

  ct_data[32] = 0x10u;
  ct_data[33] = 0x11u;
  ct_data[48] = 0x48u;
  ct_data[49] = 0x49u;
  memset(out, 0xff, sizeof(out));

  assert(cyclo_ct_snapshot_gather_indirect(&ct,
                                           segments,
                                           (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                           CT_INDIRECT_DATA_BASE,
                                           sizeof(out),
                                           out));
  assert(out[0] == 0xb0u);
  assert(out[1] == 0xb1u);
  assert(out[2] == 0x48u);
  assert(out[3] == 0x49u);
}

static void test_snapshot_gather_range_prefers_segments_and_falls_back_to_ct(void)
{
  static const uint8_t snapshot_a[2] = {0xa0u, 0xa1u};
  static const uint8_t snapshot_b[2] = {0xb0u, 0xb1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_a),
      .data = snapshot_a,
    },
    {
      .address = 36u,
      .length = sizeof(snapshot_b),
      .data = snapshot_b,
    },
  };
  uint8_t out[6];

  reset_fixture();
  ct_data[32] = 0x10u;
  ct_data[33] = 0x11u;
  ct_data[34] = 0x34u;
  ct_data[35] = 0x35u;
  ct_data[36] = 0x36u;
  ct_data[37] = 0x37u;

  assert(cyclo_ct_snapshot_range_overlaps(segments,
                                          (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                          31u,
                                          2u));
  assert(!cyclo_ct_snapshot_range_overlaps(segments,
                                           (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                           34u,
                                           2u));
  assert(cyclo_ct_snapshot_gather_range(segments,
                                        (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                        ct_data,
                                        CT_SIZE,
                                        32u,
                                        sizeof(out),
                                        out));
  assert(out[0] == 0xa0u);
  assert(out[1] == 0xa1u);
  assert(out[2] == 0x34u);
  assert(out[3] == 0x35u);
  assert(out[4] == 0xb0u);
  assert(out[5] == 0xb1u);
  assert(!cyclo_ct_snapshot_gather_range(segments,
                                         (uint8_t)(sizeof(segments) / sizeof(segments[0])),
                                         ct_data,
                                         CT_SIZE,
                                         (uint16_t)(CT_SIZE - 1u),
                                         2u,
                                         out));
}

static void test_snapshot_prepare_direct_fast_read_view_uses_scratch_payload(void)
{
  static const uint8_t snapshot_a[2] = {0xa0u, 0xa1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_a),
      .data = snapshot_a,
    },
  };
  uint8_t scratch[3];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&view, 0, sizeof(view));
  memset(scratch, 0, sizeof(scratch));
  ct_data[32] = 0x10u;
  ct_data[33] = 0x11u;
  ct_data[34] = 0x34u;

  assert(cyclo_ct_snapshot_prepare_direct_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      32u,
      sizeof(scratch),
      true,
      scratch,
      sizeof(scratch),
      &view));
  assert(view.data == scratch);
  assert(view.length == sizeof(scratch));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(scratch[0] == 0xa0u);
  assert(scratch[1] == 0xa1u);
  assert(scratch[2] == 0x34u);

  assert(!cyclo_ct_snapshot_prepare_direct_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      34u,
      1u,
      false,
      scratch,
      sizeof(scratch),
      &view));
  assert(!cyclo_ct_snapshot_prepare_direct_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      CT_INDIRECT_DATA_BASE,
      1u,
      false,
      scratch,
      sizeof(scratch),
      &view));
}

static void test_snapshot_prepare_direct_fast_read_view_uses_single_segment_view(void)
{
  static const uint8_t snapshot_a[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_a),
      .data = snapshot_a,
    },
  };
  uint8_t scratch[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&view, 0, sizeof(view));
  memset(scratch, 0x55, sizeof(scratch));

  assert(cyclo_ct_snapshot_prepare_direct_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      33u,
      2u,
      true,
      scratch,
      sizeof(scratch),
      &view));
  assert(view.data == &snapshot_a[1]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(scratch[0] == 0x55u);
  assert(scratch[1] == 0x55u);
}

static void test_snapshot_prepare_indirect_unstuffed_fast_read_view_uses_scratch_payload(void)
{
  static const uint8_t snapshot_bytes[2] = {0xa0u, 0xa1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_bytes),
      .data = snapshot_bytes,
    },
  };
  uint8_t scratch[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&view, 0, sizeof(view));
  memset(scratch, 0xff, sizeof(scratch));
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 6u, 50u);
  set_access(50u, 1u, DXL_ACCESS_W);
  dxl_ct_refresh_access_cache(&ct);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;

  assert(cyclo_ct_snapshot_prepare_indirect_unstuffed_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      CT_INDIRECT_DATA_BASE,
      sizeof(scratch),
      scratch,
      sizeof(scratch),
      &view));
  assert(view.data == scratch);
  assert(view.length == sizeof(scratch));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(scratch[0] == 0xa0u);
  assert(scratch[1] == 0xa1u);
  assert(scratch[2] == 0x48u);
  assert(scratch[3] == 0x00u);

  assert(!cyclo_ct_snapshot_prepare_indirect_unstuffed_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      32u,
      1u,
      scratch,
      sizeof(scratch),
      &view));
}

static void test_snapshot_prepare_indirect_fast_read_view_keeps_stuffing_check(void)
{
  static const uint8_t snapshot_bytes[2] = {0xa0u, 0xa1u};
  const cyclo_ct_snapshot_segment_t segments[] = {
    {
      .address = 32u,
      .length = sizeof(snapshot_bytes),
      .data = snapshot_bytes,
    },
  };
  uint8_t scratch[3];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&view, 0, sizeof(view));
  memset(scratch, 0xff, sizeof(scratch));
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 32u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 48u);
  dxl_ct_refresh_access_cache(&ct);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;

  assert(cyclo_ct_snapshot_prepare_indirect_fast_read_view(
      &ct,
      segments,
      (uint8_t)(sizeof(segments) / sizeof(segments[0])),
      CT_INDIRECT_DATA_BASE,
      sizeof(scratch),
      scratch,
      sizeof(scratch),
      &view));
  assert(view.data == scratch);
  assert(view.length == sizeof(scratch));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) == 0u);
  assert(scratch[0] == 0xa0u);
  assert(scratch[1] == 0xa1u);
  assert(scratch[2] == 0x48u);
}

static void test_snapshot_bank_rotates_and_blocks_publish_while_held(void)
{
  cyclo_ct_snapshot_bank_t bank;
  uint8_t active = 99u;
  uint8_t next;

  assert(!cyclo_ct_snapshot_bank_init(NULL, 3u));
  assert(!cyclo_ct_snapshot_bank_init(&bank, 1u));
  assert(cyclo_ct_snapshot_bank_init(&bank, 3u));
  assert(cyclo_ct_snapshot_bank_active(&bank) == 0u);
  assert(cyclo_ct_snapshot_bank_next_write(&bank) == 1u);

  assert(cyclo_ct_snapshot_bank_publish_try(&bank, 1u));
  assert(cyclo_ct_snapshot_bank_active(&bank) == 1u);
  assert(bank.publish_count == 1u);

  assert(cyclo_ct_snapshot_bank_acquire(&bank, &active));
  assert(active == 1u);
  assert(bank.hold_count == 1u);
  assert(bank.max_hold_count == 1u);
  assert(bank.acquire_count == 1u);

  next = cyclo_ct_snapshot_bank_next_write(&bank);
  assert(next == 2u);
  assert(!cyclo_ct_snapshot_bank_publish_try(&bank, next));
  assert(cyclo_ct_snapshot_bank_active(&bank) == 1u);
  assert(bank.publish_hold_skip_count == 1u);

  assert(cyclo_ct_snapshot_bank_release(&bank));
  assert(bank.hold_count == 0u);
  assert(bank.release_count == 1u);
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, next));
  assert(cyclo_ct_snapshot_bank_active(&bank) == 2u);
  assert(bank.publish_count == 2u);

  assert(!cyclo_ct_snapshot_bank_release(&bank));
  assert(bank.invalid_release_count == 1u);
  assert(!cyclo_ct_snapshot_bank_publish_try(&bank, 3u));

  assert(cyclo_ct_snapshot_bank_acquire(&bank, NULL));
  assert(bank.hold_count == 1u);
  cyclo_ct_snapshot_bank_reset_stats(&bank);
  assert(bank.active == 2u);
  assert(bank.write == 2u);
  assert(bank.hold_count == 1u);
  assert(bank.max_hold_count == 1u);
  assert(bank.publish_count == 0u);
  assert(bank.acquire_count == 0u);
  assert(bank.release_count == 0u);
  assert(bank.publish_hold_skip_count == 0u);
  assert(bank.invalid_release_count == 0u);
  assert(cyclo_ct_snapshot_bank_release(&bank));
}

static void test_ct_publish_gate_blocks_and_tracks_publish(void)
{
  cyclo_ct_publish_gate_t gate;

  cyclo_ct_publish_gate_init(NULL);
  cyclo_ct_publish_gate_init(&gate);
  assert(cyclo_ct_publish_gate_can_publish(&gate));
  assert(cyclo_ct_publish_gate_note_publish(&gate));
  assert(gate.publish_count == 1u);

  assert(cyclo_ct_publish_gate_acquire(&gate));
  assert(cyclo_ct_publish_gate_acquire(&gate));
  assert(gate.hold_count == 2u);
  assert(gate.max_hold_count == 2u);
  assert(gate.acquire_count == 2u);
  assert(!cyclo_ct_publish_gate_can_publish(&gate));
  assert(!cyclo_ct_publish_gate_note_publish(&gate));
  assert(gate.publish_count == 1u);
  assert(gate.publish_hold_skip_count == 1u);

  assert(cyclo_ct_publish_gate_release(&gate));
  assert(!cyclo_ct_publish_gate_can_publish(&gate));
  assert(cyclo_ct_publish_gate_release(&gate));
  assert(cyclo_ct_publish_gate_can_publish(&gate));
  assert(gate.release_count == 2u);
  assert(cyclo_ct_publish_gate_note_publish(&gate));
  assert(gate.publish_count == 2u);

  assert(!cyclo_ct_publish_gate_release(&gate));
  assert(gate.invalid_release_count == 1u);

  assert(cyclo_ct_publish_gate_acquire(&gate));
  cyclo_ct_publish_gate_reset_stats(&gate);
  assert(gate.hold_count == 1u);
  assert(gate.max_hold_count == 1u);
  assert(gate.publish_count == 0u);
  assert(gate.acquire_count == 0u);
  assert(gate.release_count == 0u);
  assert(gate.publish_hold_skip_count == 0u);
  assert(gate.invalid_release_count == 0u);
  assert(cyclo_ct_publish_gate_release(&gate));
}

typedef struct {
  const uint8_t *banks[3];
  uint16_t address;
  uint16_t length;
} snapshot_view_provider_state_t;

static uint8_t hook_snapshot_segments(uint8_t bank,
                                      cyclo_ct_snapshot_segment_t *segments,
                                      uint8_t max_segments,
                                      void *user)
{
  snapshot_view_provider_state_t *state = (snapshot_view_provider_state_t *)user;

  if (state == NULL || segments == NULL || max_segments == 0u || bank >= 3u ||
      state->banks[bank] == NULL) {
    return 0u;
  }

  segments[0].address = state->address;
  segments[0].length = state->length;
  segments[0].data = state->banks[bank];
  return 1u;
}

static void snapshot_fast_view_config(dxl_control_table_t *table,
                                      cyclo_ct_snapshot_bank_t *bank,
                                      snapshot_view_provider_state_t *state,
                                      cyclo_ct_snapshot_segment_t *segments,
                                      uint8_t max_segments,
                                      uint8_t *direct_scratch,
                                      uint16_t direct_scratch_size,
                                      uint8_t *indirect_scratch,
                                      uint16_t indirect_scratch_size,
                                      cyclo_ct_snapshot_fast_view_config_t *config)
{
  cyclo_ct_snapshot_fast_view_config_init(config,
                                          table,
                                          bank,
                                          hook_snapshot_segments,
                                          state,
                                          segments,
                                          max_segments,
                                          direct_scratch,
                                          direct_scratch_size,
                                          indirect_scratch,
                                          indirect_scratch_size);
}

static void hook_snapshot_capture_release(void *user)
{
  uint32_t *count = (uint32_t *)user;
  if (count != NULL) {
    (*count)++;
  }
}

static uint32_t snapshot_provider_cycle_now_value;
static uint16_t snapshot_provider_observed_address;
static uint16_t snapshot_provider_observed_length;
static uint8_t snapshot_provider_observed_force_unstuffed;
static dxl_dispatch_context_t snapshot_provider_observed_context;
static uint8_t snapshot_provider_observed_prepared;
static cyclo_ct_snapshot_fast_view_source_t snapshot_provider_observed_source;
static uint32_t snapshot_provider_observed_cycles;
static uint32_t snapshot_provider_observed_count;
static void *snapshot_provider_observed_user;

static uint32_t hook_snapshot_provider_cycle_now(void *user)
{
  uint32_t *value = (uint32_t *)user;

  if (value == NULL) {
    return 0u;
  }
  *value = (uint32_t)(*value + 11u);
  return *value;
}

static void hook_snapshot_provider_observer(
    uint16_t address,
    uint16_t length,
    bool force_unstuffed,
    dxl_dispatch_context_t context,
    bool prepared,
    cyclo_ct_snapshot_fast_view_source_t source,
    uint32_t cycles,
    void *user)
{
  snapshot_provider_observed_address = address;
  snapshot_provider_observed_length = length;
  snapshot_provider_observed_force_unstuffed = force_unstuffed ? 1u : 0u;
  snapshot_provider_observed_context = context;
  snapshot_provider_observed_prepared = prepared ? 1u : 0u;
  snapshot_provider_observed_source = source;
  snapshot_provider_observed_cycles = cycles;
  snapshot_provider_observed_count++;
  snapshot_provider_observed_user = user;
}

static void test_snapshot_fast_view_config_init_clears_and_binds_fields(void)
{
  uint8_t direct_scratch[8];
  uint8_t indirect_scratch[8];
  uint8_t direct_capture[8];
  uint8_t indirect_capture[8];
  cyclo_ct_snapshot_segment_t segments[2];
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  snapshot_view_provider_state_t state;

  reset_fixture();
  memset(&config, 0xff, sizeof(config));
  memset(&state, 0, sizeof(state));

  cyclo_ct_snapshot_dxl_fast_view_config_init(&config,
                                              &ct,
                                              &bank,
                                              hook_snapshot_segments,
                                              &state,
                                              segments,
                                              2u,
                                              direct_scratch,
                                              sizeof(direct_scratch),
                                              indirect_scratch,
                                              sizeof(indirect_scratch),
                                              direct_capture,
                                              sizeof(direct_capture),
                                              indirect_capture,
                                              sizeof(indirect_capture),
                                              &publish_gate,
                                              &release_state);

  assert(config.base.ct == &ct);
  assert(config.base.bank == &bank);
  assert(config.base.provider == hook_snapshot_segments);
  assert(config.base.provider_user == &state);
  assert(config.base.segments == segments);
  assert(config.base.max_segments == 2u);
  assert(config.base.direct_scratch == direct_scratch);
  assert(config.base.direct_scratch_size == sizeof(direct_scratch));
  assert(config.base.indirect_scratch == indirect_scratch);
  assert(config.base.indirect_scratch_size == sizeof(indirect_scratch));
  assert(config.direct_capture_scratch == direct_capture);
  assert(config.direct_capture_scratch_size == sizeof(direct_capture));
  assert(config.indirect_capture_scratch == indirect_capture);
  assert(config.indirect_capture_scratch_size == sizeof(indirect_capture));
  assert(config.capture_publish_gate == &publish_gate);
  assert(config.capture_release_state == &release_state);
  assert(config.capture_release_cb == NULL);
  assert(config.capture_release_user_data == NULL);
}

static void test_snapshot_dxl_read_view_provider_context_routes_view(bool indexed)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_read_view_provider_t provider_context;
  snapshot_view_provider_state_t state;
  uint8_t direct_scratch[4];
  uint8_t indirect_scratch[3];
  uint8_t direct_capture[4];
  uint8_t indirect_capture[3];
  uint8_t copied[4];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(&provider_context, 0xa5, sizeof(provider_context));
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(direct_scratch, 0, sizeof(direct_scratch));
  memset(indirect_scratch, 0, sizeof(indirect_scratch));
  memset(direct_capture, 0, sizeof(direct_capture));
  memset(indirect_capture, 0, sizeof(indirect_capture));
  memset(copied, 0, sizeof(copied));
  snapshot_provider_cycle_now_value = 100u;
  snapshot_provider_observed_address = 0u;
  snapshot_provider_observed_length = 0u;
  snapshot_provider_observed_force_unstuffed = 0u;
  snapshot_provider_observed_context = DXL_DISPATCH_CONTEXT_REALTIME;
  snapshot_provider_observed_prepared = 0u;
  snapshot_provider_observed_source = CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  snapshot_provider_observed_cycles = 0u;
  snapshot_provider_observed_count = 0u;
  snapshot_provider_observed_user = NULL;

  cyclo_ct_publish_gate_init(&publish_gate);
  cyclo_ct_snapshot_slot_t slots[3];
  if (indexed) {
    assert(cyclo_ct_snapshot_bank_init_slots(&bank, slots, 3u));
  } else {
    assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  }
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, indexed ? 32u : 50u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;
  ct_data[50] = 0x50u;

  cyclo_ct_snapshot_dxl_read_view_provider_init(
      &provider_context,
      &ct,
      &bank,
      hook_snapshot_segments,
      &state,
      segments,
      1u,
      direct_scratch,
      sizeof(direct_scratch),
      indirect_scratch,
      sizeof(indirect_scratch),
      direct_capture,
      sizeof(direct_capture),
      indirect_capture,
      sizeof(indirect_capture),
      &publish_gate,
      &release_state,
      hook_snapshot_provider_cycle_now,
      &snapshot_provider_cycle_now_value,
      hook_snapshot_provider_observer,
      &release_count);

  assert(provider_context.config.base.ct == &ct);
  assert(provider_context.config.base.bank == &bank);
  assert(provider_context.config.base.provider == hook_snapshot_segments);
  assert(provider_context.config.base.provider_user == &state);
  assert(provider_context.config.base.segments == segments);
  assert(provider_context.config.direct_capture_scratch == direct_capture);
  assert(provider_context.config.indirect_capture_scratch == indirect_capture);
  assert(provider_context.cycle_now == hook_snapshot_provider_cycle_now);
  assert(provider_context.observer == hook_snapshot_provider_observer);

  assert(cyclo_ct_snapshot_dxl_read_view_provider_cb(
      33u,
      2u,
      true,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      &view,
      &provider_context));
  assert(view.data == &bank0[1]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert(snapshot_provider_observed_address == 33u);
  assert(snapshot_provider_observed_length == 2u);
  assert(snapshot_provider_observed_force_unstuffed == 1u);
  assert(snapshot_provider_observed_context == DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(snapshot_provider_observed_prepared == 1u);
  assert(snapshot_provider_observed_source ==
         CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
  assert(snapshot_provider_observed_cycles == 11u);
  assert(snapshot_provider_observed_count == 1u);
  assert(snapshot_provider_observed_user == &release_count);
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0u);

  memset(&view, 0, sizeof(view));
  assert(cyclo_ct_snapshot_dxl_read_view_provider_cb(
      CT_INDIRECT_DATA_BASE,
      sizeof(indirect_capture),
      true,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      &view,
      &provider_context));
  assert(view.data == NULL);
  assert(view.length == sizeof(indirect_capture));
  assert(view.copy_cb != NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(snapshot_provider_observed_source ==
         CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE);
  assert(snapshot_provider_observed_cycles == 11u);
  assert(snapshot_provider_observed_count == 2u);
  assert(view.copy_cb(0u, copied, 1u, view.copy_user_data));
  if (indexed) {
    for (unsigned i = 0; i < 12u; ++i) {
      uint8_t next = cyclo_ct_snapshot_bank_next_write(&bank);
      assert(next != 0u && next < 3u);
      assert(cyclo_ct_snapshot_bank_publish_try(&bank, next));
    }
  }
  assert(view.copy_cb(1u, copied + 1u, 2u, view.copy_user_data));
  assert(copied[0] == 0xa1u);
  assert(copied[1] == 0x48u);
  assert(copied[2] == (indexed ? bank0[0] : 0x50u));
  assert(indirect_capture[0] == 0u);
  assert(publish_gate.hold_count == 1u);
  view.release_cb(view.release_user_data);
  assert(release_count == 0u);
  assert(bank.hold_count == 0u);
  assert(publish_gate.hold_count == 0u);

  assert(!cyclo_ct_snapshot_dxl_read_view_provider_cb(
      33u,
      2u,
      false,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      &view,
      NULL));
}

static void test_snapshot_dxl_struct_read_view_provider_binds_layout(void)
{
  static const struct_segment_snapshot_t snapshots[2] = {
    {
      .primary = {0x10u, 0x11u},
      .pad = 0xeeu,
      .secondary = {0x12u, 0x13u, 0x14u},
    },
    {
      .primary = {0x20u, 0x21u},
      .pad = 0xeeu,
      .secondary = {0x22u, 0x23u, 0x24u},
    },
  };
  static const cyclo_ct_snapshot_segment_layout_t layout[2] = {
    {
      .address = 32u,
      .length = 2u,
      .data_offset = offsetof(struct_segment_snapshot_t, primary),
    },
    {
      .address = 64u,
      .length = 3u,
      .data_offset = offsetof(struct_segment_snapshot_t, secondary),
    },
  };
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[2];
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_struct_read_view_provider_t provider_context;
  uint8_t direct_scratch[4];
  uint8_t indirect_scratch[4];
  uint8_t direct_capture[4];
  uint8_t indirect_capture[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(segments, 0, sizeof(segments));
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&provider_context, 0xa5, sizeof(provider_context));
  memset(direct_scratch, 0, sizeof(direct_scratch));
  memset(indirect_scratch, 0, sizeof(indirect_scratch));
  memset(direct_capture, 0, sizeof(direct_capture));
  memset(indirect_capture, 0, sizeof(indirect_capture));
  memset(&view, 0, sizeof(view));
  cyclo_ct_publish_gate_init(&publish_gate);
  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));

  cyclo_ct_snapshot_dxl_struct_read_view_provider_init(
      &provider_context,
      &ct,
      &bank,
      snapshots,
      sizeof(snapshots[0]),
      2u,
      layout,
      2u,
      segments,
      2u,
      direct_scratch,
      sizeof(direct_scratch),
      indirect_scratch,
      sizeof(indirect_scratch),
      direct_capture,
      sizeof(direct_capture),
      indirect_capture,
      sizeof(indirect_capture),
      &publish_gate,
      &release_state,
      NULL,
      NULL,
      NULL,
      NULL);

  assert(provider_context.segment_provider.snapshots == snapshots);
  assert(provider_context.segment_provider.snapshot_stride == sizeof(snapshots[0]));
  assert(provider_context.read_view_provider.config.base.provider ==
         cyclo_ct_snapshot_struct_segment_provider_cb);
  assert(provider_context.read_view_provider.config.base.provider_user ==
         &provider_context.segment_provider);
  assert(provider_context.read_view_provider.config.capture_source ==
         &provider_context.read_view_provider.capture_source);

  assert(cyclo_ct_snapshot_dxl_struct_segments(&provider_context,
                                               1u,
                                               segments,
                                               2u) == 2u);
  assert(segments[0].address == 32u);
  assert(segments[0].data == snapshots[1].primary);
  assert(segments[1].address == 64u);
  assert(segments[1].data == snapshots[1].secondary);

  assert(cyclo_ct_snapshot_dxl_struct_read_view_provider_cb(
      32u,
      2u,
      true,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      &view,
      &provider_context));
  assert(view.data == snapshots[0].primary);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert(bank.hold_count == 1u);
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0u);

  assert(cyclo_ct_snapshot_dxl_struct_segments(NULL,
                                               0u,
                                               segments,
                                               2u) == 0u);
  assert(!cyclo_ct_snapshot_dxl_struct_read_view_provider_cb(
      32u,
      2u,
      true,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      &view,
      NULL));
}

static bool hook_optimized_snapshot_view(dxl_slave_t *slave_arg,
                                          uint16_t address,
                                          uint16_t length,
                                          uint8_t error,
                                          dxl_fast_read_view_t *view,
                                          void *user)
{
  (void)error;
  bool prepared = cyclo_ct_snapshot_dxl_read_view_provider_cb(
      address, length, true, dxl_slave_get_dispatch_context(slave_arg), view, user);
  assert(prepared);
  assert(view->data == NULL);
  assert(view->copy_cb != NULL);
  assert((view->flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  return prepared;
}

static void test_fast_snapshot_read_releases_bank_and_publish_gate(void)
{
  static const uint8_t snapshots[2][4] = {
    {0xa0u, 0xa1u, 0xa2u, 0xa3u},
    {0xb0u, 0xb1u, 0xb2u, 0xb3u},
  };
  const uint8_t params[] = {DXL_FAST_SYNC_OPT_READ};

  for (unsigned scenario = 0u; scenario < 4u; ++scenario) {
    bool indirect = (scenario & 1u) != 0u;
    bool optimized = scenario < 2u;
    cyclo_ct_snapshot_bank_t bank;
    cyclo_ct_publish_gate_t gate;
    cyclo_ct_snapshot_segment_t segments[1];
    cyclo_ct_snapshot_dxl_capture_release_t release_state;
    cyclo_ct_snapshot_dxl_read_view_provider_t provider;
    snapshot_view_provider_state_t state = {
      .banks = {snapshots[0], snapshots[1], NULL},
      .address = 32u,
      .length = 4u,
    };
    uint8_t scratch[6];
    uint16_t address = indirect ? CT_INDIRECT_DATA_BASE : 33u;
    uint16_t length = indirect ? 3u : 6u;
    const uint8_t fast_params[] = {
      DXL_LOBYTE(address), DXL_HIBYTE(address),
      DXL_LOBYTE(length), DXL_HIBYTE(length), 1u,
    };

    reset_fixture();
    attach_streaming_fast_hal();
    dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);
    assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
    cyclo_ct_publish_gate_init(&gate);
    memset(&release_state, 0, sizeof(release_state));
    cyclo_ct_snapshot_dxl_read_view_provider_init(
        &provider, &ct, &bank, hook_snapshot_segments, &state, segments, 1u,
        scratch, sizeof(scratch), scratch, sizeof(scratch),
        scratch, sizeof(scratch), scratch, sizeof(scratch),
        &gate, &release_state, NULL, NULL, NULL, NULL);
    dxl_slave_set_fast_unstuffed_read_view_callback(
        &slave, hook_optimized_snapshot_view, &provider);
    ct_data[36] = 0x36u;
    ct_data[37] = 0x37u;
    ct_data[38] = 0x38u;
    dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
    dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 36u);
    dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 35u);
    dxl_ct_rebuild_indirect_map(&ct);
    if (optimized) {
      const uint8_t setup[] = {
        DXL_FAST_SYNC_OPT_CONFIG_READ, DXL_LOBYTE(address), DXL_HIBYTE(address),
        DXL_LOBYTE(length), DXL_HIBYTE(length), 1u,
      };
      send_optimized_setup(setup, sizeof(setup));
      assert(hal_stream_tx_len == 12u && hal_stream_tx[DXL_PKT_ERROR] == DXL_ERR_NONE);
    }

    for (unsigned sample = 0u; sample < 2u; ++sample) {
      hal_stream_tx_len = 0u;
      hal_stream_rx_tail = 0u;
      hal_stream_rx_len = build_instruction_packet(
          hal_stream_rx, DXL_BROADCAST_ID,
          optimized ? DXL_INST_FAST_SYNC_OPT : DXL_INST_FAST_SYNC_READ,
          optimized ? params : fast_params,
          optimized ? sizeof(params) : sizeof(fast_params));
      hal_rx_pending_state = hal_stream_rx_len;
      assert(dxl_slave_process_streaming(&slave, 64u) == hal_stream_rx_len);
      assert(hal_stream_tx_len == length + 12u);
      assert(DXL_MAKEWORD(hal_stream_tx[DXL_PKT_LENGTH_L], hal_stream_tx[DXL_PKT_LENGTH_H]) ==
             hal_stream_tx_len - 7u);
      assert(hal_stream_tx[DXL_PKT_ERROR] == DXL_ERR_NONE);
      assert(hal_stream_tx[10] == snapshots[sample][1]);
      assert(hal_stream_tx[11] == (indirect ? 0x36u : snapshots[sample][2]));
      assert(hal_stream_tx[12] == snapshots[sample][3]);
      assert(DXL_MAKEWORD(hal_stream_tx[hal_stream_tx_len - 2u],
                         hal_stream_tx[hal_stream_tx_len - 1u]) ==
             dxl_crc16_calc(0u, hal_stream_tx, hal_stream_tx_len - 2u));
      assert(bank.hold_count == 0u);
      assert(gate.hold_count == 0u);
      assert(bank.acquire_count == sample + 1u);
      assert(bank.release_count == bank.acquire_count);
      assert(gate.release_count == gate.acquire_count);
      assert(gate.invalid_release_count == 0u);
      assert(provider.capture_source.active == 0u);
      assert(cyclo_ct_publish_gate_note_publish(&gate));
      assert(cyclo_ct_snapshot_bank_publish_try(&bank, (sample + 1u) % 2u));
    }
    dxl_slave_deinit(&slave);
    assert(bank.release_count == 2u && gate.release_count == 2u);
  }
}

static void test_snapshot_dxl_capture_lifecycle_wraps_view_release(void)
{
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  dxl_fast_read_view_t view;
  uint32_t release_count = 0u;

  cyclo_ct_publish_gate_init(&publish_gate);
  memset(&release_state, 0, sizeof(release_state));
  memset(&view, 0, sizeof(view));
  view.data = ct_data;
  view.length = 4u;

  assert(cyclo_ct_snapshot_dxl_capture_begin(&publish_gate, &release_state));
  assert(publish_gate.hold_count == 1u);
  assert(publish_gate.acquire_count == 1u);
  assert(release_state.publish_gate == &publish_gate);
  assert(release_state.gate_acquired == 1u);
  assert(!cyclo_ct_snapshot_dxl_capture_begin(&publish_gate, &release_state));

  cyclo_ct_snapshot_dxl_capture_attach_view(&release_state,
                                            &view,
                                            hook_snapshot_capture_release,
                                            &release_count);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &release_state);

  view.release_cb(view.release_user_data);
  assert(publish_gate.hold_count == 0u);
  assert(publish_gate.release_count == 1u);
  assert(release_state.publish_gate == NULL);
  assert(release_state.gate_acquired == 0u);
  assert(release_state.next_release_cb == NULL);
  assert(release_state.next_release_user_data == NULL);
  assert(release_count == 1u);
}

static void test_snapshot_struct_segment_provider_uses_layout_offsets(void)
{
  static const struct_segment_snapshot_t snapshots[2] = {
    {
      .primary = {0x10u, 0x11u},
      .pad = 0xeeu,
      .secondary = {0x12u, 0x13u, 0x14u},
    },
    {
      .primary = {0x20u, 0x21u},
      .pad = 0xeeu,
      .secondary = {0x22u, 0x23u, 0x24u},
    },
  };
  static const cyclo_ct_snapshot_segment_layout_t layout[2] = {
    {
      .address = 32u,
      .length = 2u,
      .data_offset = offsetof(struct_segment_snapshot_t, primary),
    },
    {
      .address = 64u,
      .length = 3u,
      .data_offset = offsetof(struct_segment_snapshot_t, secondary),
    },
  };
  static const cyclo_ct_snapshot_segment_layout_t invalid_layout[1] = {
    {
      .address = 90u,
      .length = 2u,
      .data_offset = sizeof(struct_segment_snapshot_t),
    },
  };
  cyclo_ct_snapshot_struct_segment_provider_t provider;
  cyclo_ct_snapshot_segment_t segments[2];

  memset(segments, 0, sizeof(segments));
  cyclo_ct_snapshot_struct_segment_provider_init(&provider,
                                                 snapshots,
                                                 sizeof(snapshots[0]),
                                                 2u,
                                                 layout,
                                                 2u);
  assert(cyclo_ct_snapshot_struct_segments(&provider,
                                           1u,
                                           segments,
                                           2u) == 2u);
  assert(segments[0].address == 32u);
  assert(segments[0].length == 2u);
  assert(segments[0].data == snapshots[1].primary);
  assert(segments[0].data[0] == 0x20u);
  assert(segments[1].address == 64u);
  assert(segments[1].length == 3u);
  assert(segments[1].data == snapshots[1].secondary);
  assert(segments[1].data[2] == 0x24u);

  memset(segments, 0, sizeof(segments));
  assert(cyclo_ct_snapshot_struct_segment_provider_cb(0u,
                                                      segments,
                                                      2u,
                                                      &provider) == 2u);
  assert(segments[0].data == snapshots[0].primary);
  assert(segments[1].data == snapshots[0].secondary);

  assert(cyclo_ct_snapshot_struct_segments(&provider,
                                           2u,
                                           segments,
                                           2u) == 0u);
  assert(cyclo_ct_snapshot_struct_segments(&provider,
                                           0u,
                                           segments,
                                           1u) == 0u);
  cyclo_ct_snapshot_struct_segment_provider_init(&provider,
                                                 snapshots,
                                                 sizeof(snapshots[0]),
                                                 2u,
                                                 invalid_layout,
                                                 1u);
  assert(cyclo_ct_snapshot_struct_segments(&provider,
                                           0u,
                                           segments,
                                           2u) == 0u);
}

static void test_snapshot_acquire_direct_view_holds_active_bank(void)
{
  static const uint8_t bank0[4] = {0x00u, 0x01u, 0x02u, 0x03u};
  static const uint8_t bank1[4] = {0x10u, 0x11u, 0x12u, 0x13u};
  static const uint8_t bank2[4] = {0x20u, 0x21u, 0x22u, 0x23u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_view_t view;
  snapshot_view_provider_state_t state;

  memset(&state, 0, sizeof(state));
  memset(&view, 0xaa, sizeof(view));
  state.banks[0] = bank0;
  state.banks[1] = bank1;
  state.banks[2] = bank2;
  state.address = 32u;
  state.length = sizeof(bank0);

  assert(cyclo_ct_snapshot_bank_init(&bank, 3u));
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, 1u));
  assert(cyclo_ct_snapshot_acquire_direct_view(&bank,
                                               hook_snapshot_segments,
                                               &state,
                                               33u,
                                               2u,
                                               segments,
                                               1u,
                                               &view));
  assert(view.data == &bank1[1]);
  assert(view.address == 33u);
  assert(view.length == 2u);
  assert(view.bank == 1u);
  assert(view.sequence == 1u);
  assert(bank.hold_count == 1u);
  assert(bank.acquire_count == 1u);

  assert(!cyclo_ct_snapshot_bank_publish_try(&bank, 2u));
  assert(bank.active == 1u);
  assert(bank.publish_hold_skip_count == 1u);

  assert(cyclo_ct_snapshot_release_view(&bank, &view));
  assert(view.data == NULL);
  assert(view.length == 0u);
  assert(bank.hold_count == 0u);
  assert(bank.release_count == 1u);
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, 2u));
  assert(bank.active == 2u);
}

static void test_snapshot_readers_pin_only_their_own_generation(void)
{
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_slot_t slots[3];
  cyclo_ct_snapshot_view_t first, second, current;
  cyclo_ct_snapshot_segment_t segment;
  uint8_t payload[3][4] = {{0}};
  snapshot_view_provider_state_t state = {
    .banks = {payload[0], payload[1], payload[2]},
    .address = 32u,
    .length = 4u,
  };
  assert(cyclo_ct_snapshot_bank_init_slots(&bank, slots, 3u));
  assert(cyclo_ct_snapshot_acquire_direct_view(
      &bank, hook_snapshot_segments, &state, 32u, 4u, &segment, 1u, &first));
  assert(cyclo_ct_snapshot_acquire_direct_view(
      &bank, hook_snapshot_segments, &state, 32u, 4u, &segment, 1u, &second));
  for (uint8_t sample = 1u; sample <= 16u; ++sample) {
    uint8_t next = cyclo_ct_snapshot_bank_next_write(&bank);
    assert(next < 3u && next != first.bank && next != bank.active);
    memset(payload[next], sample, 4u);
    assert(cyclo_ct_snapshot_bank_publish_try(&bank, next));
    assert(memcmp(first.data, (uint8_t[4]){0}, 4u) == 0);
  }
  assert(cyclo_ct_snapshot_acquire_direct_view(
      &bank, hook_snapshot_segments, &state, 32u, 4u, &segment, 1u, &current));
  uint8_t free_slot = cyclo_ct_snapshot_bank_next_write(&bank);
  assert(free_slot < 3u);
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, free_slot));
  assert(cyclo_ct_snapshot_bank_next_write(&bank) == UINT8_MAX);
  assert(!cyclo_ct_snapshot_bank_publish_try(&bank, first.bank));
  assert(cyclo_ct_snapshot_release_view(&bank, &second));
  assert(cyclo_ct_snapshot_bank_next_write(&bank) == UINT8_MAX);
  uint8_t released = current.bank;
  assert(cyclo_ct_snapshot_release_view(&bank, &current));
  assert(cyclo_ct_snapshot_bank_next_write(&bank) == released);
  assert(!cyclo_ct_snapshot_release_view(&bank, &current));
  assert(cyclo_ct_snapshot_release_view(&bank, &first));
  assert(bank.hold_count == 0u && bank.acquire_count == bank.release_count);
  /* Anonymous users cannot identify a slot and retain whole-bank protection. */
  for (unsigned i = 0; i < UINT8_MAX; ++i) {
    assert(cyclo_ct_snapshot_bank_acquire(&bank, NULL));
  }
  assert(!cyclo_ct_snapshot_bank_acquire(&bank, NULL));
  assert(!cyclo_ct_snapshot_bank_publish_try(&bank, released));
  for (unsigned i = 0; i < UINT8_MAX; ++i) {
    assert(cyclo_ct_snapshot_bank_release(&bank));
  }
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, released));
}

static void test_snapshot_acquire_direct_view_releases_on_miss(void)
{
  static const uint8_t bank0[2] = {0x00u, 0x01u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_view_t view;
  snapshot_view_provider_state_t state;

  memset(&state, 0, sizeof(state));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(!cyclo_ct_snapshot_acquire_direct_view(&bank,
                                                hook_snapshot_segments,
                                                &state,
                                                34u,
                                                1u,
                                                segments,
                                                1u,
                                                &view));
  assert(view.data == NULL);
  assert(bank.hold_count == 0u);
  assert(bank.acquire_count == 1u);
  assert(bank.release_count == 1u);
  assert(bank.invalid_release_count == 0u);
}

static void test_snapshot_acquire_indirect_view_uses_contiguous_snapshot_source(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_view_t view;
  snapshot_view_provider_state_t state;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);

  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 34u);
  dxl_ct_rebuild_indirect_map(&ct);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_acquire_indirect_view(&ct,
                                                 &bank,
                                                 hook_snapshot_segments,
                                                 &state,
                                                 CT_INDIRECT_DATA_BASE,
                                                 2u,
                                                 segments,
                                                 1u,
                                                 &view));
  assert(view.data == &bank0[1]);
  assert(view.address == 33u);
  assert(view.length == 2u);
  assert(bank.hold_count == 1u);
  assert(cyclo_ct_snapshot_release_view(&bank, &view));
}

static void test_snapshot_acquire_indirect_view_rejects_sparse_map(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_view_t view;
  snapshot_view_provider_state_t state;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);

  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 35u);
  dxl_ct_rebuild_indirect_map(&ct);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(!cyclo_ct_snapshot_acquire_indirect_view(&ct,
                                                  &bank,
                                                  hook_snapshot_segments,
                                                  &state,
                                                  CT_INDIRECT_DATA_BASE,
                                                  2u,
                                                  segments,
                                                  1u,
                                                  &view));
  assert(view.data == NULL);
  assert(bank.hold_count == 0u);
  assert(bank.acquire_count == 0u);
}

static void test_snapshot_prepare_direct_banked_fast_read_view_uses_stable_view(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  static const uint8_t bank1[4] = {0xb0u, 0xb1u, 0xb2u, 0xb3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t config;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t scratch[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  state.banks[0] = bank0;
  state.banks[1] = bank1;
  state.address = 32u;
  state.length = sizeof(bank0);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            scratch,
                            sizeof(scratch),
                            NULL,
                            0u,
                            &config);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_bank_publish_try(&bank, 1u));
  assert(cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(&config,
                                                               33u,
                                                               2u,
                                                               true,
                                                               &view,
                                                               &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
  assert(view.data == &bank1[1]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &bank);
  assert(bank.hold_count == 1u);
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0u);
  assert(bank.release_count == 1u);
}

static void test_snapshot_prepare_direct_banked_fast_read_view_uses_scratch(void)
{
  static const uint8_t bank0[2] = {0xa0u, 0xa1u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t config;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t scratch[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(scratch, 0, sizeof(scratch));
  ct_data[31] = 0x31u;
  ct_data[34] = 0x34u;
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            scratch,
                            sizeof(scratch),
                            NULL,
                            0u,
                            &config);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_direct_banked_fast_read_view(&config,
                                                               31u,
                                                               sizeof(scratch),
                                                               true,
                                                               &view,
                                                               &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH);
  assert(view.data == scratch);
  assert(view.length == sizeof(scratch));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) == 0u);
  assert(view.release_cb == NULL);
  assert(scratch[0] == 0x31u);
  assert(scratch[1] == 0xa0u);
  assert(scratch[2] == 0xa1u);
  assert(scratch[3] == 0x34u);
  assert(bank.hold_count == 0u);
  assert(bank.acquire_count == 1u);
  assert(bank.release_count == 1u);
}

static void test_snapshot_prepare_indirect_banked_fast_read_view_uses_stable_view(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t config;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t scratch[4];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 34u);
  dxl_ct_rebuild_indirect_map(&ct);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            NULL,
                            0u,
                            scratch,
                            sizeof(scratch),
                            &config);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(&config,
                                                                 CT_INDIRECT_DATA_BASE,
                                                                 2u,
                                                                 true,
                                                                 &view,
                                                                 &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_STABLE);
  assert(view.data == &bank0[1]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &bank);
  assert(bank.hold_count == 1u);
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0u);
  assert(bank.release_count == 1u);
}

static void test_snapshot_prepare_indirect_banked_fast_read_view_uses_scratch(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t config;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t scratch[3];
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(scratch, 0, sizeof(scratch));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 50u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;
  ct_data[50] = 0x50u;
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            NULL,
                            0u,
                            scratch,
                            sizeof(scratch),
                            &config);

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_indirect_banked_fast_read_view(&config,
                                                                 CT_INDIRECT_DATA_BASE,
                                                                 sizeof(scratch),
                                                                 true,
                                                                 &view,
                                                                 &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_SCRATCH);
  assert(view.data == scratch);
  assert(view.length == sizeof(scratch));
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) == 0u);
  assert(view.release_cb == NULL);
  assert(scratch[0] == 0xa1u);
  assert(scratch[1] == 0x48u);
  assert(scratch[2] == 0x50u);
  assert(bank.hold_count == 0u);
  assert(bank.acquire_count == 1u);
  assert(bank.release_count == 1u);
}

static void test_snapshot_prepare_direct_dxl_banked_view_keeps_stable_bank_view(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t base;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t direct_scratch[4];
  uint8_t direct_capture[4];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(&release_state, 0xaa, sizeof(release_state));
  cyclo_ct_publish_gate_init(&publish_gate);
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            direct_scratch,
                            sizeof(direct_scratch),
                            NULL,
                            0u,
                            &base);
  memset(&config, 0, sizeof(config));
  config.base = base;
  config.direct_capture_scratch = direct_capture;
  config.direct_capture_scratch_size = sizeof(direct_capture);
  config.capture_release_cb = hook_snapshot_capture_release;
  config.capture_release_user_data = &release_count;
  config.capture_publish_gate = &publish_gate;
  config.capture_release_state = &release_state;

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      33u,
      2u,
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
  assert(view.data == &bank0[1]);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) == 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &bank);
  assert(publish_gate.hold_count == 0u);
  assert(publish_gate.acquire_count == 1u);
  assert(publish_gate.release_count == 1u);
  assert(cyclo_ct_publish_gate_note_publish(&publish_gate));
  view.release_cb(view.release_user_data);
  assert(release_count == 0u);
  assert(bank.hold_count == 0u);
}

static void test_snapshot_prepare_direct_dxl_banked_view_uses_capture_scratch_in_background(void)
{
  static const uint8_t bank0[2] = {0xa0u, 0xa1u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t base;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_read_source_t capture_source;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t direct_scratch[4];
  uint8_t direct_capture[4];
  uint8_t copied[4];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&capture_source, 0xaa, sizeof(capture_source));
  cyclo_ct_publish_gate_init(&publish_gate);
  memset(direct_scratch, 0, sizeof(direct_scratch));
  memset(direct_capture, 0, sizeof(direct_capture));
  memset(copied, 0, sizeof(copied));
  ct_data[31] = 0x31u;
  ct_data[34] = 0x34u;
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            direct_scratch,
                            sizeof(direct_scratch),
                            NULL,
                            0u,
                            &base);
  memset(&config, 0, sizeof(config));
  config.base = base;
  config.direct_capture_scratch = direct_capture;
  config.direct_capture_scratch_size = sizeof(direct_capture);
  config.capture_release_cb = hook_snapshot_capture_release;
  config.capture_release_user_data = &release_count;
  config.capture_publish_gate = &publish_gate;
  config.capture_release_state = &release_state;
  config.capture_source = &capture_source;

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      31u,
      sizeof(direct_capture),
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_CHUNKED_CAPTURE);
  assert(view.data == NULL);
  assert(view.copy_cb != NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) == 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(view.release_cb != NULL);
  assert(view.release_user_data == &release_state);
  assert(publish_gate.hold_count == 1u);
  assert(publish_gate.acquire_count == 1u);
  assert(!cyclo_ct_publish_gate_note_publish(&publish_gate));
  assert(publish_gate.publish_hold_skip_count == 1u);
  assert(view.copy_cb(0u, copied, sizeof(copied), view.copy_user_data));
  assert(copied[0] == 0x31u);
  assert(copied[1] == 0xa0u);
  assert(copied[2] == 0xa1u);
  assert(copied[3] == 0x34u);
#if defined(CYCLO_CT_DIRECT_READ_SPANS) && CYCLO_CT_DIRECT_READ_SPANS
  assert(view.span_cb != NULL);
  uint16_t length;
  assert(view.span_cb(view.copy_user_data, 0, &length) == &ct_data[31] && length == 1u);
  assert(view.span_cb(view.copy_user_data, 1, &length) == bank0 && length == 2u);
  assert(view.span_cb(view.copy_user_data, 3, &length) == &ct_data[34] && length == 1u);
  assert(view.span_cb(view.copy_user_data, 4, &length) == NULL);
#else
  assert(view.span_cb == NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_SPANS) == 0u);
#endif
  assert(direct_capture[0] == 0u);
  assert(direct_scratch[0] == 0u);
  view.release_cb(view.release_user_data);
  assert(publish_gate.hold_count == 0u);
  assert(publish_gate.release_count == 1u);
  assert(release_count == 1u);
}

static uint8_t overlapping_read_segments(uint8_t bank,
                                         cyclo_ct_snapshot_segment_t *segments,
                                         uint8_t capacity,
                                         void *user)
{
  (void)bank;
  assert(capacity >= 3u);
  memcpy(segments, user, 3u * sizeof(*segments));
  return 3u;
}

static void test_chunked_read_preserves_lookup_at_overlaps_and_seeks(void)
{
  static const uint8_t narrow[] = {0xffu, 0xfdu};
  static const uint8_t broad[] = {10, 11, 12, 13, 14, 15, 16, 17};
  static const uint8_t last[] = {20, 21, 22, 23};
  cyclo_ct_snapshot_segment_t layout[] = {
    {34u, sizeof(narrow), narrow},
    {48u, sizeof(last), last},
    {30u, sizeof(broad), broad},
  };
  cyclo_ct_snapshot_segment_t segments[3];
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_publish_gate_t gate;
  cyclo_ct_snapshot_dxl_capture_release_t release = {0};
  cyclo_ct_snapshot_dxl_read_view_provider_t provider;
  dxl_fast_read_view_t view = {0};
  uint8_t scratch[32], actual[32], expected[32];

  reset_fixture();
  for (uint16_t i = 24u; i < 56u; ++i) {
    ct_data[i] = (uint8_t)(i + 128u);
  }
  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  cyclo_ct_publish_gate_init(&gate);
  cyclo_ct_snapshot_dxl_read_view_provider_init(
      &provider, &ct, &bank, overlapping_read_segments, layout, segments, 3u,
      scratch, sizeof(scratch), scratch, sizeof(scratch),
      scratch, sizeof(scratch), scratch, sizeof(scratch),
      &gate, &release, NULL, NULL, NULL, NULL);
  assert(cyclo_ct_snapshot_dxl_read_view_provider_cb(
      24u, sizeof(scratch), false, DXL_DISPATCH_CONTEXT_BACKGROUND, &view, &provider));
  assert(view.copy_cb != NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_SPANS) == 0);
  /* A new callback may start or end anywhere in the same captured view. */
  for (uint16_t len = 1u; len <= sizeof(scratch); ++len) {
    for (uint16_t offset = 0u; offset + len <= sizeof(scratch); ++offset) {
      assert(cyclo_ct_snapshot_gather_range(layout, 3u, ct.data, ct.size,
                                            (uint16_t)(24u + offset), len, expected));
      assert(view.copy_cb(offset, actual, len, view.copy_user_data));
      assert(memcmp(actual, expected, len) == 0);
    }
  }
  assert(view.copy_cb(6u, actual, 1u, view.copy_user_data) && actual[0] == broad[0]);
  assert(view.copy_cb(10u, actual, 2u, view.copy_user_data));
  assert(memcmp(actual, narrow, 2u) == 0);
  assert(!view.copy_cb(31u, actual, 2u, view.copy_user_data));
  assert(!view.copy_cb(0u, actual, 0u, view.copy_user_data));
  view.release_cb(view.release_user_data);
  assert(gate.hold_count == 0u && bank.hold_count == 0u);
}

static void test_snapshot_prepare_direct_dxl_banked_view_uses_normal_scratch_in_realtime(void)
{
  static const uint8_t bank0[2] = {0xa0u, 0xa1u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t base;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t direct_scratch[4];
  uint8_t direct_capture[4];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(direct_scratch, 0, sizeof(direct_scratch));
  memset(direct_capture, 0, sizeof(direct_capture));
  ct_data[31] = 0x31u;
  ct_data[34] = 0x34u;
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            direct_scratch,
                            sizeof(direct_scratch),
                            NULL,
                            0u,
                            &base);
  memset(&config, 0, sizeof(config));
  config.base = base;
  config.direct_capture_scratch = direct_capture;
  config.direct_capture_scratch_size = sizeof(direct_capture);
  config.capture_release_cb = hook_snapshot_capture_release;
  config.capture_release_user_data = &release_count;

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_direct_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_REALTIME,
      31u,
      sizeof(direct_scratch),
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_SCRATCH);
  assert(view.data == direct_scratch);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) == 0u);
  assert(view.release_cb == NULL);
  assert(direct_scratch[0] == 0x31u);
  assert(direct_capture[0] == 0u);
  assert(release_count == 0u);
}

static void test_snapshot_prepare_indirect_dxl_banked_view_uses_capture_scratch_in_background(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t base;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_read_source_t capture_source;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t indirect_scratch[3];
  uint8_t indirect_capture[3];
  uint8_t copied[3];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&capture_source, 0xaa, sizeof(capture_source));
  cyclo_ct_publish_gate_init(&publish_gate);
  memset(indirect_scratch, 0, sizeof(indirect_scratch));
  memset(indirect_capture, 0, sizeof(indirect_capture));
  memset(copied, 0, sizeof(copied));
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 50u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;
  ct_data[50] = 0x50u;
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            NULL,
                            0u,
                            indirect_scratch,
                            sizeof(indirect_scratch),
                            &base);
  memset(&config, 0, sizeof(config));
  config.base = base;
  config.indirect_capture_scratch = indirect_capture;
  config.indirect_capture_scratch_size = sizeof(indirect_capture);
  config.capture_release_cb = hook_snapshot_capture_release;
  config.capture_release_user_data = &release_count;
  config.capture_publish_gate = &publish_gate;
  config.capture_release_state = &release_state;
  config.capture_source = &capture_source;

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));
  assert(cyclo_ct_snapshot_prepare_indirect_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      CT_INDIRECT_DATA_BASE,
      sizeof(indirect_capture),
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE);
  assert(view.data == NULL);
  assert(view.copy_cb != NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(view.release_cb != NULL);
  assert(publish_gate.hold_count == 1u);
  assert(view.copy_cb(0u, copied, sizeof(copied), view.copy_user_data));
  assert(copied[0] == 0xa1u);
  assert(copied[1] == 0x48u);
  assert(copied[2] == 0x50u);
  assert(indirect_capture[0] == 0u);
  assert(indirect_scratch[0] == 0u);
  view.release_cb(view.release_user_data);
  assert(publish_gate.hold_count == 0u);
  assert(release_count == 1u);
}

static void test_snapshot_prepare_dxl_banked_view_routes_direct_and_indirect(void)
{
  static const uint8_t bank0[4] = {0xa0u, 0xa1u, 0xa2u, 0xa3u};
  cyclo_ct_snapshot_bank_t bank;
  cyclo_ct_snapshot_segment_t segments[1];
  cyclo_ct_snapshot_fast_view_config_t base;
  cyclo_ct_snapshot_dxl_fast_view_config_t config;
  cyclo_ct_publish_gate_t publish_gate;
  cyclo_ct_snapshot_dxl_capture_release_t release_state;
  cyclo_ct_snapshot_dxl_read_source_t capture_source;
  cyclo_ct_snapshot_fast_view_source_t source;
  snapshot_view_provider_state_t state;
  uint8_t direct_scratch[4];
  uint8_t indirect_scratch[3];
  uint8_t direct_capture[4];
  uint8_t indirect_capture[3];
  uint8_t copied[3];
  uint32_t release_count = 0u;
  dxl_fast_read_view_t view;

  reset_fixture();
  memset(&state, 0, sizeof(state));
  memset(&view, 0, sizeof(view));
  memset(&release_state, 0xaa, sizeof(release_state));
  memset(&capture_source, 0xaa, sizeof(capture_source));
  memset(direct_scratch, 0, sizeof(direct_scratch));
  memset(indirect_scratch, 0, sizeof(indirect_scratch));
  memset(direct_capture, 0, sizeof(direct_capture));
  memset(indirect_capture, 0, sizeof(indirect_capture));
  memset(copied, 0, sizeof(copied));
  cyclo_ct_publish_gate_init(&publish_gate);
  state.banks[0] = bank0;
  state.address = 32u;
  state.length = sizeof(bank0);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE, 33u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 2u, 48u);
  dxl_ct_write16(&ct, CT_INDIRECT_ADDRESS_BASE + 4u, 50u);
  dxl_ct_rebuild_indirect_map(&ct);
  ct_data[48] = 0x48u;
  ct_data[50] = 0x50u;
  snapshot_fast_view_config(&ct,
                            &bank,
                            &state,
                            segments,
                            1u,
                            direct_scratch,
                            sizeof(direct_scratch),
                            indirect_scratch,
                            sizeof(indirect_scratch),
                            &base);
  memset(&config, 0, sizeof(config));
  config.base = base;
  config.direct_capture_scratch = direct_capture;
  config.direct_capture_scratch_size = sizeof(direct_capture);
  config.indirect_capture_scratch = indirect_capture;
  config.indirect_capture_scratch_size = sizeof(indirect_capture);
  config.capture_release_cb = hook_snapshot_capture_release;
  config.capture_release_user_data = &release_count;
  config.capture_publish_gate = &publish_gate;
  config.capture_release_state = &release_state;
  config.capture_source = &capture_source;

  assert(cyclo_ct_snapshot_bank_init(&bank, 2u));

  source = CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  assert(cyclo_ct_snapshot_prepare_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      33u,
      2u,
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_DIRECT_STABLE);
  assert(view.data == &bank0[1]);
  assert(view.length == 2u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_TX) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) == 0u);
  assert(publish_gate.hold_count == 0u);
  assert(publish_gate.acquire_count == 1u);
  assert(publish_gate.release_count == 1u);
  view.release_cb(view.release_user_data);
  assert(bank.hold_count == 0u);

  memset(&view, 0, sizeof(view));
  source = CYCLO_CT_SNAPSHOT_FAST_VIEW_NONE;
  assert(cyclo_ct_snapshot_prepare_dxl_banked_fast_read_view(
      &config,
      DXL_DISPATCH_CONTEXT_BACKGROUND,
      CT_INDIRECT_DATA_BASE,
      sizeof(indirect_capture),
      true,
      &view,
      &source));
  assert(source == CYCLO_CT_SNAPSHOT_FAST_VIEW_INDIRECT_CHUNKED_CAPTURE);
  assert(view.data == NULL);
  assert(view.length == sizeof(indirect_capture));
  assert(view.copy_cb != NULL);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_NO_STUFFING) != 0u);
  assert((view.flags & DXL_FAST_READ_VIEW_FLAG_STABLE_DURING_CAPTURE) != 0u);
  assert(view.release_cb != NULL);
  assert(view.copy_cb(0u, copied, sizeof(copied), view.copy_user_data));
  assert(copied[0] == 0xa1u);
  assert(copied[1] == 0x48u);
  assert(copied[2] == 0x50u);
  assert(view.release_user_data == &release_state);
  assert(release_state.next_release_cb != NULL);
  assert(release_state.next_release_user_data == &capture_source);
  assert(release_state.gate_acquired == 1u);
  assert(capture_source.active == 1u);
  assert(indirect_capture[0] == 0u);
  assert(indirect_scratch[0] == 0u);
  assert(publish_gate.hold_count == 1u);
  assert(publish_gate.acquire_count == 2u);
  assert(publish_gate.release_count == 1u);
  assert(!cyclo_ct_publish_gate_note_publish(&publish_gate));
  view.release_cb(view.release_user_data);
  assert(publish_gate.hold_count == 0u);
  assert(publish_gate.release_count == 2u);
  assert(release_count == 1u);
}

static void test_guarded_actions_delay_before_request(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.reset_guard_us = 1234u;
  assert(cyclo_dxl_device_init(&device, &config));

  cyclo_dxl_device_guarded_reboot(&device);
  assert(hook_state.delayed_us == 1234u);
  assert(hook_state.reboot_count == 1u);

  hook_state.delayed_us = 0u;
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.delayed_us == 1234u);
  assert(hook_state.bootloader_count == 1u);
}

static void test_guarded_actions_refuse_unresolved_persistence(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.reset_guard_us = 1234u;
  assert(cyclo_dxl_device_init(&device, &config));
  assert(cyclo_dxl_device_persistence_is_resolved(&device));

  dxl_ct_write8(&ct, CT_ID, 202u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  assert(!cyclo_dxl_device_persistence_is_resolved(&device));

  cyclo_dxl_device_guarded_reboot(&device);
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.delayed_us == 0u);
  assert(hook_state.reboot_count == 0u);
  assert(hook_state.bootloader_count == 0u);

  hook_persist_success = false;
  cyclo_dxl_device_process_pending(&device);
  cyclo_dxl_device_process_pending(&device);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_FAILED);
  assert(!cyclo_dxl_device_persistence_is_resolved(&device));
  cyclo_dxl_device_guarded_reboot(&device);
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.reboot_count == 0u);
  assert(hook_state.bootloader_count == 0u);

  hook_persist_success = true;
  assert(cyclo_dxl_device_request_persist(&device));
  cyclo_dxl_device_process_pending(&device);
  assert(cyclo_dxl_device_persistence_is_resolved(&device));
  cyclo_dxl_device_guarded_reboot(&device);
  cyclo_dxl_device_guarded_bootloader_entry(&device);
  assert(hook_state.delayed_us == 1234u);
  assert(hook_state.reboot_count == 1u);
  assert(hook_state.bootloader_count == 1u);
}

static void test_reconcile_clears_superseded_persistence_and_apply_work(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 42u);
  dxl_ct_write8(&ct, CT_BAUD, 7u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 2u);
  device.baud_apply_failed = 1u;
  device.persist_state = CYCLO_DXL_PERSIST_STATE_FAILED;
  assert(!cyclo_dxl_device_persistence_is_resolved(&device));

  assert(cyclo_dxl_device_reconcile_persisted_live_state(&device));
  assert(cyclo_dxl_device_persistence_is_resolved(&device));
  assert(device.persist_pending == 0u);
  assert(device.id_apply_pending == 0u);
  assert(device.baud_apply_pending == 0u);
  assert(device.return_delay_apply_pending == 0u);
  assert(device.status_return_level_apply_pending == 0u);
  assert(device.baud_apply_failed == 0u);
  assert(device.post_write_defer_count == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_NONE);
}

static void test_external_persistence_can_reconcile_verified_state(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.persistence_mode = CYCLO_DXL_PERSISTENCE_EXTERNAL;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 42u);
  dxl_ct_write8(&ct, CT_BAUD, 7u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 2u);
  assert(device.id_apply_pending != 0u);
  assert(device.baud_apply_pending != 0u);
  assert(device.post_write_defer_count != 0u);

  assert(cyclo_dxl_device_reconcile_persisted_live_state(&device));
  assert(device.persist_pending == 0u);
  assert(device.id_apply_pending == 0u);
  assert(device.baud_apply_pending == 0u);
  assert(device.return_delay_apply_pending == 0u);
  assert(device.status_return_level_apply_pending == 0u);
  assert(device.baud_apply_failed == 0u);
  assert(device.post_write_defer_count == 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_VERIFIED);
  assert(device.persist_last_error == CYCLO_DXL_PERSIST_ERROR_NONE);
}

static void test_pending_control_work_tracks_post_write_apply_lifecycle(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  assert(!cyclo_dxl_device_has_pending_control_work(NULL));
  config = base_config();
  config.persistence_mode = CYCLO_DXL_PERSISTENCE_EXTERNAL;
  assert(cyclo_dxl_device_init(&device, &config));
  assert(!cyclo_dxl_device_has_pending_control_work(&device));

  dxl_ct_write8(&ct, CT_ID, 42u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  assert(cyclo_dxl_device_has_pending_control_work(&device));

  /* First bounded visit honors the post-response defer. */
  cyclo_dxl_device_process_pending(&device);
  assert(device.post_write_defer_count == 0u);
  assert(device.id_apply_pending != 0u);
  assert(cyclo_dxl_device_has_pending_control_work(&device));

  /* The next visit applies the live endpoint and resolves the work. */
  cyclo_dxl_device_process_pending(&device);
  assert(device.id_apply_pending == 0u);
  assert(!cyclo_dxl_device_has_pending_control_work(&device));
}

static void test_terminal_control_failures_are_not_runnable_work(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));

  device.persist_pending = 1u;
  device.id_apply_pending = 1u;
  device.persist_state = CYCLO_DXL_PERSIST_STATE_FAILED;
  assert(!cyclo_dxl_device_has_pending_control_work(&device));

  /*
   * A newly notified write still owns one actionable defer step even when an
   * older terminal fault is latched. This prevents the terminal classification
   * from stranding an unrelated deferred command callback.
   */
  device.post_write_defer_count = 1u;
  assert(cyclo_dxl_device_has_pending_control_work(&device));
  device.post_write_defer_count = 0u;

  reset_fixture();
  config = base_config();
  assert(cyclo_dxl_device_init(&device, &config));
  device.baud_apply_pending = 1u;
  device.baud_apply_failed = 1u;
  device.id_apply_pending = 1u;
  assert(!cyclo_dxl_device_has_pending_control_work(&device));
}

static void test_volatile_persistence_cannot_claim_reconciliation(void)
{
  cyclo_dxl_device_config_t config;

  reset_fixture();
  config = base_config();
  config.persistence_mode = CYCLO_DXL_PERSISTENCE_VOLATILE;
  assert(cyclo_dxl_device_init(&device, &config));

  dxl_ct_write8(&ct, CT_ID, 42u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);
  assert(device.id_apply_pending != 0u);
  assert(!cyclo_dxl_device_reconcile_persisted_live_state(&device));
  assert(device.id_apply_pending != 0u);
  assert(device.persist_state == CYCLO_DXL_PERSIST_STATE_CLEAN);
}

static void test_runtime_defaults_and_service_slice(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.begin_dxl_budget = hook_begin_budget;
  config.has_pending_dxl = hook_has_pending;
  config.service_slice = hook_service_slice;
  config.service_drain_iterations = 2u;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(runtime.cfg.process_byte_budget == CYCLO_DXL_DEFAULT_PROCESS_BYTE_BUDGET);
  cyclo_runtime_process_idle(&runtime);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == CYCLO_DXL_DEFAULT_PROCESS_BYTE_BUDGET);
  assert(hook_state.service_count == 2u);
}

static void test_runtime_custom_processor_and_drain(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_dxl = hook_process_dxl;
  config.has_pending_dxl = hook_has_pending;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_drain_dxl(&runtime, 3u) == 3u);
  assert(hook_state.process_count == 3u);
  assert(hook_state.budget_count == 0u);
}

static void test_runtime_profiled_drain_helpers_use_configured_counts(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_dxl = hook_process_dxl;
  config.has_pending_dxl = hook_has_pending;
  config.idle_drain_iterations = 4u;
  config.service_drain_iterations = 2u;
  config.user = &hook_state;

  assert(cyclo_runtime_drain_dxl_idle(NULL) == 0u);
  assert(cyclo_runtime_drain_dxl_service(NULL) == 0u);
  assert(cyclo_runtime_drain_dxl_idle(&runtime) == 0u);
  assert(cyclo_runtime_drain_dxl_service(&runtime) == 0u);

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_drain_dxl_idle(&runtime) == 4u);
  assert(hook_state.process_count == 4u);
  assert(cyclo_runtime_drain_dxl_service(&runtime) == 2u);
  assert(hook_state.process_count == 6u);
}

static void test_runtime_sets_normal_status_build_budget(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.normal_status_build_byte_budget = 128u;

  assert(slave.normal_status_build_budget == 0u);
  assert(cyclo_runtime_init(&runtime, &config));
  assert(slave.normal_status_build_budget == 128u);
}

static void test_runtime_background_processes_rx_with_yield_guard(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 3u);
  assert(result.processed_any == 1u);
  assert(result.iterations == 3u);
  assert(result.background_rx_processed == 3u);
  assert(hook_state.process_count == 3u);

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.should_yield = hook_should_yield_after_calls;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;
  hook_state.yield_after_calls = 1u;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.processed_any == 1u);
  assert(result.iterations == 1u);
  assert(result.background_rx_processed == 1u);
  assert(result.yielded == 1u);
  assert(hook_state.process_count == 1u);
  assert(hook_state.yield_call_count == 1u);
}

static void test_runtime_background_prioritizes_deferred_instruction(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.tx_start_copy = hook_tx_start_copy;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
  prepare_deferred_ping_packet();

  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.processed_any == 1u);
  assert(result.deferred_instruction_processed == 1u);
  assert(result.background_rx_processed == 0u);
  assert(hook_state.process_count == 0u);
  assert(hook_state.tx_count == 1u);
  assert(slave.deferred_instruction_process_count == 1u);
  assert(!dxl_slave_has_deferred_instruction(&slave));
}

static void test_runtime_background_snoops_rx_while_deferred_status_builds(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;
  uint8_t params[6];

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.tx_start_copy = hook_tx_start_copy;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
  dxl_slave_set_deferred_response_mode(&slave, DXL_DEFERRED_MODE_SNOOP);

  params[0] = 0u;
  params[1] = 0u;
  params[2] = 16u;
  params[3] = 0u;
  params[4] = 2u;
  params[5] = 1u;
  slave.deferred_instruction_total_length =
      build_instruction_packet(slave.deferred_instruction,
                               DXL_BROADCAST_ID,
                               DXL_INST_SYNC_READ,
                               params,
                               sizeof(params));
  slave.deferred_instruction_pending = 1u;

  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.normal_status_build_byte_budget = 4u;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.deferred_instruction_processed == 1u);
  assert(result.background_rx_processed == 0u);
  assert(dxl_slave_has_pending_status(&slave));
  assert(dxl_slave_has_pending_deferred_status(&slave));
  assert(dxl_slave_has_deferred_response(&slave));
  assert(slave.deferred_response_len == 0u);
  assert(slave.deferred_responses_before == 1u);
  assert(hook_state.process_count == 0u);

  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.pending_status_progressed == 1u);
  assert(result.pending_status_still_active == 1u);
  assert(result.background_rx_processed == 1u);
  assert(hook_state.process_count == 1u);
  assert(dxl_slave_has_pending_deferred_status(&slave));
}

static void test_runtime_background_status_build_uses_cycle_budget(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;
  uint8_t params[4];

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.tx_start_copy = hook_tx_start_copy;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
  dxl_slave_set_status_return_level(&slave, DXL_STATUS_RETURN_ALL);

  params[0] = 0u;
  params[1] = 0u;
  params[2] = 64u;
  params[3] = 0u;
  slave.deferred_instruction_total_length =
      build_instruction_packet(slave.deferred_instruction,
                               1u,
                               DXL_INST_READ,
                               params,
                               sizeof(params));
  slave.deferred_instruction_pending = 1u;

  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.cycle_now = hook_cycle_now_step;
  config.normal_status_build_byte_budget = 128u;
  config.normal_status_build_cycle_budget = 150u;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;

  assert(cyclo_runtime_init(&runtime, &config));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.deferred_instruction_processed == 1u);
  assert(dxl_slave_has_pending_status(&slave));
  assert(hook_state.process_count == 0u);

  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.pending_status_progressed == 1u);
  assert(result.pending_status_still_active == 1u);
  assert(result.pending_status_budget_exhausted == 1u);
  assert(result.yielded == 1u);
  assert(result.background_rx_processed == 0u);
  assert(hook_state.process_count == 0u);
  assert(slave.pending_status_cycle_budget_exhaust_count == 1u);
  assert(dxl_slave_has_pending_status(&slave));
}

static void test_runtime_has_dxl_response_work_reflects_pending_status(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;

  assert(!cyclo_runtime_has_dxl_response_work(NULL));
  assert(!cyclo_runtime_has_dxl_response_work(&runtime));
  assert(cyclo_runtime_init(&runtime, &config));
  assert(!cyclo_runtime_has_dxl_response_work(&runtime));

  prepare_deferred_ping_packet();
  assert(cyclo_runtime_has_dxl_response_work(&runtime));
}

static void test_runtime_background_runs_side_effect_only_after_tx_complete(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.idle_drain_iterations = 1u;
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.get_time_us = hook_time_us_zero;
  hal.tx_busy = hook_tx_busy;
  assert(dxl_slave_attach_hal(&slave, &hal));
  dxl_slave_set_reboot_callback(&slave, hook_dxl_reboot);
  slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_REBOOT;

  assert(cyclo_runtime_init(&runtime, &config));
  hal_tx_busy_state = true;
  assert(dxl_slave_has_pending_side_effect(&slave));
  assert(!dxl_slave_side_effect_ready(&slave));
  assert(!cyclo_runtime_has_dxl_response_work(&runtime));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 0u);
  assert(result.side_effect_processed == 0u);
  assert(hook_state.reboot_count == 0u);

  hal_tx_busy_state = false;
  assert(dxl_slave_side_effect_ready(&slave));
  assert(cyclo_runtime_has_dxl_response_work(&runtime));
  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 1u);
  assert(result.side_effect_processed == 1u);
  assert(hook_state.reboot_count == 1u);
  assert(!dxl_slave_has_pending_side_effect(&slave));

  assert(cyclo_runtime_process_dxl_background(&runtime, &result) == 0u);
  assert(hook_state.reboot_count == 1u);
}

static void test_runtime_has_dxl_realtime_work_combines_irq_rx_and_response(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.has_pending_dxl = hook_has_rx_pending_user;

  assert(!cyclo_runtime_has_dxl_realtime_work(NULL, false));
  assert(cyclo_runtime_has_dxl_realtime_work(NULL, true));
  assert(!cyclo_runtime_has_dxl_realtime_work(&runtime, false));
  assert(cyclo_runtime_has_dxl_realtime_work(&runtime, true));

  assert(cyclo_runtime_init(&runtime, &config));
  assert(!cyclo_runtime_has_dxl_realtime_work(&runtime, false));
  hal_rx_pending_state = 3u;
  assert(cyclo_runtime_has_dxl_realtime_work(&runtime, false));
  hal_rx_pending_state = 0u;
  assert(!cyclo_runtime_has_dxl_realtime_work(&runtime, false));

  prepare_deferred_ping_packet();
  assert(cyclo_runtime_has_dxl_realtime_work(&runtime, false));
}

static void test_runtime_response_work_never_dispatches_new_rx(void)
{
  cyclo_runtime_config_t config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.process_background_dxl = hook_process_dxl;
  config.has_pending_background_dxl = hook_has_pending;
  config.idle_drain_iterations = 3u;
  config.user = &hook_state;
  assert(cyclo_runtime_init(&runtime, &config));

  /*
   * Continuous raw RX is visible to ordinary background service, but the
   * response-fence variant leaves it untouched when no older response work
   * exists.
   */
  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &result) == 0u);
  assert(result.background_rx_processed == 0u);
  assert(hook_state.process_count == 0u);

  assert(cyclo_runtime_process_dxl_background(
             &runtime, &result) == 3u);
  assert(result.background_rx_processed == 3u);
  assert(hook_state.process_count == 3u);
}

static void
test_runtime_response_work_snoops_owned_fast_prefix_only(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t background_result;
  cyclo_runtime_slow_service_config_t control_config;
  cyclo_runtime_slow_service_result_t control_result;
  cyclo_deferred_notify_t notify;
  const uint8_t opt_params[5] = {
    DXL_FAST_SYNC_OPT_READ_WRITE,
    0x11u,
    0x5au,
    0u,
    0u,
  };
  const uint8_t later_write_params[3] = {
    21u,
    0u,
    0xa7u,
  };
  uint16_t request_length;
  uint16_t owned_prefix_length;
  uint16_t later_request_length;

  reset_fixture();
  attach_streaming_fast_hal();
  cyclo_deferred_notify_init(&notify);
  dxl_slave_set_fast_callbacks(
      &slave,
      NULL,
      cyclo_deferred_notify_dxl_fast_write_cb,
      &notify);

  /*
   * Configure this device as the second responder. The combined operation
   * writes one byte per device and returns one byte per device.
   */
  const uint8_t setup[][7] = {
    {DXL_FAST_SYNC_OPT_CONFIG_READ, 30u, 0u, 1u, 0u, 2u, 1u},
    {DXL_FAST_SYNC_OPT_CONFIG_WRITE, 20u, 0u, 1u, 0u, 2u, 1u},
  };
  for (unsigned i = 0u; i < sizeof(setup) / sizeof(setup[0]); ++i) {
    send_optimized_setup(setup[i], sizeof(setup[i]));
    assert(dxl_slave_has_deferred_response(&slave));
    hal_stream_rx_tail = 0u;
    hal_stream_rx_len = build_first_fast_status_entry(hal_stream_rx, 2u, NULL, 0u, 9u);
    hal_rx_pending_state = hal_stream_rx_len;
    (void)dxl_slave_process_deferred_response_streaming(&slave, 0u);
    assert(!dxl_slave_has_deferred_response(&slave));
    assert(hook_state.tx_count == i + 1u);
    assert(hal_stream_tx_len == 4u);
    assert(hal_stream_tx[0] == DXL_ERR_NONE && hal_stream_tx[1] == 1u);
  }
  const uint32_t setup_responses = hook_state.tx_count;
  ct_data[20] = 0x20u;
  ct_data[21] = 0x21u;
  ct_data[30] = 0x30u;

  request_length =
      build_instruction_packet(hal_stream_rx,
                               DXL_BROADCAST_ID,
                               DXL_INST_FAST_SYNC_OPT,
                               opt_params,
                               (uint16_t)sizeof(opt_params));
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len = request_length;
  hal_rx_pending_state = request_length;
  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);
  assert(dxl_slave_process_streaming(&slave, request_length) ==
         request_length);
  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);

  assert(ct_data[20] == 0x5au);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(dxl_slave_has_deferred_response(&slave));
  assert(dxl_slave_is_deferred_fast(&slave));
  assert(slave.deferred_fast_bytes_before == 13u);
  assert(slave.deferred_fast_bytes_seen == 0u);
  assert(hook_state.tx_count == setup_responses);

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_byte_budget = 7u;
  runtime_config.idle_drain_iterations = 3u;
  assert(cyclo_runtime_init(&runtime, &runtime_config));
  assert(cyclo_runtime_has_dxl_response_work(&runtime));

  cyclo_runtime_slow_service_config_init(&control_config,
                                         &runtime,
                                         &notify,
                                         hook_control_write,
                                         NULL,
                                         NULL,
                                         &hook_state);
  assert(cyclo_runtime_process_committed_control(
             &control_config, true, &control_result) == 0u);
  assert(control_result.yielded == 1u);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_length == 0u);

  /*
   * Place the exact first-responder entry immediately before an unrelated new
   * WRITE. Response-only service must consume the former and leave every byte
   * of the latter for the normal realtime parser.
   */
  const uint8_t predecessor_data = 0x22u;
  owned_prefix_length =
      build_first_fast_status_entry(hal_stream_rx, 2u, &predecessor_data, 1u, 11u);
  later_request_length =
      build_instruction_packet(&hal_stream_rx[owned_prefix_length],
                               1u,
                               DXL_INST_WRITE,
                               later_write_params,
                               (uint16_t)sizeof(later_write_params));
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len =
      (uint16_t)(owned_prefix_length + later_request_length);
  hal_rx_pending_state = hal_stream_rx_len;

  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &background_result) == 1u);
  assert(background_result.deferred_response_progressed == 1u);
  assert(background_result.deferred_response_still_active == 1u);
  assert(background_result.deferred_response_rx_processed == 7u);
  assert(background_result.background_rx_processed == 0u);
  assert(slave.deferred_fast_bytes_seen == 7u);
  assert(dxl_slave_has_deferred_response(&slave));
  assert(cyclo_runtime_has_dxl_response_work(&runtime));
  assert(hook_state.tx_count == setup_responses);
  assert(hal_stream_rx_tail == 7u);
  assert(hook_stream_available(&hal) ==
         (uint16_t)(owned_prefix_length - 7u + later_request_length));
  assert(ct_data[21] == 0x21u);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(cyclo_runtime_process_committed_control(
             &control_config, true, &control_result) == 0u);
  assert(control_result.yielded == 1u);
  assert(cyclo_deferred_notify_pending(&notify));

  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &background_result) == 1u);
  assert(background_result.deferred_response_progressed == 1u);
  assert(background_result.deferred_response_still_active == 0u);
  assert(background_result.deferred_response_rx_processed ==
         (uint16_t)(owned_prefix_length - 7u));
  assert(background_result.background_rx_processed == 0u);
  assert(slave.deferred_fast_bytes_seen == 0u);
  assert(!dxl_slave_has_deferred_response(&slave));
  assert(!cyclo_runtime_has_dxl_response_work(&runtime));
  assert(hook_state.tx_count == setup_responses + 1u);
  assert(hal_stream_tx_len == 5u);
  assert(hal_stream_rx_tail == owned_prefix_length);
  assert(hook_stream_available(&hal) == later_request_length);
  assert(ct_data[21] == 0x21u);
  assert(cyclo_deferred_notify_pending(&notify));

  assert(cyclo_runtime_process_committed_control(
             &control_config, true, &control_result) == 1u);
  assert(control_result.deferred_notify_processed == 1u);
  assert(hook_state.last_control_write_address == 20u);
  assert(hook_state.last_control_write_length == 1u);
  assert(!cyclo_deferred_notify_pending(&notify));
  assert(hook_stream_available(&hal) == later_request_length);
  assert(ct_data[21] == 0x21u);
}

static void
test_deferred_response_streaming_advances_timed_tx_without_side_effect(void)
{
  reset_fixture();
  attach_streaming_fast_hal();
  hal.get_time_us = hook_time_us_now;
  dxl_slave_set_reboot_callback(&slave, hook_dxl_reboot);

  slave.deferred_response[0] = 0x42u;
  slave.deferred_response_len = 1u;
  slave.deferred_pending = true;
  slave.deferred_is_fast = false;
  slave.deferred_response_mode =
      (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT;
  slave.deferred_slot_us = 10u;
  slave.deferred_due_time_us = 100u;
  slave.deferred_responses_before = 1u;
  slave.deferred_responses_seen = 0u;
  slave.pending_side_effect = (uint8_t)DXL_SIDE_EFFECT_REBOOT;
  hook_now_value = 100u;

  assert(!dxl_slave_side_effect_ready(&slave));
  assert(dxl_slave_process_deferred_response_streaming(
             &slave, 64u) == 0u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_tx_len == 1u);
  assert(!dxl_slave_has_deferred_response(&slave));
  assert(dxl_slave_has_pending_side_effect(&slave));
  assert(dxl_slave_side_effect_ready(&slave));
  assert(hook_state.reboot_count == 0u);
}

static void
test_timed_response_consumes_owned_status_but_preserves_later_ping(void)
{
  const uint8_t status_params[1] = {DXL_ERR_NONE};
  uint16_t status_length;
  uint16_t ping_length;

  reset_fixture();
  attach_streaming_fast_hal();
  hal.get_time_us = hook_time_us_now;
  slave.deferred_response[0] = 0x42u;
  slave.deferred_response_len = 1u;
  slave.deferred_pending = true;
  slave.deferred_is_fast = false;
  slave.deferred_response_mode =
      (uint8_t)DXL_DEFERRED_MODE_TIMED_SLOT;
  slave.deferred_slot_us = 10u;
  slave.deferred_due_time_us = 100u;
  slave.deferred_responses_before = 1u;
  slave.deferred_responses_seen = 0u;
  hook_now_value = 100u;

  status_length =
      build_instruction_packet(hal_stream_rx,
                               2u,
                               DXL_INST_STATUS,
                               status_params,
                               (uint16_t)sizeof(status_params));
  ping_length =
      build_instruction_packet(&hal_stream_rx[status_length],
                               1u,
                               DXL_INST_PING,
                               NULL,
                               0u);
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len = (uint16_t)(status_length + ping_length);
  hal_rx_pending_state = hal_stream_rx_len;

  assert(dxl_slave_process_deferred_response_streaming(
             &slave, 64u) == status_length);
  assert(!dxl_slave_has_deferred_response(&slave));
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_rx_tail == status_length);
  assert(hook_stream_available(&hal) == ping_length);
}

static void
test_deferred_response_streaming_leaves_non_status_request_buffered(void)
{
  const uint8_t write_params[3] = {
    21u,
    0u,
    0xa7u,
  };
  uint16_t request_length;

  reset_fixture();
  attach_streaming_fast_hal();
  ct_data[21] = 0x21u;
  slave.deferred_response[0] = 0x42u;
  slave.deferred_response_len = 1u;
  slave.deferred_pending = true;
  slave.deferred_is_fast = false;
  slave.deferred_response_mode = (uint8_t)DXL_DEFERRED_MODE_SNOOP;
  slave.deferred_responses_before = 1u;
  slave.deferred_responses_seen = 0u;

  request_length =
      build_instruction_packet(hal_stream_rx,
                               1u,
                               DXL_INST_WRITE,
                               write_params,
                               (uint16_t)sizeof(write_params));
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len = request_length;
  hal_rx_pending_state = request_length;

  assert(dxl_slave_process_deferred_response_streaming(
             &slave, 64u) == 0u);
  assert(dxl_slave_has_deferred_response(&slave));
  assert(hal_stream_rx_tail == 0u);
  assert(hook_stream_available(&hal) == request_length);
  assert(ct_data[21] == 0x21u);
  assert(hook_state.tx_count == 0u);
  assert(slave.rx_error_count == 0u);
}

static void
test_normal_snoop_timeout_preserves_later_ping_across_clock_wrap(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;
  const uint8_t sync_read_params[] = {0u, 0u, 1u, 0u, 2u, 1u};
  uint16_t request_length;
  uint16_t ping_length;
  const uint32_t start_us = UINT32_MAX - 49u;

  reset_fixture();
  attach_streaming_fast_hal();
  hal.get_time_us = hook_time_us_now;
  hook_now_value = start_us;
  request_length = build_instruction_packet(hal_stream_rx, DXL_BROADCAST_ID,
                                            DXL_INST_SYNC_READ, sync_read_params,
                                            sizeof(sync_read_params));
  hal_stream_rx_len = request_length;
  hal_rx_pending_state = request_length;
  assert(dxl_slave_process_streaming(&slave, request_length) == request_length);
  assert(dxl_slave_has_deferred_response(&slave));

  ping_length =
      build_instruction_packet(hal_stream_rx,
                               1u,
                               DXL_INST_PING,
                               NULL,
                               0u);
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len = ping_length;
  hal_rx_pending_state = ping_length;

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_byte_budget = 64u;
  runtime_config.idle_drain_iterations = 1u;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  hook_now_value = start_us + 1999u;
  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &result) == 0u);
  assert(dxl_slave_has_deferred_response(&slave));
  assert(hal_stream_rx_tail == 0u);
  assert(dxl_slave_get_deferred_snoop_timeout_count(&slave) == 0u);

  hook_now_value = start_us + 2000u;
  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &result) == 1u);
  assert(!dxl_slave_has_deferred_response(&slave));
  assert(dxl_slave_get_deferred_snoop_timeout_count(&slave) == 1u);
  assert(slave.parse_state == DXL_PARSE_IDLE);
  assert(hal_stream_rx_tail == 0u);
  assert(hook_stream_available(&hal) == ping_length);
  assert(hook_state.tx_count == 0u);

  assert(dxl_slave_process_streaming(&slave, ping_length) == ping_length);
  assert(hook_stream_available(&hal) == 0u);
  assert(hook_state.tx_count == 1u);
}

static void
test_normal_snoop_corrupt_predecessor_times_out_and_preserves_ping(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_dxl_background_result_t result;
  const uint8_t status_params[1] = {DXL_ERR_NONE};
  uint16_t corrupt_status_length;
  uint16_t ping_length;

  reset_fixture();
  attach_streaming_fast_hal();
  hal.get_time_us = hook_time_us_now;
  hook_now_value = 0u;
  slave.deferred_response[0] = 0x42u;
  slave.deferred_response_len = 1u;
  slave.deferred_pending = true;
  slave.deferred_is_fast = false;
  slave.deferred_response_mode = (uint8_t)DXL_DEFERRED_MODE_SNOOP;
  slave.deferred_responses_before = 1u;
  dxl_slave_set_deferred_snoop_timeout_us(&slave, 100u);

  corrupt_status_length =
      build_instruction_packet(hal_stream_rx,
                               2u,
                               DXL_INST_STATUS,
                               status_params,
                               (uint16_t)sizeof(status_params));
  hal_stream_rx[corrupt_status_length - 1u] ^= 0x80u;
  ping_length =
      build_instruction_packet(&hal_stream_rx[corrupt_status_length],
                               1u,
                               DXL_INST_PING,
                               NULL,
                               0u);
  hal_stream_rx_tail = 0u;
  hal_stream_rx_len =
      (uint16_t)(corrupt_status_length + ping_length);
  hal_rx_pending_state = hal_stream_rx_len;

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_byte_budget = 64u;
  runtime_config.idle_drain_iterations = 1u;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &result) == 1u);
  assert(result.deferred_response_rx_processed ==
         corrupt_status_length);
  assert(dxl_slave_has_deferred_response(&slave));
  assert(slave.last_rx_error_reason == DXL_RX_ERROR_SNOOP_CRC);
  assert(hal_stream_rx_tail == corrupt_status_length);
  assert(hook_stream_available(&hal) == ping_length);

  hook_now_value = 100u;
  assert(cyclo_runtime_process_dxl_response_work(
             &runtime, &result) == 1u);
  assert(!dxl_slave_has_deferred_response(&slave));
  assert(dxl_slave_get_deferred_snoop_timeout_count(&slave) == 1u);
  assert(hal_stream_rx_tail == corrupt_status_length);
  assert(hook_stream_available(&hal) == ping_length);

  assert(dxl_slave_process_streaming(&slave, ping_length) == ping_length);
  assert(hook_state.tx_count == 1u);
}

static void
test_normal_snoop_timeout_does_not_expire_during_local_status_build(void)
{
  reset_fixture();
  attach_streaming_fast_hal();
  hal.get_time_us = hook_time_us_now;
  hook_now_value = 10u;
  slave.deferred_response_len = 0u;
  slave.deferred_pending = true;
  slave.deferred_is_fast = false;
  slave.deferred_response_mode = (uint8_t)DXL_DEFERRED_MODE_SNOOP;
  slave.deferred_responses_before = 1u;
  slave.pending_status_active = 1u;
  slave.pending_status_deferred = 1u;
  dxl_slave_set_deferred_snoop_timeout_us(&slave, 100u);

  hook_now_value = 1000u;
  assert(dxl_slave_process_deferred_response_streaming(
             &slave, 64u) == 0u);
  assert(dxl_slave_has_deferred_response(&slave));
  assert(dxl_slave_get_deferred_snoop_timeout_count(&slave) == 0u);
}

static void
test_runtime_committed_control_bypasses_continuous_new_rx(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;
  cyclo_deferred_notify_t notify;

  reset_fixture();
  device_config = base_config();
  assert(cyclo_dxl_device_init(&device, &device_config));
  cyclo_deferred_notify_init(&notify);
  assert(cyclo_deferred_notify_queue(&notify, 20u, 4u));

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_background_dxl = hook_process_dxl;
  runtime_config.has_pending_background_dxl = hook_has_pending;
  runtime_config.idle_drain_iterations = 3u;
  runtime_config.user = &hook_state;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  cyclo_runtime_slow_service_config_init(&service_config,
                                         &runtime,
                                         &notify,
                                         hook_control_write,
                                         &device,
                                         NULL,
                                         &hook_state);

  /* The explicit physical-TX fence is fail-closed. */
  assert(cyclo_runtime_process_committed_control(
             &service_config, false, &result) == 0u);
  assert(result.yielded == 1u);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_length == 0u);

  /* Runtime-owned response work is independently rechecked. */
  prepare_deferred_ping_packet();
  assert(cyclo_runtime_has_dxl_response_work(&runtime));
  assert(cyclo_runtime_process_committed_control(
             &service_config, true, &result) == 0u);
  assert(result.yielded == 1u);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_length == 0u);
  slave.deferred_instruction_pending = 0u;

  assert(cyclo_runtime_process_committed_control(
             &service_config, true, &result) == 1u);
  assert(result.deferred_notify_processed == 1u);
  assert(result.device_pending_checked == 1u);
  assert(result.background_processed == 0u);
  assert(result.background.background_rx_processed == 0u);
  assert(!cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_address == 20u);
  assert(hook_state.last_control_write_length == 4u);
  assert(hook_state.process_count == 0u);

  /* The preserved newer RX resumes on the ordinary background turn. */
  assert(cyclo_runtime_process_dxl_background(
             &runtime, &result.background) == 3u);
  assert(hook_state.process_count == 3u);
}

static void
test_runtime_committed_control_preserves_prior_device_order(void)
{
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;
  cyclo_deferred_notify_t notify;

  reset_fixture();
  device_config = base_config();
  assert(cyclo_dxl_device_init(&device, &device_config));
  dxl_ct_write8(&ct, CT_ID, 42u);
  device.id_apply_pending = 1u;
  cyclo_deferred_notify_init(&notify);
  assert(cyclo_deferred_notify_queue(&notify, 20u, 4u));

  cyclo_runtime_slow_service_config_init(&service_config,
                                         NULL,
                                         &notify,
                                         hook_control_write,
                                         &device,
                                         NULL,
                                         &hook_state);

  assert(cyclo_runtime_process_committed_control(
             &service_config, true, &result) == 1u);
  assert(result.device_pending_checked == 1u);
  assert(result.deferred_notify_processed == 0u);
  assert(slave.id == 42u);
  assert(cyclo_deferred_notify_pending(&notify));

  assert(cyclo_runtime_process_committed_control(
             &service_config, true, &result) == 1u);
  assert(result.deferred_notify_processed == 1u);
  assert(!cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_address == 20u);
}

static void test_runtime_slow_service_sequences_background_notify_and_device(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;
  cyclo_deferred_notify_t notify;

  reset_fixture();
  device_config = base_config();
  assert(cyclo_dxl_device_init(&device, &device_config));
  dxl_ct_write8(&ct, CT_ID, 42u);
  device.id_apply_pending = 1u;

  cyclo_deferred_notify_init(&notify);
  assert(cyclo_deferred_notify_queue(&notify, 20u, 4u));

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_background_dxl = hook_process_dxl;
  runtime_config.has_pending_background_dxl = hook_has_pending;
  runtime_config.idle_drain_iterations = 1u;
  runtime_config.user = &hook_state;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  cyclo_runtime_slow_service_config_init(&service_config,
                                         &runtime,
                                         &notify,
                                         hook_control_write,
                                         &device,
                                         NULL,
                                         &hook_state);

  assert(cyclo_runtime_process_slow_service(&service_config, &result) == 1u);
  assert(result.processed_any == 1u);
  assert(result.background_processed == 1u);
  assert(result.deferred_notify_processed == 1u);
  assert(result.device_pending_checked == 1u);
  assert(hook_state.process_count == 1u);
  assert(hook_state.last_control_write_address == 20u);
  assert(hook_state.last_control_write_length == 4u);
  assert(hook_state.applied_id == 42u);
}

static void test_runtime_slow_service_yields_before_side_effects(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;
  cyclo_deferred_notify_t notify;

  reset_fixture();
  device_config = base_config();
  assert(cyclo_dxl_device_init(&device, &device_config));
  dxl_ct_write8(&ct, CT_ID, 42u);
  device.id_apply_pending = 1u;

  cyclo_deferred_notify_init(&notify);
  assert(cyclo_deferred_notify_queue(&notify, 20u, 4u));

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_background_dxl = hook_process_dxl;
  runtime_config.has_pending_background_dxl = hook_has_pending;
  runtime_config.should_yield = hook_should_yield_after_calls;
  runtime_config.idle_drain_iterations = 1u;
  runtime_config.user = &hook_state;
  hook_state.yield_after_calls = 1u;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  cyclo_runtime_slow_service_config_init(&service_config,
                                         &runtime,
                                         &notify,
                                         hook_control_write,
                                         &device,
                                         hook_should_yield_after_calls,
                                         &hook_state);

  assert(cyclo_runtime_process_slow_service(&service_config, &result) == 0u);
  assert(result.processed_any == 0u);
  assert(result.background_processed == 0u);
  assert(result.yielded == 1u);
  assert(result.deferred_notify_processed == 0u);
  assert(result.device_pending_checked == 0u);
  assert(cyclo_deferred_notify_pending(&notify));
  assert(hook_state.last_control_write_length == 0u);
  assert(hook_state.applied_id == 0u);
  assert(hook_state.process_count == 0u);
}

static void test_runtime_slow_service_preserves_post_notify_defer(void)
{
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;
  cyclo_deferred_notify_t notify;

  reset_fixture();
  device_config = base_config();
  assert(cyclo_dxl_device_init(&device, &device_config));
  cyclo_deferred_notify_init(&notify);

  dxl_ct_write8(&ct, CT_ID, 202u);
  assert(cyclo_deferred_notify_queue(&notify, CT_ID, 1u));
  cyclo_runtime_slow_service_config_init(
      &service_config,
      NULL,
      &notify,
      cyclo_dxl_device_notify_write_cb,
      &device,
      NULL,
      &device);

  /*
   * Pre-notify device processing sees no work. The post-notify step consumes
   * only the defer, so the status response retains the request's old ID.
   */
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(result.deferred_notify_processed == 1u);
  assert(result.device_pending_checked == 1u);
  assert(slave.id == 1u);
  assert(device.post_write_defer_count == 0u);
  assert(device.id_apply_pending != 0u);
  assert(hook_state.persist_count == 0u);

  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(result.deferred_notify_processed == 0u);
  assert(slave.id == 202u);
  assert(device.id_apply_pending == 0u);
  assert(hook_state.persist_count == 1u);
  assert(hook_state.persisted_id == 202u);
}

static void
test_runtime_slow_service_commits_before_applying_id_under_continuous_background(void)
{
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t service_config;
  cyclo_runtime_slow_service_result_t result;
  cyclo_dxl_device_config_t device_config;

  reset_fixture();
  hal.tx_busy = hook_tx_busy;
  device_config = base_config();
  device_config.defer_persist_until_idle = true;
  device_config.persist_idle_ms = 1000u;
  device_config.persist_max_pending_ms = 5000u;
  assert(cyclo_dxl_device_init(&device, &device_config));

  memset(&runtime, 0, sizeof(runtime));
  memset(&runtime_config, 0, sizeof(runtime_config));
  runtime_config.slave = &slave;
  runtime_config.process_background_dxl = hook_process_dxl;
  runtime_config.has_pending_background_dxl = hook_has_pending;
  runtime_config.idle_drain_iterations = 1u;
  runtime_config.user = &hook_state;
  assert(cyclo_runtime_init(&runtime, &runtime_config));

  cyclo_runtime_slow_service_config_init(&service_config,
                                         &runtime,
                                         NULL,
                                         NULL,
                                         &device,
                                         NULL,
                                         &hook_state);

  dxl_ct_write8(&ct, CT_ID, 202u);
  cyclo_dxl_device_notify_write(&device, CT_ID, 1u);

  /*
   * The first service consumes only the response-ordering defer. A busy TX
   * then keeps both the live ID and persistence pending while background
   * traffic continues to observe the old ID.
   */
  hal_tx_busy_state = true;
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(result.device_pending_checked == 1u);
  assert(slave.id == 1u);
  assert(hook_state.process_seen_id == 1u);
  assert(device.post_write_defer_count == 0u);

  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(slave.id == 1u);
  assert(hook_state.process_seen_id == 1u);
  assert(device.id_apply_pending != 0u);

  /*
   * TX idle alone is insufficient: the live endpoint remains unchanged until
   * the coalescing window closes and persistence succeeds.
   */
  hal_tx_busy_state = false;
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(slave.id == 1u);
  assert(hook_state.applied_id == 0u);
  assert(hook_state.process_seen_id == 1u);
  assert(device.id_apply_pending != 0u);
  assert(device.persist_pending != 0u);
  assert(hook_state.persist_count == 0u);

  hook_now_value = 999u;
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(hook_state.persist_count == 0u);
  assert(device.persist_pending != 0u);
  assert(slave.id == 1u);

  hook_now_value = 1000u;
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(hook_state.persist_count == 1u);
  assert(hook_state.persisted_id == 202u);
  assert(device.persist_pending == 0u);
  assert(slave.id == 202u);
  assert(hook_state.applied_id == 202u);
  assert(hook_state.process_seen_id == 202u);
  assert(device.id_apply_pending == 0u);
  assert(hook_state.persist_event < hook_state.apply_id_event);

  hook_now_value = 2000u;
  assert(cyclo_runtime_process_slow_service(
             &service_config, &result) == 1u);
  assert(hook_state.persist_count == 1u);
}

static void test_runtime_slow_service_config_init_binds_callbacks(void)
{
  cyclo_runtime_t runtime;
  cyclo_deferred_notify_t notify;
  cyclo_runtime_slow_service_config_t config;

  reset_fixture();
  memset(&runtime, 0, sizeof(runtime));
  cyclo_deferred_notify_init(&notify);
  memset(&config, 0xa5, sizeof(config));

  cyclo_runtime_slow_service_config_init(&config,
                                         &runtime,
                                         &notify,
                                         hook_control_write,
                                         &device,
                                         hook_should_yield_after_calls,
                                         &hook_state);

  assert(config.runtime == &runtime);
  assert(config.deferred_notify == &notify);
  assert(config.notify == hook_control_write);
  assert(config.device == &device);
  assert(config.should_yield == hook_should_yield_after_calls);
  assert(config.user == &hook_state);
}

static void test_runtime_realtime_loop_prioritizes_response_slice(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.dxl_response_pending = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.dxl_process_calls == 0u);
  assert(probe.response_slice_calls == 1u);
  assert(probe.slow_service_calls == 1u);
  assert(probe.drain_calls[CYCLO_RUNTIME_REALTIME_DRAIN_PRE_DXL] == 0u);
  assert(probe.drain_calls[CYCLO_RUNTIME_REALTIME_DRAIN_URGENT_STATUS] == 0u);
  assert(probe.housekeeping_calls == 1u);
  assert(result.response_slice_processed == 1u);
  assert(result.urgent_status_drain == 0u);
  assert(result.slow_service_processed == 1u);
  assert(result.yielded == 1u);
}

static void test_runtime_realtime_loop_idle_rx_can_start_response_slice(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.dxl_process_return = 1u;
  probe.dxl_process_sets_response_pending = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.dxl_process_calls == 1u);
  assert(!probe.dxl_process_realtime_ready_seen);
  assert(probe.response_slice_calls == 1u);
  assert(probe.slow_service_calls == 1u);
  assert(probe.housekeeping_calls == 1u);
  assert(result.dxl_realtime_processed == 1u);
  assert(result.response_slice_processed == 1u);
  assert(result.slow_service_processed == 1u);
  assert(result.yielded == 1u);
}

static void
test_runtime_realtime_loop_safe_tail_services_recurring_realtime_work(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.dxl_process_sets_realtime_ready = true;
  probe.dxl_process_return = 1u;
  realtime_loop_probe_config(&probe, &config);

  /*
   * Model the recurring production phase: DXL work starts while the IMU is
   * quiet, an IMU event arrives during that bounded DXL slice, and draining
   * the event leaves a safe tail before the next iteration.
   */
  for (uint8_t iteration = 0u; iteration < 4u; iteration++) {
    probe.dxl_realtime_pending = true;
    probe.realtime_ready = false;

    cyclo_runtime_process_realtime_loop_once(&config, &result);

    assert(probe.drain_calls[CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL] ==
           (uint8_t)(iteration + 1u));
    assert(probe.slow_service_calls == (uint8_t)(iteration + 1u));
    assert(result.post_dxl_drain == 1u);
    assert(result.slow_service_processed == 1u);
    assert(result.yielded == 1u);
  }
}

static void
test_runtime_realtime_loop_safe_tail_never_services_while_realtime_ready(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.dxl_realtime_pending = true;
  probe.dxl_process_sets_realtime_ready = true;
  probe.dxl_process_return = 1u;
  probe.drain_keeps_realtime_ready = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.drain_calls[CYCLO_RUNTIME_REALTIME_DRAIN_POST_DXL] == 1u);
  assert(probe.realtime_ready);
  assert(probe.slow_service_calls == 0u);
  assert(result.slow_service_processed == 0u);
  assert(result.yielded == 1u);
}

static void
test_runtime_realtime_loop_safe_tail_waits_for_response_and_dxl_safety(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.dxl_response_pending = true;
  probe.response_slice_keeps_pending = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.response_slice_calls == 1u);
  assert(probe.dxl_response_pending);
  assert(probe.slow_service_calls == 0u);
  assert(result.slow_service_processed == 0u);

  memset(&probe, 0, sizeof(probe));
  probe.dxl_response_pending = true;
  probe.response_slice_sets_dxl_pending = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.response_slice_calls == 1u);
  assert(!probe.dxl_response_pending);
  assert(probe.dxl_realtime_pending);
  assert(probe.slow_service_calls == 0u);
  assert(result.slow_service_processed == 0u);
}

static void test_runtime_realtime_loop_slow_service_yields_to_ready_work(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;
  cyclo_runtime_realtime_loop_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.slow_service_sets_realtime_ready = true;
  realtime_loop_probe_config(&probe, &config);

  cyclo_runtime_process_realtime_loop_once(&config, &result);

  assert(probe.dxl_process_calls == 1u);
  assert(probe.response_slice_calls == 0u);
  assert(probe.slow_service_calls == 1u);
  assert(probe.housekeeping_calls == 1u);
  assert(probe.drain_calls[CYCLO_RUNTIME_REALTIME_DRAIN_SLOW] == 1u);
  assert(result.slow_service_processed == 1u);
  assert(result.slow_drain == 1u);
  assert(result.yielded == 0u);
}

static void test_runtime_realtime_loop_config_init_binds_callbacks(void)
{
  realtime_loop_probe_t probe;
  cyclo_runtime_realtime_loop_config_t config;

  memset(&probe, 0, sizeof(probe));
  memset(&config, 0xa5, sizeof(config));

  realtime_loop_probe_config(&probe, &config);

  assert(config.dxl_realtime_pending == hook_loop_dxl_pending);
  assert(config.dxl_response_pending == hook_loop_response_pending);
  assert(config.realtime_work_ready == hook_loop_realtime_ready);
  assert(config.process_dxl_realtime == hook_loop_process_dxl);
  assert(config.process_dxl_response_slice == hook_loop_response_slice);
  assert(config.drain_realtime_work == hook_loop_drain);
  assert(config.service_housekeeping == hook_loop_housekeeping);
  assert(config.process_slow_service == hook_loop_slow_service);
  assert(config.user == &probe);
}

static void test_runtime_realtime_drain_limited_stops_when_no_work(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_drain_config_t config;
  cyclo_runtime_realtime_drain_result_t result;

  memset(&probe, 0, sizeof(probe));
  realtime_drain_probe_config(&probe, &config);

  assert(cyclo_runtime_drain_realtime_work_limited(&config,
                                                   3u,
                                                   true,
                                                   &result) == 0u);
  assert(probe.work_ready_calls == 1u);
  assert(probe.run_once_calls == 0u);
  assert(probe.stop_calls == 0u);
  assert(result.no_work == 1u);
  assert(result.ran == 0u);
}

static void test_runtime_realtime_drain_limited_stops_after_one_when_requested(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_drain_config_t config;
  cyclo_runtime_realtime_drain_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.work_ready_remaining = 4u;
  probe.stop_after_runs = 1u;
  realtime_drain_probe_config(&probe, &config);

  assert(cyclo_runtime_drain_realtime_work_limited(&config,
                                                   4u,
                                                   true,
                                                   &result) == 1u);
  assert(probe.work_ready_calls == 1u);
  assert(probe.run_once_calls == 1u);
  assert(probe.stop_calls == 1u);
  assert(result.iterations == 1u);
  assert(result.ran == 1u);
  assert(result.stopped == 1u);
}

static void test_runtime_realtime_drain_limited_handles_run_false(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_drain_config_t config;
  cyclo_runtime_realtime_drain_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.work_ready_remaining = 4u;
  probe.fail_on_run = 2u;
  realtime_drain_probe_config(&probe, &config);

  assert(cyclo_runtime_drain_realtime_work_limited(&config,
                                                   4u,
                                                   false,
                                                   &result) == 1u);
  assert(probe.work_ready_calls == 2u);
  assert(probe.run_once_calls == 2u);
  assert(probe.stop_calls == 0u);
  assert(result.iterations == 2u);
  assert(result.ran == 1u);
  assert(result.run_returned_false == 1u);
}

static void test_runtime_realtime_work_service_init_binds_callbacks(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_work_service_t service;

  memset(&probe, 0, sizeof(probe));
  cyclo_runtime_realtime_work_service_init(&service,
                                           hook_drain_work_ready,
                                           hook_drain_run_once,
                                           hook_drain_stop_requested,
                                           4u,
                                           1u,
                                           &probe);

  assert(service.work_ready == hook_drain_work_ready);
  assert(service.run_once == hook_drain_run_once);
  assert(service.preempt_requested == hook_drain_stop_requested);
  assert(service.max_iterations == 4u);
  assert(service.preempt_max_iterations == 1u);
  assert(service.user == &probe);
}

static void test_runtime_realtime_stack_config_init_binds_callbacks(void)
{
  realtime_drain_probe_t work_probe;
  realtime_loop_probe_t loop_probe;
  cyclo_runtime_realtime_work_service_t service;
  cyclo_runtime_realtime_loop_config_t loop_config;
  cyclo_runtime_realtime_stack_config_t config;

  memset(&work_probe, 0, sizeof(work_probe));
  memset(&loop_probe, 0, sizeof(loop_probe));
  memset(&config, 0xa5, sizeof(config));

  cyclo_runtime_realtime_stack_config_init(&config,
                                           &service,
                                           &loop_config,
                                           hook_drain_work_ready,
                                           hook_drain_run_once,
                                           hook_drain_stop_requested,
                                           4u,
                                           1u,
                                           &work_probe,
                                           hook_loop_dxl_pending,
                                           hook_loop_response_pending,
                                           hook_loop_realtime_ready,
                                           hook_loop_process_dxl,
                                           hook_loop_response_slice,
                                           hook_loop_drain,
                                           hook_loop_housekeeping,
                                           hook_loop_slow_service,
                                           &loop_probe);

  assert(config.work_service == &service);
  assert(config.loop_config == &loop_config);
  assert(config.work_ready == hook_drain_work_ready);
  assert(config.run_once == hook_drain_run_once);
  assert(config.preempt_requested == hook_drain_stop_requested);
  assert(config.max_iterations == 4u);
  assert(config.preempt_max_iterations == 1u);
  assert(config.work_user == &work_probe);
  assert(config.dxl_realtime_pending == hook_loop_dxl_pending);
  assert(config.dxl_response_pending == hook_loop_response_pending);
  assert(config.realtime_work_ready == hook_loop_realtime_ready);
  assert(config.process_dxl_realtime == hook_loop_process_dxl);
  assert(config.process_dxl_response_slice == hook_loop_response_slice);
  assert(config.drain_realtime_work == hook_loop_drain);
  assert(config.service_housekeeping == hook_loop_housekeeping);
  assert(config.process_slow_service == hook_loop_slow_service);
  assert(config.loop_user == &loop_probe);
}

static void test_runtime_realtime_stack_init_binds_work_and_loop(void)
{
  realtime_drain_probe_t work_probe;
  realtime_loop_probe_t loop_probe;
  cyclo_runtime_realtime_work_service_t service;
  cyclo_runtime_realtime_loop_config_t loop_config;
  cyclo_runtime_realtime_stack_config_t config;

  memset(&work_probe, 0, sizeof(work_probe));
  memset(&loop_probe, 0, sizeof(loop_probe));
  memset(&service, 0xa5, sizeof(service));
  memset(&loop_config, 0x5a, sizeof(loop_config));
  cyclo_runtime_realtime_stack_config_init(&config,
                                           &service,
                                           &loop_config,
                                           hook_drain_work_ready,
                                           hook_drain_run_once,
                                           hook_drain_stop_requested,
                                           4u,
                                           1u,
                                           &work_probe,
                                           hook_loop_dxl_pending,
                                           hook_loop_response_pending,
                                           hook_loop_realtime_ready,
                                           hook_loop_process_dxl,
                                           hook_loop_response_slice,
                                           hook_loop_drain,
                                           hook_loop_housekeeping,
                                           hook_loop_slow_service,
                                           &loop_probe);

  assert(cyclo_runtime_realtime_stack_init(&config));
  assert(service.work_ready == hook_drain_work_ready);
  assert(service.run_once == hook_drain_run_once);
  assert(service.preempt_requested == hook_drain_stop_requested);
  assert(service.max_iterations == 4u);
  assert(service.preempt_max_iterations == 1u);
  assert(service.user == &work_probe);

  assert(loop_config.dxl_realtime_pending == hook_loop_dxl_pending);
  assert(loop_config.dxl_response_pending == hook_loop_response_pending);
  assert(loop_config.realtime_work_ready == hook_loop_realtime_ready);
  assert(loop_config.process_dxl_realtime == hook_loop_process_dxl);
  assert(loop_config.process_dxl_response_slice == hook_loop_response_slice);
  assert(loop_config.drain_realtime_work == hook_loop_drain);
  assert(loop_config.service_housekeeping == hook_loop_housekeeping);
  assert(loop_config.process_slow_service == hook_loop_slow_service);
  assert(loop_config.user == &loop_probe);
}

static void test_runtime_realtime_stack_init_rejects_invalid_config(void)
{
  cyclo_runtime_realtime_work_service_t service;
  cyclo_runtime_realtime_loop_config_t loop_config;
  cyclo_runtime_realtime_stack_config_t config;

  memset(&service, 0xa5, sizeof(service));
  memset(&loop_config, 0x5a, sizeof(loop_config));
  memset(&config, 0, sizeof(config));
  config.work_service = &service;
  config.loop_config = &loop_config;
  config.work_ready = hook_drain_work_ready;
  config.run_once = hook_drain_run_once;

  assert(!cyclo_runtime_realtime_stack_init(NULL));
  assert(!cyclo_runtime_realtime_stack_init(&config));
  assert(((const uint8_t *)&service)[0] == 0xa5u);
  assert(((const uint8_t *)&loop_config)[0] == 0x5au);
}

static void test_runtime_realtime_work_service_uses_normal_budget(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_work_service_t service;
  cyclo_runtime_realtime_drain_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.work_ready_remaining = 3u;
  cyclo_runtime_realtime_work_service_init(&service,
                                           hook_drain_work_ready,
                                           hook_drain_run_once,
                                           hook_drain_stop_requested,
                                           3u,
                                           1u,
                                           &probe);

  assert(cyclo_runtime_drain_realtime_work_service(&service, &result) == 3u);
  assert(probe.work_ready_calls == 3u);
  assert(probe.run_once_calls == 3u);
  assert(probe.stop_calls == 6u);
  assert(result.iterations == 3u);
  assert(result.ran == 3u);
  assert(result.stopped == 0u);
}

static void test_runtime_realtime_work_service_uses_preempt_budget(void)
{
  realtime_drain_probe_t probe;
  cyclo_runtime_realtime_work_service_t service;
  cyclo_runtime_realtime_drain_result_t result;

  memset(&probe, 0, sizeof(probe));
  probe.work_ready_remaining = 4u;
  probe.preempt_initially = true;
  cyclo_runtime_realtime_work_service_init(&service,
                                           hook_drain_work_ready,
                                           hook_drain_run_once,
                                           hook_drain_stop_requested,
                                           4u,
                                           1u,
                                           &probe);

  assert(cyclo_runtime_drain_realtime_work_service(&service, &result) == 1u);
  assert(probe.work_ready_calls == 1u);
  assert(probe.run_once_calls == 1u);
  assert(probe.stop_calls == 2u);
  assert(result.iterations == 1u);
  assert(result.ran == 1u);
  assert(result.stopped == 1u);
}

static void test_dxl_timing_profile_applies_to_configs(void)
{
  const cyclo_dxl_timing_profile_t profile = {
    .process_byte_budget = 321u,
    .fast_packet_max = 123u,
    .idle_drain_iterations = 4u,
    .service_drain_iterations = 2u,
    .process_order = CYCLO_RUNTIME_DXL_GENERIC_FIRST,
  };
  cyclo_dxl_device_config_t device_config;
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_dxl_fast_config_t fast_config;

  memset(&device_config, 0, sizeof(device_config));
  memset(&runtime_config, 0, sizeof(runtime_config));
  memset(&fast_config, 0, sizeof(fast_config));

  cyclo_dxl_device_apply_timing_profile(&device_config, &profile);
  assert(device_config.process_byte_budget == 321u);
  assert(device_config.idle_drain_iterations == 4u);
  assert(device_config.service_drain_iterations == 2u);

  cyclo_runtime_apply_timing_profile(&runtime_config, &profile);
  assert(runtime_config.process_byte_budget == 321u);
  assert(runtime_config.idle_drain_iterations == 4u);
  assert(runtime_config.service_drain_iterations == 2u);

  cyclo_runtime_dxl_fast_apply_timing_profile(&fast_config, &profile);
  assert(fast_config.process_byte_budget == 321u);
  assert(fast_config.fast_packet_max == 123u);
  assert(fast_config.order == CYCLO_RUNTIME_DXL_GENERIC_FIRST);
}

static void test_dxl_runtime_profile_applies_timing_to_configs(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .profile_id = 42u,
    .timing = {
      .process_byte_budget = 222u,
      .fast_packet_max = 111u,
      .idle_drain_iterations = 3u,
      .service_drain_iterations = 2u,
      .process_order = CYCLO_RUNTIME_DXL_GENERIC_FIRST,
    },
    .normal_status_build_byte_budget = 64u,
    .normal_status_crc_byte_budget = 128u,
    .normal_status_build_cycle_budget = 700u,
    .streaming_process_chunk_byte_budget = 16u,
    .streaming_process_cycle_budget = 500u,
    .realtime_drain_iterations = 2u,
    .default_return_delay_us = 0u,
    .reset_guard_us = 3000u,
    .persist_idle_ms = 250u,
    .persist_max_pending_ms = 1250u,
    .persist_flags = CYCLO_DXL_RUNTIME_PROFILE_DEFER_PERSIST_UNTIL_IDLE,
    .deferred_response_policy = CYCLO_DXL_DEFERRED_RESPONSE_SNOOP,
    .deferred_slot_us = 0u,
    .diagnostics_level = CYCLO_DXL_DIAGNOSTICS_LEVEL_TIMING,
  };
  cyclo_dxl_device_config_t device_config;
  cyclo_runtime_config_t runtime_config;
  cyclo_runtime_dxl_fast_config_t fast_config;

  memset(&device_config, 0, sizeof(device_config));
  memset(&runtime_config, 0, sizeof(runtime_config));
  memset(&fast_config, 0, sizeof(fast_config));

  cyclo_dxl_device_apply_runtime_profile(&device_config, &profile);
  assert(device_config.process_byte_budget == 222u);
  assert(device_config.idle_drain_iterations == 3u);
  assert(device_config.service_drain_iterations == 2u);
  assert(device_config.reset_guard_us == 3000u);
  assert(device_config.persist_idle_ms == 250u);
  assert(device_config.persist_max_pending_ms == 1250u);
  assert(device_config.defer_persist_until_idle);

  cyclo_runtime_apply_dxl_runtime_profile(&runtime_config, &profile);
  assert(runtime_config.process_byte_budget == 222u);
  assert(runtime_config.idle_drain_iterations == 3u);
  assert(runtime_config.service_drain_iterations == 2u);
  assert(runtime_config.normal_status_build_byte_budget == 64u);
  assert(runtime_config.normal_status_crc_byte_budget == 128u);
  assert(runtime_config.normal_status_build_cycle_budget == 700u);

  cyclo_runtime_dxl_fast_apply_runtime_profile(&fast_config, &profile);
  assert(fast_config.process_byte_budget == 222u);
  assert(fast_config.fast_packet_max == 111u);
  assert(fast_config.order == CYCLO_RUNTIME_DXL_GENERIC_FIRST);
  assert(fast_config.process_chunk_byte_budget == 16u);
  assert(fast_config.process_cycle_budget == 500u);

  reset_fixture();
  assert(cyclo_runtime_apply_dxl_slave_profile(&slave, &profile));
  assert(slave.deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_SNOOP);
  assert(slave.deferred_slot_us == 0u);

  {
    cyclo_dxl_runtime_profile_t timed_profile = profile;
    timed_profile.deferred_response_policy = CYCLO_DXL_DEFERRED_RESPONSE_TIMED_SLOT;
    timed_profile.deferred_slot_us = 25u;

    assert(!cyclo_runtime_apply_dxl_slave_profile(&slave, &timed_profile));
    assert(slave.deferred_response_mode == (uint8_t)DXL_DEFERRED_MODE_SNOOP);
    assert(slave.deferred_slot_us == 0u);
  }
}

static void test_diag_timing_window_tracks_resettable_measurements(void)
{
  cyclo_diag_timing_window_t window;
  cyclo_diag_timing_window_snapshot_t snapshot;

  cyclo_diag_timing_window_init(&window);
  cyclo_diag_timing_window_snapshot(&window, &snapshot);
  assert(snapshot.sequence == 0u);
  assert(snapshot.count == 0u);
  assert(snapshot.last_cycles == 0u);
  assert(snapshot.min_cycles == 0u);
  assert(snapshot.max_cycles == 0u);
  assert(snapshot.avg_cycles == 0u);

  cyclo_diag_timing_window_observe(&window, 30u);
  cyclo_diag_timing_window_observe(&window, 10u);
  cyclo_diag_timing_window_observe(&window, 20u);
  cyclo_diag_timing_window_snapshot(&window, &snapshot);
  assert(snapshot.sequence == 0u);
  assert(snapshot.count == 3u);
  assert(snapshot.last_cycles == 20u);
  assert(snapshot.min_cycles == 10u);
  assert(snapshot.max_cycles == 30u);
  assert(snapshot.avg_cycles == 20u);

  cyclo_diag_timing_window_reset(&window);
  cyclo_diag_timing_window_snapshot(&window, &snapshot);
  assert(snapshot.sequence == 1u);
  assert(snapshot.count == 0u);
  assert(snapshot.last_cycles == 0u);
  assert(snapshot.min_cycles == 0u);
  assert(snapshot.max_cycles == 0u);
  assert(snapshot.avg_cycles == 0u);

  cyclo_diag_timing_window_observe(&window, 7u);
  cyclo_diag_timing_window_snapshot(&window, &snapshot);
  assert(snapshot.sequence == 1u);
  assert(snapshot.count == 1u);
  assert(snapshot.last_cycles == 7u);
  assert(snapshot.min_cycles == 7u);
  assert(snapshot.max_cycles == 7u);
  assert(snapshot.avg_cycles == 7u);
}

static void test_diag_profile_metadata_writes_mapped_ct_fields(void)
{
  uint8_t data[32];
  dxl_control_table_t local_ct;
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .profile_id = 1234u,
    .timing = {
      .process_byte_budget = 1024u,
      .fast_packet_max = 192u,
      .idle_drain_iterations = 4u,
      .service_drain_iterations = 2u,
      .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
    },
    .default_return_delay_us = 0u,
    .deferred_response_policy = CYCLO_DXL_DEFERRED_RESPONSE_SNOOP,
    .deferred_slot_us = 0u,
    .diagnostics_level = CYCLO_DXL_DIAGNOSTICS_LEVEL_FULL,
  };
  const cyclo_diag_profile_ct_map_t map = {
    .schema_version_addr = 0u,
    .runtime_profile_id_addr = 2u,
    .diagnostics_level_addr = 4u,
    .measurement_sequence_addr = 8u,
  };
  cyclo_diag_profile_snapshot_t snapshot;

  memset(data, 0, sizeof(data));
  dxl_ct_init(&local_ct, data, sizeof(data));
  dxl_ct_write8(&local_ct, 5u, 0xaau);

  cyclo_diag_profile_snapshot_from_runtime(&snapshot, &profile, 77u);
  cyclo_diag_write_profile_ct(&local_ct, &map, &snapshot);

  assert(dxl_ct_read16(&local_ct, 0u) == CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION);
  assert(dxl_ct_read16(&local_ct, 2u) == 1234u);
  assert(dxl_ct_read8(&local_ct, 4u) == CYCLO_DXL_DIAGNOSTICS_LEVEL_FULL);
  assert(dxl_ct_read32(&local_ct, 8u) == 77u);
  assert(dxl_ct_read8(&local_ct, 5u) == 0xaau);
}

static void test_runtime_fast_guard_idle_skips_processing(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 77u;
  config.fast_packet_max = 64u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_fast_guarded(&config, &result) == 0u);
  assert(result.pending_before == 0u);
  assert(result.fast_attempted == 0u);
  assert(result.generic_attempted == 0u);
  assert(hook_state.budget_count == 0u);
}

static void test_runtime_fast_guard_holds_partial_packet(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  hal.rx_pending = hook_rx_pending;
  hal.rx_peek = hook_rx_peek_partial_packet;
  hal.rx_consume = hook_rx_consume;
  hal.tx_start_copy = hook_tx_start_copy;
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
  hal_rx_pending_state = 8u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 77u;
  config.fast_packet_max = 64u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_fast_guarded(&config, &result) == 0u);
  assert(result.pending_before == 8u);
  assert(result.held_for_fast_packet == 1u);
  assert(result.fast_attempted == 1u);
  assert(result.fast_result == DXL_FAST_RESULT_WAITING);
  assert(result.generic_attempted == 0u);
  assert(hook_state.budget_count == 0u);
}

static void test_runtime_fast_guard_falls_back_to_generic(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_read_none;
  hal.write = hook_write_all;
  hal.available = hook_available_none;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));
  hal_rx_pending_state = 8u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 77u;
  config.fast_packet_max = 64u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_fast_guarded(&config, &result) == 0u);
  assert(result.pending_before == 8u);
  assert(result.fast_attempted == 1u);
  assert(result.fast_result == DXL_FAST_RESULT_FALLBACK);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == 0u);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == 77u);
}

static void test_runtime_streaming_guard_uses_byte_budget(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t crc;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));

  hal_stream_rx[DXL_PKT_HEADER0] = DXL_HEADER_0;
  hal_stream_rx[DXL_PKT_HEADER1] = DXL_HEADER_1;
  hal_stream_rx[DXL_PKT_HEADER2] = DXL_HEADER_2;
  hal_stream_rx[DXL_PKT_RESERVED] = DXL_RESERVED;
  hal_stream_rx[DXL_PKT_ID] = 1u;
  hal_stream_rx[DXL_PKT_LENGTH_L] = 3u;
  hal_stream_rx[DXL_PKT_LENGTH_H] = 0u;
  hal_stream_rx[DXL_PKT_INSTRUCTION] = DXL_INST_PING;
  crc = dxl_crc16_calc(0u, hal_stream_rx, 8u);
  hal_stream_rx[8] = DXL_LOBYTE(crc);
  hal_stream_rx[9] = DXL_HIBYTE(crc);
  hal_stream_rx_len = 10u;
  hal_rx_pending_state = hal_stream_rx_len;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 8u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(&config, &result) == 8u);
  assert(result.pending_before == 10u);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == 8u);
  assert(result.pending_after == 2u);
  assert(slave.parse_state == DXL_PARSE_DATA);
  assert(hal_stream_tx_len == 0u);

  config.process_byte_budget = 8u;
  assert(cyclo_runtime_process_dxl_streaming_guarded(&config, &result) == 2u);
  assert(result.pending_before == 2u);
  assert(result.pending_after == 0u);
  assert(slave.parse_state == DXL_PARSE_IDLE);
  assert(hal_stream_tx_len >= DXL_MIN_STATUS_PACKET_SIZE);
  assert(hook_state.budget_count == 2u);
  assert(hook_state.last_budget == 8u);
}

static void test_runtime_streaming_guard_uses_cycle_budget(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));

  for (uint8_t i = 0u; i < 10u; i++) {
    hal_stream_rx[i] = i;
  }
  hal_stream_rx_len = 10u;
  hal_rx_pending_state = hal_stream_rx_len;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.cycle_now = hook_cycle_now_step;
  config.process_byte_budget = 10u;
  config.process_chunk_byte_budget = 4u;
  config.process_cycle_budget = 150u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(&config, &result) == 4u);
  assert(result.pending_before == 10u);
  assert(result.pending_after == 6u);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == 4u);
  assert(result.chunk_count == 1u);
  assert(result.budget_exhausted == 1u);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == 4u);
}

static void test_runtime_streaming_guard_yields_between_chunks(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));

  for (uint8_t i = 0u; i < 10u; i++) {
    hal_stream_rx[i] = i;
  }
  hal_stream_rx_len = 10u;
  hal_rx_pending_state = hal_stream_rx_len;
  hook_state.yield_after_calls = 1u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.cycle_now = hook_cycle_now_zero;
  config.should_yield = hook_should_yield_after_calls;
  config.process_byte_budget = 10u;
  config.process_chunk_byte_budget = 4u;
  config.process_cycle_budget = 1000u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(&config, &result) == 4u);
  assert(result.pending_before == 10u);
  assert(result.pending_after == 6u);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == 4u);
  assert(result.chunk_count == 1u);
  assert(result.budget_exhausted == 0u);
  assert(result.yielded == 1u);
  assert(hook_state.yield_call_count == 1u);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == 4u);
}

static void test_runtime_streaming_guard_fast_first_handles_complete_fast_bulk(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  for (uint16_t i = 0u; i < 40u; i++) {
    ct_data[84u + i] = (uint8_t)(i + 1u);
  }
  packet_length = load_single_fast_bulk_packet(84u, 40u);

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.pending_before == packet_length);
  assert(result.pending_after == 0u);
  assert(result.fast_attempted == 1u);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.generic_attempted == 0u);
  assert(result.generic_processed == 0u);
  assert(result.chunk_count == 1u);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 1u);
  assert(hook_state.budget_count == 0u);
  assert(hal_stream_tx_len == 52u);
  assert(hal_stream_tx[4] == DXL_BROADCAST_ID);
  assert(hal_stream_tx[7] == DXL_INST_STATUS);
  assert(hal_stream_tx[9] == 1u);
  for (uint16_t i = 0u; i < 40u; i++) {
    const uint8_t expected =
        (uint16_t)(84u + i) >= CT_INDIRECT_DATA_BASE &&
        (uint16_t)(84u + i) <
            (uint16_t)(CT_INDIRECT_DATA_BASE +
                       CT_INDIRECT_DATA_COUNT) ?
        0u :
        (uint8_t)(i + 1u);
    assert(hal_stream_tx[10u + i] == expected);
  }
}

static void test_runtime_streaming_guard_fast_first_reports_exact_bytes_with_rx_arrival(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);
  hal_stream_append_on_tx = 10u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.pending_before == packet_length);
  assert(result.pending_after == 10u);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.generic_attempted == 0u);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_rx_tail == packet_length);
  assert(hook_stream_available(&hal) == 10u);
}

static void test_runtime_streaming_guard_fast_first_crc_error_is_consumed_once(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);
  hal_stream_rx[packet_length - 1u] ^= 0x80u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_result == DXL_FAST_RESULT_ERROR);
  assert(result.pending_after == 0u);
  assert(slave.rx_error_count == 1u);
  assert(slave.last_rx_error_reason == DXL_RX_ERROR_FAST_CRC);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 0u);

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == 0u);
  assert(slave.rx_error_count == 1u);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 0u);
}

static void test_runtime_streaming_guard_fast_first_handles_wrapped_packet(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint8_t packet[32];
  const uint8_t params[5] = { 1u, 84u, 0u, 40u, 0u };
  uint16_t packet_length;

  reset_fixture();
  packet_length =
      build_instruction_packet(packet,
                               DXL_BROADCAST_ID,
                               DXL_INST_FAST_BULK_READ,
                               params,
                               (uint16_t)sizeof(params));
  load_wrapped_ring_packet(packet, packet_length, 25u);
  attach_ring_fast_hal();

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_ring_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.pending_before == packet_length);
  assert(result.pending_after == 0u);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.generic_attempted == 0u);
  assert(hal_ring_count == 0u);
  assert(hal_ring_tail == (uint16_t)((25u + packet_length) %
                                     HAL_TEST_RING_SIZE));
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_tx_len == 52u);
}

static void test_runtime_streaming_guard_fast_first_oversize_uses_streaming_once(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = (uint16_t)(packet_length - 1u);
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_attempted == 1u);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == packet_length);
  assert(result.pending_after == 0u);
  assert(hook_state.consume_count == 0u);
  assert(hook_state.tx_count == 1u);
  assert(slave.rx_packet_count == 1u);
}

static void test_runtime_streaming_guard_fast_first_broadcast_multi_device_defers_position(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  const uint8_t params[10] = {
    2u, 32u, 0u, 1u, 0u,
    1u, 84u, 0u, 40u, 0u,
  };
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length =
      build_instruction_packet(hal_stream_rx,
                               DXL_BROADCAST_ID,
                               DXL_INST_FAST_BULK_READ,
                               params,
                               (uint16_t)sizeof(params));
  hal_stream_rx_len = packet_length;
  hal_rx_pending_state = packet_length;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.generic_attempted == 0u);
  assert(result.pending_after == 0u);
  assert(slave.sync_position == 1u);
  assert(slave.sync_total == 2u);
  assert(slave.deferred_pending);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 0u);
}

static void test_runtime_streaming_guard_fast_first_broadcast_without_id_is_silent(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  const uint8_t params[5] = { 2u, 84u, 0u, 40u, 0u };
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length =
      build_instruction_packet(hal_stream_rx,
                               DXL_BROADCAST_ID,
                               DXL_INST_FAST_BULK_READ,
                               params,
                               (uint16_t)sizeof(params));
  hal_stream_rx_len = packet_length;
  hal_rx_pending_state = packet_length;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.pending_after == 0u);
  assert(!slave.deferred_pending);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 0u);
}

static void test_runtime_streaming_guard_fast_first_holds_partial_packet(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);
  hal_rx_pending_state = 7u;
  hal_stream_rx_len = 7u;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == 0u);
  assert(result.fast_attempted == 1u);
  assert(result.fast_result == DXL_FAST_RESULT_WAITING);
  assert(result.held_for_fast_packet == 1u);
  assert(result.generic_attempted == 0u);
  assert(hook_state.consume_count == 0u);
  assert(hook_state.tx_count == 0u);

  hal_stream_rx_len = packet_length;
  hal_rx_pending_state = packet_length;
  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.pending_after == 0u);
  assert(hook_state.consume_count == 1u);
  assert(hook_state.tx_count == 1u);
}

static void test_runtime_streaming_guard_fast_first_resumes_partial_parser(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 8u;
  config.fast_packet_max = 0u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == 8u);
  assert(slave.parse_state == DXL_PARSE_DATA);
  assert(result.fast_attempted == 0u);
  assert(result.generic_attempted == 1u);
  assert(result.pending_after == (uint16_t)(packet_length - 8u));
  assert(hook_state.tx_count == 0u);

  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == (uint16_t)(packet_length - 8u));
  assert(result.fast_attempted == 1u);
  assert(result.generic_attempted == 1u);
  assert(result.fast_result == DXL_FAST_RESULT_HANDLED);
  assert(result.pending_after == 0u);
  assert(slave.parse_state == DXL_PARSE_IDLE);
  assert(hook_state.consume_count == 0u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_tx_len == 52u);
}

static void test_runtime_streaming_guard_stuffed_write_obeys_realtime_policy(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  const uint8_t params[6] = {
    32u, 0u,
    0xffu, 0xffu, 0xfdu, 0xfdu,
  };
  uint16_t unstuffed_length;
  uint16_t stuffed_length;

  reset_fixture();
  attach_streaming_fast_hal();
  dxl_slave_set_dispatch_policy(
      &slave,
      cyclo_dxl_device_fast_realtime_dispatch_policy_cb,
      NULL);

  unstuffed_length =
      build_instruction_packet(hal_stream_rx,
                               1u,
                               DXL_INST_WRITE,
                               params,
                               (uint16_t)sizeof(params));
  stuffed_length =
      stuff_instruction_packet(hal_stream_rx, unstuffed_length);
  assert(stuffed_length > unstuffed_length);
  hal_stream_rx_len = stuffed_length;
  hal_rx_pending_state = stuffed_length;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_with_context(
             &config,
             NULL,
             DXL_DISPATCH_CONTEXT_REALTIME,
             &result) == stuffed_length);
  assert(result.fast_attempted == 1u);
  assert(result.generic_attempted == 1u);
  assert(result.pending_after == 0u);
  assert(slave.deferred_instruction_pending == 1u);
  assert(slave.deferred_instruction_total_length == unstuffed_length);
  assert(ct_data[32u] == 0u);
  assert(ct_data[33u] == 0u);
  assert(ct_data[34u] == 0u);
  assert(ct_data[35u] == 0u);
  assert(hook_state.tx_count == 0u);

  assert(dxl_slave_process_deferred_instruction(&slave));
  assert(slave.deferred_instruction_pending == 0u);
  assert(slave.deferred_instruction_process_count == 1u);
  assert(ct_data[32u] == 0xffu);
  assert(ct_data[33u] == 0xffu);
  assert(ct_data[34u] == 0xfdu);
  assert(ct_data[35u] == 0xfdu);
  assert(hook_state.tx_count == 1u);
}

static void test_runtime_streaming_guard_stuffed_read_obeys_realtime_policy(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  const uint8_t params[4] = { 0xffu, 0xffu, 0xfdu, 0u };
  uint16_t unstuffed_length;
  uint16_t stuffed_length;

  reset_fixture();
  attach_streaming_fast_hal();
  dxl_slave_set_dispatch_policy(
      &slave,
      cyclo_dxl_device_fast_realtime_dispatch_policy_cb,
      NULL);

  unstuffed_length =
      build_instruction_packet(hal_stream_rx,
                               1u,
                               DXL_INST_READ,
                               params,
                               (uint16_t)sizeof(params));
  stuffed_length =
      stuff_instruction_packet(hal_stream_rx, unstuffed_length);
  assert(stuffed_length > unstuffed_length);
  hal_stream_rx_len = stuffed_length;
  hal_rx_pending_state = stuffed_length;

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_FAST_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_with_context(
             &config,
             NULL,
             DXL_DISPATCH_CONTEXT_REALTIME,
             &result) == stuffed_length);
  assert(slave.deferred_instruction_pending == 1u);
  assert(slave.deferred_instruction_total_length == unstuffed_length);
  assert(hook_state.tx_count == 0u);

  assert(dxl_slave_process_deferred_instruction(&slave));
  assert(slave.deferred_instruction_pending == 0u);
  assert(slave.deferred_instruction_process_count == 1u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_tx_len >= DXL_MIN_STATUS_PACKET_SIZE);
  assert(hal_stream_tx[8] == DXL_ERR_ACCESS);
}

static void test_runtime_streaming_guard_generic_first_keeps_streaming_path(void)
{
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;
  uint16_t packet_length;

  reset_fixture();
  attach_streaming_fast_hal();
  packet_length = load_single_fast_bulk_packet(84u, 40u);

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_user;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 1024u;
  config.fast_packet_max = 64u;
  config.order = CYCLO_RUNTIME_DXL_GENERIC_FIRST;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_guarded(
             &config, &result) == packet_length);
  assert(result.fast_attempted == 0u);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == packet_length);
  assert(result.pending_after == 0u);
  assert(hook_state.consume_count == 0u);
  assert(hook_state.tx_count == 1u);
  assert(hal_stream_tx_len == 52u);
}

static void test_runtime_streaming_context_applies_profile_and_restores_context(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .timing = {
      .process_byte_budget = 33u,
      .fast_packet_max = 64u,
      .idle_drain_iterations = 1u,
      .service_drain_iterations = 1u,
      .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
    },
    .streaming_process_chunk_byte_budget = 4u,
    .streaming_process_cycle_budget = 0u,
  };
  cyclo_runtime_dxl_fast_config_t config;
  cyclo_runtime_dxl_fast_result_t result;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));

  hal_stream_rx[0] = 0x55u;
  hal_stream_rx_len = 1u;
  hal_rx_pending_state = hal_stream_rx_len;
  dispatch_context_probe_slave = &slave;
  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_REALTIME;
  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_BACKGROUND);

  memset(&config, 0, sizeof(config));
  config.slave = &slave;
  config.rx_pending = hook_rx_pending_probe_context;
  config.begin_dxl_budget = hook_begin_budget;
  config.process_byte_budget = 99u;
  config.user = &hook_state;

  assert(cyclo_runtime_process_dxl_streaming_with_context(
             &config,
             &profile,
             DXL_DISPATCH_CONTEXT_REALTIME,
             &result) == 1u);
  assert(dispatch_context_probe_count != 0u);
  assert(dispatch_context_probe_seen == DXL_DISPATCH_CONTEXT_REALTIME);
  assert(dxl_slave_get_dispatch_context(&slave) ==
         DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(result.generic_attempted == 1u);
  assert(result.generic_processed == 1u);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == 33u);
}

static void test_runtime_streaming_service_initializers_bind_runtime_config(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .timing = {
      .process_byte_budget = 66u,
      .fast_packet_max = 64u,
      .idle_drain_iterations = 3u,
      .service_drain_iterations = 2u,
      .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
    },
    .normal_status_build_byte_budget = 24u,
    .normal_status_build_cycle_budget = 144u,
    .streaming_process_chunk_byte_budget = 8u,
    .streaming_process_cycle_budget = 96u,
  };
  cyclo_runtime_dxl_streaming_service_t service;
  cyclo_runtime_config_t config;

  reset_fixture();
  memset(&service, 0xa5, sizeof(service));
  memset(&config, 0x5a, sizeof(config));

  cyclo_runtime_dxl_streaming_service_init(&service,
                                           &slave,
                                           &profile,
                                           hook_rx_pending_user,
                                           hook_begin_budget,
                                           hook_cycle_now_zero,
                                           hook_should_yield_after_calls,
                                           hook_streaming_observe,
                                           &hook_state);
  assert(service.slave == &slave);
  assert(service.profile == &profile);
  assert(service.rx_pending == hook_rx_pending_user);
  assert(service.begin_dxl_budget == hook_begin_budget);
  assert(service.cycle_now == hook_cycle_now_zero);
  assert(service.should_yield == hook_should_yield_after_calls);
  assert(service.observe == hook_streaming_observe);
  assert(service.user == &hook_state);

  cyclo_runtime_config_init_dxl_streaming_service(&config, &service);
  assert(config.slave == &slave);
  assert(config.process_dxl ==
         cyclo_runtime_dxl_streaming_service_process_realtime);
  assert(config.process_background_dxl ==
         cyclo_runtime_dxl_streaming_service_process_background);
  assert(config.has_pending_dxl ==
         cyclo_runtime_dxl_streaming_service_has_pending);
  assert(config.has_pending_background_dxl ==
         cyclo_runtime_dxl_streaming_service_has_pending);
  assert(config.should_yield == hook_should_yield_after_calls);
  assert(config.cycle_now == hook_cycle_now_zero);
  assert(config.user == &service);
  assert(config.process_byte_budget == 66u);
  assert(config.idle_drain_iterations == 3u);
  assert(config.service_drain_iterations == 2u);
  assert(config.normal_status_build_byte_budget == 24u);
  assert(config.normal_status_build_cycle_budget == 144u);

  cyclo_runtime_config_init_dxl_streaming_service(&config, NULL);
  assert(config.slave == NULL);
  assert(config.process_dxl == NULL);
  assert(config.user == NULL);
}

static void test_runtime_streaming_service_adapts_runtime_callbacks(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .timing = {
      .process_byte_budget = 5u,
      .fast_packet_max = 64u,
      .idle_drain_iterations = 1u,
      .service_drain_iterations = 1u,
      .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
    },
    .streaming_process_chunk_byte_budget = 0u,
    .streaming_process_cycle_budget = 0u,
  };
  cyclo_runtime_dxl_streaming_service_t service;

  reset_fixture();
  hal.set_direction = hook_set_direction;
  hal.read = hook_stream_read;
  hal.write = hook_stream_write;
  hal.available = hook_stream_available;
  hal.get_time_us = hook_time_us_zero;
  assert(dxl_slave_attach_hal(&slave, &hal));

  for (uint8_t i = 0u; i < 8u; i++) {
    hal_stream_rx[i] = i;
  }
  hal_stream_rx_len = 8u;
  hal_rx_pending_state = hal_stream_rx_len;
  dispatch_context_probe_slave = &slave;
  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_BACKGROUND;
  dxl_slave_set_dispatch_context(&slave, DXL_DISPATCH_CONTEXT_REALTIME);

  cyclo_runtime_dxl_streaming_service_init(&service,
                                           &slave,
                                           &profile,
                                           hook_rx_pending_probe_context,
                                           hook_begin_budget,
                                           NULL,
                                           NULL,
                                           hook_streaming_observe,
                                           &hook_state);

  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_REALTIME;
  assert(cyclo_runtime_dxl_streaming_service_has_pending(&service));
  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_BACKGROUND;
  assert(cyclo_runtime_dxl_streaming_service_process_background(&service) == 5u);
  assert(dispatch_context_probe_count != 0u);
  assert(dispatch_context_probe_seen == DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(dxl_slave_get_dispatch_context(&slave) ==
         DXL_DISPATCH_CONTEXT_REALTIME);
  assert(streaming_observe_count == 1u);
  assert(streaming_observe_context == DXL_DISPATCH_CONTEXT_BACKGROUND);
  assert(streaming_observe_processed == 5u);
  assert(streaming_observe_pending_before == 8u);
  assert(streaming_observe_pending_after == 3u);
  assert(streaming_observe_user == &hook_state);
  assert(hook_state.budget_count == 1u);
  assert(hook_state.last_budget == 5u);
  dispatch_context_probe_expected = DXL_DISPATCH_CONTEXT_REALTIME;
  assert(cyclo_runtime_dxl_streaming_service_has_pending(&service));

  assert(cyclo_runtime_dxl_streaming_service_process_realtime(&service) == 3u);
  assert(!cyclo_runtime_dxl_streaming_service_has_pending(&service));
  assert(streaming_observe_count == 2u);
  assert(streaming_observe_context == DXL_DISPATCH_CONTEXT_REALTIME);
  assert(streaming_observe_processed == 3u);
}

static void test_runtime_dxl_stack_config_init_binds_callbacks(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
  };
  cyclo_runtime_dxl_streaming_service_t service;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t slow_service;
  cyclo_deferred_notify_t notify;
  cyclo_runtime_dxl_stack_config_t config;

  reset_fixture();
  memset(&config, 0xa5, sizeof(config));

  cyclo_runtime_dxl_stack_config_init(&config,
                                      &service,
                                      &runtime,
                                      &slow_service,
                                      &slave,
                                      &profile,
                                      hook_rx_pending_user,
                                      hook_begin_budget,
                                      hook_cycle_now_zero,
                                      hook_should_yield_after_calls,
                                      hook_streaming_observe,
                                      hook_observe_background_cycles,
                                      &notify,
                                      hook_control_write,
                                      &device,
                                      &hook_state);

  assert(config.streaming_service == &service);
  assert(config.runtime == &runtime);
  assert(config.slow_service == &slow_service);
  assert(config.slave == &slave);
  assert(config.profile == &profile);
  assert(config.rx_pending == hook_rx_pending_user);
  assert(config.begin_dxl_budget == hook_begin_budget);
  assert(config.cycle_now == hook_cycle_now_zero);
  assert(config.should_yield == hook_should_yield_after_calls);
  assert(config.observe_streaming == hook_streaming_observe);
  assert(config.observe_background_cycles == hook_observe_background_cycles);
  assert(config.deferred_notify == &notify);
  assert(config.notify == hook_control_write);
  assert(config.device == &device);
  assert(config.user == &hook_state);
}

static void test_runtime_dxl_stack_init_binds_runtime_stack(void)
{
  const cyclo_dxl_runtime_profile_t profile = {
    .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
    .timing = {
      .process_byte_budget = 66u,
      .fast_packet_max = 64u,
      .idle_drain_iterations = 3u,
      .service_drain_iterations = 2u,
      .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
    },
    .normal_status_build_byte_budget = 24u,
    .normal_status_build_cycle_budget = 144u,
    .streaming_process_chunk_byte_budget = 8u,
    .streaming_process_cycle_budget = 96u,
  };
  cyclo_runtime_dxl_streaming_service_t service;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t slow_service;
  cyclo_deferred_notify_t notify;
  cyclo_runtime_dxl_stack_config_t config;

  reset_fixture();
  cyclo_deferred_notify_init(&notify);
  memset(&service, 0xa5, sizeof(service));
  memset(&runtime, 0xa5, sizeof(runtime));
  memset(&slow_service, 0xa5, sizeof(slow_service));
  cyclo_runtime_dxl_stack_config_init(&config,
                                      &service,
                                      &runtime,
                                      &slow_service,
                                      &slave,
                                      &profile,
                                      hook_rx_pending_user,
                                      hook_begin_budget,
                                      hook_cycle_now_zero,
                                      hook_should_yield_after_calls,
                                      hook_streaming_observe,
                                      hook_observe_background_cycles,
                                      &notify,
                                      hook_control_write,
                                      &device,
                                      &hook_state);

  assert(cyclo_runtime_dxl_stack_init(&config));
  assert(service.slave == &slave);
  assert(service.profile == &profile);
  assert(service.rx_pending == hook_rx_pending_user);
  assert(service.begin_dxl_budget == hook_begin_budget);
  assert(service.cycle_now == hook_cycle_now_zero);
  assert(service.should_yield == hook_should_yield_after_calls);
  assert(service.observe == hook_streaming_observe);
  assert(service.user == &hook_state);

  assert(runtime.initialized == 1u);
  assert(runtime.cfg.slave == &slave);
  assert(runtime.cfg.process_dxl ==
         cyclo_runtime_dxl_streaming_service_process_realtime);
  assert(runtime.cfg.process_background_dxl ==
         cyclo_runtime_dxl_streaming_service_process_background);
  assert(runtime.cfg.has_pending_dxl ==
         cyclo_runtime_dxl_streaming_service_has_pending);
  assert(runtime.cfg.has_pending_background_dxl ==
         cyclo_runtime_dxl_streaming_service_has_pending);
  assert(runtime.cfg.should_yield == hook_should_yield_after_calls);
  assert(runtime.cfg.cycle_now == hook_cycle_now_zero);
  assert(runtime.cfg.observe_background_cycles ==
         hook_observe_background_cycles);
  assert(runtime.cfg.user == &service);
  assert(runtime.cfg.process_byte_budget == 66u);
  assert(runtime.cfg.idle_drain_iterations == 3u);
  assert(runtime.cfg.service_drain_iterations == 2u);
  assert(runtime.cfg.normal_status_build_byte_budget == 24u);
  assert(runtime.cfg.normal_status_build_cycle_budget == 144u);

  assert(slow_service.runtime == &runtime);
  assert(slow_service.deferred_notify == &notify);
  assert(slow_service.notify == hook_control_write);
  assert(slow_service.device == &device);
  assert(slow_service.should_yield == hook_should_yield_after_calls);
  assert(slow_service.user == &hook_state);
}

static void test_runtime_dxl_stack_init_rejects_invalid_config(void)
{
  cyclo_runtime_dxl_streaming_service_t service;
  cyclo_runtime_t runtime;
  cyclo_runtime_slow_service_config_t slow_service;
  cyclo_runtime_dxl_stack_config_t config;

  reset_fixture();
  memset(&service, 0xa5, sizeof(service));
  memset(&runtime, 0x5a, sizeof(runtime));
  memset(&slow_service, 0xc3, sizeof(slow_service));
  memset(&config, 0, sizeof(config));
  config.streaming_service = &service;
  config.runtime = &runtime;
  config.slow_service = &slow_service;
  config.slave = &slave;

  assert(!cyclo_runtime_dxl_stack_init(NULL));
  assert(!cyclo_runtime_dxl_stack_init(&config));
  assert(((const uint8_t *)&service)[0] == 0xa5u);
  assert(((const uint8_t *)&runtime)[0] == 0x5au);
  assert(((const uint8_t *)&slow_service)[0] == 0xc3u);
}

static void test_boot_policy_guards_requests(void)
{
  cyclo_boot_policy_t policy;

  reset_fixture();
  memset(&policy, 0, sizeof(policy));
  policy.guard_us = 4321u;
  policy.delay_us = hook_delay_us;
  policy.request_reboot = hook_reboot;
  policy.request_bootloader = hook_bootloader;
  policy.user = &hook_state;

  cyclo_boot_policy_request_reboot(&policy);
  assert(hook_state.delayed_us == 4321u);
  assert(hook_state.reboot_count == 1u);

  cyclo_boot_policy_request_bootloader(&policy);
  assert(hook_state.bootloader_count == 1u);
}

static void test_persist_sanitizes_common_fields(void)
{
  cyclo_persist_dxl_fields_t fields = { 253u, 99u, 255u, 3u };
  const cyclo_persist_dxl_fields_t defaults = { 1u, 2u, 0u, 2u };
  cyclo_persist_limits_t limits;

  cyclo_persist_default_limits(&limits);
  cyclo_persist_sanitize_dxl_fields(&fields, &defaults, &limits);
  assert(fields.id == defaults.id);
  assert(fields.baud_rate == defaults.baud_rate);
  assert(fields.return_delay == defaults.return_delay);
  assert(fields.status_return_level == defaults.status_return_level);
}

static void test_persist_uses_board_baud_sanitizer(void)
{
  cyclo_persist_dxl_fields_t fields = { 1u, 7u, 0u, 2u };
  const cyclo_persist_dxl_fields_t defaults = { 1u, 8u, 0u, 2u };
  cyclo_persist_limits_t limits;

  cyclo_persist_default_limits(&limits);
  limits.sanitize_baud_rate = hook_sanitize_baud;

  cyclo_persist_sanitize_dxl_fields(&fields, &defaults, &limits);
  assert(fields.baud_rate == 8u);

  fields.baud_rate = 3u;
  cyclo_persist_sanitize_dxl_fields(&fields, &defaults, &limits);
  assert(fields.baud_rate == 3u);
}

static void test_diag_totals(void)
{
  cyclo_diag_snapshot_t diag;

  memset(&diag, 0xff, sizeof(diag));
  cyclo_diag_clear(&diag);
  assert(cyclo_diag_uart_error_total(&diag) == 0u);
  assert(cyclo_diag_dxl_error_total(&diag) == 0u);

  diag.uart_rx_error_count = 1u;
  diag.uart_tx_error_count = 2u;
  diag.uart_ore_count = 3u;
  diag.uart_fe_count = 4u;
  diag.uart_ne_count = 5u;
  diag.uart_tx_timeout_count = 6u;
  diag.uart_tx_stall_recovery_count = 7u;
  diag.uart_rx_muted_recovery_count = 8u;
  diag.uart_rx_reack_timeout_count = 9u;
  diag.dxl_rx_error_count = 7u;
  diag.fast_validation_error_count = 8u;
  assert(cyclo_diag_uart_error_total(&diag) == 45u);
  assert(cyclo_diag_dxl_error_total(&diag) == 15u);
}

static void test_diag_collects_dxl_slave_counters(void)
{
  cyclo_diag_snapshot_t diag;

  reset_fixture();
  cyclo_diag_clear(&diag);
  slave.rx_packet_count = 11u;
  slave.tx_packet_count = 12u;
  slave.rx_error_count = 2u;
  slave.fast_deferred_wait_count = 3u;
  slave.fast_snoop_byte_count = 4u;
  slave.fast_deferred_send_count = 5u;
  slave.fast_tail_drain_byte_count = 6u;
  slave.fast_tail_drain_incomplete_count = 7u;
  slave.fast_chain_validation_error_count = 8u;
  slave.fast_residue_timeout_count = 9u;

  cyclo_diag_collect_dxl_slave(&diag, &slave);
  assert(diag.dxl_rx_packet_count == 11u);
  assert(diag.dxl_tx_packet_count == 12u);
  assert(diag.dxl_rx_error_count == 2u);
  assert(diag.fast_deferred_wait_count == 3u);
  assert(diag.fast_snoop_byte_count == 4u);
  assert(diag.fast_deferred_send_count == 5u);
  assert(diag.fast_tail_drain_byte_count == 6u);
  assert(diag.fast_tail_drain_incomplete_count == 7u);
  assert(diag.fast_validation_error_count == 8u);
  assert(diag.fast_residue_timeout_count == 9u);
  assert(cyclo_diag_dxl_error_total(&diag) == 19u);
}

static void test_diag_collects_uart_dma_fields(void)
{
  cyclo_diag_snapshot_t diag;
  cyclo_diag_uart_dma_snapshot_t uart;

  memset(&diag, 0, sizeof(diag));
  memset(&uart, 0, sizeof(uart));
  uart.rx_error_count = 1u;
  uart.tx_error_count = 2u;
  uart.overrun_error_count = 3u;
  uart.framing_error_count = 4u;
  uart.noise_error_count = 5u;
  uart.tx_timeout_count = 6u;
  uart.tx_stall_recovery_count = 7u;
  uart.rx_muted_recovery_count = 8u;
  uart.rx_reack_timeout_count = 9u;
  uart.last_rx_idle_cycle = 100u;
  uart.last_tx_start_cycle = 200u;
  uart.last_tx_dma_enable_cycle = 250u;
  uart.last_tx_complete_cycle = 300u;
  uart.last_tx_start_idle_delta_cycles = 101u;
  uart.last_tx_dma_enable_idle_delta_cycles = 151u;
  uart.last_tx_dma_setup_cycles = 50u;
  uart.last_tx_dma_transfer_cycles = 50u;
  uart.tx_start_idle_delta_count = 11u;
  uart.tx_start_idle_delta_min_cycles = 80u;
  uart.tx_start_idle_delta_max_cycles = 170u;
  uart.tx_dma_enable_idle_delta_count = 10u;
  uart.tx_dma_enable_idle_delta_min_cycles = 90u;
  uart.tx_dma_enable_idle_delta_max_cycles = 180u;
  uart.last_tx_length = 42u;

  cyclo_diag_collect_uart_dma(&diag, &uart);
  assert(diag.uart_rx_error_count == 1u);
  assert(diag.uart_tx_error_count == 2u);
  assert(diag.uart_ore_count == 3u);
  assert(diag.uart_fe_count == 4u);
  assert(diag.uart_ne_count == 5u);
  assert(diag.uart_tx_timeout_count == 6u);
  assert(diag.uart_tx_stall_recovery_count == 7u);
  assert(diag.uart_rx_muted_recovery_count == 8u);
  assert(diag.uart_rx_reack_timeout_count == 9u);
  assert(diag.last_rx_cycle == 100u);
  assert(diag.last_tx_start_cycle == 200u);
  assert(diag.last_tx_dma_enable_cycle == 250u);
  assert(diag.last_tx_complete_cycle == 300u);
  assert(diag.last_tx_start_idle_delta_cycles == 101u);
  assert(diag.last_tx_dma_enable_idle_delta_cycles == 151u);
  assert(diag.last_tx_dma_setup_cycles == 50u);
  assert(diag.last_tx_dma_transfer_cycles == 50u);
  assert(diag.tx_start_idle_delta_count == 11u);
  assert(diag.tx_start_idle_delta_min_cycles == 80u);
  assert(diag.tx_start_idle_delta_max_cycles == 170u);
  assert(diag.tx_dma_enable_idle_delta_count == 10u);
  assert(diag.tx_dma_enable_idle_delta_min_cycles == 90u);
  assert(diag.tx_dma_enable_idle_delta_max_cycles == 180u);
  assert(diag.last_tx_length == 42u);
  assert(cyclo_diag_uart_error_total(&diag) == 45u);
}

static void test_diag_writes_mapped_timing_fields(void)
{
  cyclo_diag_snapshot_t diag;
  const cyclo_diag_timing_ct_map_t map = CYCLO_DIAG_TIMING_CT_MAP(
      20u,
      24u,
      28u,
      32u,
      36u,
      40u,
      44u,
      48u,
      52u,
      56u,
      60u,
      64u,
      68u,
      72u,
      76u);

  reset_fixture();
  memset(&diag, 0, sizeof(diag));
  diag.last_rx_cycle = 11u;
  diag.last_tx_start_cycle = 22u;
  diag.last_tx_dma_enable_cycle = 33u;
  diag.last_tx_complete_cycle = 44u;
  diag.last_tx_start_idle_delta_cycles = 55u;
  diag.last_tx_dma_enable_idle_delta_cycles = 66u;
  diag.last_tx_dma_setup_cycles = 77u;
  diag.last_tx_dma_transfer_cycles = 88u;
  diag.tx_start_idle_delta_count = 90u;
  diag.tx_start_idle_delta_min_cycles = 91u;
  diag.tx_start_idle_delta_max_cycles = 92u;
  diag.tx_dma_enable_idle_delta_count = 99u;
  diag.tx_dma_enable_idle_delta_min_cycles = 111u;
  diag.tx_dma_enable_idle_delta_max_cycles = 222u;
  diag.last_tx_length = 12u;

  cyclo_diag_write_timing_ct(&ct, &map, &diag);
  assert(dxl_ct_read32(&ct, 20u) == 11u);
  assert(dxl_ct_read32(&ct, 24u) == 22u);
  assert(dxl_ct_read32(&ct, 28u) == 33u);
  assert(dxl_ct_read32(&ct, 32u) == 44u);
  assert(dxl_ct_read32(&ct, 36u) == 12u);
  assert(dxl_ct_read32(&ct, 40u) == 55u);
  assert(dxl_ct_read32(&ct, 44u) == 66u);
  assert(dxl_ct_read32(&ct, 48u) == 77u);
  assert(dxl_ct_read32(&ct, 52u) == 88u);
  assert(dxl_ct_read32(&ct, 56u) == 90u);
  assert(dxl_ct_read32(&ct, 60u) == 91u);
  assert(dxl_ct_read32(&ct, 64u) == 92u);
  assert(dxl_ct_read32(&ct, 68u) == 99u);
  assert(dxl_ct_read32(&ct, 72u) == 111u);
  assert(dxl_ct_read32(&ct, 76u) == 222u);
}

static void test_diag_writes_mapped_counter_fields(void)
{
  cyclo_diag_snapshot_t diag;
  cyclo_diag_counter_ct_map_t map;

  reset_fixture();
  memset(&diag, 0, sizeof(diag));
  memset(&map, 0xff, sizeof(map));
  diag.dxl_rx_packet_count = 10u;
  diag.dxl_tx_packet_count = 11u;
  diag.dxl_rx_error_count = 12u;
  diag.fast_deferred_wait_count = 13u;
  diag.fast_snoop_byte_count = 14u;
  diag.fast_deferred_send_count = 15u;
  diag.fast_tail_drain_byte_count = 16u;
  diag.fast_tail_drain_incomplete_count = 17u;
  diag.fast_validation_error_count = 18u;
  diag.fast_residue_timeout_count = 19u;
  diag.uart_rx_error_count = 20u;
  diag.uart_tx_error_count = 21u;
  diag.uart_ore_count = 22u;
  diag.uart_fe_count = 23u;
  diag.uart_ne_count = 24u;
  diag.uart_tx_timeout_count = 25u;
  diag.uart_tx_stall_recovery_count = 26u;
  diag.uart_rx_muted_recovery_count = 27u;
  diag.uart_rx_reack_timeout_count = 28u;

  map.dxl_rx_packet_count_addr = 20u;
  map.dxl_tx_packet_count_addr = 24u;
  map.dxl_rx_error_count_addr = 28u;
  map.fast_deferred_wait_count_addr = 32u;
  map.fast_snoop_byte_count_addr = 36u;
  map.fast_deferred_send_count_addr = 40u;
  map.fast_tail_drain_byte_count_addr = 44u;
  map.fast_tail_drain_incomplete_count_addr = 48u;
  map.fast_validation_error_count_addr = 52u;
  map.fast_residue_timeout_count_addr = 56u;
  map.uart_rx_error_count_addr = 60u;
  map.uart_tx_error_count_addr = 64u;
  map.uart_ore_count_addr = 68u;
  map.uart_fe_count_addr = 72u;
  map.uart_ne_count_addr = 76u;
  map.uart_tx_timeout_count_addr = 80u;
  map.uart_tx_stall_recovery_count_addr = 84u;
  map.uart_rx_muted_recovery_count_addr = 88u;
  map.uart_rx_reack_timeout_count_addr = CYCLO_DIAG_CT_ADDR_UNUSED;

  cyclo_diag_write_counter_ct(&ct, &map, &diag);
  assert(dxl_ct_read32(&ct, 20u) == 10u);
  assert(dxl_ct_read32(&ct, 24u) == 11u);
  assert(dxl_ct_read32(&ct, 28u) == 12u);
  assert(dxl_ct_read32(&ct, 32u) == 13u);
  assert(dxl_ct_read32(&ct, 36u) == 14u);
  assert(dxl_ct_read32(&ct, 40u) == 15u);
  assert(dxl_ct_read32(&ct, 44u) == 16u);
  assert(dxl_ct_read32(&ct, 48u) == 17u);
  assert(dxl_ct_read32(&ct, 52u) == 18u);
  assert(dxl_ct_read32(&ct, 56u) == 19u);
  assert(dxl_ct_read32(&ct, 60u) == 20u);
  assert(dxl_ct_read32(&ct, 64u) == 21u);
  assert(dxl_ct_read32(&ct, 68u) == 22u);
  assert(dxl_ct_read32(&ct, 72u) == 23u);
  assert(dxl_ct_read32(&ct, 76u) == 24u);
  assert(dxl_ct_read32(&ct, 80u) == 25u);
  assert(dxl_ct_read32(&ct, 84u) == 26u);
  assert(dxl_ct_read32(&ct, 88u) == 27u);
  assert(dxl_ct_read32(&ct, 92u) == 0u);
}

static void test_diag_writes_mapped_uart_dma_fields(void)
{
  cyclo_diag_uart_dma_snapshot_t uart;
  cyclo_diag_uart_dma_ct_map_t map;

  reset_fixture();
  memset(&uart, 0, sizeof(uart));
  memset(&map, 0xff, sizeof(map));
  uart.tx_start_count = 31u;
  uart.tx_complete_count = 32u;
  uart.tx_abort_count = 33u;
  uart.tx_busy_reject_count = 34u;
  uart.tx_patch_error_count = 35u;
  uart.rx_overflow_count = 36u;
  uart.rx_dma_recovery_count = 37u;
  uart.last_tx_duration_cycles = 38u;
  uart.last_rx_idle_pending = 39u;
  uart.last_error_cycle = 40u;
  uart.last_error_flags = 41u;
  uart.last_rx_consume_length = 42u;

  map.tx_start_count_addr = 20u;
  map.tx_complete_count_addr = 24u;
  map.tx_abort_count_addr = 28u;
  map.tx_busy_reject_count_addr = 32u;
  map.tx_patch_error_count_addr = 36u;
  map.rx_overflow_count_addr = 40u;
  map.rx_dma_recovery_count_addr = 44u;
  map.last_tx_duration_cycles_addr = 48u;
  map.last_rx_idle_pending_addr = 52u;
  map.last_error_cycle_addr = 56u;
  map.last_error_flags_addr = 60u;
  map.last_rx_consume_length_addr = CYCLO_DIAG_CT_ADDR_UNUSED;

  cyclo_diag_write_uart_dma_ct(&ct, &map, &uart);
  assert(dxl_ct_read32(&ct, 20u) == 31u);
  assert(dxl_ct_read32(&ct, 24u) == 32u);
  assert(dxl_ct_read32(&ct, 28u) == 33u);
  assert(dxl_ct_read32(&ct, 32u) == 34u);
  assert(dxl_ct_read32(&ct, 36u) == 35u);
  assert(dxl_ct_read32(&ct, 40u) == 36u);
  assert(dxl_ct_read32(&ct, 44u) == 37u);
  assert(dxl_ct_read32(&ct, 48u) == 38u);
  assert(dxl_ct_read32(&ct, 52u) == 39u);
  assert(dxl_ct_read32(&ct, 56u) == 40u);
  assert(dxl_ct_read32(&ct, 60u) == 41u);
  assert(dxl_ct_read32(&ct, 64u) == 0u);
}

static void test_diag_writes_aggregate_ct_map(void)
{
  cyclo_diag_snapshot_t diag;
  cyclo_diag_uart_dma_snapshot_t uart;
  cyclo_diag_counter_ct_map_t counter_map;
  cyclo_diag_timing_ct_map_t timing_map;
  cyclo_diag_uart_dma_ct_map_t uart_dma_map;
  cyclo_diag_ct_map_t map;

  reset_fixture();
  memset(&diag, 0, sizeof(diag));
  memset(&uart, 0, sizeof(uart));
  memset(&counter_map, 0xff, sizeof(counter_map));
  memset(&timing_map, 0xff, sizeof(timing_map));
  memset(&uart_dma_map, 0xff, sizeof(uart_dma_map));

  diag.dxl_rx_packet_count = 101u;
  diag.uart_ore_count = 102u;
  diag.last_tx_start_idle_delta_cycles = 103u;
  diag.tx_start_idle_delta_max_cycles = 107u;
  diag.tx_dma_enable_idle_delta_max_cycles = 104u;
  uart.tx_start_count = 105u;
  uart.rx_dma_recovery_count = 106u;

  counter_map.dxl_rx_packet_count_addr = 20u;
  counter_map.uart_ore_count_addr = 24u;
  counter_map.uart_fe_count_addr = CYCLO_DIAG_CT_ADDR_UNUSED;
  timing_map.last_tx_start_idle_delta_cycles_addr = 28u;
  timing_map.tx_dma_enable_idle_delta_max_cycles_addr = 32u;
  timing_map.tx_start_idle_delta_max_cycles_addr = 44u;
  uart_dma_map.tx_start_count_addr = 36u;
  uart_dma_map.rx_dma_recovery_count_addr = 40u;

  map.counter = &counter_map;
  map.timing = &timing_map;
  map.uart_dma = &uart_dma_map;

  cyclo_diag_write_ct(&ct, &map, &diag, &uart);
  assert(dxl_ct_read32(&ct, 20u) == 101u);
  assert(dxl_ct_read32(&ct, 24u) == 102u);
  assert(dxl_ct_read32(&ct, 28u) == 103u);
  assert(dxl_ct_read32(&ct, 32u) == 104u);
  assert(dxl_ct_read32(&ct, 36u) == 105u);
  assert(dxl_ct_read32(&ct, 40u) == 106u);
  assert(dxl_ct_read32(&ct, 44u) == 107u);
  assert(dxl_ct_read32(&ct, 48u) == 0u);

  cyclo_diag_write_ct(&ct, NULL, &diag, &uart);
  map.timing = NULL;
  cyclo_diag_write_ct(&ct, &map, &diag, &uart);
}

static void test_deferred_notify_coalesces_ranges(void)
{
  cyclo_deferred_notify_t notify;
  uint16_t address = 0u;
  uint16_t length = 0u;

  cyclo_deferred_notify_init(&notify);
  assert(!cyclo_deferred_notify_pending(&notify));
  assert(!cyclo_deferred_notify_queue(&notify, 10u, 0u));
  assert(cyclo_deferred_notify_queue(&notify, 20u, 4u));
  assert(cyclo_deferred_notify_queue(&notify, 16u, 2u));
  assert(cyclo_deferred_notify_queue(&notify, 23u, 6u));
  assert(cyclo_deferred_notify_pending(&notify));
  assert(cyclo_deferred_notify_take(&notify, &address, &length));
  assert(address == 16u);
  assert(length == 13u);
  assert(!cyclo_deferred_notify_pending(&notify));
  assert(!cyclo_deferred_notify_take(&notify, &address, &length));
}

static void test_deferred_notify_dxl_fast_write_cb_queues_range(void)
{
  cyclo_deferred_notify_t notify;
  uint16_t address = 0u;
  uint16_t length = 0u;

  reset_fixture();
  cyclo_deferred_notify_init(&notify);
  cyclo_deferred_notify_dxl_fast_write_cb(&slave, 20u, 4u, &notify);
  cyclo_deferred_notify_dxl_fast_write_cb(NULL, 18u, 1u, &notify);
  cyclo_deferred_notify_dxl_fast_write_cb(&slave, 10u, 0u, &notify);

  assert(cyclo_deferred_notify_take(&notify, &address, &length));
  assert(address == 18u);
  assert(length == 6u);
  assert(!cyclo_deferred_notify_pending(&notify));
}

static void test_deferred_notify_ct_write_cb_queues_range(void)
{
  cyclo_deferred_notify_t notify;
  uint16_t address = 0u;
  uint16_t length = 0u;

  cyclo_deferred_notify_init(&notify);
  cyclo_deferred_notify_ct_write_cb(40u, 2u, &notify);
  cyclo_deferred_notify_ct_write_cb(38u, 1u, &notify);
  cyclo_deferred_notify_ct_write_cb(41u, 4u, &notify);

  assert(cyclo_deferred_notify_take(&notify, &address, &length));
  assert(address == 38u);
  assert(length == 7u);
  assert(!cyclo_deferred_notify_pending(&notify));
}

static void test_indirect_config_helper_sets_cache(void)
{
  cyclo_dxl_indirect_config_t indirect;

  reset_fixture();
  memset(indirect_map, 0, sizeof(indirect_map));
  indirect.address_base = CT_INDIRECT_ADDRESS_BASE;
  indirect.address_count = CT_INDIRECT_ADDRESS_COUNT;
  indirect.data_base = CT_INDIRECT_DATA_BASE;
  indirect.data_count = CT_INDIRECT_DATA_COUNT;
  indirect.map = indirect_map;
  indirect.map_count = CT_INDIRECT_DATA_COUNT;

  assert(cyclo_dxl_configure_indirect(&ct, &indirect));
  assert(ct.indirect_address_base == CT_INDIRECT_ADDRESS_BASE);
  assert(ct.indirect_address_count == CT_INDIRECT_ADDRESS_COUNT);
  assert(ct.indirect_data_base == CT_INDIRECT_DATA_BASE);
  assert(ct.indirect_data_count == CT_INDIRECT_DATA_COUNT);
  assert(ct.indirect_map == indirect_map);
  assert(ct.indirect_map_count == CT_INDIRECT_DATA_COUNT);

  /* Reject overlap without disturbing an already configured valid window. */
  indirect.data_base = CT_INDIRECT_ADDRESS_BASE + 1u;
  assert(!cyclo_dxl_configure_indirect(&ct, &indirect));
  assert(ct.indirect_data_base == CT_INDIRECT_DATA_BASE);
  indirect.data_base = CT_INDIRECT_ADDRESS_BASE + 2u * CT_INDIRECT_ADDRESS_COUNT;
  assert(cyclo_dxl_configure_indirect(&ct, &indirect)); /* Adjacent is valid. */
  indirect.data_count = CT_INDIRECT_DATA_COUNT + 1u;
  assert(!cyclo_dxl_configure_indirect(&ct, &indirect));
  assert(!cyclo_dxl_configure_indirect(NULL, &indirect));
  assert(!cyclo_dxl_configure_indirect(&ct, NULL));
}

static void test_indirect_mapping_write_rejects_transactional_targets(void)
{
  static const cyclo_dxl_protected_range_t protected_ranges[] = {
    {CT_ID, 3u},
    {CT_STATUS_RETURN_LEVEL, 1u},
  };
  uint8_t mapping[2];
  uint8_t value;

  reset_fixture();

  mapping[0] = 10u;
  mapping[1] = 0u;
  assert(cyclo_dxl_indirect_mapping_write_valid(
      &ct,
      CT_INDIRECT_ADDRESS_BASE,
      mapping,
      (uint16_t)sizeof(mapping),
      protected_ranges,
      (uint16_t)(sizeof(protected_ranges) /
                 sizeof(protected_ranges[0]))));

  mapping[0] = CT_ID;
  assert(!cyclo_dxl_indirect_mapping_write_valid(
      &ct,
      CT_INDIRECT_ADDRESS_BASE,
      mapping,
      (uint16_t)sizeof(mapping),
      protected_ranges,
      (uint16_t)(sizeof(protected_ranges) /
                 sizeof(protected_ranges[0]))));

  mapping[0] = CT_STATUS_RETURN_LEVEL;
  assert(!cyclo_dxl_indirect_mapping_write_valid(
      &ct,
      CT_INDIRECT_ADDRESS_BASE,
      mapping,
      (uint16_t)sizeof(mapping),
      protected_ranges,
      (uint16_t)(sizeof(protected_ranges) /
                 sizeof(protected_ranges[0]))));

  /*
   * Partial writes are validated against the other byte already in the table,
   * so a transient protected mapping cannot be installed one byte at a time.
   */
  ct_data[CT_INDIRECT_ADDRESS_BASE + 1u] = 0u;
  value = CT_BAUD;
  assert(!cyclo_dxl_indirect_mapping_write_valid(
      &ct,
      CT_INDIRECT_ADDRESS_BASE,
      &value,
      1u,
      protected_ranges,
      (uint16_t)(sizeof(protected_ranges) /
                 sizeof(protected_ranges[0]))));

  value = 0u;
  assert(cyclo_dxl_indirect_mapping_write_valid(
      &ct,
      CT_INDIRECT_ADDRESS_BASE,
      &value,
      1u,
      protected_ranges,
      (uint16_t)(sizeof(protected_ranges) /
                 sizeof(protected_ranges[0]))));

  value = 0x5au;
  assert(cyclo_dxl_indirect_mapping_write_valid(
      &ct, 20u, &value, 1u, protected_ranges, 2u));
  assert(!cyclo_dxl_indirect_mapping_write_valid(
      NULL, 20u, &value, 1u, protected_ranges, 2u));
  assert(!cyclo_dxl_indirect_mapping_write_valid(
      &ct, 20u, NULL, 1u, protected_ranges, 2u));
}

static void test_ct_memory_read_cb_refreshes_dynamic_and_indirect(void)
{
  cyclo_ct_memory_read_context_t read_context;
  cyclo_dynamic_ct_region_t regions[1];
  uint8_t data[2] = {0u, 0u};

  reset_fixture();
  ct_data[20u] = 0x42u;
  ct_data[21u] = 0x24u;
  ct_data[CT_INDIRECT_ADDRESS_BASE] = 20u;
  ct_data[CT_INDIRECT_ADDRESS_BASE + 1u] = 0u;
  ct_data[CT_INDIRECT_ADDRESS_BASE + 2u] = 21u;
  ct_data[CT_INDIRECT_ADDRESS_BASE + 3u] = 0u;
  dxl_ct_rebuild_indirect_map(&ct);

  regions[0].address = CT_INDIRECT_DATA_BASE;
  regions[0].length = 2u;
  regions[0].refresh = hook_service_slice;
  regions[0].user = &hook_state;
  cyclo_ct_memory_read_context_init(&read_context, &ct, regions, 1u);

  assert(cyclo_ct_memory_read_cb(CT_INDIRECT_DATA_BASE,
                                 data,
                                 2u,
                                 &read_context) == 2);
  assert(data[0] == 0x42u);
  assert(data[1] == 0x24u);
  assert(ct_data[CT_INDIRECT_DATA_BASE] == 0x42u);
  assert(ct_data[CT_INDIRECT_DATA_BASE + 1u] == 0x24u);
  assert(hook_state.service_count == 1u);

  assert(cyclo_ct_memory_read_cb(CT_INDIRECT_DATA_BASE, data, 2u, NULL) == -1);
}

static void test_profile_ring_wraps(void)
{
  volatile cyclo_profile_entry_t entries[2];
  volatile uint32_t head = 99u;
  volatile uint32_t wraps = 99u;
  cyclo_profile_ring_t ring;

  profile_now_value = 0u;
  memset((void *)entries, 0, sizeof(entries));
  assert(cyclo_profile_ring_init(&ring,
                                 entries,
                                 2u,
                                 &head,
                                 &wraps,
                                 hook_profile_now,
                                 NULL));
  assert(head == 0u);
  assert(wraps == 0u);
  cyclo_profile_ring_mark(&ring, 10u, 20u, 30u);
  cyclo_profile_ring_mark(&ring, 11u, 21u, 31u);
  cyclo_profile_ring_mark(&ring, 12u, 22u, 32u);
  assert(head == 3u);
  assert(wraps == 1u);
  assert(entries[0].event == 12u);
  assert(entries[0].value == 22u);
  assert(entries[0].aux == 32u);
  assert(entries[1].event == 11u);
  assert(entries[1].cycle == 2u);
}

static void test_dynamic_ct_refreshes_overlapping_regions(void)
{
  cyclo_dynamic_ct_region_t regions[2];

  memset(&hook_state, 0, sizeof(hook_state));
  regions[0].address = 20u;
  regions[0].length = 4u;
  regions[0].refresh = hook_service_slice;
  regions[0].user = &hook_state;
  regions[1].address = 40u;
  regions[1].length = 8u;
  regions[1].refresh = hook_service_slice;
  regions[1].user = &hook_state;

  assert(cyclo_ct_range_overlaps(22u, 1u, 20u, 4u));
  assert(!cyclo_ct_range_overlaps(24u, 1u, 20u, 4u));
  cyclo_dynamic_ct_refresh_overlaps(regions, 2u, 21u, 20u);
  assert(hook_state.service_count == 1u);
}

static void test_dynamic_ct_refresh_observer_uses_context(void)
{
  cyclo_dynamic_ct_refresh_context_t context;
  cyclo_dynamic_ct_region_t regions[1];

  memset(&hook_state, 0, sizeof(hook_state));
  regions[0].address = 30u;
  regions[0].length = 4u;
  regions[0].refresh = hook_service_slice;
  regions[0].user = &hook_state;
  cyclo_dynamic_ct_refresh_context_init(&context, regions, 1u);

  cyclo_dynamic_ct_refresh_observer_cb(10u, 2u, &context);
  assert(hook_state.service_count == 0u);
  cyclo_dynamic_ct_refresh_observer_cb(32u, 1u, &context);
  assert(hook_state.service_count == 1u);
  cyclo_dynamic_ct_refresh_observer_cb(32u, 1u, NULL);
  assert(hook_state.service_count == 1u);

  cyclo_dynamic_ct_refresh_context_init(NULL, regions, 1u);
}

static void test_project_descriptor_validation(void)
{
  cyclo_project_descriptor_t descriptor = {
    .name = "template_stm32_dxl",
    .model_number = 1234u,
    .firmware_version = 1u,
    .default_id = 1u,
    .default_baud_rate = 2u,
    .control_table_size = 128u,
  };

  assert(cyclo_project_validate_descriptor(&descriptor) == 1);
  descriptor.default_id = 253u;
  assert(cyclo_project_validate_descriptor(&descriptor) == 0);
}

static void test_status_led_common_policy(void)
{
  cyclo_status_led_t led;
  cyclo_status_led_config_t config;

  cyclo_status_led_config_defaults(&config);
  assert(config.boot_on_ms == 3000u);
  assert(cyclo_status_led_init(&led, &config));

  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_AUTO,
                                  CYCLO_STATUS_LED_OK,
                                  100u) == 1u);
  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_AUTO,
                                  CYCLO_STATUS_LED_OK,
                                  3000u) == 0u);
  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_AUTO,
                                  CYCLO_STATUS_LED_CAL_REQUIRED,
                                  3000u) == 1u);
  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_AUTO,
                                  CYCLO_STATUS_LED_CAL_REQUIRED,
                                  3500u) == 0u);
  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_ON,
                                  CYCLO_STATUS_LED_OK,
                                  5000u) == 1u);
  assert(cyclo_status_led_compute(&led,
                                  CYCLO_LED_MODE_OFF,
                                  CYCLO_STATUS_LED_SENSOR_ERROR,
                                  5000u) == 0u);
}

static uint32_t hook_service_event_lock(void *user)
{
  uint32_t *state = (uint32_t *)user;
  service_event_lock_count++;
  return *state;
}

static void hook_service_event_unlock(uint32_t state, void *user)
{
  uint32_t *stored = (uint32_t *)user;
  service_event_unlock_count++;
  *stored = state;
}

static void test_service_event_guard_init_binds_callbacks(void)
{
  cyclo_service_event_guard_t guard;
  uint32_t guard_state = 7u;

  memset(&guard, 0xa5, sizeof(guard));
  cyclo_service_event_guard_init(&guard,
                                 hook_service_event_lock,
                                 hook_service_event_unlock,
                                 &guard_state);

  assert(guard.lock == hook_service_event_lock);
  assert(guard.unlock == hook_service_event_unlock);
  assert(guard.user == &guard_state);
}

static void test_service_event_signals_takes_and_tracks_intervals(void)
{
  cyclo_service_event_t event;
  cyclo_service_event_snapshot_t snapshot;
  cyclo_service_event_guard_t guard;
  uint32_t guard_state = 7u;
  uint32_t last_cycle = 0u;
  bool last_cycle_valid = false;

  service_event_lock_count = 0u;
  service_event_unlock_count = 0u;
  cyclo_service_event_guard_init(&guard,
                                 hook_service_event_lock,
                                 hook_service_event_unlock,
                                 &guard_state);

  cyclo_service_event_init(&event);
  cyclo_service_event_note_signal(&event, 50u);
  cyclo_service_event_signal(&event, 100u);
  cyclo_service_event_signal(&event, 225u);
  cyclo_service_event_signal(&event, 325u);

  assert(cyclo_service_event_pending(&event) == 3u);
  assert(cyclo_service_event_signal_count(&event) == 4u);
  cyclo_service_event_snapshot_guarded(&event, &snapshot, &guard);
  assert(snapshot.last_signal_cycle == 325u);
  assert(snapshot.last_interval_cycles == 100u);
  assert(snapshot.min_interval_cycles == 50u);
  assert(snapshot.max_interval_cycles == 125u);
  assert(service_event_lock_count == 1u);
  assert(service_event_unlock_count == 1u);

  assert(cyclo_service_event_take_pending_ex(
             &event, &last_cycle, &last_cycle_valid, &guard) == 3u);
  assert(last_cycle == 325u);
  assert(last_cycle_valid);
  assert(cyclo_service_event_pending(&event) == 0u);
  assert(service_event_lock_count == 2u);
  assert(service_event_unlock_count == 2u);
  assert(guard_state == 7u);

  cyclo_service_event_reset(&event, &guard);
  cyclo_service_event_snapshot(&event, &snapshot);
  assert(snapshot.signal_count == 0u);
  assert(snapshot.max_interval_cycles == 0u);
  assert(service_event_lock_count == 3u);
  assert(service_event_unlock_count == 3u);
}

static void test_service_event_watchdog_due_tracks_age(void)
{
  cyclo_service_event_t event;
  cyclo_service_event_guard_t guard;
  uint32_t guard_state = 7u;
  uint32_t age_us = 123u;

  service_event_lock_count = 0u;
  service_event_unlock_count = 0u;
  cyclo_service_event_guard_init(&guard,
                                 hook_service_event_lock,
                                 hook_service_event_unlock,
                                 &guard_state);

  cyclo_service_event_init(&event);
  assert(cyclo_service_event_watchdog_due(&event,
                                          &guard,
                                          1000u,
                                          10u,
                                          25u,
                                          &age_us));
  assert(age_us == UINT32_MAX);
  assert(service_event_lock_count == 1u);
  assert(service_event_unlock_count == 1u);

  cyclo_service_event_note_signal(&event, 1000u);
  assert(!cyclo_service_event_watchdog_due(&event,
                                           &guard,
                                           1240u,
                                           10u,
                                           25u,
                                           &age_us));
  assert(age_us == 24u);

  assert(cyclo_service_event_watchdog_due(&event,
                                          &guard,
                                          1250u,
                                          10u,
                                          25u,
                                          &age_us));
  assert(age_us == 25u);

  /*
   * Model an IRQ that publishes a newer event after the caller sampled
   * now_cycles but before watchdog_due() takes its guarded snapshot.
   * This ordering must not underflow into a false timeout.
   */
  cyclo_service_event_note_signal(&event, 1300u);
  assert(!cyclo_service_event_watchdog_due(&event,
                                           &guard,
                                           1290u,
                                           10u,
                                           25u,
                                           &age_us));
  assert(age_us == 0u);

  age_us = 777u;
  assert(!cyclo_service_event_watchdog_due(&event,
                                           &guard,
                                           1500u,
                                           0u,
                                           25u,
                                           &age_us));
  assert(age_us == 777u);
  assert(service_event_lock_count == 5u);
  assert(service_event_unlock_count == 5u);
  assert(guard_state == 7u);
}

static void test_service_event_accepts_cycle_zero_after_wrap(void)
{
  cyclo_service_event_t event;
  cyclo_service_event_snapshot_t snapshot;
  uint32_t last_cycle = UINT32_MAX;
  uint32_t age_us = UINT32_MAX;
  bool last_cycle_valid = false;

  cyclo_service_event_init(&event);
  cyclo_service_event_signal(&event, UINT32_MAX - 9u);
  cyclo_service_event_signal(&event, 0u);
  cyclo_service_event_snapshot(&event, &snapshot);

  assert(snapshot.signal_count == 2u);
  assert(snapshot.pending_count == 2u);
  assert(snapshot.last_signal_cycle == 0u);
  assert(snapshot.last_interval_cycles == 10u);
  assert(snapshot.min_interval_cycles == 10u);
  assert(snapshot.max_interval_cycles == 10u);
  assert(!cyclo_service_event_watchdog_due(&event,
                                           NULL,
                                           20u,
                                           10u,
                                           3u,
                                           &age_us));
  assert(age_us == 2u);
  assert(cyclo_service_event_take_pending_ex(
             &event, &last_cycle, &last_cycle_valid, NULL) == 2u);
  assert(last_cycle == 0u);
  assert(last_cycle_valid);

  /*
   * A wrapped zero must remain a valid prior timestamp for the next signal,
   * rather than reverting to the old "zero means missing" sentinel.
   */
  cyclo_service_event_signal(&event, 100u);
  cyclo_service_event_snapshot(&event, &snapshot);
  assert(snapshot.signal_count == 3u);
  assert(snapshot.pending_count == 1u);
  assert(snapshot.last_signal_cycle == 100u);
  assert(snapshot.last_interval_cycles == 100u);
  assert(snapshot.min_interval_cycles == 10u);
  assert(snapshot.max_interval_cycles == 100u);
}

static void test_service_event_explicit_no_timestamp_paths(void)
{
  cyclo_service_event_t event;
  cyclo_service_event_snapshot_t snapshot;
  uint32_t last_cycle = UINT32_MAX;
  bool last_cycle_valid = true;

  cyclo_service_event_init(&event);
  cyclo_service_event_note_signal_no_timestamp(&event);
  cyclo_service_event_signal_no_timestamp(&event);
  cyclo_service_event_snapshot(&event, &snapshot);

  assert(snapshot.signal_count == 2u);
  assert(snapshot.pending_count == 1u);
  assert(snapshot.last_signal_cycle == 0u);
  assert(snapshot.last_interval_cycles == 0u);
  assert(snapshot.min_interval_cycles == 0u);
  assert(snapshot.max_interval_cycles == 0u);
  assert(!snapshot.last_signal_cycle_valid);
  assert(cyclo_service_event_take_pending_ex(
             &event, &last_cycle, &last_cycle_valid, NULL) == 1u);
  assert(last_cycle == 0u);
  assert(!last_cycle_valid);
}

int main(void)
{
  test_device_config_init_binds_common_fields();
  test_defaults_are_applied();
  test_dxl_baud_policy();
  test_fast_realtime_dispatch_policy_allows_fast_work_only();
  test_invalid_config_is_rejected();
  test_persistence_ownership_must_be_explicit();
  test_deferred_persistence_requires_time_source();
  test_write_notification_applies_common_fields();
  test_write_notification_callback_applies_common_fields();
  test_write_notification_waits_for_tx_idle();
  test_deferred_persist_waits_for_bus_idle();
  test_request_persist_uses_same_deferred_idle_policy();
  test_deferred_persist_records_late_first_service();
  test_deferred_persist_deadline_handles_uint32_wraparound();
  test_deferred_persist_forces_commit_at_deadline();
  test_immediate_persist_failure_is_latched_until_new_request();
  test_baud_apply_failure_is_latched_after_durable_commit();
  test_baud_failure_does_not_half_apply_id();
  test_status_return_level_can_be_absent();
  test_prepare_read_view_refreshes_dynamic_ct();
  test_prepare_unstuffed_fast_read_view_marks_no_stuffing();
  test_prepare_indirect_fast_read_view_refreshes_source_range();
  test_prepare_indirect_unstuffed_fast_read_view_refreshes_source_range();
  test_read_view_chain_prefers_primary_provider();
  test_read_view_chain_init_binds_callbacks();
  test_attach_read_view_chain_binds_slave_callbacks();
  test_slave_setup_configures_common_runtime_policy();
  test_slave_setup_rejects_invalid_hal_before_mutation();
  test_read_view_chain_falls_back_to_indirect_device_view();
  test_prepare_fast_read_view_marks_background_capture_stable();
  test_prepare_fast_read_view_keeps_realtime_view_unheld();
  test_prepare_indirect_fast_read_view_marks_background_capture_stable();
  test_snapshot_writer_writes_little_endian_and_checks_bounds();
  test_snapshot_copy_segments_to_ct_checks_bounds();
  test_snapshot_publish_segments_to_ct_respects_bank_and_gate();
  test_snapshot_gather_indirect_prefers_snapshot_segments();
  test_snapshot_gather_indirect_copies_contiguous_source_runs();
  test_snapshot_gather_range_prefers_segments_and_falls_back_to_ct();
  test_snapshot_prepare_direct_fast_read_view_uses_scratch_payload();
  test_snapshot_prepare_direct_fast_read_view_uses_single_segment_view();
  test_snapshot_prepare_indirect_unstuffed_fast_read_view_uses_scratch_payload();
  test_snapshot_prepare_indirect_fast_read_view_keeps_stuffing_check();
  test_snapshot_fast_view_config_init_clears_and_binds_fields();
  test_snapshot_dxl_read_view_provider_context_routes_view(false);
  test_snapshot_dxl_read_view_provider_context_routes_view(true);
  test_snapshot_dxl_struct_read_view_provider_binds_layout();
  test_fast_snapshot_read_releases_bank_and_publish_gate();
  test_snapshot_dxl_capture_lifecycle_wraps_view_release();
  test_snapshot_struct_segment_provider_uses_layout_offsets();
  test_snapshot_bank_rotates_and_blocks_publish_while_held();
  test_ct_publish_gate_blocks_and_tracks_publish();
  test_snapshot_acquire_direct_view_holds_active_bank();
  test_snapshot_readers_pin_only_their_own_generation();
  test_snapshot_acquire_direct_view_releases_on_miss();
  test_snapshot_acquire_indirect_view_uses_contiguous_snapshot_source();
  test_snapshot_acquire_indirect_view_rejects_sparse_map();
  test_snapshot_prepare_direct_banked_fast_read_view_uses_stable_view();
  test_snapshot_prepare_direct_banked_fast_read_view_uses_scratch();
  test_snapshot_prepare_indirect_banked_fast_read_view_uses_stable_view();
  test_snapshot_prepare_indirect_banked_fast_read_view_uses_scratch();
  test_snapshot_prepare_direct_dxl_banked_view_keeps_stable_bank_view();
  test_snapshot_prepare_direct_dxl_banked_view_uses_capture_scratch_in_background();
  test_chunked_read_preserves_lookup_at_overlaps_and_seeks();
  test_snapshot_prepare_direct_dxl_banked_view_uses_normal_scratch_in_realtime();
  test_snapshot_prepare_indirect_dxl_banked_view_uses_capture_scratch_in_background();
  test_snapshot_prepare_dxl_banked_view_routes_direct_and_indirect();
  test_guarded_actions_delay_before_request();
  test_guarded_actions_refuse_unresolved_persistence();
  test_reconcile_clears_superseded_persistence_and_apply_work();
  test_external_persistence_can_reconcile_verified_state();
  test_pending_control_work_tracks_post_write_apply_lifecycle();
  test_terminal_control_failures_are_not_runnable_work();
  test_volatile_persistence_cannot_claim_reconciliation();
  test_runtime_defaults_and_service_slice();
  test_runtime_custom_processor_and_drain();
  test_runtime_profiled_drain_helpers_use_configured_counts();
  test_runtime_sets_normal_status_build_budget();
  test_runtime_background_processes_rx_with_yield_guard();
  test_runtime_background_prioritizes_deferred_instruction();
  test_runtime_background_snoops_rx_while_deferred_status_builds();
  test_runtime_background_status_build_uses_cycle_budget();
  test_runtime_has_dxl_response_work_reflects_pending_status();
  test_runtime_background_runs_side_effect_only_after_tx_complete();
  test_runtime_has_dxl_realtime_work_combines_irq_rx_and_response();
  test_runtime_response_work_never_dispatches_new_rx();
  test_runtime_response_work_snoops_owned_fast_prefix_only();
  test_deferred_response_streaming_advances_timed_tx_without_side_effect();
  test_timed_response_consumes_owned_status_but_preserves_later_ping();
  test_deferred_response_streaming_leaves_non_status_request_buffered();
  test_normal_snoop_timeout_preserves_later_ping_across_clock_wrap();
  test_normal_snoop_corrupt_predecessor_times_out_and_preserves_ping();
  test_normal_snoop_timeout_does_not_expire_during_local_status_build();
  test_runtime_committed_control_bypasses_continuous_new_rx();
  test_runtime_committed_control_preserves_prior_device_order();
  test_runtime_slow_service_sequences_background_notify_and_device();
  test_runtime_slow_service_yields_before_side_effects();
  test_runtime_slow_service_preserves_post_notify_defer();
  test_runtime_slow_service_commits_before_applying_id_under_continuous_background();
  test_runtime_slow_service_config_init_binds_callbacks();
  test_runtime_realtime_loop_prioritizes_response_slice();
  test_runtime_realtime_loop_idle_rx_can_start_response_slice();
  test_runtime_realtime_loop_safe_tail_services_recurring_realtime_work();
  test_runtime_realtime_loop_safe_tail_never_services_while_realtime_ready();
  test_runtime_realtime_loop_safe_tail_waits_for_response_and_dxl_safety();
  test_runtime_realtime_loop_slow_service_yields_to_ready_work();
  test_runtime_realtime_loop_config_init_binds_callbacks();
  test_runtime_realtime_drain_limited_stops_when_no_work();
  test_runtime_realtime_drain_limited_stops_after_one_when_requested();
  test_runtime_realtime_drain_limited_handles_run_false();
  test_runtime_realtime_work_service_init_binds_callbacks();
  test_runtime_realtime_stack_config_init_binds_callbacks();
  test_runtime_realtime_stack_init_binds_work_and_loop();
  test_runtime_realtime_stack_init_rejects_invalid_config();
  test_runtime_realtime_work_service_uses_normal_budget();
  test_runtime_realtime_work_service_uses_preempt_budget();
  test_dxl_timing_profile_applies_to_configs();
  test_dxl_runtime_profile_applies_timing_to_configs();
  test_diag_timing_window_tracks_resettable_measurements();
  test_diag_profile_metadata_writes_mapped_ct_fields();
  test_runtime_fast_guard_idle_skips_processing();
  test_runtime_fast_guard_holds_partial_packet();
  test_runtime_fast_guard_falls_back_to_generic();
  test_runtime_streaming_guard_uses_byte_budget();
  test_runtime_streaming_guard_uses_cycle_budget();
  test_runtime_streaming_guard_yields_between_chunks();
  test_runtime_streaming_guard_fast_first_handles_complete_fast_bulk();
  test_runtime_streaming_guard_fast_first_reports_exact_bytes_with_rx_arrival();
  test_runtime_streaming_guard_fast_first_crc_error_is_consumed_once();
  test_runtime_streaming_guard_fast_first_handles_wrapped_packet();
  test_runtime_streaming_guard_fast_first_oversize_uses_streaming_once();
  test_runtime_streaming_guard_fast_first_broadcast_multi_device_defers_position();
  test_runtime_streaming_guard_fast_first_broadcast_without_id_is_silent();
  test_runtime_streaming_guard_fast_first_holds_partial_packet();
  test_runtime_streaming_guard_fast_first_resumes_partial_parser();
  test_runtime_streaming_guard_stuffed_write_obeys_realtime_policy();
  test_runtime_streaming_guard_stuffed_read_obeys_realtime_policy();
  test_runtime_streaming_guard_generic_first_keeps_streaming_path();
  test_runtime_streaming_context_applies_profile_and_restores_context();
  test_runtime_streaming_service_initializers_bind_runtime_config();
  test_runtime_streaming_service_adapts_runtime_callbacks();
  test_runtime_dxl_stack_config_init_binds_callbacks();
  test_runtime_dxl_stack_init_binds_runtime_stack();
  test_runtime_dxl_stack_init_rejects_invalid_config();
  test_boot_policy_guards_requests();
  test_persist_sanitizes_common_fields();
  test_persist_uses_board_baud_sanitizer();
  test_diag_totals();
  test_diag_collects_dxl_slave_counters();
  test_diag_collects_uart_dma_fields();
  test_diag_writes_mapped_timing_fields();
  test_diag_writes_mapped_counter_fields();
  test_diag_writes_mapped_uart_dma_fields();
  test_diag_writes_aggregate_ct_map();
  test_deferred_notify_coalesces_ranges();
  test_deferred_notify_dxl_fast_write_cb_queues_range();
  test_deferred_notify_ct_write_cb_queues_range();
  test_indirect_config_helper_sets_cache();
  test_indirect_mapping_write_rejects_transactional_targets();
  test_ct_memory_read_cb_refreshes_dynamic_and_indirect();
  test_profile_ring_wraps();
  test_dynamic_ct_refreshes_overlapping_regions();
  test_dynamic_ct_refresh_observer_uses_context();
  test_project_descriptor_validation();
  test_status_led_common_policy();
  test_service_event_guard_init_binds_callbacks();
  test_service_event_signals_takes_and_tracks_intervals();
  test_service_event_watchdog_due_tracks_age();
  test_service_event_accepts_cycle_zero_after_wrap();
  test_service_event_explicit_no_timestamp_paths();
  return 0;
}
