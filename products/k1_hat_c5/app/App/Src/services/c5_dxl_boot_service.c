#include "services/c5_dxl_boot_service.h"

#include "bootloader/k1_hat_c5_app_boot_entry.h"
#include "cyclo_dxl_device.h"
#include "cyclo_runtime.h"
#include "cyclo_stm32_timebase.h"
#include "dxl/k1_dxl_ct.h"
#include "dxl/k1_dxl_persist.h"
#include "dxl/k1_dxl_table.h"
#include "dxl_control_table.h"
#include "dxl_hal.h"
#include "dxl_protocol.h"
#include "dxl_slave.h"
#include "dxl_stm32_uart_lpdma.h"
#include "services/c5_dxl_health.h"
#include "services/c5_dxl_profile.h"
#include "services/k1_fault_log_service.h"
#include "services/estop_service.h"
#include "services/led_service.h"
#include "services/remote_passthrough_service.h"
#include "services/remote_crsf_service.h"
#include "stm32_hal.h"
#include "stm32_ll.h"
#include "stm32c5xx.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define C5_DXL_RESET_GUARD_US 2000u
#define C5_DXL_UART_DMA_BUFFER_SIZE 2048u
_Static_assert(C5_DXL_UART_DMA_BUFFER_SIZE >= DXL_TX_BUFFER_SIZE,
               "Copied UART writes must hold a full status packet");
#define C5_DXL_UART_TX_TIMEOUT_MS 5u
#define C5_DXL_PROCESS_BYTE_BUDGET 1024u
#define C5_DXL_PROCESS_CHUNK_BYTE_BUDGET 32u
#define C5_DXL_PROCESS_CYCLE_BUDGET 6000u
#define C5_DXL_DRAIN_ITERATIONS 2u
#define C5_DXL_SYSTEM_STATUS_UPDATE_PERIOD_MS 1u

_Static_assert(C5_DXL_PROCESS_CHUNK_BYTE_BUDGET <=
                 C5_DXL_PROCESS_BYTE_BUDGET,
               "DXL streaming chunk must fit the total byte budget");

static uint8_t s_uart_rx_dma_buffer[C5_DXL_UART_DMA_BUFFER_SIZE];
static uint8_t s_uart_tx_dma_buffer[C5_DXL_UART_DMA_BUFFER_SIZE];
static uint32_t s_uart_rx_dma_node[LL_DMA_NODE_REGISTER_NUM]
  __attribute__((aligned(32)));
static uint8_t s_ct_access[K1_CT_SIZE];
static uint8_t s_ct_reg_data[DXL_REG_WRITE_BUFFER_SIZE];
static dxl_hal_t s_dxl_hal;
static dxl_control_table_t s_dxl_ct;
static dxl_slave_t s_dxl_slave;
static cyclo_dxl_device_t s_cyclo_device;
static cyclo_runtime_t s_cyclo_runtime;
static cyclo_runtime_dxl_streaming_service_t s_dxl_streaming_service;
static c5_dxl_master_t s_master;
static uint32_t s_last_runtime_refresh_ms;
static c5_dxl_health_t s_dxl_health;
static uint32_t s_last_rx_error_count;
static uint8_t s_pending_table_changes;
static uint8_t s_inited;

volatile uint32_t g_c5_dxl_packets;
volatile uint32_t g_c5_dxl_crc_errors;
volatile uint32_t g_c5_dxl_length_errors;
volatile uint32_t g_c5_dxl_status_tx;

static uint32_t c5_dxl_now_ms(void);
static void c5_dxl_delay_us(uint32_t delay_us);
static uint32_t *c5_dxl_rx_dma_get_lli_reg(void);

static const dxl_stm32_uart_lpdma_config_t s_dxl_uart_config = {
  .usart = USART2,
  /* LPDMA2 CH0 is owned by the continuously active UART5 Remote 2 RX.
   * Sharing it would stop reception on every DXL status response. */
  .tx_channel = LPDMA2_CH1,
  .rx_channel = LPDMA1_CH0,
  .tx_irqn = LPDMA2_CH1_IRQn,
  .rx_irqn = LPDMA1_CH0_IRQn,
  .tx_request = LL_LPDMA2_REQUEST_USART2_TX,
  .rx_request = LL_LPDMA1_REQUEST_USART2_RX,
  .rx_lli_reg = c5_dxl_rx_dma_get_lli_reg,
  .usart_clock_hz = 144000000u,
  .oversampling = LL_USART_OVERSAMPLING_8,
  .rx_buffer = s_uart_rx_dma_buffer,
  .rx_buffer_size = (uint16_t)sizeof(s_uart_rx_dma_buffer),
  .tx_buffer = s_uart_tx_dma_buffer,
  .tx_buffer_size = (uint16_t)sizeof(s_uart_tx_dma_buffer),
  .tx_stall_timeout_ms = C5_DXL_UART_TX_TIMEOUT_MS,
  .reack_timeout_iter = 10000u,
  .fast_response_min_len = 60u,
  .wait_reack_after_rx_unmute = false,
  /* H5 UART7 <-> C5 USART2 uses independent TX/RX wires. Keeping RX DMA
   * active during TX is required for raw full-duplex maintenance traffic. */
  .mute_rx_during_tx = false,
  .flush_rx_after_tx = false,
};

static const cyclo_dxl_runtime_profile_t s_dxl_runtime_profile = {
  .schema_version = CYCLO_DXL_RUNTIME_PROFILE_SCHEMA_VERSION,
  .profile_id = K1_MODEL_NUMBER,
  .timing = {
    .process_byte_budget = C5_DXL_PROCESS_BYTE_BUDGET,
    .fast_packet_max = DXL_MAX_PACKET_SIZE,
    .idle_drain_iterations = C5_DXL_DRAIN_ITERATIONS,
    .service_drain_iterations = 1u,
    .process_order = CYCLO_RUNTIME_DXL_FAST_FIRST,
  },
  .streaming_process_chunk_byte_budget =
    C5_DXL_PROCESS_CHUNK_BYTE_BUDGET,
  .streaming_process_cycle_budget = C5_DXL_PROCESS_CYCLE_BUDGET,
  .realtime_drain_iterations = C5_DXL_DRAIN_ITERATIONS,
  .default_return_delay_us = 0u,
  .reset_guard_us = C5_DXL_RESET_GUARD_US,
  .deferred_response_policy = CYCLO_DXL_DEFERRED_RESPONSE_SNOOP,
  .diagnostics_level = CYCLO_DXL_DIAGNOSTICS_LEVEL_BASIC,
};

static uint32_t *c5_dxl_rx_dma_get_lli_reg(void)
{
  return s_uart_rx_dma_node;
}

static void apply_led_from_ct(void)
{
  const uint8_t *ct = k1_dxl_table_const_data();
  led_service_set_mode(ct[K1_CT_LED_MODE]);
  led_service_set_user_brightness(ct[K1_CT_USER_LED_BRIGHTNESS]);
  led_service_set_user_rgb(ct[K1_CT_USER_LED_RED],
                           ct[K1_CT_USER_LED_GREEN],
                           ct[K1_CT_USER_LED_BLUE]);
  led_service_set_policy(ct[K1_CT_STATUS_LED_POLICY]);
  led_service_set_count(ct[K1_CT_NEOPIXEL_COUNT]);
}

static void init_control_table(void)
{
  k1_persist_params_t params;

  k1_dxl_persist_defaults(&params);
  (void)k1_dxl_persist_init(&params);
  k1_dxl_table_init(params.dxl.id, SystemCoreClock / 1000000u);
  k1_dxl_table_publish_clock(c5_dxl_now_ms());
  k1_dxl_table_write8(K1_CT_BAUD_RATE, params.dxl.baud_rate);
  k1_dxl_table_write8(K1_CT_RETURN_DELAY, params.dxl.return_delay);
  k1_dxl_table_write8(K1_CT_STATUS_RETURN_LEVEL,
                      params.dxl.status_return_level);
  k1_dxl_table_write8(K1_CT_BMS_ENABLE, params.bms_enable);
  k1_dxl_table_write8(K1_CT_BMS_CRSF_MIRROR_ENABLE,
                      params.bms_crsf_mirror_enable);
  k1_dxl_table_write32(K1_CT_BMS_BAUD, params.bms_baud);
  k1_dxl_table_write16(K1_CT_BMS_POLL_PERIOD_MS,
                       params.bms_poll_period_ms);
  k1_dxl_table_write16(K1_CT_BMS_STALE_TIMEOUT_MS,
                       params.bms_stale_timeout_ms);
  apply_led_from_ct();
}

static void refresh_control_table(void)
{
  const uint32_t now_ms = c5_dxl_now_ms();
  dxl_stm32_uart_lpdma_diagnostics_t dxl_diag;
  dxl_stm32_uart_lpdma_get_diagnostics(&dxl_diag);
  c5_dxl_profile_uart(&dxl_diag);
  const c5_dxl_health_sample_t health_sample = {
    .rx_packet_count = g_c5_dxl_packets,
    .rx_error_count = dxl_diag.rx_error_count,
    .tx_abort_count = dxl_diag.tx_abort_count,
    .tx_patch_error_count = dxl_diag.tx_patch_error_count,
    .rx_overflow_count = dxl_diag.rx_overflow_count,
  };
  remote_crsf_status_t remote_status = {0};
  remote_crsf_service_get_status(now_ms, &remote_status);
  c5_dxl_health_update(&s_dxl_health, &health_sample, now_ms);

  const k1_dxl_table_runtime_t runtime = {
    .dxl_rx_packet_count = g_c5_dxl_packets,
    .dxl_tx_packet_count = g_c5_dxl_status_tx,
    .dxl_rx_error_count = g_c5_dxl_crc_errors + g_c5_dxl_length_errors,
    .uart_rx_error_count = dxl_diag.rx_error_count,
    .uart_tx_error_count = dxl_diag.tx_error_count + dxl_diag.tx_timeout_count,
    .uart_rx_overflow_count = dxl_diag.rx_overflow_count,
    .uart_rx_overflow_dropped_bytes = dxl_diag.rx_overflow_dropped_bytes,
    .uart_rx_overflow_last_available = dxl_diag.rx_overflow_last_available,
    .uart_rx_overflow_last_dropped = dxl_diag.rx_overflow_last_dropped,
    .uart_rx_overflow_last_head = dxl_diag.rx_overflow_last_head,
    .uart_rx_overflow_last_tail = dxl_diag.rx_overflow_last_tail,
    .dxl_tx_mode = K1_DXL_TX_MODE_DMA,
    .dxl_transport_fault =
      c5_dxl_health_fault_active(&s_dxl_health) ? 1u : 0u,
    .master_seen = s_master.seen,
    .master_active = s_master.active,
    .master_last_packet_age_ms = c5_dxl_master_age_ms(&s_master, now_ms),
    .estop_level = estop_service_get_pin_level(),
    .crsf_signal_known = remote_status.signal_known,
    .crsf_seen = remote_status.seen_rc,
    .crsf_failsafe = remote_status.failsafe,
  };

  const uint16_t flags = k1_dxl_table_refresh_runtime(&runtime);
  /* Latch the exact timeout we publish, even if the limit is later raised. */
  if ((flags & K1_STATUS_FLAG_MASTER_TIMEOUT) != 0u) {
    s_master.active = 0u;
  }
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_LAST_RX_IDLE_TICKS,
                       dxl_diag.last_rx_idle_cycle);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_LAST_RX_IDLE_PENDING,
                       dxl_diag.last_rx_idle_pending);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_START_TICKS,
                       dxl_diag.last_tx_start_cycle);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_DMA_ENABLE_TICKS,
                       dxl_diag.last_tx_dma_enable_cycle);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_COMPLETE_TICKS,
                       dxl_diag.last_tx_complete_cycle);
  k1_dxl_table_write16(K1_CT_DXL_PROFILE_TX_LENGTH,
                       (uint16_t)dxl_diag.last_tx_length);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_START_IDLE_DELTA_TICKS,
                       dxl_diag.last_tx_start_idle_delta_cycles);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_DMA_ENABLE_IDLE_DELTA_TICKS,
                       dxl_diag.last_tx_dma_enable_idle_delta_cycles);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_DMA_SETUP_TICKS,
                       dxl_diag.last_tx_dma_setup_cycles);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TX_DMA_TRANSFER_TICKS,
                       dxl_diag.last_tx_dma_transfer_cycles);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_DMA_ENABLE_IDLE_DELTA_COUNT,
                       dxl_diag.tx_dma_enable_idle_delta_count);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_DMA_ENABLE_IDLE_DELTA_MIN_TICKS,
                       dxl_diag.tx_dma_enable_idle_delta_min_cycles);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_DMA_ENABLE_IDLE_DELTA_MAX_TICKS,
                       dxl_diag.tx_dma_enable_idle_delta_max_cycles);
  led_service_set_system_status(
    flags,
    k1_dxl_table_read8(K1_CT_PASSTHROUGH_STATE),
    k1_dxl_table_read8(K1_CT_BMS_FAULT_CODE));
  led_service_set_estop_active(k1_dxl_table_read8(K1_CT_ESTOP_ACTIVE));
  s_last_runtime_refresh_ms = now_ms;
}

static void refresh_control_table_periodic(void)
{
  const uint32_t now_ms = c5_dxl_now_ms();
  if ((uint32_t)(now_ms - s_last_runtime_refresh_ms) >=
      C5_DXL_SYSTEM_STATUS_UPDATE_PERIOD_MS) {
    refresh_control_table();
  }
}

static uint32_t c5_dxl_now_ms(void)
{
  return HAL_GetTick();
}

static void c5_dxl_delay_us(uint32_t delay_us)
{
  if (s_dxl_hal.delay_us != NULL) {
    s_dxl_hal.delay_us(&s_dxl_hal, delay_us);
  } else {
    cyclo_stm32_timebase_delay_us(delay_us);
  }
}

static uint8_t c5_dxl_current_baud_index(void)
{
  return k1_dxl_baud_index_sanitize(k1_dxl_table_read8(K1_CT_BAUD_RATE));
}

static uint32_t c5_dxl_current_baudrate(void)
{
  return k1_dxl_baudrate_from_index(c5_dxl_current_baud_index());
}

static void build_access_map(void)
{
  for (uint16_t address = 0u; address < K1_CT_SIZE; address++) {
    s_ct_access[address] = (uint8_t)DXL_ACCESS_R;
    if (k1_dxl_table_range_writable(address, 1u)) {
      s_ct_access[address] |= (uint8_t)DXL_ACCESS_W;
    }
  }
}

/* A custom copy callback alone cannot serve fixed-slot combined reads. */
static bool fast_read_cb(dxl_slave_t *slave, uint16_t address, uint16_t length,
                         const uint8_t **data, void *user)
{
  (void)user;
  if (!dxl_ct_can_read(slave->control_table, address, length)) return false;
  *data = k1_dxl_table_read_view(address, length);
  return *data != NULL;
}

static int16_t control_table_read_cb(uint16_t address,
                                     uint8_t *data,
                                     uint16_t length,
                                     void *user_data)
{
  (void)user_data;
  return k1_dxl_table_read(address, data, length) ? (int16_t)length : -1;
}

static int16_t control_table_write_cb(uint16_t address,
                                      const uint8_t *data,
                                      uint16_t length,
                                      void *user_data)
{
  uint8_t change_flags = K1_DXL_TABLE_WRITE_CHANGE_NONE;
  (void)user_data;

  if (!k1_dxl_table_write(address, data, length, &change_flags)) {
    return -1;
  }
  s_pending_table_changes |= change_flags;
  if ((change_flags & K1_DXL_TABLE_WRITE_CHANGE_LED) != 0u) {
    apply_led_from_ct();
  }
  return (int16_t)length;
}

static void control_table_notify_cb(uint16_t address,
                                    uint16_t length,
                                    void *user_data)
{
  (void)user_data;
  cyclo_dxl_device_notify_write(&s_cyclo_device, address, length);
}

static void fast_write_notify_cb(dxl_slave_t *slave,
                                 uint16_t address,
                                 uint16_t length,
                                 void *user_data)
{
  (void)slave;
  (void)user_data;
  cyclo_dxl_device_notify_write(&s_cyclo_device, address, length);
}

static void process_table_side_effects(void)
{
  uint8_t changes;
  uint8_t command;

  if (s_pending_table_changes == K1_DXL_TABLE_WRITE_CHANGE_NONE ||
      dxl_stm32_uart_lpdma_tx_busy()) {
    return;
  }
  changes = s_pending_table_changes;
  s_pending_table_changes = K1_DXL_TABLE_WRITE_CHANGE_NONE;
  if ((changes & K1_DXL_TABLE_WRITE_CHANGE_PERSIST) != 0u) {
    cyclo_dxl_device_request_persist(&s_cyclo_device);
  }
  if ((changes & K1_DXL_TABLE_WRITE_CHANGE_PASSTHROUGH) == 0u) {
    return;
  }

  command = k1_dxl_table_read8(K1_CT_PASSTHROUGH_COMMAND);
  if (command == K1_PASSTHROUGH_COMMAND_ENTER) {
    k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE,
                        K1_PASSTHROUGH_STATE_PENDING);
    (void)remote_passthrough_service_start_from_ct(c5_dxl_now_ms());
    refresh_control_table();
  } else if (command == K1_PASSTHROUGH_COMMAND_EXIT) {
    remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_EXITED);
    refresh_control_table();
  }
}

static bool apply_baud(uint8_t baud_index, void *user)
{
  (void)user;
  if (s_dxl_hal.set_baudrate == NULL) {
    return false;
  }
  return s_dxl_hal.set_baudrate(&s_dxl_hal,
                                k1_dxl_baudrate_from_index(
                                  k1_dxl_baud_index_sanitize(baud_index)));
}

static void read_persisted_params(k1_persist_params_t *params)
{
  if (params == NULL) {
    return;
  }

  params->dxl.id = k1_dxl_table_read8(K1_CT_ID);
  params->dxl.baud_rate = k1_dxl_table_read8(K1_CT_BAUD_RATE);
  params->dxl.return_delay = k1_dxl_table_read8(K1_CT_RETURN_DELAY);
  params->dxl.status_return_level =
    k1_dxl_table_read8(K1_CT_STATUS_RETURN_LEVEL);
  params->bms_enable = k1_dxl_table_read8(K1_CT_BMS_ENABLE);
  params->bms_crsf_mirror_enable =
    k1_dxl_table_read8(K1_CT_BMS_CRSF_MIRROR_ENABLE);
  params->bms_baud = k1_dxl_table_read32(K1_CT_BMS_BAUD);
  params->bms_poll_period_ms =
    k1_dxl_table_read16(K1_CT_BMS_POLL_PERIOD_MS);
  params->bms_stale_timeout_ms =
    k1_dxl_table_read16(K1_CT_BMS_STALE_TIMEOUT_MS);
}

static bool persist_now(void *user)
{
  k1_persist_params_t params;
  (void)user;

  read_persisted_params(&params);
  return k1_dxl_persist_save(&params);
}

static uint32_t framework_now_ms(void *user)
{
  (void)user;
  return c5_dxl_now_ms();
}

static void framework_delay_us(uint32_t us, void *user)
{
  (void)user;
  c5_dxl_delay_us(us);
}

static void request_reboot(void *user)
{
  (void)user;
  k1_fault_log_capture_intentional_reset(1u);
  __DSB();
  __ISB();
  NVIC_SystemReset();
}

static void request_bootloader(void *user)
{
  (void)user;
  k1_fault_log_capture_intentional_reset(2u);
  c5_dxl_profile_boot_request();
  k1_dxl_table_write8(K1_CT_SYSTEM_STATUS_STATE,
                      K1_SYSTEM_STATUS_BOOTLOADER_PENDING);
  k1_hat_c5_request_bootloader_and_reset();
}

static const cyclo_dxl_device_hooks_t s_cyclo_hooks = {
  .apply_baud = apply_baud,
  .persist_now = persist_now,
  .request_reboot = request_reboot,
  .request_bootloader = request_bootloader,
  .now_ms = framework_now_ms,
  .delay_us = framework_delay_us,
};

static uint8_t factory_reset_prepare_cb(dxl_slave_t *slave, uint8_t option)
{
  k1_persist_params_t params;
  (void)slave;

  k1_dxl_persist_defaults(&params);
  if (option == DXL_RESET_EXCEPT_ID ||
      option == DXL_RESET_EXCEPT_ID_BAUD) {
    params.dxl.id = k1_dxl_table_read8(K1_CT_ID);
  }
  if (option == DXL_RESET_EXCEPT_ID_BAUD) {
    params.dxl.baud_rate = k1_dxl_table_read8(K1_CT_BAUD_RATE);
  }

  return k1_dxl_persist_factory_reset(&params)
           ? DXL_ERR_NONE
           : DXL_ERR_RESULT_FAIL;
}

static uint8_t lifecycle_ready_cb(const dxl_slave_t *slave, uint8_t instruction)
{
  (void)slave;
  (void)instruction;
  if ((s_pending_table_changes & K1_DXL_TABLE_WRITE_CHANGE_PERSIST) ||
      !cyclo_dxl_device_persistence_is_resolved(&s_cyclo_device))
    return DXL_ERR_RESULT_FAIL;
  return DXL_ERR_NONE;
}

static void reboot_cb(dxl_slave_t *slave)
{
  (void)slave;
  cyclo_dxl_device_guarded_reboot(&s_cyclo_device);
}

static void bootloader_entry_cb(dxl_slave_t *slave)
{
  (void)slave;
  cyclo_dxl_device_guarded_bootloader_entry(&s_cyclo_device);
}

static void factory_reset_control_table(uint8_t option)
{
  const uint8_t old_id = k1_dxl_table_read8(K1_CT_ID);
  const uint8_t old_baud = k1_dxl_table_read8(K1_CT_BAUD_RATE);
  const uint8_t remote2_applied = k1_dxl_table_read8(K1_CT_REMOTE2_APPLIED);
  const uint8_t remote2_driver = k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE);
  uint8_t new_id = K1_DXL_DEFAULT_ID;
  uint8_t new_baud = K1_DXL_BAUD_DEFAULT_INDEX;

  if (option == DXL_RESET_EXCEPT_ID ||
      option == DXL_RESET_EXCEPT_ID_BAUD) {
    new_id = old_id;
  }
  if (option == DXL_RESET_EXCEPT_ID_BAUD) {
    new_baud = old_baud;
  }

  k1_dxl_table_init(new_id, SystemCoreClock / 1000000u);
  k1_dxl_table_publish_clock(c5_dxl_now_ms());
  estop_service_publish_state();
  remote_crsf_service_republish();
  /* The active UART and its driver state survive a control table reset. */
  k1_dxl_table_write8(K1_CT_REMOTE2_APPLIED, remote2_applied);
  k1_dxl_table_write8(K1_CT_REMOTE2_DRIVER_STATE, remote2_driver);
  s_pending_table_changes = K1_DXL_TABLE_WRITE_CHANGE_NONE;
  k1_dxl_table_write8(K1_CT_BAUD_RATE,
                      k1_dxl_baud_index_sanitize(new_baud));
  dxl_ct_configure_indirect(&s_dxl_ct,
                            K1_CT_INDIRECT_ADDRESS_WRITE,
                            K1_CT_INDIRECT_ADDRESS_COUNT,
                            K1_CT_INDIRECT_DATA_WRITE,
                            K1_CT_INDIRECT_DATA_COUNT);
  dxl_slave_set_id(&s_dxl_slave, new_id);
  dxl_slave_set_return_delay(&s_dxl_slave,
                             (uint16_t)k1_dxl_table_read8(K1_CT_RETURN_DELAY) * 2u);
  dxl_slave_set_status_return_level(
    &s_dxl_slave, k1_dxl_table_read8(K1_CT_STATUS_RETURN_LEVEL));
  if (apply_baud(k1_dxl_table_read8(K1_CT_BAUD_RATE), NULL))
    (void)cyclo_dxl_device_reconcile_persisted_live_state(&s_cyclo_device);
  apply_led_from_ct();
  refresh_control_table();
}

static void factory_reset_cb(dxl_slave_t *slave, uint8_t option)
{
  (void)slave;
  factory_reset_control_table(option);
}

static void master_request_cb(dxl_slave_t *slave, uint8_t id, uint8_t instruction)
{
  (void)slave;
  (void)id;

  c5_dxl_master_request(&s_master, c5_dxl_now_ms());
  c5_dxl_profile_request(instruction);
}

static uint16_t c5_dxl_rx_pending(void *user)
{
  (void)user;
  /* Service entry and the budget hook already maintain TX and UART errors.
   * The scheduler only needs the RX cursor between parser chunks. */
  return s_dxl_hal.rx_pending(&s_dxl_hal);
}

static void c5_dxl_begin_process_budget(uint16_t byte_budget, void *user)
{
  (void)user;
  dxl_stm32_uart_lpdma_begin_process_budget(byte_budget);
}

static uint32_t c5_dxl_cycle_now(void *user)
{
  (void)user;
  return cyclo_stm32_timebase_cycles_now();
}

static void update_protocol_diagnostics(void)
{
  uint32_t error_delta;

  g_c5_dxl_packets = s_dxl_slave.rx_packet_count;
  g_c5_dxl_status_tx = s_dxl_slave.tx_packet_count;
  if (s_dxl_slave.rx_error_count == s_last_rx_error_count) {
    return;
  }

  error_delta = s_dxl_slave.rx_error_count - s_last_rx_error_count;
  s_last_rx_error_count = s_dxl_slave.rx_error_count;
  if (s_dxl_slave.last_rx_error_reason == DXL_RX_ERROR_BAD_LENGTH) {
    g_c5_dxl_length_errors += error_delta;
  } else {
    g_c5_dxl_crc_errors += error_delta;
  }
}

c5_dxl_boot_service_init_result_t c5_dxl_boot_service_init(void)
{
  cyclo_dxl_slave_setup_config_t slave_config;
  cyclo_dxl_device_config_t device_config;
  cyclo_runtime_config_t runtime_config;

  s_inited = 0u;
  s_master = (c5_dxl_master_t){0};
  s_last_runtime_refresh_ms = 0u;
  c5_dxl_health_init(&s_dxl_health);
  s_last_rx_error_count = 0u;
  s_pending_table_changes = K1_DXL_TABLE_WRITE_CHANGE_NONE;

  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CRC);
  LL_CRC_SetDataReverseMode(CRC, LL_CRC_INDATA_REVERSE_NONE, LL_CRC_OUTDATA_REVERSE_NONE);
  LL_CRC_SetPolynomialSize(CRC, LL_CRC_POLY_SIZE_16B);
  LL_CRC_SetPolynomialCoef(CRC, 0x8005u);
  if (dxl_crc16_accel_mode() != DXL_CRC_ACCEL_MODE_HW) {
    return C5_DXL_BOOT_SERVICE_INIT_CRC;
  }

  if (!dxl_ct_init(&s_dxl_ct, k1_dxl_table_data(), k1_dxl_table_size())) {
    return C5_DXL_BOOT_SERVICE_INIT_CONTROL_TABLE;
  }
  init_control_table();
  build_access_map();
  s_dxl_ct.reg_data = s_ct_reg_data;
  dxl_ct_set_access_map(&s_dxl_ct, s_ct_access);
  dxl_ct_set_read_callback(&s_dxl_ct, control_table_read_cb, NULL);
  dxl_ct_set_write_callback(&s_dxl_ct, control_table_write_cb, NULL);
  dxl_ct_configure_indirect(&s_dxl_ct,
                            K1_CT_INDIRECT_ADDRESS_WRITE,
                            K1_CT_INDIRECT_ADDRESS_COUNT,
                            K1_CT_INDIRECT_DATA_WRITE,
                            K1_CT_INDIRECT_DATA_COUNT);

  NVIC_SetPriority(s_dxl_uart_config.rx_irqn, 5u);
  NVIC_ClearPendingIRQ(USART2_IRQn);
  NVIC_SetPriority(USART2_IRQn, 5u);
  NVIC_EnableIRQ(USART2_IRQn);
  if (!dxl_stm32_uart_lpdma_setup_with_config(&s_dxl_hal,
                                               &s_dxl_uart_config,
                                               c5_dxl_current_baudrate())) {
    NVIC_DisableIRQ(USART2_IRQn);
    return C5_DXL_BOOT_SERVICE_INIT_UART_TRANSPORT;
  }

  memset(&slave_config, 0, sizeof(slave_config));
  slave_config.slave = &s_dxl_slave;
  slave_config.hal = &s_dxl_hal;
  slave_config.ct = &s_dxl_ct;
  slave_config.id = k1_dxl_table_read8(K1_CT_ID);
  slave_config.model_number = K1_MODEL_NUMBER;
  slave_config.firmware_version = K1_FIRMWARE_VERSION;
  slave_config.status_return_level =
    k1_dxl_table_read8(K1_CT_STATUS_RETURN_LEVEL);
  slave_config.return_delay_us =
    (uint16_t)k1_dxl_table_read8(K1_CT_RETURN_DELAY) * 2u;
  slave_config.reboot_cb = reboot_cb;
  slave_config.bootloader_entry_cb = bootloader_entry_cb;
  slave_config.reset_prepare_cb = factory_reset_prepare_cb;
  slave_config.reset_cb = factory_reset_cb;
  slave_config.fast_read_cb = fast_read_cb;
  slave_config.fast_write_notify_cb = fast_write_notify_cb;
  if (!cyclo_dxl_device_setup_slave(&slave_config)) {
    (void)dxl_stm32_uart_lpdma_suspend();
    NVIC_DisableIRQ(USART2_IRQn);
    return C5_DXL_BOOT_SERVICE_INIT_SLAVE;
  }
  s_dxl_slave.request_cb = master_request_cb;
  s_dxl_slave.lifecycle_ready_cb = lifecycle_ready_cb;

  cyclo_dxl_device_config_init(&device_config,
                               &s_dxl_slave,
                               &s_dxl_hal,
                               &s_dxl_ct,
                               k1_dxl_table_data(),
                               k1_dxl_table_size(),
                               K1_CT_ID,
                               K1_CT_BAUD_RATE,
                               K1_CT_RETURN_DELAY,
                               K1_CT_STATUS_RETURN_LEVEL);
  device_config.process_byte_budget = C5_DXL_PROCESS_BYTE_BUDGET;
  device_config.idle_drain_iterations = C5_DXL_DRAIN_ITERATIONS;
  device_config.reset_guard_us = C5_DXL_RESET_GUARD_US;
  device_config.persistence_mode = CYCLO_DXL_PERSISTENCE_HOOK;
  device_config.hooks = &s_cyclo_hooks;
  if (!cyclo_dxl_device_init(&s_cyclo_device, &device_config)) {
    (void)dxl_stm32_uart_lpdma_suspend();
    NVIC_DisableIRQ(USART2_IRQn);
    return C5_DXL_BOOT_SERVICE_INIT_DEVICE;
  }
  dxl_ct_set_notify_callback(&s_dxl_ct, control_table_notify_cb, NULL);

  cyclo_stm32_timebase_init();
  cyclo_runtime_dxl_streaming_service_init(
    &s_dxl_streaming_service,
    &s_dxl_slave,
    &s_dxl_runtime_profile,
    c5_dxl_rx_pending,
    c5_dxl_begin_process_budget,
    c5_dxl_cycle_now,
    NULL,
    C5_DXL_STREAM_OBSERVER,
    NULL);
  cyclo_runtime_config_init_dxl_streaming_service(
    &runtime_config,
    &s_dxl_streaming_service);
  if (!cyclo_runtime_init(&s_cyclo_runtime, &runtime_config)) {
    (void)dxl_stm32_uart_lpdma_suspend();
    NVIC_DisableIRQ(USART2_IRQn);
    return C5_DXL_BOOT_SERVICE_INIT_RUNTIME;
  }

  s_inited = 1u;
  refresh_control_table();
  return C5_DXL_BOOT_SERVICE_INIT_OK;
}

void c5_dxl_boot_service_process(void)
{
  cyclo_runtime_dxl_background_result_t background_result;

  if (s_inited == 0u) {
    return;
  }

  cyclo_dxl_device_process_pending(&s_cyclo_device);
  (void)cyclo_runtime_process_ready_side_effect(&s_cyclo_runtime);
  const uint16_t pending = dxl_stm32_uart_lpdma_rx_pending();
  if (dxl_stm32_uart_lpdma_recover_rx_gap()) {
    dxl_slave_reset_rx_stream(&s_dxl_slave);
  } else if (pending != 0u || dxl_slave_has_pending_status(&s_dxl_slave)) {
    (void)cyclo_runtime_drain_dxl(&s_cyclo_runtime,
                                  C5_DXL_DRAIN_ITERATIONS);
    (void)cyclo_runtime_process_dxl_background(&s_cyclo_runtime,
                                               &background_result);
  }
  cyclo_dxl_device_process_pending(&s_cyclo_device);
  process_table_side_effects();
  update_protocol_diagnostics();
  refresh_control_table_periodic();
}

void c5_dxl_boot_service_refresh_status(void)
{
  if (s_inited != 0u) {
    refresh_control_table();
  }
}

void c5_dxl_boot_service_raw_begin(void)
{
  dxl_stm32_uart_lpdma_flush_rx();
  dxl_slave_reset_rx_stream(&s_dxl_slave);
}

void c5_dxl_boot_service_raw_end(void)
{
  dxl_stm32_uart_lpdma_flush_tx();
  dxl_stm32_uart_lpdma_flush_rx();
  dxl_slave_reset_rx_stream(&s_dxl_slave);
}

bool c5_dxl_boot_service_raw_read(uint8_t *data, uint16_t capacity, uint16_t *length)
{
  if (length == NULL) return false;
  *length = 0u;
  if (!s_inited || data == NULL || capacity == 0u) return false;
  dxl_stm32_uart_lpdma_begin_process_budget(capacity);
  *length = s_dxl_hal.read(&s_dxl_hal, data, capacity);
  /* A byte-transparent session cannot resynchronize across a missing span. */
  return !dxl_stm32_uart_lpdma_recover_rx_gap();
}

bool c5_dxl_boot_service_raw_write(const uint8_t *data, uint16_t length)
{
  return dxl_stm32_uart_lpdma_tx_start_copy(data, length);
}

bool c5_dxl_boot_service_raw_tx_busy(void)
{
  return dxl_stm32_uart_lpdma_tx_busy();
}

bool c5_dxl_boot_service_transport_idle(void)
{
  if (s_inited == 0u) {
    return true;
  }
  return !dxl_stm32_uart_lpdma_tx_busy() &&
         dxl_stm32_uart_lpdma_rx_idle() &&
         !dxl_slave_has_pending_status(&s_dxl_slave);
}

void LPDMA1_CH0_IRQHandler(void)
{
  dxl_stm32_uart_lpdma_rx_dma_irq_handler();
}

void USART2_IRQHandler(void)
{
  (void)dxl_stm32_uart_lpdma_irq_handler();
}
