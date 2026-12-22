#include "dxl/k1_dxl_table.h"

#include <stdint.h>
#include <string.h>

#include "dxl_protocol.h"
#include "persistent_fault_log.h"
#include "persistent_fault_log_ct.h"
#include "services/k1_status_policy.h"
#include "services/led_service.h"

static uint8_t s_ct[K1_CT_SIZE];
static uint32_t s_published_clock_ms;

static uint32_t range_end(uint16_t address, uint16_t length)
{
  return (uint32_t)address + (uint32_t)length;
}

static int range_touches(uint16_t address,
                         uint16_t length,
                         uint16_t target,
                         uint16_t target_length)
{
  const uint32_t end = range_end(address, length);
  const uint32_t target_end = range_end(target, target_length);

  return ((uint32_t)address < target_end) && (end > target);
}

static int is_indirect_address_range(uint16_t address, uint16_t length)
{
  const uint32_t start = K1_CT_INDIRECT_ADDRESS_WRITE;
  const uint32_t end = start + ((uint32_t)K1_CT_INDIRECT_ADDRESS_COUNT * 2u);
  return ((uint32_t)address >= start) && (range_end(address, length) <= end);
}

static int is_indirect_data_range(uint16_t address, uint16_t length)
{
  const uint32_t start = K1_CT_INDIRECT_DATA_WRITE;
  const uint32_t end = start + (uint32_t)K1_CT_INDIRECT_DATA_COUNT;
  return ((uint32_t)address >= start) && (range_end(address, length) <= end);
}

static uint16_t indirect_data_slot(uint16_t address)
{
  return (uint16_t)(address - K1_CT_INDIRECT_DATA_WRITE);
}

static uint16_t indirect_address_for_slot(uint16_t slot)
{
  const uint16_t address = (uint16_t)(K1_CT_INDIRECT_ADDRESS_WRITE + (slot * 2u));
  return (uint16_t)s_ct[address] | ((uint16_t)s_ct[address + 1u] << 8u);
}

/* Zero unmaps a slot. The contiguous indirect address and data windows
 * cannot themselves be targets. Reads and writes check unmapped slots. */
static int is_indirect_target_valid(uint16_t target)
{
  return (target < K1_CT_INDIRECT_ADDRESS_WRITE) ||
         (target >= K1_CT_INDIRECT_TABLE_END && target < K1_CT_SIZE);
}

void k1_dxl_table_write8(uint16_t address, uint8_t value)
{
  if (address < K1_CT_SIZE) {
    s_ct[address] = value;
  }
}

void k1_dxl_table_write16(uint16_t address, uint16_t value)
{
  if (range_end(address, 2u) <= K1_CT_SIZE) {
    s_ct[address] = (uint8_t)(value & 0xFFu);
    s_ct[address + 1u] = (uint8_t)(value >> 8u);
  }
}

void k1_dxl_table_write32(uint16_t address, uint32_t value)
{
  if (range_end(address, 4u) <= K1_CT_SIZE) {
    s_ct[address] = (uint8_t)(value & 0xFFu);
    s_ct[address + 1u] = (uint8_t)(value >> 8u);
    s_ct[address + 2u] = (uint8_t)(value >> 16u);
    s_ct[address + 3u] = (uint8_t)(value >> 24u);
  }
}

uint8_t k1_dxl_table_read8(uint16_t address)
{
  return address < K1_CT_SIZE ? s_ct[address] : 0u;
}

uint16_t k1_dxl_table_read16(uint16_t address)
{
  if (range_end(address, 2u) > K1_CT_SIZE) {
    return 0u;
  }
  return (uint16_t)s_ct[address] | ((uint16_t)s_ct[address + 1u] << 8u);
}

uint32_t k1_dxl_table_read32(uint16_t address)
{
  if (range_end(address, 4u) > K1_CT_SIZE) {
    return 0u;
  }
  return (uint32_t)s_ct[address] |
         ((uint32_t)s_ct[address + 1u] << 8u) |
         ((uint32_t)s_ct[address + 2u] << 16u) |
         ((uint32_t)s_ct[address + 3u] << 24u);
}

void k1_dxl_table_init(uint8_t id, uint32_t ticks_per_us)
{
  memset(s_ct, 0, sizeof(s_ct));
  s_published_clock_ms = 0u;
  k1_dxl_table_write16(K1_CT_REMOTE_FORMAT, K1_REMOTE_INTERFACE_VERSION);
  k1_dxl_table_write16(K1_CT_REMOTE_CAPABILITIES, K1_REMOTE_CAPABILITIES_VALUE);
  /* Both profiles use the fixed policy. Save state and reboot flag stay zero. */
  k1_dxl_table_write8(K1_CT_REMOTE2_ENABLE, K1_REMOTE2_ENABLED);
  k1_dxl_table_write8(K1_CT_REMOTE2_SAVED_ENABLE, K1_REMOTE2_ENABLED);
  for (uint16_t base = K1_CT_REMOTE1_BASE; base <= K1_CT_REMOTE2_BASE;
       base += K1_CT_REMOTE_RECORD_SIZE) {
    k1_dxl_table_write16(base + K1_REMOTE_RC_AGE, UINT16_MAX);
    k1_dxl_table_write16(base + K1_REMOTE_LINK_AGE, UINT16_MAX);
    k1_dxl_table_write16(base + K1_REMOTE_MIMIC_SLOT, UINT16_MAX);
    for (uint16_t ch = 0; ch < 16; ++ch)
      k1_dxl_table_write16(base + K1_REMOTE_CHANNELS + ch * 2u, 1500u);
  }

  k1_dxl_table_write16(K1_CT_MODEL_NUMBER, K1_MODEL_NUMBER);
  k1_dxl_table_write32(K1_CT_MODEL_INFO, 0x000105C5u);
  k1_dxl_table_write8(K1_CT_FIRMWARE_VERSION, K1_FIRMWARE_VERSION);
  k1_dxl_table_write8(K1_CT_ID,
                      id <= DXL_MAX_ID ? id : K1_DXL_DEFAULT_ID);
  k1_dxl_table_write8(K1_CT_BAUD_RATE, K1_DXL_BAUD_DEFAULT_INDEX);
  k1_dxl_table_write8(K1_CT_RETURN_DELAY, 0u);
  k1_dxl_table_write8(K1_CT_STATUS_RETURN_LEVEL, DXL_STATUS_RETURN_ALL);

  k1_dxl_table_write8(K1_CT_LED_MODE, led_service_get_mode());
  k1_dxl_table_write8(K1_CT_USER_LED_BRIGHTNESS,
                      led_service_get_user_brightness());
  k1_dxl_table_write8(K1_CT_USER_LED_RED, led_service_get_user_red());
  k1_dxl_table_write8(K1_CT_USER_LED_GREEN, led_service_get_user_green());
  k1_dxl_table_write8(K1_CT_USER_LED_BLUE, led_service_get_user_blue());
  k1_dxl_table_write8(K1_CT_STATUS_LED_POLICY, led_service_get_policy());
  k1_dxl_table_write8(K1_CT_NEOPIXEL_COUNT, led_service_get_count());
  k1_dxl_table_write8(K1_CT_APP_STATUS, K1_APP_STATUS_READY);
  k1_dxl_table_write8(K1_CT_SYSTEM_STATUS_STATE, K1_SYSTEM_STATUS_NORMAL);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_TARGET, K1_PASSTHROUGH_TARGET_NONE);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_DXL);
  k1_dxl_table_write32(K1_CT_PASSTHROUGH_BAUD, K1_PASSTHROUGH_DEFAULT_BAUD);
  k1_dxl_table_write32(K1_CT_PASSTHROUGH_IDLE_TIMEOUT_MS,
                       K1_PASSTHROUGH_DEFAULT_IDLE_TIMEOUT_MS);
  k1_dxl_table_write32(K1_CT_PASSTHROUGH_MAX_DURATION_MS,
                       K1_PASSTHROUGH_DEFAULT_MAX_DURATION_MS);
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_ENABLE,
                      K1_CRSF_DEFAULT_TELEMETRY_ENABLE);
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_RATE_HZ,
                      K1_CRSF_DEFAULT_TELEMETRY_RATE_HZ);
  k1_dxl_table_write8(K1_CT_CRSF_TELEMETRY_FLAGS,
                      K1_CRSF_TELEMETRY_FLAGS_DEFAULT);
  k1_dxl_table_write16(K1_CT_MASTER_TIMEOUT_MS, K1_MASTER_TIMEOUT_DEFAULT_MS);

  k1_dxl_table_write8(K1_CT_BMS_ENABLE, K1_BMS_DEFAULT_ENABLE);
  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_DISABLED);
  k1_dxl_table_write8(K1_CT_BMS_ADDRESS, K1_BMS_DEFAULT_ADDRESS);
  k1_dxl_table_write8(K1_CT_BMS_MODBUS_START_REGISTER,
                      K1_BMS_DEFAULT_MODBUS_START_REGISTER);
  k1_dxl_table_write8(K1_CT_BMS_MODBUS_REGISTER_COUNT,
                      K1_BMS_DEFAULT_MODBUS_REGISTER_COUNT);
  k1_dxl_table_write8(K1_CT_BMS_CRC_WIRE_ORDER,
                      K1_BMS_DEFAULT_CRC_WIRE_ORDER);
  k1_dxl_table_write8(K1_CT_BMS_CRSF_MIRROR_ENABLE,
                      K1_BMS_DEFAULT_CRSF_MIRROR_ENABLE);
  k1_dxl_table_write32(K1_CT_BMS_BAUD, K1_BMS_DEFAULT_BAUD);
  k1_dxl_table_write16(K1_CT_BMS_POLL_PERIOD_MS,
                       K1_BMS_DEFAULT_POLL_PERIOD_MS);
  k1_dxl_table_write16(K1_CT_BMS_LAST_PACKET_AGE_MS, 0xFFFFu);
  k1_dxl_table_write16(K1_CT_BMS_STALE_TIMEOUT_MS,
                       K1_BMS_DEFAULT_STALE_TIMEOUT_MS);
  k1_dxl_table_write8(K1_CT_BMS_FET_STATE, 2u);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
  k1_dxl_table_write16(K1_CT_BMS_HARDWARE_VERSION_RAW, 0xffffu);
  k1_dxl_table_write16(K1_CT_BMS_FIRMWARE_VERSION_RAW, 0xffffu);
  k1_dxl_table_write8(K1_CT_FET_SOFT_START_ENABLE,
                      K1_FET_SOFT_START_DEFAULT_ENABLE);
  k1_dxl_table_write16(K1_CT_FET_SOFT_START_RAMP_MS,
                       K1_FET_SOFT_START_DEFAULT_RAMP_MS);
  k1_dxl_table_write32(K1_CT_DXL_PROFILE_TICKS_PER_US, ticks_per_us);
}

/* Both writes and every CT response capture run in the foreground. */
void k1_dxl_table_publish_clock(uint32_t now_ms)
{
  if (s_published_clock_ms == now_ms) {
    return;
  }
  k1_dxl_table_write32(K1_CT_UPTIME_MS, now_ms);
  k1_dxl_table_write16(K1_CT_REALTIME_TICK_MS, (uint16_t)(now_ms & 0x7fffu));
  s_published_clock_ms = now_ms;
}

void k1_dxl_table_publish_bms_fault(void)
{
  if (s_ct[K1_CT_BMS_ENABLE] && k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) &&
      s_ct[K1_CT_BMS_FAULT_ACTIVE]) {
    s_ct[K1_CT_HW_ERROR] |= K1_HW_ERROR_BMS_FAULT;
  } else {
    s_ct[K1_CT_HW_ERROR] &= (uint8_t)~K1_HW_ERROR_BMS_FAULT;
  }
}

uint16_t k1_dxl_table_refresh_runtime(const k1_dxl_table_runtime_t *runtime)
{
  uint16_t status_flags = 0u;
  uint8_t system_status;
  uint16_t master_timeout;
  uint16_t master_age_display;

  if (runtime == NULL) {
    return 0u;
  }

  const uint8_t bms_enabled = k1_dxl_table_read8(K1_CT_BMS_ENABLE);
  const uint8_t bms_state = k1_dxl_table_read8(K1_CT_BMS_STATE);
  k1_dxl_table_publish_bms_fault();
  const uint8_t passthrough_state =
    k1_dxl_table_read8(K1_CT_PASSTHROUGH_STATE);

  master_timeout = k1_dxl_table_read16(K1_CT_MASTER_TIMEOUT_MS);
  if (master_timeout == 0u) {
    master_timeout = K1_MASTER_TIMEOUT_DEFAULT_MS;
    k1_dxl_table_write16(K1_CT_MASTER_TIMEOUT_MS, master_timeout);
  }

  if (runtime->master_seen != 0u) {
    status_flags |= K1_STATUS_FLAG_MASTER_SEEN;
  }
  if ((runtime->master_seen == 0u) || (runtime->master_active == 0u) ||
      (runtime->master_last_packet_age_ms > master_timeout)) {
    status_flags |= K1_STATUS_FLAG_MASTER_TIMEOUT;
  }

  if (runtime->dxl_transport_fault != 0u) {
    status_flags |= K1_STATUS_FLAG_DXL_TRANSPORT_FAULT;
  }

  if (runtime->crsf_seen != 0u) {
    status_flags |= K1_STATUS_FLAG_CRSF_SEEN;
    if (runtime->crsf_failsafe != 0u) {
      status_flags |= K1_STATUS_FLAG_CRSF_FAILSAFE;
    }
  }
  /* Receiver availability is independent of C5 maintenance traffic. */
  if ((runtime->crsf_signal_known != 0u) && (runtime->crsf_seen == 0u)) {
    status_flags |= K1_STATUS_FLAG_ELRS_NO_SIGNAL;
  }
  /* A valid battery fault remains authoritative until another valid BMS
   * snapshot clears it. Communication state is reported independently. */
  if (s_ct[K1_CT_HW_ERROR] & K1_HW_ERROR_BMS_FAULT) {
    status_flags |= K1_STATUS_FLAG_BMS_FAULT;
  }
  if (bms_enabled != 0u &&
      (bms_state == K1_BMS_STATE_STALE ||
       bms_state == K1_BMS_STATE_ERROR ||
       bms_state == K1_BMS_STATE_DEGRADED)) {
    status_flags |= K1_STATUS_FLAG_BMS_COMM_ERROR;
  }
  if (passthrough_state == K1_PASSTHROUGH_STATE_PENDING ||
      passthrough_state == K1_PASSTHROUGH_STATE_ACTIVE) {
    status_flags |= K1_STATUS_FLAG_PASSTHROUGH;
  }

  system_status = k1_status_policy_select(status_flags, passthrough_state);

  /* Export error-only CT70 separately from informational/runtime flags.
   * Preserve the existing fault assert/clear policy, not the LED debounce. */
  if (runtime->dxl_transport_fault) {
    s_ct[K1_CT_HW_ERROR] |= K1_HW_ERROR_DXL_TRANSPORT;
  } else {
    s_ct[K1_CT_HW_ERROR] &= (uint8_t)~K1_HW_ERROR_DXL_TRANSPORT;
  }

  k1_dxl_table_write32(K1_CT_DXL_RX_PACKET_COUNT,
                       runtime->dxl_rx_packet_count);
  k1_dxl_table_write32(K1_CT_DXL_TX_PACKET_COUNT,
                       runtime->dxl_tx_packet_count);
  k1_dxl_table_write32(K1_CT_DXL_RX_ERROR_COUNT,
                       runtime->dxl_rx_error_count);
  k1_dxl_table_write32(K1_CT_UART_RX_ERROR_COUNT,
                       runtime->uart_rx_error_count);
  k1_dxl_table_write32(K1_CT_UART_TX_ERROR_COUNT,
                       runtime->uart_tx_error_count);
  k1_dxl_table_write32(K1_CT_UART_RX_OVERFLOW_COUNT,
                       runtime->uart_rx_overflow_count);
  k1_dxl_table_write32(K1_CT_UART_RX_OVERFLOW_DROPPED_BYTES,
                       runtime->uart_rx_overflow_dropped_bytes);
  k1_dxl_table_write16(K1_CT_UART_RX_OVERFLOW_LAST_AVAILABLE,
                       runtime->uart_rx_overflow_last_available);
  k1_dxl_table_write16(K1_CT_UART_RX_OVERFLOW_LAST_DROPPED,
                       runtime->uart_rx_overflow_last_dropped);
  k1_dxl_table_write16(K1_CT_UART_RX_OVERFLOW_LAST_HEAD,
                       runtime->uart_rx_overflow_last_head);
  k1_dxl_table_write16(K1_CT_UART_RX_OVERFLOW_LAST_TAIL,
                       runtime->uart_rx_overflow_last_tail);
  k1_dxl_table_write8(K1_CT_DXL_TX_MODE, runtime->dxl_tx_mode);
  k1_dxl_table_write8(K1_CT_APP_STATUS, K1_APP_STATUS_READY);
  k1_dxl_table_write8(K1_CT_SYSTEM_STATUS_STATE, system_status);
  k1_dxl_table_write16(K1_CT_SYSTEM_STATUS_FLAGS, status_flags);
  master_age_display =
    (runtime->master_seen == 0u ||
     runtime->master_last_packet_age_ms > UINT16_MAX) ?
      UINT16_MAX : (uint16_t)runtime->master_last_packet_age_ms;
  k1_dxl_table_write16(K1_CT_MASTER_LAST_PACKET_AGE_MS,
                       master_age_display);
  k1_dxl_table_write8(K1_CT_ESTOP_PIN_LEVEL, runtime->estop_level);
  k1_dxl_table_write8(K1_CT_FET_SOFT_START_ENABLE,
                      0u);
  k1_dxl_table_write16(K1_CT_FET_SOFT_START_RAMP_MS,
                       0u);
  return status_flags;
}

uint8_t *k1_dxl_table_data(void)
{
  return s_ct;
}

const uint8_t *k1_dxl_table_const_data(void)
{
  return s_ct;
}

const uint8_t *k1_dxl_table_read_view(uint16_t address, uint16_t length)
{
  if (length == 0u || !k1_dxl_table_range_valid(address, length)) return NULL;

  /* The C5 has direct registers on BOTH sides of the indirect tables.
   * Refresh only the requested intersection in the existing CT shadow.
   * A target cannot alias either the address or the data table. */
  const uint16_t end = address + length;
  uint16_t at = address < K1_CT_INDIRECT_DATA_WRITE ? K1_CT_INDIRECT_DATA_WRITE : address;
  for (; at < end && at < K1_CT_INDIRECT_TABLE_END; ++at) {
    const uint16_t target = indirect_address_for_slot(indirect_data_slot(at));
    s_ct[at] = target != 0u && is_indirect_target_valid(target) ? s_ct[target] : 0u;
  }
  return s_ct + address;
}

int k1_dxl_table_read(uint16_t address, uint8_t *data, uint16_t length)
{
  if (data == NULL) return 0;
  const uint8_t *view = k1_dxl_table_read_view(address, length);
  if (view == NULL) return 0;
  if (data != view) memcpy(data, view, length);
  return 1;
}

uint16_t k1_dxl_table_size(void)
{
  return K1_CT_SIZE;
}

int k1_dxl_table_range_valid(uint16_t address, uint16_t length)
{
  return range_end(address, length) <= K1_CT_SIZE;
}

static int within(uint16_t address, uint32_t end, uint16_t start, uint16_t size)
{
  return address >= start && end <= (uint32_t)start + size;
}

static int passthrough_writable(uint16_t address, uint32_t end)
{
  return ((address == K1_CT_PASSTHROUGH_TARGET ||
           address == K1_CT_PASSTHROUGH_COMMAND) && end == address + 1u) ||
         within(address, end, K1_CT_PASSTHROUGH_BAUD, 4u) ||
         within(address, end, K1_CT_PASSTHROUGH_IDLE_TIMEOUT_MS, 4u) ||
         within(address, end, K1_CT_PASSTHROUGH_MAX_DURATION_MS, 4u);
}

static int bms_writable(uint16_t address, uint32_t end)
{
  return ((address == K1_CT_BMS_ENABLE ||
           address == K1_CT_BMS_CRSF_MIRROR_ENABLE) && end == address + 1u) ||
         within(address, end, K1_CT_BMS_BAUD, 4u) ||
         within(address, end, K1_CT_BMS_POLL_PERIOD_MS, 2u) ||
         within(address, end, K1_CT_BMS_STALE_TIMEOUT_MS, 2u);
}

/* Fields sharing a writable window may be sent together. Adjacent windows
 * with different owners must still reject writes across their boundary. */
static int direct_range_writable(uint16_t address, uint32_t end)
{
  if (address < K1_CT_PASSTHROUGH_TARGET) {
    return within(address, end, K1_CT_ID, K1_CT_RETURN_DELAY + 1u - K1_CT_ID) ||
           within(address, end, K1_CT_STATUS_RETURN_LEVEL, 1u) ||
           within(address, end, K1_CT_LED_MODE, K1_CT_NEOPIXEL_COUNT + 1u - K1_CT_LED_MODE);
  }
  if (address < K1_CT_CRSF_TELEMETRY_ENABLE) {
    return passthrough_writable(address, end);
  }
  if (address < K1_CT_BMS_ENABLE) {
    return within(address, end, K1_CT_CRSF_TELEMETRY_ENABLE,
                  K1_CT_CRSF_BATTERY_REMAINING + 1u - K1_CT_CRSF_TELEMETRY_ENABLE) ||
           within(address, end, K1_CT_MASTER_TIMEOUT_MS, 2u);
  }
  if (address < K1_CT_INDIRECT_ADDRESS_WRITE) {
    return bms_writable(address, end);
  }
  return within(address, end, K1_CT_FAULT_LOG_BASE + PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE, 4u) ||
         within(address, end, K1_CT_FAULT_LOG_BASE + PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND, 4u);
}

typedef enum {
  WRITE_REJECTED,
  WRITE_DIRECT,
  WRITE_MAPPING,
  WRITE_MAPPED_DATA
} write_path_t;

static write_path_t write_path(uint16_t address, uint16_t length)
{
  const uint32_t end = range_end(address, length);
  if (end > K1_CT_SIZE) return WRITE_REJECTED;
  if (is_indirect_address_range(address, length)) return WRITE_MAPPING;
  if (is_indirect_data_range(address, length)) return WRITE_MAPPED_DATA;
  return direct_range_writable(address, end) ? WRITE_DIRECT : WRITE_REJECTED;
}

int k1_dxl_table_range_writable(uint16_t address, uint16_t length)
{
  return write_path(address, length) != WRITE_REJECTED;
}

static int validate_indirect_address_update(uint16_t address,
                                            const uint8_t *data,
                                            uint16_t length)
{
  /* Only partial slots need an existing byte from the live table. Do
   * not publish any mapping until every target in the request is valid. */
  if (((address - K1_CT_INDIRECT_ADDRESS_WRITE) & 1u) != 0u) {
    if (!is_indirect_target_valid((uint16_t)s_ct[address - 1u] |
                                  (uint16_t)data[0] << 8u)) {
      return 0;
    }
    ++address;
    ++data;
    --length;
  }

  if ((length & 1u) != 0u) {
    --length;
    if (!is_indirect_target_valid((uint16_t)data[length] |
                                  (uint16_t)s_ct[address + length + 1u] << 8u)) {
      return 0;
    }
  }
  const uint8_t *end = data + length;
  while (data != end) {
    const uint16_t target = (uint16_t)data[0] | ((uint16_t)data[1] << 8u);
    if (!is_indirect_target_valid(target)) {
      return 0;
    }
    data += 2u;
  }
  return 1;
}

static int valid_byte(uint16_t address, uint8_t value)
{
  switch (address) {
  case K1_CT_ID:
    return value <= DXL_MAX_ID;
  case K1_CT_BAUD_RATE:
    return value == K1_DXL_BAUD_DEFAULT_INDEX && k1_dxl_baud_index_sanitize(value) == value;
  case K1_CT_RETURN_DELAY:
    return value <= 254u;
  case K1_CT_STATUS_RETURN_LEVEL:
    return value <= DXL_STATUS_RETURN_ALL;
  case K1_CT_LED_MODE:
    return value <= K1_LED_MODE_STATUS_AUTO;
  case K1_CT_STATUS_LED_POLICY:
    return value <= K1_STATUS_LED_POLICY_STATUS_ONLY;
  case K1_CT_NEOPIXEL_COUNT:
    return value > 0u && value <= K1_LED_COUNT_MAX;
  case K1_CT_PASSTHROUGH_TARGET:
    return value <= K1_PASSTHROUGH_TARGET_REMOTE2_ELRS;
  case K1_CT_PASSTHROUGH_COMMAND:
    return value == K1_PASSTHROUGH_COMMAND_ENTER || value == K1_PASSTHROUGH_COMMAND_EXIT;
  case K1_CT_CRSF_TELEMETRY_ENABLE:
  case K1_CT_BMS_ENABLE:
  case K1_CT_BMS_CRSF_MIRROR_ENABLE:
    return value <= 1u;
  case K1_CT_CRSF_TELEMETRY_RATE_HZ:
    return value > 0u && value <= 50u;
  case K1_CT_CRSF_TELEMETRY_FLAGS:
    return (value & (uint8_t)~K1_CRSF_TELEMETRY_FLAGS_SUPPORTED) == 0u;
  case K1_CT_CRSF_BATTERY_REMAINING:
    return value <= 100u;
  default:
    return 1;
  }
}

/* A partial write replaces only part of one validated little-endian field.
 * Compose its proposed value without changing the live control table. */
static uint32_t proposed_value(uint16_t field, uint16_t width,
                               uint16_t address, const uint8_t *data, uint16_t length)
{
  uint32_t value = 0u;
  const uint16_t start = address - field;
  for (uint16_t i = 0u; i < width; ++i) {
    const uint8_t byte = (i >= start && i < start + length)
                           ? data[i - start] : s_ct[field + i];
    value |= (uint32_t)byte << (8u * i);
  }
  return value;
}

/* Range authorization precedes this check for both direct and mapped writes.
 * The three BMS settings and the log command each own an entire window. */
static int valid_direct_write(uint16_t address, const uint8_t *data, uint16_t length)
{
  if (address < K1_CT_BMS_BAUD) {
    for (uint16_t i = 0; i < length; ++i) {
      if (!valid_byte(address + i, data[i])) return 0;
    }
    return 1;
  }
  const uint16_t clear = K1_CT_FAULT_LOG_BASE + PERSISTENT_FAULT_LOG_CT_CLEAR_COMMAND;
  if (address >= K1_CT_BMS_BAUD && address < K1_CT_BMS_BAUD + 4u) {
    const uint32_t value = proposed_value(K1_CT_BMS_BAUD, 4u, address, data, length);
    return value >= 1200u && value <= 2000000u;
  }
  if (address >= K1_CT_BMS_POLL_PERIOD_MS && address < K1_CT_BMS_POLL_PERIOD_MS + 2u) {
    const uint32_t value = proposed_value(K1_CT_BMS_POLL_PERIOD_MS, 2u, address, data, length);
    return value >= K1_BMS_MIN_POLL_PERIOD_MS && value <= 60000u;
  }
  if (address >= K1_CT_BMS_STALE_TIMEOUT_MS && address < K1_CT_BMS_STALE_TIMEOUT_MS + 2u) {
    const uint32_t value = proposed_value(K1_CT_BMS_STALE_TIMEOUT_MS, 2u, address, data, length);
    return value >= K1_BMS_MIN_STALE_TIMEOUT_MS && value <= 60000u;
  }
  if (address >= clear && address < clear + 4u) {
    const uint32_t value = proposed_value(clear, 4u, address, data, length);
    return value == 0u || value == PERSISTENT_FAULT_LOG_CLEAR_KEY;
  }
  /* The remaining writable field in this range selects a log record. */
  return 1;
}

static int valid_mapped_write(uint16_t first, const uint8_t *data, uint16_t length)
{
  /* Mapped bytes must be individually writable. Nested mappings and
   * unassigned slots may never resolve to an ordinary control register. */
  for (uint16_t i = 0u; i < length; ++i) {
    const uint16_t target = indirect_address_for_slot(first + i);
    if (target == 0u || !is_indirect_target_valid(target) ||
        !direct_range_writable(target, target + 1u) ||
        !valid_direct_write(target, data + i, 1u)) {
      return 0;
    }
  }
  return 1;
}

/* Each authorized direct write lies within one owner's window. A mapped
 * write calls this once per byte in the order supplied by the master. */
static uint8_t direct_change(uint16_t address)
{
  if (address >= K1_CT_LED_MODE && address <= K1_CT_NEOPIXEL_COUNT) {
    return K1_DXL_TABLE_WRITE_CHANGE_LED;
  }
  if (address >= K1_CT_PASSTHROUGH_TARGET &&
      address < K1_CT_PASSTHROUGH_MAX_DURATION_MS + 4u) {
    return K1_DXL_TABLE_WRITE_CHANGE_PASSTHROUGH;
  }
  if (address == K1_CT_BMS_ENABLE) {
    k1_dxl_table_publish_bms_fault();
  }
  if (address >= K1_CT_BMS_ENABLE && bms_writable(address, address + 1u)) {
    return K1_DXL_TABLE_WRITE_CHANGE_PERSIST;
  }
  return K1_DXL_TABLE_WRITE_CHANGE_NONE;
}

int k1_dxl_table_write(uint16_t address,
                       const uint8_t *data,
                       uint16_t length,
                       uint8_t *change_flags)
{
  uint8_t flags = K1_DXL_TABLE_WRITE_CHANGE_NONE;

  if (data == NULL || length == 0u) return 0;

  switch (write_path(address, length)) {
  case WRITE_MAPPED_DATA: {
    const uint16_t first = indirect_data_slot(address);
    if (!valid_mapped_write(first, data, length)) return 0;
    for (uint16_t i = 0u; i < length; ++i) {
      const uint16_t target = indirect_address_for_slot(first + i);
      s_ct[target] = data[i];
      flags |= direct_change(target);
    }
    break;
  }
  case WRITE_MAPPING:
    if (!validate_indirect_address_update(address, data, length)) return 0;
    memcpy(&s_ct[address], data, length);
    break;
  case WRITE_DIRECT:
    if (!valid_direct_write(address, data, length)) return 0;
    memcpy(&s_ct[address], data, length);
    if (range_touches(address, length,
                      K1_CT_FAULT_LOG_BASE +
                        PERSISTENT_FAULT_LOG_CT_QUERY_SEQUENCE,
                      4u)) {
      s_ct[K1_CT_FAULT_LOG_BASE +
           PERSISTENT_FAULT_LOG_CT_QUERY_STATUS] =
        PERSISTENT_FAULT_LOG_QUERY_BUSY;
    }
    flags |= direct_change(address);
    break;
  default:
    return 0;
  }

  if (change_flags != NULL) {
    *change_flags = flags;
  }

  return 1;
}
