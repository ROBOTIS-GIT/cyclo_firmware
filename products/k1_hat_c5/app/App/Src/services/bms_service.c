#include "services/bms_service.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#include "dxl/k1_dxl_ct.h"
#include "dxl/k1_dxl_table.h"
#include "mx_uart4.h"
#include "services/bms_modbus_protocol.h"
#include "services/bms_modbus_stream.h"
#include "stm32_hal.h"
#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_dma.h"

#define BMS_PROCESS_BUDGET 128u
#define BMS_TX_TIMEOUT_MS 20u
#define BMS_RESPONSE_TIMEOUT_MS 150u
#define BMS_RX_RING_SIZE 256u
#define BMS_RX_RING_MASK (BMS_RX_RING_SIZE - 1u)
#define BMS_TX_DMA_CHANNEL LL_LPDMA1_CH3
#define BMS_TX_DMA_REQUEST LL_LPDMA1_REQUEST_UART4_TX

#define BMS_VALID_VOLTAGE (1u << 0)
#define BMS_VALID_CURRENT (1u << 1)
#define BMS_VALID_SOC (1u << 2)
#define BMS_VALID_STATUS (1u << 3)
#define BMS_VALID_TTF (1u << 4)
#define BMS_VALID_TTE (1u << 5)
#define BMS_VALID_TEMP (1u << 6)
#define BMS_VALID_SOH (1u << 7)
#define BMS_VALID_RESERVED3 (1u << 10)

#define BMS_STATUS_OVER_VOLTAGE (1u << 0)
#define BMS_STATUS_UNDER_VOLTAGE (1u << 1)
#define BMS_STATUS_OVER_CURRENT (1u << 2)
#define BMS_STATUS_OVER_TEMP (1u << 4)
#define BMS_STATUS_UNDER_TEMP (1u << 5)
#define BMS_STATUS_BMU_ERROR (1u << 6)

typedef enum {
  BMS_TRANSACTION_IDLE = 0,
  BMS_TRANSACTION_TX_DMA,
  BMS_TRANSACTION_WAIT_UART_TC,
  BMS_TRANSACTION_WAIT_RESPONSE,
  BMS_TRANSACTION_VALIDATE,
  BMS_TRANSACTION_UPDATE
} bms_transaction_state_t;

static uint8_t s_tx_buffer[K1_BMS_MODBUS_REQUEST_SIZE];
static uint8_t s_rx_ring[BMS_RX_RING_SIZE];
static k1_bms_modbus_stream_t s_rx_stream;
static uint32_t s_active_baud;
static uint32_t s_last_poll_ms;
static uint32_t s_transaction_started_ms;
static uint32_t s_response_wait_started_ms;
static uint32_t s_last_packet_ms;
static uint32_t s_last_housekeeping_ms;
static uint32_t s_rx_byte_count;
static uint32_t s_tx_byte_count;
static uint32_t s_rx_frame_count;
static uint32_t s_crc_error_count;
static uint32_t s_timeout_count;
static uint32_t s_protocol_error_count;
static uint32_t s_uart_error_count;
static uint32_t s_rx_overflow_count;
static uint32_t s_unknown_fault_count;
static uint32_t s_status_mismatch_count;
static uint32_t s_exception_count;
static uint16_t s_service_error_flags;
static bms_transaction_state_t s_transaction_state;
static uint8_t s_initialized;
static uint8_t s_suspended;
static uint8_t s_seen_packet;
static volatile uint16_t s_rx_ring_head;
static volatile uint16_t s_rx_ring_tail;
static volatile uint8_t s_rx_ring_overflow_pending;
static volatile uint8_t s_uart_error_pending;

static void write_i16(uint16_t address, int16_t value)
{
  k1_dxl_table_write16(address, (uint16_t)value);
}

static uint16_t clamp_u16(uint32_t value)
{
  return value > 0xffffu ? 0xffffu : (uint16_t)value;
}

static uint8_t clamp_percent(uint16_t value)
{
  return value > 100u ? UINT8_MAX : (uint8_t)value;
}

static void set_state(uint8_t state)
{
  k1_dxl_table_write8(K1_CT_BMS_STATE, state);
}

static void update_error_flags(void)
{
  k1_dxl_table_write16(K1_CT_BMS_SERVICE_ERROR_FLAGS,
                       s_service_error_flags);
}

static void set_comm_status(uint8_t ok, uint8_t error)
{
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, ok);
  k1_dxl_table_write8(K1_CT_BMS_LAST_COMM_ERROR, error);
}

static void parser_reset(void)
{
  k1_bms_modbus_stream_reset(&s_rx_stream);
}

static void rx_ring_reset(void)
{
  s_rx_ring_head = 0u;
  s_rx_ring_tail = 0u;
  s_rx_ring_overflow_pending = 0u;
  s_uart_error_pending = 0u;
}

static void tx_dma_stop(void)
{
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_LPDMA1);
  UART4->CR3 &= ~USART_CR3_DMAT;
  LL_DMA_DisableChannel(BMS_TX_DMA_CHANNEL);
  LL_DMA_ResetChannel(BMS_TX_DMA_CHANNEL);
  LL_DMA_ClearFlag(BMS_TX_DMA_CHANNEL, LL_DMA_FLAG_ALL);
}

static void clear_transaction(void)
{
  s_transaction_state = BMS_TRANSACTION_IDLE;
  tx_dma_stop();
  parser_reset();
}

static void clear_transport(void)
{
  clear_transaction();
  rx_ring_reset();
  UART4->RQR = USART_RQR_RXFRQ | USART_RQR_TXFRQ;
  UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
               USART_ICR_PECF | USART_ICR_TCCF;
}

static uint32_t sanitized_baud(void)
{
  uint32_t baud = k1_dxl_table_read32(K1_CT_BMS_BAUD);

  if ((baud < 1200u) || (baud > 2000000u)) {
    baud = K1_BMS_DEFAULT_BAUD;
    k1_dxl_table_write32(K1_CT_BMS_BAUD, baud);
  }
  return baud;
}

static uint16_t sanitized_poll_period(void)
{
  uint16_t period = k1_dxl_table_read16(K1_CT_BMS_POLL_PERIOD_MS);

  if (period < K1_BMS_MIN_POLL_PERIOD_MS) {
    period = K1_BMS_MIN_POLL_PERIOD_MS;
    k1_dxl_table_write16(K1_CT_BMS_POLL_PERIOD_MS, period);
  }
  return period;
}

static uint16_t sanitized_stale_timeout(void)
{
  uint16_t timeout = k1_dxl_table_read16(K1_CT_BMS_STALE_TIMEOUT_MS);

  if (timeout < K1_BMS_MIN_STALE_TIMEOUT_MS) {
    timeout = K1_BMS_DEFAULT_STALE_TIMEOUT_MS;
    k1_dxl_table_write16(K1_CT_BMS_STALE_TIMEOUT_MS, timeout);
  }
  return timeout;
}

static bool configure_uart(uint32_t baud)
{
  if (HAL_UART_SetBaudRate(mx_uart4_uart_gethandle(), baud) != HAL_OK) {
    s_service_error_flags |= K1_BMS_ERROR_INIT;
    set_comm_status(0u, K1_BMS_COMM_ERROR_TRANSPORT);
    update_error_flags();
    return false;
  }

  UART4->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
  clear_transport();
  NVIC_ClearPendingIRQ(UART4_IRQn);
  NVIC_SetPriority(UART4_IRQn, 5u);
  NVIC_EnableIRQ(UART4_IRQn);
  UART4->CR3 |= USART_CR3_EIE;
  UART4->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
  s_active_baud = baud;
  s_initialized = 1u;
  s_service_error_flags &= (uint16_t)~K1_BMS_ERROR_INIT;
  update_error_flags();
  return true;
}

static void stop_uart(void)
{
  UART4->CR1 &= ~USART_CR1_RXNEIE_RXFNEIE;
  UART4->CR3 &= ~(USART_CR3_EIE | USART_CR3_DMAT);
  NVIC_DisableIRQ(UART4_IRQn);
  clear_transport();
  s_initialized = 0u;
  s_active_baud = 0u;
}

static uint32_t tx_dma_ctr1(void)
{
  return LL_DMA_SRC_ADDR_INCREMENTED |
         LL_DMA_SRC_DATA_WIDTH_BYTE |
         LL_DMA_DEST_ADDR_FIXED |
         LL_DMA_DEST_DATA_WIDTH_BYTE;
}

static uint32_t tx_dma_ctr2(void)
{
  return BMS_TX_DMA_REQUEST |
         LL_DMA_DIRECT_XFER_EVENT_BLOCK |
         LL_DMA_HARDWARE_REQUEST_BURST |
         LL_DMA_TRIGGER_POLARITY_MASKED |
         LL_DMA_TRIGGER_BLOCK_TRANSFER |
         LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
}

static void set_state_after_comm_error(uint32_t now_ms)
{
  if (s_seen_packet == 0u) {
    set_state(K1_BMS_STATE_ERROR);
  } else if ((now_ms - s_last_packet_ms) > sanitized_stale_timeout()) {
    set_state(K1_BMS_STATE_STALE);
  } else {
    set_state(K1_BMS_STATE_DEGRADED);
  }
}

static void transaction_failed(uint32_t now_ms,
                               uint16_t service_error,
                               uint8_t comm_error)
{
  clear_transaction();
  s_service_error_flags |= service_error;
  set_comm_status(0u, comm_error);
  update_error_flags();
  set_state_after_comm_error(now_ms);
}

static void tx_dma_poll(uint32_t now_ms)
{
  if (s_transaction_state == BMS_TRANSACTION_TX_DMA) {
    if (LL_DMA_IsActiveFlag_DTE(BMS_TX_DMA_CHANNEL) ||
        LL_DMA_IsActiveFlag_ULE(BMS_TX_DMA_CHANNEL) ||
        LL_DMA_IsActiveFlag_USE(BMS_TX_DMA_CHANNEL) ||
        LL_DMA_IsActiveFlag_TO(BMS_TX_DMA_CHANNEL)) {
      transaction_failed(now_ms,
                         K1_BMS_ERROR_DMA | K1_BMS_ERROR_TX_BUSY,
                         K1_BMS_COMM_ERROR_TRANSPORT);
      return;
    }

    if (LL_DMA_IsActiveFlag_TC(BMS_TX_DMA_CHANNEL)) {
      UART4->CR3 &= ~USART_CR3_DMAT;
      LL_DMA_DisableChannel(BMS_TX_DMA_CHANNEL);
      LL_DMA_ResetChannel(BMS_TX_DMA_CHANNEL);
      LL_DMA_ClearFlag(BMS_TX_DMA_CHANNEL, LL_DMA_FLAG_ALL);
      s_transaction_state = BMS_TRANSACTION_WAIT_UART_TC;
    }
  }

  if ((s_transaction_state == BMS_TRANSACTION_WAIT_UART_TC) &&
      ((UART4->ISR & USART_ISR_TC) != 0u)) {
    UART4->ICR = USART_ICR_TCCF;
    s_transaction_state = BMS_TRANSACTION_WAIT_RESPONSE;
    s_response_wait_started_ms = now_ms;
    s_service_error_flags &= (uint16_t)~(K1_BMS_ERROR_TX_BUSY |
                                         K1_BMS_ERROR_DMA);
    update_error_flags();
  }
}

static bool transmit_request(void)
{
  if (s_transaction_state != BMS_TRANSACTION_IDLE) {
    return false;
  }

  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_LPDMA1);
  tx_dma_stop();
  LL_DMA_ConfigControl(BMS_TX_DMA_CHANNEL, LL_DMA_PRIORITY_HIGH);
  LL_DMA_ConfigTransfer(BMS_TX_DMA_CHANNEL, tx_dma_ctr1());
  LL_DMA_ConfigChannelTransfer(BMS_TX_DMA_CHANNEL, tx_dma_ctr2());
  LL_DMA_SetBlkDataLength(BMS_TX_DMA_CHANNEL, sizeof(s_tx_buffer));
  LL_DMA_ConfigAddresses(BMS_TX_DMA_CHANNEL,
                         (uint32_t)s_tx_buffer,
                         (uint32_t)&UART4->TDR);
  LL_DMA_ClearFlag(BMS_TX_DMA_CHANNEL, LL_DMA_FLAG_ALL);

  UART4->ICR = USART_ICR_TCCF;
  UART4->CR3 |= USART_CR3_DMAT;
  LL_DMA_EnableChannel(BMS_TX_DMA_CHANNEL);
  s_transaction_state = BMS_TRANSACTION_TX_DMA;
  return true;
}

static void update_ages(uint32_t now_ms)
{
  uint32_t age;
  const uint8_t state = k1_dxl_table_read8(K1_CT_BMS_STATE);

  if (s_seen_packet == 0u) {
    k1_dxl_table_write16(K1_CT_BMS_LAST_PACKET_AGE_MS, 0xffffu);
    k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
    k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
    return;
  }

  age = now_ms - s_last_packet_ms;
  k1_dxl_table_write16(K1_CT_BMS_LAST_PACKET_AGE_MS, clamp_u16(age));
  if (age > sanitized_stale_timeout()) {
    k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
    k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
    if ((state == K1_BMS_STATE_ONLINE) ||
        (state == K1_BMS_STATE_DEGRADED) ||
        (state == K1_BMS_STATE_POLLING)) {
      set_state(K1_BMS_STATE_STALE);
    }
  } else {
    k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 0u);
  }
}

static void mirror_to_crsf(const k1_bms_modbus_snapshot_t *snapshot)
{
  const uint16_t voltage_mv =
    clamp_u16((uint32_t)snapshot->pack_voltage_raw * 100u);
  const int32_t current_ma = (int32_t)snapshot->current_raw * 100;
  const uint32_t draw_ma = current_ma < 0 ? (uint32_t)-current_ma : 0u;

  if (k1_dxl_table_read8(K1_CT_BMS_CRSF_MIRROR_ENABLE) == 0u) {
    return;
  }
  k1_dxl_table_write16(K1_CT_CRSF_BATTERY_VOLTAGE_MV, voltage_mv);
  k1_dxl_table_write16(K1_CT_CRSF_BATTERY_CURRENT_MA, clamp_u16(draw_ma));
  k1_dxl_table_write8(K1_CT_CRSF_BATTERY_REMAINING,
                      clamp_percent(snapshot->soc_percent));
}

static uint16_t status_flags_from_snapshot(
  const k1_bms_modbus_snapshot_t *snapshot)
{
  uint16_t flags = 0u;

  switch (snapshot->fault_code) {
    case 0x00u:
      break;
    case 0x01u:
      flags |= BMS_STATUS_OVER_VOLTAGE;
      break;
    case 0x02u:
      flags |= BMS_STATUS_UNDER_VOLTAGE;
      break;
    case 0x03u:
      flags |= BMS_STATUS_OVER_TEMP;
      break;
    case 0x04u:
      flags |= BMS_STATUS_UNDER_TEMP;
      break;
    case 0x05u:
      flags |= BMS_STATUS_OVER_CURRENT;
      break;
    default:
      flags |= BMS_STATUS_BMU_ERROR;
      break;
  }

  if ((snapshot->operating_state == 0x08u) &&
      (snapshot->fault_code == 0u)) {
    flags |= BMS_STATUS_BMU_ERROR;
  }
  return flags;
}

static void write_snapshot(const k1_bms_modbus_snapshot_t *snapshot,
                           uint32_t now_ms)
{
  const int32_t current_ma = (int32_t)snapshot->current_raw * 100;
  uint16_t valid_mask = BMS_VALID_VOLTAGE |
                              BMS_VALID_CURRENT |
                              BMS_VALID_STATUS |
                              BMS_VALID_TEMP |
                              BMS_VALID_RESERVED3;
  if (snapshot->soc_percent <= 100u) valid_mask |= BMS_VALID_SOC;
  if (snapshot->soh_percent <= 100u) valid_mask |= BMS_VALID_SOH;
  if (snapshot->time_to_full_min != UINT16_MAX) valid_mask |= BMS_VALID_TTF;
  if (snapshot->time_to_empty_min != UINT16_MAX) valid_mask |= BMS_VALID_TTE;

  k1_dxl_table_write16(K1_CT_BMS_VALID_MASK, valid_mask);
  k1_dxl_table_write16(K1_CT_BMS_STATUS_FLAGS,
                       status_flags_from_snapshot(snapshot));
  k1_dxl_table_write16(K1_CT_BMS_RAW_STATUS, snapshot->raw_status);
  k1_dxl_table_write16(K1_CT_BMS_RAW_FAULT, snapshot->raw_fault);
  k1_dxl_table_write8(K1_CT_BMS_FET_STATE, (uint8_t)snapshot->fet_state);
  k1_dxl_table_write8(K1_CT_BMS_OPERATING_STATE,
                      snapshot->operating_state);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_CODE, snapshot->fault_code);
  k1_dxl_table_write8(K1_CT_BMS_FAULT_ACTIVE,
                      snapshot->fault_active ? 1u : 0u);
  k1_dxl_table_publish_bms_fault();
  k1_dxl_table_write32(K1_CT_BMS_LAST_VALID_UPDATE_MS, now_ms);
  k1_dxl_table_write16(K1_CT_BMS_VOLTAGE_MV,
                       clamp_u16((uint32_t)snapshot->pack_voltage_raw * 100u));
  k1_dxl_table_write32(K1_CT_BMS_CURRENT_MA, (uint32_t)current_ma);
  k1_dxl_table_write8(K1_CT_BMS_SOC,
                      clamp_percent(snapshot->soc_percent));
  k1_dxl_table_write8(K1_CT_BMS_SOH,
                      clamp_percent(snapshot->soh_percent));
  write_i16(K1_CT_BMS_TEMPERATURE_DECI_C,
            snapshot->average_temperature_raw);
  k1_dxl_table_write16(K1_CT_BMS_TTF_MIN,
                       snapshot->time_to_full_min);
  k1_dxl_table_write16(K1_CT_BMS_TTE_MIN,
                       snapshot->time_to_empty_min);
  k1_dxl_table_write16(K1_CT_BMS_HARDWARE_VERSION_RAW,
                        snapshot->hardware_version_raw);
  k1_dxl_table_write16(K1_CT_BMS_FIRMWARE_VERSION_RAW,
                        snapshot->firmware_version_raw);
}

static bool handle_frame(const uint8_t *frame, size_t length, uint32_t now_ms)
{
  k1_bms_modbus_snapshot_t snapshot;
  k1_bms_modbus_result_t result;
  uint8_t exception_code = 0u;

  s_transaction_state = BMS_TRANSACTION_VALIDATE;
  result = k1_bms_modbus_parse_response(frame,
                                         length,
                                         &snapshot,
                                         &exception_code);

  if (result == K1_BMS_MODBUS_CRC_ERROR) {
    s_crc_error_count++;
    s_protocol_error_count++;
    s_rx_stream.malformed_seen = true;
    s_service_error_flags |= K1_BMS_ERROR_CRC;
    set_comm_status(0u, K1_BMS_COMM_ERROR_CRC);
    update_error_flags();
    s_transaction_state = BMS_TRANSACTION_WAIT_RESPONSE;
    return false;
  }
  if (result == K1_BMS_MODBUS_EXCEPTION) {
    s_exception_count++;
    s_protocol_error_count++;
    k1_dxl_table_write8(K1_CT_BMS_MODBUS_EXCEPTION, exception_code);
    transaction_failed(now_ms, K1_BMS_ERROR_PROTOCOL,
                       K1_BMS_COMM_ERROR_EXCEPTION);
    return true;
  }
  if (result != K1_BMS_MODBUS_OK) {
    s_protocol_error_count++;
    s_rx_stream.malformed_seen = true;
    s_service_error_flags |= K1_BMS_ERROR_PROTOCOL;
    set_comm_status(0u, K1_BMS_COMM_ERROR_PROTOCOL);
    update_error_flags();
    s_transaction_state = BMS_TRANSACTION_WAIT_RESPONSE;
    return false;
  }

  s_transaction_state = BMS_TRANSACTION_UPDATE;
  s_rx_frame_count++;
  s_last_packet_ms = now_ms;
  s_seen_packet = 1u;
  if (snapshot.unknown_fault) {
    s_unknown_fault_count++;
  }
  if (snapshot.status_mismatch) {
    s_status_mismatch_count++;
  }
  k1_dxl_table_write8(K1_CT_BMS_MODBUS_EXCEPTION, 0u);
  s_service_error_flags &= (uint16_t)~(K1_BMS_ERROR_TX_BUSY |
                                       K1_BMS_ERROR_UART |
                                       K1_BMS_ERROR_RX_OVERFLOW |
                                       K1_BMS_ERROR_TIMEOUT |
                                       K1_BMS_ERROR_CRC |
                                       K1_BMS_ERROR_PROTOCOL |
                                       K1_BMS_ERROR_DMA);
  update_error_flags();
  write_snapshot(&snapshot, now_ms);
  mirror_to_crsf(&snapshot);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 0u);
  set_comm_status(1u, K1_BMS_COMM_ERROR_NONE);
  set_state(K1_BMS_STATE_ONLINE);
  clear_transaction();
  return true;
}

static void process_rx(uint32_t now_ms)
{
  uint16_t budget = BMS_PROCESS_BUDGET;

  while ((budget > 0u) && (s_rx_ring_tail != s_rx_ring_head)) {
    const uint8_t *frame;
    size_t frame_length;
    const bool malformed_before = s_rx_stream.malformed_seen;
    const uint16_t tail = s_rx_ring_tail;
    const uint8_t byte = s_rx_ring[tail];
    s_rx_ring_tail = (uint16_t)((tail + 1u) & BMS_RX_RING_MASK);
    s_rx_byte_count++;
    budget--;

    if (s_transaction_state != BMS_TRANSACTION_WAIT_RESPONSE) {
      continue;
    }
    if (k1_bms_modbus_stream_feed(&s_rx_stream, byte,
                                  &frame, &frame_length)) {
      (void)handle_frame(frame, frame_length, now_ms);
    } else if (!malformed_before && s_rx_stream.malformed_seen) {
      s_protocol_error_count++;
    }
  }
}

static void flush_rx_ring(void)
{
  NVIC_DisableIRQ(UART4_IRQn);
  s_rx_ring_tail = s_rx_ring_head;
  s_rx_ring_overflow_pending = 0u;
  NVIC_ClearPendingIRQ(UART4_IRQn);
  NVIC_EnableIRQ(UART4_IRQn);
}

static void process_transport_errors(uint32_t now_ms)
{
  uint16_t service_errors = 0u;
  uint8_t comm_error = K1_BMS_COMM_ERROR_NONE;

  if (s_uart_error_pending != 0u) {
    s_uart_error_pending = 0u;
    s_uart_error_count++;
    UART4->RQR = USART_RQR_RXFRQ;
    service_errors |= K1_BMS_ERROR_UART;
    comm_error = K1_BMS_COMM_ERROR_UART;
  }

  if (s_rx_ring_overflow_pending != 0u) {
    s_rx_overflow_count++;
    flush_rx_ring();
    service_errors |= K1_BMS_ERROR_RX_OVERFLOW;
    comm_error = K1_BMS_COMM_ERROR_OVERFLOW;
  }

  if (service_errors != 0u) {
    transaction_failed(now_ms, service_errors, comm_error);
  }
}

static bool send_request(uint32_t now_ms)
{
  parser_reset();
  if (k1_bms_modbus_build_request(s_tx_buffer, sizeof(s_tx_buffer)) !=
      sizeof(s_tx_buffer)) {
    transaction_failed(now_ms, K1_BMS_ERROR_INIT,
                       K1_BMS_COMM_ERROR_TRANSPORT);
    return false;
  }
  if (!transmit_request()) {
    transaction_failed(now_ms, K1_BMS_ERROR_TX_BUSY,
                       K1_BMS_COMM_ERROR_TRANSPORT);
    return false;
  }

  s_tx_byte_count += sizeof(s_tx_buffer);
  s_last_poll_ms = now_ms;
  s_transaction_started_ms = now_ms;
  if (s_seen_packet == 0u &&
      k1_dxl_table_read8(K1_CT_BMS_STATE) == K1_BMS_STATE_IDLE) {
    set_state(K1_BMS_STATE_POLLING);
  }
  return true;
}

static void update_counters(void)
{
  k1_dxl_table_write32(K1_CT_BMS_RX_BYTE_COUNT, s_rx_byte_count);
  k1_dxl_table_write32(K1_CT_BMS_TX_BYTE_COUNT, s_tx_byte_count);
  k1_dxl_table_write32(K1_CT_BMS_RX_FRAME_COUNT, s_rx_frame_count);
  k1_dxl_table_write32(K1_CT_BMS_CRC_ERROR_COUNT, s_crc_error_count);
  k1_dxl_table_write32(K1_CT_BMS_TIMEOUT_COUNT, s_timeout_count);
  k1_dxl_table_write32(K1_CT_BMS_PROTOCOL_ERROR_COUNT,
                       s_protocol_error_count);
  k1_dxl_table_write32(K1_CT_BMS_UART_ERROR_COUNT, s_uart_error_count);
  k1_dxl_table_write32(K1_CT_BMS_RX_OVERFLOW_COUNT, s_rx_overflow_count);
  k1_dxl_table_write32(K1_CT_BMS_UNKNOWN_FAULT_COUNT,
                       s_unknown_fault_count);
  k1_dxl_table_write32(K1_CT_BMS_STATUS_MISMATCH_COUNT,
                       s_status_mismatch_count);
  k1_dxl_table_write32(K1_CT_BMS_MODBUS_EXCEPTION_COUNT,
                       s_exception_count);
}

void bms_service_init(void)
{
  parser_reset();
  k1_dxl_table_write16(K1_CT_BMS_HARDWARE_VERSION_RAW, UINT16_MAX);
  k1_dxl_table_write16(K1_CT_BMS_FIRMWARE_VERSION_RAW, UINT16_MAX);
  k1_dxl_table_write8(K1_CT_BMS_STATE, K1_BMS_STATE_DISABLED);
  k1_dxl_table_write8(K1_CT_BMS_MODBUS_EXCEPTION, 0u);
  k1_dxl_table_write16(K1_CT_BMS_LAST_PACKET_AGE_MS, 0xffffu);
  k1_dxl_table_write8(K1_CT_BMS_FET_STATE, K1_BMS_FET_UNKNOWN);
  k1_dxl_table_write8(K1_CT_BMS_DATA_STALE, 1u);
  set_comm_status(0u, K1_BMS_COMM_ERROR_NONE);
  clear_transport();
}

void bms_service_process(uint32_t now_ms)
{
  uint32_t baud;
  uint16_t period;

  if (s_last_housekeeping_ms != now_ms) {
    s_last_housekeeping_ms = now_ms;
    update_counters();
    update_error_flags();
    update_ages(now_ms);
  }

  if (s_suspended != 0u) {
    set_state(K1_BMS_STATE_PASSTHROUGH);
    return;
  }

  if (k1_dxl_table_read8(K1_CT_BMS_ENABLE) == 0u) {
    if (s_initialized != 0u) {
      stop_uart();
    }
    k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
    set_state(K1_BMS_STATE_DISABLED);
    return;
  }

  baud = sanitized_baud();
  period = sanitized_poll_period();
  if ((s_initialized == 0u) || (s_active_baud != baud)) {
    if (!configure_uart(baud)) {
      set_state(K1_BMS_STATE_ERROR);
      return;
    }
    set_state(K1_BMS_STATE_IDLE);
  }

  tx_dma_poll(now_ms);
  process_transport_errors(now_ms);
  process_rx(now_ms);

  if (((s_transaction_state == BMS_TRANSACTION_TX_DMA) ||
       (s_transaction_state == BMS_TRANSACTION_WAIT_UART_TC)) &&
      ((now_ms - s_transaction_started_ms) >= BMS_TX_TIMEOUT_MS)) {
    s_timeout_count++;
    transaction_failed(now_ms,
                       K1_BMS_ERROR_TIMEOUT | K1_BMS_ERROR_DMA,
                       K1_BMS_COMM_ERROR_TRANSPORT);
  }

  if ((s_transaction_state == BMS_TRANSACTION_WAIT_RESPONSE) &&
      ((now_ms - s_response_wait_started_ms) >=
       BMS_RESPONSE_TIMEOUT_MS)) {
    const k1_bms_modbus_result_t timeout_result =
      k1_bms_modbus_classify_timeout(s_rx_stream.length);
    s_timeout_count++;
    s_service_error_flags |= K1_BMS_ERROR_TIMEOUT;
    if ((timeout_result == K1_BMS_MODBUS_SHORT_FRAME) ||
        s_rx_stream.malformed_seen) {
      if (!s_rx_stream.malformed_seen) {
        s_protocol_error_count++;
      }
      s_service_error_flags |= K1_BMS_ERROR_PROTOCOL;
      transaction_failed(now_ms,
                         K1_BMS_ERROR_TIMEOUT | K1_BMS_ERROR_PROTOCOL,
                         K1_BMS_COMM_ERROR_PROTOCOL);
    } else {
      transaction_failed(now_ms, K1_BMS_ERROR_TIMEOUT,
                         K1_BMS_COMM_ERROR_TIMEOUT);
    }
  }

  if ((s_transaction_state == BMS_TRANSACTION_IDLE) &&
      ((now_ms - s_last_poll_ms) >= period)) {
    (void)send_request(now_ms);
  }
}

void bms_service_suspend(void)
{
  stop_uart();
  s_suspended = 1u;
  k1_dxl_table_write8(K1_CT_BMS_COMM_OK, 0u);
  set_state(K1_BMS_STATE_PASSTHROUGH);
}

bool bms_service_resume(void)
{
  s_suspended = 0u;
  set_state(k1_dxl_table_read8(K1_CT_BMS_ENABLE) != 0u ?
              K1_BMS_STATE_IDLE :
              K1_BMS_STATE_DISABLED);
  return true;
}

bool bms_service_is_active(void)
{
  return (s_initialized != 0u) && (s_suspended == 0u);
}

bool bms_service_transport_idle(void)
{
  return s_transaction_state == BMS_TRANSACTION_IDLE;
}

void UART4_IRQHandler(void)
{
  const uint32_t isr = UART4->ISR;

  if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) !=
      0u) {
    s_uart_error_pending = 1u;
    UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                 USART_ICR_NECF | USART_ICR_PECF;
  }

  while ((UART4->ISR & USART_ISR_RXNE_RXFNE) != 0u) {
    const uint8_t byte = (uint8_t)UART4->RDR;
    const uint16_t head = s_rx_ring_head;
    const uint16_t next = (uint16_t)((head + 1u) & BMS_RX_RING_MASK);

    if (next == s_rx_ring_tail) {
      s_rx_ring_overflow_pending = 1u;
      continue;
    }

    s_rx_ring[head] = byte;
    s_rx_ring_head = next;
  }
}
