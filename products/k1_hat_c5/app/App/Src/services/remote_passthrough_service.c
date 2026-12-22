#include "services/remote_passthrough_service.h"

#include "dxl/k1_dxl_ct.h"
#include "dxl/k1_dxl_table.h"
#include "mx_uart4.h"
#include "mx_usart1.h"
#include "platform/remote_uart5.h"
#include "services/c5_dxl_boot_service.h"
#include "services/bms_service.h"
#include "services/remote_crsf_service.h"
#include "stm32_hal.h"
#include "stm32c5xx.h"

#include <string.h>

#define PASSTHROUGH_QUEUE_SIZE 1024u
#define PASSTHROUGH_QUEUE_MASK (PASSTHROUGH_QUEUE_SIZE - 1u)
#define PASSTHROUGH_PROCESS_BUDGET 1024u
#define PASSTHROUGH_ESCAPE_GUARD_MS 1000u
#define PASSTHROUGH_HOST_CHUNK_SIZE 256u

typedef struct {
  uint8_t data[PASSTHROUGH_QUEUE_SIZE];
  uint16_t head;
  uint16_t tail;
} byte_queue_t;

static byte_queue_t s_host_to_remote;
static byte_queue_t s_remote_to_host;
static USART_TypeDef *s_remote_uart;
static uint32_t s_started_ms;
static uint32_t s_last_activity_ms;
static uint32_t s_last_host_rx_ms;
static uint32_t s_idle_timeout_ms;
static uint32_t s_max_duration_ms;
static uint16_t s_host_to_remote_overflow_count;
static uint16_t s_remote_to_host_overflow_count;
static uint8_t s_active;
static uint8_t s_target;
static uint8_t s_escape_index;
static uint8_t s_escape_pending[sizeof("+++K1DXL\r\n") - 1u];
static uint8_t s_host_rx_chunk[PASSTHROUGH_HOST_CHUNK_SIZE];
static uint8_t s_host_tx_chunk[PASSTHROUGH_HOST_CHUNK_SIZE];

static const uint8_t s_escape_sequence[] = "+++K1DXL\r\n";

static void queue_reset(byte_queue_t *q)
{
  q->head = 0u;
  q->tail = 0u;
}

static bool queue_empty(const byte_queue_t *q)
{
  return q->head == q->tail;
}

static bool queue_push(byte_queue_t *q, uint8_t value)
{
  const uint16_t next = (uint16_t)((q->head + 1u) & PASSTHROUGH_QUEUE_MASK);

  if (next == q->tail) {
    return false;
  }

  q->data[q->head] = value;
  q->head = next;
  return true;
}

static void note_host_to_remote_overflow(void)
{
  if (s_host_to_remote_overflow_count != 0xffffu) {
    s_host_to_remote_overflow_count++;
  }
  k1_dxl_table_write16(K1_CT_PASSTHROUGH_HOST_TO_REMOTE_OVERFLOW_COUNT,
                       s_host_to_remote_overflow_count);
}

static void note_remote_to_host_overflow(void)
{
  if (s_remote_to_host_overflow_count != 0xffffu) {
    s_remote_to_host_overflow_count++;
  }
  k1_dxl_table_write16(K1_CT_PASSTHROUGH_REMOTE_TO_HOST_OVERFLOW_COUNT,
                       s_remote_to_host_overflow_count);
}

static bool queue_pop(byte_queue_t *q, uint8_t *value)
{
  if (queue_empty(q)) {
    return false;
  }

  *value = q->data[q->tail];
  q->tail = (uint16_t)((q->tail + 1u) & PASSTHROUGH_QUEUE_MASK);
  return true;
}

static uint16_t queue_peek(const byte_queue_t *q, uint8_t *data,
                           uint16_t max_length)
{
  uint16_t length = 0u;

  while (length < max_length &&
         ((uint16_t)(q->tail + length) & PASSTHROUGH_QUEUE_MASK) != q->head) {
    data[length] = q->data[(uint16_t)(q->tail + length) &
                           PASSTHROUGH_QUEUE_MASK];
    length++;
  }
  return length;
}

static void queue_consume(byte_queue_t *q, uint16_t length)
{
  q->tail = (uint16_t)((q->tail + length) & PASSTHROUGH_QUEUE_MASK);
}

static void uart_clear(USART_TypeDef *uart)
{
  uart->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
              USART_ICR_PECF | USART_ICR_TCCF;
  uart->RQR = USART_RQR_RXFRQ | USART_RQR_TXFRQ;
}

static void uart_enable(USART_TypeDef *uart)
{
  uart->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

static bool is_elrs_target(uint8_t target)
{
  return target == K1_PASSTHROUGH_TARGET_REMOTE_ELRS ||
         target == K1_PASSTHROUGH_TARGET_REMOTE2_ELRS;
}

static remote_crsf_source_t remote_source(uint8_t target)
{
  return target == K1_PASSTHROUGH_TARGET_REMOTE2_ELRS ?
    REMOTE_CRSF_GROUP : REMOTE_CRSF_PERSONAL;
}

static bool configure_remote_uart(uint8_t target, uint32_t baud)
{
  if (target == K1_PASSTHROUGH_TARGET_REMOTE_ELRS) {
    if (HAL_UART_SetBaudRate(mx_usart1_uart_gethandle(), baud) != HAL_OK) {
      return false;
    }
    s_remote_uart = USART1;
  } else if (target == K1_PASSTHROUGH_TARGET_REMOTE2_ELRS) {
    if (HAL_UART_SetBaudRate(remote_uart5_gethandle(), baud) != HAL_OK) {
      return false;
    }
    s_remote_uart = UART5;
  } else if (target == K1_PASSTHROUGH_TARGET_BMS_RS485) {
    if (HAL_UART_SetBaudRate(mx_uart4_uart_gethandle(), baud) != HAL_OK) {
      return false;
    }
    s_remote_uart = UART4;
  } else {
    return false;
  }

  uart_clear(s_remote_uart);
  uart_enable(s_remote_uart);
  if (is_elrs_target(target) &&
      !remote_crsf_service_raw_rx_start_source(remote_source(target))) return false;
  return true;
}

static bool timeout_elapsed(uint32_t now_ms, uint32_t start_ms, uint32_t timeout_ms)
{
  return (timeout_ms != 0u) && ((now_ms - start_ms) >= timeout_ms);
}

static void flush_escape_pending(void)
{
  for (uint8_t i = 0u; i < s_escape_index; i++) {
    if (!queue_push(&s_host_to_remote, s_escape_pending[i])) {
      note_host_to_remote_overflow();
    }
  }
  s_escape_index = 0u;
}

static bool consume_escape_byte(uint8_t byte, uint32_t now_ms)
{
  if ((s_escape_index > 0u) &&
      ((now_ms - s_last_host_rx_ms) > PASSTHROUGH_ESCAPE_GUARD_MS)) {
    flush_escape_pending();
  }

  if (s_escape_index == 0u) {
    if (((now_ms - s_last_host_rx_ms) >= PASSTHROUGH_ESCAPE_GUARD_MS) &&
        (byte == s_escape_sequence[0])) {
      s_escape_pending[s_escape_index++] = byte;
      s_last_host_rx_ms = now_ms;
      return s_escape_index >= (sizeof(s_escape_sequence) - 1u);
    }
    s_last_host_rx_ms = now_ms;
    return false;
  }

  if (byte == s_escape_sequence[s_escape_index]) {
    s_escape_pending[s_escape_index++] = byte;
    s_last_host_rx_ms = now_ms;
    return s_escape_index >= (sizeof(s_escape_sequence) - 1u);
  }

  flush_escape_pending();
  s_last_host_rx_ms = now_ms;
  return false;
}

static void service_resume_owner(void)
{
  if (is_elrs_target(s_target)) {
    remote_crsf_service_raw_rx_stop_source(remote_source(s_target));
    (void)remote_crsf_service_resume_source(remote_source(s_target));
  } else if (s_target == K1_PASSTHROUGH_TARGET_BMS_RS485) {
    (void)bms_service_resume();
  }
}

static void stop_on_overflow(void)
{
  remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_ERROR);
}

void remote_passthrough_service_init(void)
{
  queue_reset(&s_host_to_remote);
  queue_reset(&s_remote_to_host);
  s_active = 0u;
  s_target = K1_PASSTHROUGH_TARGET_NONE;
  s_remote_uart = NULL;
  s_host_to_remote_overflow_count = 0u;
  s_remote_to_host_overflow_count = 0u;
  k1_dxl_table_write16(K1_CT_PASSTHROUGH_HOST_TO_REMOTE_OVERFLOW_COUNT, 0u);
  k1_dxl_table_write16(K1_CT_PASSTHROUGH_REMOTE_TO_HOST_OVERFLOW_COUNT, 0u);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_DXL);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_COMMAND, K1_PASSTHROUGH_COMMAND_EXIT);
}

bool remote_passthrough_service_start_from_ct(uint32_t now_ms)
{
  const uint8_t target = k1_dxl_table_read8(K1_CT_PASSTHROUGH_TARGET);
  uint32_t baud = k1_dxl_table_read32(K1_CT_PASSTHROUGH_BAUD);

  if (baud < 1200u || baud > 2000000u) {
    baud = K1_PASSTHROUGH_DEFAULT_BAUD;
    k1_dxl_table_write32(K1_CT_PASSTHROUGH_BAUD, baud);
  }

  if (s_active != 0u) {
    remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_EXITED);
  }

  if (is_elrs_target(target)) {
    if (!remote_crsf_service_suspend_source(remote_source(target))) {
      k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_ERROR);
      return false;
    }
  } else if (target == K1_PASSTHROUGH_TARGET_BMS_RS485) {
    bms_service_suspend();
  } else {
    k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_ERROR);
    return false;
  }

  if (!configure_remote_uart(target, baud)) {
    s_target = target;
    service_resume_owner();
    k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_ERROR);
    return false;
  }

  queue_reset(&s_host_to_remote);
  queue_reset(&s_remote_to_host);
  c5_dxl_boot_service_raw_begin();
  s_target = target;
  s_started_ms = now_ms;
  s_last_activity_ms = now_ms;
  s_last_host_rx_ms = now_ms - PASSTHROUGH_ESCAPE_GUARD_MS;
  s_idle_timeout_ms = k1_dxl_table_read32(K1_CT_PASSTHROUGH_IDLE_TIMEOUT_MS);
  s_max_duration_ms = k1_dxl_table_read32(K1_CT_PASSTHROUGH_MAX_DURATION_MS);
  s_escape_index = 0u;
  s_active = 1u;
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, K1_PASSTHROUGH_STATE_ACTIVE);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_COMMAND, K1_PASSTHROUGH_COMMAND_EXIT);
  return true;
}

void remote_passthrough_service_stop(uint8_t state)
{
  if (s_active == 0u) {
    return;
  }

  if (state == K1_PASSTHROUGH_STATE_EXITED) {
    flush_escape_pending();
  } else {
    s_escape_index = 0u;
  }
  s_active = 0u;
  if (s_remote_uart != NULL) {
    uart_clear(s_remote_uart);
  }
  c5_dxl_boot_service_raw_end();
  service_resume_owner();
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_STATE, state);
  k1_dxl_table_write8(K1_CT_PASSTHROUGH_COMMAND, K1_PASSTHROUGH_COMMAND_EXIT);
  s_target = K1_PASSTHROUGH_TARGET_NONE;
  s_remote_uart = NULL;
}

void remote_passthrough_service_process(uint32_t now_ms)
{
  uint16_t budget = PASSTHROUGH_PROCESS_BUDGET;

  if (s_active == 0u || s_remote_uart == NULL) {
    return;
  }

  while (budget > 0u) {
    uint16_t length;
    const uint16_t capacity = budget < sizeof(s_host_rx_chunk) ?
      budget : sizeof(s_host_rx_chunk);
    if (!c5_dxl_boot_service_raw_read(s_host_rx_chunk, capacity, &length)) {
      note_host_to_remote_overflow();
      stop_on_overflow();
      return;
    }
    if (length == 0u) {
      break;
    }
    for (uint16_t i = 0u; i < length; i++) {
      const uint8_t byte = s_host_rx_chunk[i];
      s_last_activity_ms = now_ms;
      budget--;
      if (consume_escape_byte(byte, now_ms)) {
        remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_EXITED);
        return;
      }
      if (s_escape_index == 0u) {
        if (!queue_push(&s_host_to_remote, byte)) {
          note_host_to_remote_overflow();
          stop_on_overflow();
          return;
        }
      }
    }
  }

  if (is_elrs_target(s_target)) {
    while (budget > 0u) {
      uint16_t length = 0u;
      const uint16_t capacity = budget < sizeof(s_host_tx_chunk) ?
        budget : sizeof(s_host_tx_chunk);
      if (!remote_crsf_service_raw_rx_read_source(remote_source(s_target),
                                                  s_host_tx_chunk, capacity, &length)) {
        stop_on_overflow();
        return;
      }
      if (length == 0u) break;
      s_last_activity_ms = now_ms;
      budget = (uint16_t)(budget - length);
      for (uint16_t i = 0u; i < length; ++i) {
        if (!queue_push(&s_remote_to_host, s_host_tx_chunk[i])) {
          note_remote_to_host_overflow();
          stop_on_overflow();
          return;
        }
      }
    }
  } else {
    while ((budget > 0u) && ((s_remote_uart->ISR & USART_ISR_RXNE_RXFNE) != 0u)) {
      const uint8_t byte = (uint8_t)s_remote_uart->RDR;
      s_last_activity_ms = now_ms;
      budget--;
      if (!queue_push(&s_remote_to_host, byte)) {
        note_remote_to_host_overflow();
        stop_on_overflow();
        return;
      }
    }
  }

  while ((budget > 0u) && !queue_empty(&s_host_to_remote) &&
         ((s_remote_uart->ISR & USART_ISR_TXE_TXFNF) != 0u)) {
    uint8_t byte;
    (void)queue_pop(&s_host_to_remote, &byte);
    s_remote_uart->TDR = byte;
    budget--;
  }

  if ((budget > 0u) && !queue_empty(&s_remote_to_host) &&
      !c5_dxl_boot_service_raw_tx_busy()) {
    uint16_t length = queue_peek(
        &s_remote_to_host, s_host_tx_chunk,
        (budget < sizeof(s_host_tx_chunk)) ? budget : sizeof(s_host_tx_chunk));
    if (length > 0u &&
        c5_dxl_boot_service_raw_write(s_host_tx_chunk, length)) {
      queue_consume(&s_remote_to_host, length);
      budget = (uint16_t)(budget - length);
    }
  }

  if (timeout_elapsed(now_ms, s_last_activity_ms, s_idle_timeout_ms)) {
    remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_TIMEOUT);
    return;
  }
  if (timeout_elapsed(now_ms, s_started_ms, s_max_duration_ms)) {
    remote_passthrough_service_stop(K1_PASSTHROUGH_STATE_TIMEOUT);
  }
}

bool remote_passthrough_service_is_active(void)
{
  return s_active != 0u;
}
