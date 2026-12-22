#include "services/remote_crsf_service.h"

#include "dxl/k1_dxl_ct.h"
#include "dxl/k1_dxl_table.h"
#include "cyclo_dma_ring.h"
#include "cyclo_startup_wait.h"
#include "cyclo_stm32_timebase.h"
#include "mx_usart1.h"
#include "platform/remote_uart5.h"
#include "services/remote_control_service.h"
#include "stm32_hal.h"
#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_dma.h"

#include <string.h>

#define REMOTE_CRSF_PROCESS_BYTE_BUDGET 128u
#define CRSF_RX_BUFFER_SIZE 512u
#define CRSF_RX_BUFFER_MASK (CRSF_RX_BUFFER_SIZE - 1u)
#define CRSF_RX_DMA_ERROR_FLAGS \
  (LL_DMA_FLAG_DTE | LL_DMA_FLAG_ULE | LL_DMA_FLAG_USE | LL_DMA_FLAG_TO)
#define CRSF_TX_BUFFER_SIZE 64u
#define CRSF_TX_BUFFER_MASK (CRSF_TX_BUFFER_SIZE - 1u)
#define CRSF_TX_DRAIN_TIMEOUT_US 2000u
#define CRSF_TX_DRAIN_MAX_POLLS 100000u
#define CRSF_RX_FLUSH_MAX_READS 16u
#define CRSF_RX_RECOVERY_RETRY_MS 50u
#define CRSF_PARTIAL_IDLE_TIMEOUT_MS 3u

#define CRSF_SYNC_BYTE 0xc8u
#define CRSF_FRAME_TYPE_BATTERY_SENSOR 0x08u
#define CRSF_FRAME_LENGTH_TYPE_CRC 2u
#define CRSF_BATTERY_PAYLOAD_SIZE 8u
#define CRSF_BATTERY_FRAME_SIZE (3u + CRSF_BATTERY_PAYLOAD_SIZE + 1u)


/* Last values observed by the foreground publisher. IRQ-owned counters are
 * sampled once per visit; later interrupts are visible on the next visit. */
typedef struct {
  uint32_t bytes, frames, generation;
  uint32_t uart_errors, overflows, tx_bytes, tx_drops;
  uint16_t flags, rc_age_ms, link_age_ms;
} remote_published_t;

typedef struct {
  USART_TypeDef *uart;
  DMA_Channel_TypeDef *dma;
  uint32_t dma_request, dma_clock;
  IRQn_Type uart_irq, dma_irq;
  hal_uart_handle_t *handle;
  uint8_t source;
  remote_crsf_input_t input;
  remote_published_t published;
  uint32_t started_ms, last_telemetry_ms;
  volatile uint32_t tx_byte_count, uart_error_count, rx_dma_wrap_count;
  uint32_t tx_drop_count, rx_overflow_count, rx_produced_total, rx_consumed_total;
  uint32_t rx_progress_ms, rx_retry_ms, rx_polled_ms;
  uint8_t rx_retry_wait, run_requested;
  volatile uint8_t rx_drop_pending, rx_restart_pending, rx_dma_active;
  uint8_t rx_ring[CRSF_RX_BUFFER_SIZE] __attribute__((aligned(32)));
  uint32_t rx_dma_node[LL_DMA_NODE_REGISTER_NUM] __attribute__((aligned(32)));
  uint8_t tx_ring[CRSF_TX_BUFFER_SIZE];
  volatile uint16_t tx_head, tx_tail;
} remote_crsf_context_t;
static remote_crsf_context_t s_remotes[REMOTE_CRSF_SOURCE_COUNT] = {
  { .uart = USART1, .dma = LPDMA1_CH1,
    .dma_request = LL_LPDMA1_REQUEST_USART1_RX,
    .dma_clock = LL_AHB1_GRP1_PERIPH_LPDMA1,
    .uart_irq = USART1_IRQn, .dma_irq = LPDMA1_CH1_IRQn, .source = 0 },
  { .uart = UART5, .dma = LPDMA2_CH0,
    .dma_request = LL_LPDMA2_REQUEST_UART5_RX,
    .dma_clock = LL_AHB1_GRP1_PERIPH_LPDMA2,
    .uart_irq = UART5_IRQn, .dma_irq = LPDMA2_CH0_IRQn, .source = 1 },
};

_Static_assert((CRSF_RX_BUFFER_SIZE & (CRSF_RX_BUFFER_SIZE - 1u)) == 0u,
               "CRSF RX buffer size must be a power of two");
_Static_assert((CRSF_TX_BUFFER_SIZE & (CRSF_TX_BUFFER_SIZE - 1u)) == 0u,
               "CRSF TX buffer size must be a power of two");
_Static_assert(CRSF_BATTERY_FRAME_SIZE < CRSF_TX_BUFFER_SIZE,
               "CRSF battery frame must fit in the TX queue");

static uint32_t wait_cycles(void *context)
{
  (void)context;
  return cyclo_stm32_timebase_cycles_now();
}

static void uart_error_count_increment_foreground(remote_crsf_context_t *ctx)
{
  const uint32_t primask = __get_PRIMASK();

  __disable_irq();
  ctx->uart_error_count++;
  if (primask == 0u) {
    __enable_irq();
  }
}

static void write_u16_be(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)(value >> 8u);
  data[1] = (uint8_t)(value & 0xffu);
}

static void write_u24_be(uint8_t *data, uint32_t value)
{
  if (value > 0xffffffu) {
    value = 0xffffffu;
  }
  data[0] = (uint8_t)(value >> 16u);
  data[1] = (uint8_t)(value >> 8u);
  data[2] = (uint8_t)(value & 0xffu);
}

static bool tx_queue_empty(remote_crsf_context_t *ctx)
{
  return ctx->tx_head == ctx->tx_tail;
}

static bool tx_in_progress(remote_crsf_context_t *ctx)
{
  return !tx_queue_empty(ctx) ||
         ((ctx->uart->CR1 & (USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE)) != 0u);
}

static void tx_queue_reset(remote_crsf_context_t *ctx)
{
  ctx->uart->CR1 &= ~(USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE);
  ctx->tx_head = 0u;
  ctx->tx_tail = 0u;
}

static bool tx_queue_push_frame(remote_crsf_context_t *ctx, const uint8_t *data, uint8_t length)
{
  const uint32_t primask = __get_PRIMASK();
  uint16_t head;
  uint16_t tail;
  uint16_t free_bytes;

  if ((data == NULL) || (length == 0u)) {
    return false;
  }

  __disable_irq();
  head = ctx->tx_head;
  tail = ctx->tx_tail;
  free_bytes = (uint16_t)((tail - head - 1u) & CRSF_TX_BUFFER_MASK);
  if (length > free_bytes) {
    ctx->tx_drop_count++;
    if (primask == 0u) {
      __enable_irq();
    }
    return false;
  }

  for (uint8_t i = 0u; i < length; i++) {
    ctx->tx_ring[head] = data[i];
    head = (uint16_t)((head + 1u) & CRSF_TX_BUFFER_MASK);
  }

  /* Publish the complete frame at once so the ISR cannot transmit a prefix. */
  __DMB();
  ctx->tx_head = head;
  ctx->uart->CR1 |= USART_CR1_TXEIE_TXFNFIE;
  if (primask == 0u) {
    __enable_irq();
  }
  return true;
}

static bool tx_queue_pop(remote_crsf_context_t *ctx, uint8_t *value)
{
  const uint16_t tail = ctx->tx_tail;

  if ((value == NULL) || (tail == ctx->tx_head)) {
    return false;
  }

  *value = ctx->tx_ring[tail];
  ctx->tx_tail = (uint16_t)((tail + 1u) & CRSF_TX_BUFFER_MASK);
  return true;
}

static bool tx_is_idle(void *context)
{
  return !tx_in_progress(context);
}

static bool tx_wait_idle(remote_crsf_context_t *ctx)
{
  const uint32_t ticks = (SystemCoreClock / 1000000u) * CRSF_TX_DRAIN_TIMEOUT_US;
  const cyclo_startup_wait_config_t wait = {
    .ready = tx_is_idle, .ready_context = ctx,
    .now = wait_cycles, .now_context = NULL,
    .timeout_ticks = ticks != 0u ? ticks : 1u,
    .max_polls = CRSF_TX_DRAIN_MAX_POLLS,
  };
  return cyclo_startup_wait_until(&wait) == CYCLO_STARTUP_WAIT_READY;
}

static void send_battery_telemetry(remote_crsf_context_t *ctx)
{
  uint8_t frame[CRSF_BATTERY_FRAME_SIZE];
  const uint32_t voltage_mv = k1_dxl_table_read16(K1_CT_CRSF_BATTERY_VOLTAGE_MV);
  uint32_t current_ma = k1_dxl_table_read16(K1_CT_CRSF_BATTERY_CURRENT_MA);
  const uint32_t capacity_mah = k1_dxl_table_read32(K1_CT_CRSF_BATTERY_CAPACITY_MAH);
  uint8_t remaining = k1_dxl_table_read8(K1_CT_CRSF_BATTERY_REMAINING);

  if (k1_dxl_table_read8(K1_CT_BMS_CRSF_MIRROR_ENABLE) != 0u) {
    if (remaining > 100u ||
        (k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & 0x07u) != 0x07u) {
      return;
    }
    const int32_t signed_ma = (int32_t)k1_dxl_table_read32(K1_CT_BMS_CURRENT_MA);
    /* Unsigned subtraction also handles INT32_MIN without signed overflow. */
    current_ma = signed_ma < 0 ? 0u - (uint32_t)signed_ma : 0u;
  }
  const uint32_t current_deci_a = (current_ma + 50u) / 100u;

  if (remaining > 100u) {
    remaining = 100u;
  }

  frame[0] = CRSF_SYNC_BYTE;
  frame[1] = (uint8_t)(CRSF_BATTERY_PAYLOAD_SIZE + CRSF_FRAME_LENGTH_TYPE_CRC);
  frame[2] = CRSF_FRAME_TYPE_BATTERY_SENSOR;
  write_u16_be(&frame[3], (uint16_t)((voltage_mv + 50u) / 100u));
  write_u16_be(&frame[5], current_deci_a > UINT16_MAX ? UINT16_MAX :
                               (uint16_t)current_deci_a);
  write_u24_be(&frame[7], capacity_mah);
  frame[10] = remaining;
  frame[11] = remote_crsf_crc(&frame[2], (uint8_t)(CRSF_BATTERY_PAYLOAD_SIZE + 1u));
  (void)tx_queue_push_frame(ctx, frame, sizeof(frame));
}

static bool battery_telemetry_is_fresh(void)
{
  const uint8_t state = k1_dxl_table_read8(K1_CT_BMS_STATE);

  if (k1_dxl_table_read8(K1_CT_BMS_CRSF_MIRROR_ENABLE) == 0u) {
    return true;
  }

  return (k1_dxl_table_read8(K1_CT_BMS_ENABLE) != 0u) &&
         (state != K1_BMS_STATE_DISABLED) &&
         (state != K1_BMS_STATE_PASSTHROUGH) &&
         (k1_dxl_table_read8(K1_CT_BMS_COMM_OK) != 0u) &&
         (k1_dxl_table_read8(K1_CT_BMS_DATA_STALE) == 0u) &&
         ((k1_dxl_table_read16(K1_CT_BMS_VALID_MASK) & 0x07u) == 0x07u) &&
         (k1_dxl_table_read8(K1_CT_BMS_SOC) <= 100u);
}

static void process_telemetry(remote_crsf_context_t *ctx, uint32_t now_ms)
{
  if (ctx->source != REMOTE_CRSF_PERSONAL) return;
  uint8_t rate_hz;
  uint32_t period_ms;

  if (k1_dxl_table_read8(K1_CT_CRSF_TELEMETRY_ENABLE) == 0u) {
    return;
  }
  if ((k1_dxl_table_read8(K1_CT_CRSF_TELEMETRY_FLAGS) &
       K1_CRSF_TELEMETRY_FLAG_BATTERY) == 0u) {
    return;
  }
  if (!battery_telemetry_is_fresh()) {
    return;
  }

  rate_hz = k1_dxl_table_read8(K1_CT_CRSF_TELEMETRY_RATE_HZ);
  if (rate_hz == 0u) {
    rate_hz = K1_CRSF_DEFAULT_TELEMETRY_RATE_HZ;
  }
  period_ms = 1000u / rate_hz;
  if (period_ms == 0u) {
    period_ms = 1u;
  }

  if ((now_ms - ctx->last_telemetry_ms) >= period_ms) {
    ctx->last_telemetry_ms = now_ms;
    send_battery_telemetry(ctx);
  }
}

static uint16_t rx_dma_get_head(remote_crsf_context_t *ctx)
{
  uint32_t remaining = LL_DMA_GetBlkDataLength(ctx->dma);

  if (remaining > CRSF_RX_BUFFER_SIZE) {
    remaining = 0u;
  }

  return (uint16_t)((CRSF_RX_BUFFER_SIZE - remaining) & CRSF_RX_BUFFER_MASK);
}

static uint32_t rx_dma_get_produced_total(remote_crsf_context_t *ctx)
{
  const uint32_t primask = __get_PRIMASK();
  uint32_t wraps;
  uint16_t head;

  __disable_irq();
  wraps = ctx->rx_dma_wrap_count;
  head = rx_dma_get_head(ctx);

  /* A block may complete between the first position read and this flag read.
   * Account for it here and resample the position after the wrap. */
  if (LL_DMA_IsActiveFlag_TC(ctx->dma)) {
    LL_DMA_ClearFlag(ctx->dma, LL_DMA_FLAG_TC);
    wraps++;
    ctx->rx_dma_wrap_count = wraps;
    head = rx_dma_get_head(ctx);
  }
  if (primask == 0u) {
    __enable_irq();
  }

  return cyclo_dma_ring_producer_count(wraps, head, CRSF_RX_BUFFER_SIZE);
}

static void rx_ring_reset(remote_crsf_context_t *ctx)
{
  ctx->rx_dma_wrap_count = 0u;
  ctx->rx_produced_total = 0u;
  ctx->rx_consumed_total = 0u;
  ctx->rx_drop_pending = 0u;
  ctx->rx_restart_pending = 0u;
}

static uint32_t rx_dma_ctr1(void)
{
  return LL_DMA_SRC_ADDR_FIXED |
         LL_DMA_SRC_DATA_WIDTH_BYTE |
         LL_DMA_DEST_ADDR_INCREMENTED |
         LL_DMA_DEST_DATA_WIDTH_BYTE;
}

static uint32_t rx_dma_ctr2(remote_crsf_context_t *ctx)
{
  return ctx->dma_request |
         LL_DMA_DIRECT_XFER_EVENT_BLOCK |
         LL_DMA_HARDWARE_REQUEST_BURST |
         LL_DMA_TRIGGER_POLARITY_MASKED |
         LL_DMA_TRIGGER_BLOCK_TRANSFER |
         LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
}

static void rx_dma_prepare_node(remote_crsf_context_t *ctx)
{
  const uint32_t node_addr = (uint32_t)ctx->rx_dma_node;

  ctx->rx_dma_node[LL_DMA_NODE_CTR1_REG_OFFSET] = rx_dma_ctr1();
  ctx->rx_dma_node[LL_DMA_NODE_CTR2_REG_OFFSET] = rx_dma_ctr2(ctx);
  ctx->rx_dma_node[LL_DMA_NODE_CBR1_REG_OFFSET] = CRSF_RX_BUFFER_SIZE;
  ctx->rx_dma_node[LL_DMA_NODE_CSAR_REG_OFFSET] = (uint32_t)&ctx->uart->RDR;
  ctx->rx_dma_node[LL_DMA_NODE_CDAR_REG_OFFSET] = (uint32_t)ctx->rx_ring;
  ctx->rx_dma_node[LL_DMA_NODE_CLLR_REG_OFFSET] =
    LL_DMA_UPDATE_ALL | (node_addr & DMA_CLLR_LA);
}

static void rx_dma_stop(remote_crsf_context_t *ctx)
{
  NVIC_DisableIRQ(ctx->dma_irq);
  LL_DMA_DisableIT_TC(ctx->dma);
  LL_DMA_DisableIT_DTE(ctx->dma);
  LL_DMA_DisableIT_ULE(ctx->dma);
  LL_DMA_DisableIT_USE(ctx->dma);
  LL_DMA_DisableIT_TO(ctx->dma);
  ctx->uart->CR1 &= ~USART_CR1_RXNEIE_RXFNEIE;
  ctx->uart->CR3 &= ~USART_CR3_DMAR;
  LL_DMA_DisableChannel(ctx->dma);
  LL_DMA_ResetChannel(ctx->dma);
  LL_DMA_ClearFlag(ctx->dma, LL_DMA_FLAG_ALL);
  NVIC_ClearPendingIRQ(ctx->dma_irq);
  ctx->rx_dma_active = 0u;
}

static bool rx_dma_start(remote_crsf_context_t *ctx)
{
  const uint32_t node_addr = (uint32_t)ctx->rx_dma_node;

  LL_AHB1_GRP1_EnableClock(ctx->dma_clock);
  rx_dma_stop(ctx);
  rx_ring_reset(ctx);
  rx_dma_prepare_node(ctx);

  LL_DMA_SetLinkedListBaseAddr(ctx->dma,
                               node_addr & DMA_CLBAR_LBA);
  LL_DMA_ConfigControl(ctx->dma,
                       LL_DMA_PRIORITY_HIGH | LL_DMA_LINKEDLIST_EXECUTION_Q);
  LL_DMA_ConfigTransfer(ctx->dma, rx_dma_ctr1());
  LL_DMA_ConfigChannelTransfer(ctx->dma, rx_dma_ctr2(ctx));
  LL_DMA_SetBlkDataLength(ctx->dma, CRSF_RX_BUFFER_SIZE);
  LL_DMA_ConfigAddresses(ctx->dma,
                         (uint32_t)&ctx->uart->RDR,
                         (uint32_t)ctx->rx_ring);
  LL_DMA_ConfigLinkUpdate(ctx->dma,
                          LL_DMA_UPDATE_ALL,
                          node_addr & DMA_CLLR_LA);
  LL_DMA_ClearFlag(ctx->dma, LL_DMA_FLAG_ALL);
  LL_DMA_EnableIT_TC(ctx->dma);
  LL_DMA_EnableIT_DTE(ctx->dma);
  LL_DMA_EnableIT_ULE(ctx->dma);
  LL_DMA_EnableIT_USE(ctx->dma);
  LL_DMA_EnableIT_TO(ctx->dma);

  ctx->uart->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
                USART_ICR_PECF;
  ctx->uart->RQR = USART_RQR_RXFRQ;
  for (unsigned n = 0; n < CRSF_RX_FLUSH_MAX_READS &&
       (ctx->uart->ISR & USART_ISR_RXNE_RXFNE) != 0u; ++n) {
    (void)ctx->uart->RDR;
  }
  if ((ctx->uart->ISR & USART_ISR_RXNE_RXFNE) != 0u) {
    return false;
  }
  NVIC_ClearPendingIRQ(ctx->uart_irq);
  NVIC_SetPriority(ctx->uart_irq, 5u);
  NVIC_EnableIRQ(ctx->uart_irq);
  NVIC_ClearPendingIRQ(ctx->dma_irq);
  NVIC_SetPriority(ctx->dma_irq, 5u);
  NVIC_EnableIRQ(ctx->dma_irq);
  ctx->uart->CR3 |= USART_CR3_EIE;
  ctx->uart->CR1 &= ~USART_CR1_RXNEIE_RXFNEIE;
  LL_DMA_EnableChannel(ctx->dma);
  ctx->uart->CR3 |= USART_CR3_DMAR;
  ctx->rx_dma_active = 1u;
  return true;
}

static void rx_dma_recover(remote_crsf_context_t *ctx, uint32_t now_ms)
{
  if (!ctx->input.faulted) remote_crsf_input_invalidate(&ctx->input);
  if (ctx->rx_retry_wait &&
      (uint32_t)(now_ms - ctx->rx_retry_ms) < CRSF_RX_RECOVERY_RETRY_MS) return;
  const bool ready = rx_dma_start(ctx);
  /* An IRQ may request another restart after DMA is enabled. Do not erase it. */
  if (!ready) ctx->rx_restart_pending = 1u;
  ctx->rx_retry_wait = !ready;
  ctx->rx_retry_ms = ctx->rx_progress_ms = now_ms;
  if (!ready) uart_error_count_increment_foreground(ctx);
}

static void rx_dma_poll(remote_crsf_context_t *ctx, uint32_t now_ms)
{
  uint32_t produced;
  uint32_t pending;
  uint8_t drop_pending;
  uint8_t restart_pending;

  if (ctx->rx_restart_pending != 0u) {
    rx_dma_recover(ctx, now_ms);
    return;
  }
  if (ctx->rx_dma_active == 0u) {
    return;
  }

  produced = rx_dma_get_produced_total(ctx);

  {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (LL_DMA_IsActiveFlag_DTE(ctx->dma) ||
        LL_DMA_IsActiveFlag_ULE(ctx->dma) ||
        LL_DMA_IsActiveFlag_USE(ctx->dma) ||
        LL_DMA_IsActiveFlag_TO(ctx->dma)) {
      ctx->uart_error_count++;
      ctx->rx_restart_pending = 1u;
      LL_DMA_ClearFlag(ctx->dma, CRSF_RX_DMA_ERROR_FLAGS);
    }
    restart_pending = ctx->rx_restart_pending;
    if (primask == 0u) {
      __enable_irq();
    }
  }

  if (restart_pending != 0u) {
    rx_dma_recover(ctx, now_ms);
    return;
  }

  pending = cyclo_dma_ring_pending(produced, ctx->rx_consumed_total);
  const uint32_t poll_gap_ms = now_ms - ctx->rx_polled_ms;
  ctx->rx_polled_ms = now_ms;
  {
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    drop_pending = ctx->rx_drop_pending;
    ctx->rx_drop_pending = 0u;
    if (primask == 0u) {
      __enable_irq();
    }
  }
  if (cyclo_dma_ring_overrun(produced, ctx->rx_consumed_total,
                             CRSF_RX_BUFFER_SIZE) ||
      (drop_pending != 0u)) {
    if (pending >= CRSF_RX_BUFFER_SIZE) {
      ctx->rx_overflow_count++;
      uart_error_count_increment_foreground(ctx);
    }
    ctx->rx_consumed_total = produced;
    ctx->rx_produced_total = produced;
    remote_crsf_input_invalidate(&ctx->input);
    return;
  }

  if (ctx->rx_produced_total != produced) ctx->rx_progress_ms = now_ms;
  ctx->rx_produced_total = produced;
  /* DMA has no per-byte timestamps. After a long foreground gap, buffered
   * bytes cannot prove a fresh STOP release; wait for the next complete frame. */
  if (poll_gap_ms > REMOTE_RC_TIMEOUT_MS &&
      (pending != 0u || ctx->input.state != 0u)) {
    ctx->rx_consumed_total = produced;
    remote_crsf_input_invalidate(&ctx->input);
  }
}

static int rx_ring_pop(remote_crsf_context_t *ctx, uint8_t *value)
{
  uint16_t index;

  if ((value == NULL) ||
      (ctx->rx_consumed_total == ctx->rx_produced_total)) {
    return 0;
  }

  index = (uint16_t)(ctx->rx_consumed_total & CRSF_RX_BUFFER_MASK);
  *value = ctx->rx_ring[index];
  ctx->rx_consumed_total++;
  return 1;
}

static void clear_errors(remote_crsf_context_t *ctx)
{
  const uint32_t primask = __get_PRIMASK();
  uint32_t errors;

  __disable_irq();
  errors = ctx->uart->ISR & (USART_ISR_ORE | USART_ISR_FE |
                          USART_ISR_NE | USART_ISR_PE);
  if (errors != 0u) {
    ctx->uart_error_count++;
    ctx->uart->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                  USART_ICR_NECF | USART_ICR_PECF;
    if ((errors & USART_ISR_ORE) != 0u) {
      ctx->uart->RQR = USART_RQR_RXFRQ;
    }
    ctx->rx_drop_pending = 1u;
  }
  if (primask == 0u) {
    __enable_irq();
  }
}

static void uart_irq(remote_crsf_context_t *ctx)
{
  const uint32_t errors = ctx->uart->ISR & (USART_ISR_ORE | USART_ISR_FE |
                                         USART_ISR_NE | USART_ISR_PE);
  uint8_t tx_byte;

  if (errors != 0u) {
    ctx->uart_error_count++;
    ctx->uart->ICR = USART_ICR_ORECF | USART_ICR_FECF |
                  USART_ICR_NECF | USART_ICR_PECF;

    if ((errors & USART_ISR_ORE) != 0u) {
      ctx->uart->RQR = USART_RQR_RXFRQ;
    }
    ctx->rx_drop_pending = 1u;
  }

  if (((ctx->uart->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0u) &&
      ((ctx->uart->ISR & USART_ISR_TXE_TXFNF) != 0u)) {
    if (tx_queue_pop(ctx, &tx_byte)) {
      ctx->uart->TDR = tx_byte;
      ctx->tx_byte_count++;
    } else {
      ctx->uart->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
      ctx->uart->CR1 |= USART_CR1_TCIE;
    }
  }

  if (((ctx->uart->CR1 & USART_CR1_TCIE) != 0u) &&
      ((ctx->uart->ISR & USART_ISR_TC) != 0u)) {
    ctx->uart->ICR = USART_ICR_TCCF;
    ctx->uart->CR1 &= ~USART_CR1_TCIE;
  }
}

static void dma_irq(remote_crsf_context_t *ctx)
{
  if (LL_DMA_IsActiveFlag_TC(ctx->dma)) {
    LL_DMA_ClearFlag(ctx->dma, LL_DMA_FLAG_TC);
    ctx->rx_dma_wrap_count++;
  }

  if (LL_DMA_IsActiveFlag_DTE(ctx->dma) ||
      LL_DMA_IsActiveFlag_ULE(ctx->dma) ||
      LL_DMA_IsActiveFlag_USE(ctx->dma) ||
      LL_DMA_IsActiveFlag_TO(ctx->dma)) {
    LL_DMA_ClearFlag(ctx->dma, CRSF_RX_DMA_ERROR_FLAGS);
    ctx->uart_error_count++;
    ctx->rx_restart_pending = 1u;
  }
}

static void publish_record(remote_crsf_context_t *ctx, bool force)
{
  const remote_crsf_input_t *r = &ctx->input;
  remote_published_t *last = &ctx->published;
  const bool personal = ctx->source == REMOTE_CRSF_PERSONAL;
  const uint16_t base = personal ? K1_CT_REMOTE1_BASE : K1_CT_REMOTE2_BASE;
  const bool valid = remote_crsf_input_valid(r);
  const bool link_valid = r->active && r->seen_link && r->link_age_ms <= REMOTE_LINK_TIMEOUT_MS;
  const uint16_t flags = (uint16_t)(r->active | (r->seen_rc << 1) |
    (valid << 2) | (r->seen_link << 3) | (link_valid << 4));
  const bool validity_changed = ((flags ^ last->flags) & (1u << 2)) != 0u;
  const uint32_t uart_errors = ctx->uart_error_count;
  const uint32_t tx_bytes = ctx->tx_byte_count;

  if (force || flags != last->flags) {
    last->flags = flags;
    k1_dxl_table_write16(base + K1_REMOTE_FLAGS, flags);
    if (personal) k1_dxl_table_write8(K1_CT_CRSF_FAILSAFE, !valid);
  }
  if (force || r->rc_age_ms != last->rc_age_ms) {
    last->rc_age_ms = r->rc_age_ms;
    k1_dxl_table_write16(base + K1_REMOTE_RC_AGE, r->rc_age_ms);
    if (personal) k1_dxl_table_write16(K1_CT_CRSF_LAST_FRAME_AGE_MS, r->rc_age_ms);
  }
  if (force || r->link_age_ms != last->link_age_ms) {
    last->link_age_ms = r->link_age_ms;
    k1_dxl_table_write16(base + K1_REMOTE_LINK_AGE, r->link_age_ms);
  }
  const bool new_rc = force || r->frames != last->frames;
  if (new_rc) {
    last->frames = r->frames;
    k1_dxl_table_write32(base + K1_REMOTE_FRAMES, r->frames);
    if (personal) k1_dxl_table_write32(K1_CT_CRSF_FRAME_COUNT, r->frames);
    /* STM32 and the CT both store the 16 channel words little-endian. */
    memcpy(k1_dxl_table_data() + base + K1_REMOTE_CHANNELS, r->channels, sizeof(r->channels));
  }
  if (personal && (new_rc || validity_changed)) {
    if (valid)
      memcpy(k1_dxl_table_data() + K1_CT_CRSF_CHANNELS, r->channels, sizeof(r->channels));
    else
      for (unsigned i = 0; i < REMOTE_CHANNEL_COUNT; ++i)
        k1_dxl_table_write16(K1_CT_CRSF_CHANNELS + 2u * i, 1500u);
  }
  if (force || r->bytes != last->bytes) {
    last->bytes = r->bytes;
    k1_dxl_table_write32(base + K1_REMOTE_RX_BYTES, r->bytes);
    k1_dxl_table_write32(base + K1_REMOTE_CRC_ERRORS, r->crc_errors);
    if (personal) {
      k1_dxl_table_write32(K1_CT_CRSF_RX_BYTE_COUNT, r->bytes);
      k1_dxl_table_write32(K1_CT_CRSF_CRC_FAIL_COUNT, r->crc_errors);
    }
    uint8_t *table = k1_dxl_table_data();
    if (force || memcmp(table + base + K1_REMOTE_LINK, r->link, sizeof(r->link)) != 0) {
      memcpy(table + base + K1_REMOTE_LINK, r->link, sizeof(r->link));
      if (personal) memcpy(table + K1_CT_CRSF_LINK_RSSI1, r->link, 9u);
    }
  }
  if (force || r->generation != last->generation) {
    last->generation = r->generation;
    k1_dxl_table_write32(base + K1_REMOTE_GENERATION, r->generation);
  }
  if (force || uart_errors != last->uart_errors || ctx->rx_overflow_count != last->overflows ||
      tx_bytes != last->tx_bytes || ctx->tx_drop_count != last->tx_drops) {
    last->uart_errors = uart_errors;
    last->overflows = ctx->rx_overflow_count;
    last->tx_bytes = tx_bytes;
    last->tx_drops = ctx->tx_drop_count;
    k1_dxl_table_write32(base + K1_REMOTE_UART_ERRORS, uart_errors);
    k1_dxl_table_write32(base + K1_REMOTE_OVERFLOWS, last->overflows);
    k1_dxl_table_write32(base + K1_REMOTE_TX_BYTES, tx_bytes);
    k1_dxl_table_write32(base + K1_REMOTE_TX_DROPS, last->tx_drops);
    if (personal) {
      k1_dxl_table_write32(K1_CT_CRSF_UART_ERROR_COUNT, uart_errors);
      k1_dxl_table_write32(K1_CT_CRSF_RX_OVERFLOW_COUNT, last->overflows);
      k1_dxl_table_write32(K1_CT_CRSF_TX_BYTE_COUNT, tx_bytes);
      k1_dxl_table_write32(K1_CT_CRSF_TX_DROP_COUNT, last->tx_drops);
    }
  }
  if (force) {
    k1_dxl_table_write8(base + K1_REMOTE_MODE, 0);
    k1_dxl_table_write8(base + K1_REMOTE_API, 0);
    k1_dxl_table_write16(base + K1_REMOTE_MIMIC_SLOT, UINT16_MAX);
  }
}

void remote_crsf_service_republish(void)
{
  for (unsigned i = 0; i < REMOTE_CRSF_SOURCE_COUNT; ++i)
    publish_record(&s_remotes[i], true);
}

static bool start(remote_crsf_context_t *ctx)
{
  ctx->run_requested = 1u;
  if (ctx->input.active) return true;
  if (!ctx->handle || HAL_UART_SetBaudRate(ctx->handle, K1_CRSF_DEFAULT_BAUD) != HAL_OK) {
    uart_error_count_increment_foreground(ctx);
    return false;
  }
  ctx->uart->RQR = USART_RQR_RXFRQ | USART_RQR_TXFRQ;
  ctx->uart->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF |
                    USART_ICR_PECF | USART_ICR_TCCF;
  ctx->uart->CR1 |= USART_CR1_RE | USART_CR1_UE;
  if (ctx->source == REMOTE_CRSF_PERSONAL) ctx->uart->CR1 |= USART_CR1_TE;
  else ctx->uart->CR1 &= ~USART_CR1_TE;
  tx_queue_reset(ctx);
  remote_crsf_input_invalidate(&ctx->input);
  if (!rx_dma_start(ctx)) return false;
  ctx->started_ms = HAL_GetTick();
  ctx->rx_progress_ms = ctx->started_ms;
  ctx->rx_polled_ms = ctx->started_ms;
  ctx->rx_retry_wait = 0u;
  ctx->input.active = 1;
  return true;
}

/* A maintenance session can own the DMA ring without running the CRSF parser. */
static void publish_remote2_driver_state(void)
{
  const remote_crsf_context_t *ctx = &s_remotes[REMOTE_CRSF_GROUP];
  const uint8_t state = ctx->input.active && ctx->rx_dma_active && !ctx->rx_restart_pending
                          ? K1_REMOTE2_READY : K1_REMOTE2_UNAVAILABLE;
  if (k1_dxl_table_read8(K1_CT_REMOTE2_DRIVER_STATE) != state)
    k1_dxl_table_write8(K1_CT_REMOTE2_DRIVER_STATE, state);
}

void remote_crsf_service_init(void)
{
  s_remotes[REMOTE_CRSF_PERSONAL].handle = mx_usart1_uart_gethandle();
  /* LPDMA2 CH1 belongs to DXL TX. Never reset the entire controller. */
  s_remotes[REMOTE_CRSF_GROUP].handle = remote_uart5_init();
  k1_dxl_table_write8(K1_CT_REMOTE2_APPLIED, K1_REMOTE2_ENABLED);
  for (unsigned i = 0; i < REMOTE_CRSF_SOURCE_COUNT; ++i) {
    remote_crsf_input_init(&s_remotes[i].input);
    const bool ready = start(&s_remotes[i]);
    if (!ready) {
      s_remotes[i].rx_retry_wait = 1u;
      s_remotes[i].rx_retry_ms = HAL_GetTick();
    }
    publish_record(&s_remotes[i], true);
  }
  publish_remote2_driver_state();
}
bool remote_crsf_service_start(void) { return start(&s_remotes[0]); }
bool remote_crsf_service_suspend_source(remote_crsf_source_t source)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return false;
  remote_crsf_context_t *ctx = &s_remotes[source];
  if (!ctx->handle || !ctx->run_requested) return false;
  ctx->run_requested = 0u;
  ctx->input.active = 0;
  if (!tx_wait_idle(ctx)) ctx->tx_drop_count++;
  tx_queue_reset(ctx);
  ctx->uart->RQR = USART_RQR_TXFRQ;
  rx_dma_stop(ctx);
  remote_crsf_input_invalidate(&ctx->input);
  if (source == REMOTE_CRSF_GROUP) publish_remote2_driver_state();
  publish_record(ctx, false);
  return true;
}
bool remote_crsf_service_resume_source(remote_crsf_source_t source)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return false;
  const bool ready = start(&s_remotes[source]);
  if (source == REMOTE_CRSF_GROUP) publish_remote2_driver_state();
  return ready;
}

bool remote_crsf_service_raw_rx_start_source(remote_crsf_source_t source)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return false;
  remote_crsf_context_t *ctx = &s_remotes[source];
  if (!ctx->handle) return false;
  if (ctx->run_requested || ctx->input.active) return false;
  return rx_dma_start(ctx);
}

void remote_crsf_service_raw_rx_stop_source(remote_crsf_source_t source)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return;
  remote_crsf_context_t *ctx = &s_remotes[source];
  if (!ctx->handle) return;
  rx_dma_stop(ctx);
  if (source == REMOTE_CRSF_GROUP) ctx->uart->CR1 &= ~USART_CR1_TE;
}

bool remote_crsf_service_raw_rx_read_source(remote_crsf_source_t source,
                                            uint8_t *data, uint16_t capacity,
                                            uint16_t *length)
{
  if (!length) return false;
  *length = 0u;
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return false;
  remote_crsf_context_t *ctx = &s_remotes[source];
  if (!data || !ctx->rx_dma_active || ctx->run_requested || ctx->input.active)
    return false;
  clear_errors(ctx);
  if (ctx->rx_drop_pending || ctx->rx_restart_pending ||
      (LL_DMA_IsActiveFlag_DTE(ctx->dma) || LL_DMA_IsActiveFlag_ULE(ctx->dma) ||
       LL_DMA_IsActiveFlag_USE(ctx->dma) || LL_DMA_IsActiveFlag_TO(ctx->dma)))
    return false;
  const uint32_t consumed = ctx->rx_consumed_total;
  const uint32_t produced = rx_dma_get_produced_total(ctx);
  if (cyclo_dma_ring_overrun(produced, consumed, CRSF_RX_BUFFER_SIZE)) {
    ctx->rx_overflow_count++;
    return false;
  }
  ctx->rx_produced_total = produced;
  uint16_t count = 0u;
  while (count < capacity && rx_ring_pop(ctx, &data[count])) count++;
  /* Detect overwrite/error during the copy too. Never forward a partial
   * stream after loss; the maintenance session must fail and be retried. */
  clear_errors(ctx);
  if (ctx->rx_drop_pending || ctx->rx_restart_pending ||
      cyclo_dma_ring_overrun(rx_dma_get_produced_total(ctx), consumed,
                             CRSF_RX_BUFFER_SIZE)) return false;
  *length = count;
  return true;
}
/* Preserve the established single-receiver API. */
void remote_crsf_service_suspend(void)
{ (void)remote_crsf_service_suspend_source(REMOTE_CRSF_PERSONAL); }
bool remote_crsf_service_resume(void)
{ return remote_crsf_service_resume_source(REMOTE_CRSF_PERSONAL); }
bool remote_crsf_service_raw_rx_start(void)
{ return remote_crsf_service_raw_rx_start_source(REMOTE_CRSF_PERSONAL); }
void remote_crsf_service_raw_rx_stop(void)
{ remote_crsf_service_raw_rx_stop_source(REMOTE_CRSF_PERSONAL); }
bool remote_crsf_service_raw_rx_read(uint8_t *data, uint16_t capacity, uint16_t *length)
{ return remote_crsf_service_raw_rx_read_source(REMOTE_CRSF_PERSONAL, data, capacity, length); }

void remote_crsf_service_process_source(remote_crsf_source_t source, uint32_t now_ms)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return;
  remote_crsf_context_t *ctx = &s_remotes[source];
  remote_crsf_input_tick(&ctx->input, now_ms);
  if (ctx->run_requested && !ctx->input.active &&
      (!ctx->rx_retry_wait ||
       (uint32_t)(now_ms - ctx->rx_retry_ms) >= CRSF_RX_RECOVERY_RETRY_MS)) {
    if (!ctx->handle && source == REMOTE_CRSF_GROUP)
      ctx->handle = remote_uart5_init();
    if (!start(ctx)) {
      ctx->rx_retry_wait = 1u;
      ctx->rx_retry_ms = now_ms;
    }
  }
  if (ctx->input.active) {
    clear_errors(ctx);
    rx_dma_poll(ctx, now_ms);
    for (unsigned n = 0; n < REMOTE_CRSF_PROCESS_BYTE_BUDGET; ++n) {
      uint8_t byte;
      if (!rx_ring_pop(ctx, &byte)) break;
      if (remote_crsf_input_feed(&ctx->input, byte, ctx->rx_progress_ms))
        remote_control_service_process(now_ms);
    }
    /* CPU scheduling gaps are not wire gaps. Expire only an empty stream
     * whose DMA producer has made no progress across foreground observations. */
    if (ctx->rx_consumed_total == ctx->rx_produced_total &&
        (uint32_t)(now_ms - ctx->rx_progress_ms) >= CRSF_PARTIAL_IDLE_TIMEOUT_MS)
      remote_crsf_input_reset_parser(&ctx->input);
    process_telemetry(ctx, now_ms);
  }
  if (source == REMOTE_CRSF_GROUP && ctx->run_requested) publish_remote2_driver_state();
  publish_record(ctx, false);
}
void remote_crsf_service_process(uint32_t now_ms)
{
  remote_crsf_service_process_source(REMOTE_CRSF_PERSONAL, now_ms);
  remote_crsf_service_process_source(REMOTE_CRSF_GROUP, now_ms);
}
bool remote_crsf_service_is_active(void) { return s_remotes[0].input.active != 0; }
bool remote_crsf_service_tx_idle(void) { return !tx_in_progress(&s_remotes[0]); }
const remote_crsf_input_t *remote_crsf_service_input(remote_crsf_source_t source, uint32_t now_ms)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return NULL;
  remote_crsf_input_tick(&s_remotes[source].input, now_ms);
  return &s_remotes[source].input;
}
uint16_t remote_crsf_service_get_channel_source(remote_crsf_source_t source, uint8_t index)
{
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT || index >= 16) return 1500;
  const remote_crsf_input_t *r = &s_remotes[source].input;
  return remote_crsf_input_valid(r) ? r->channels[index] : 1500;
}
uint16_t remote_crsf_service_get_channel(uint8_t index)
{ return remote_crsf_service_get_channel_source(REMOTE_CRSF_PERSONAL, index); }
void remote_crsf_service_get_status_source(remote_crsf_source_t source, uint32_t now_ms,
                                           remote_crsf_status_t *status)
{
  if (!status) return;
  memset(status, 0, sizeof(*status));
  status->failsafe = 1;
  status->last_rc_age_ms = UINT16_MAX;
  if ((unsigned)source >= REMOTE_CRSF_SOURCE_COUNT) return;
  remote_crsf_context_t *ctx = &s_remotes[source];
  const remote_crsf_input_t *r = remote_crsf_service_input(source, now_ms);
  status->active = r->active;
  status->signal_known = r->seen_rc || (r->active && (uint32_t)(now_ms - ctx->started_ms) >= REMOTE_RC_TIMEOUT_MS);
  status->seen_rc = r->seen_rc;
  status->failsafe = !remote_crsf_input_valid(r);
  status->last_rc_age_ms = r->rc_age_ms;
  status->frame_count = r->frames;
  status->uart_error_count = ctx->uart_error_count;
}
void remote_crsf_service_get_status(uint32_t now_ms, remote_crsf_status_t *status)
{ remote_crsf_service_get_status_source(REMOTE_CRSF_PERSONAL, now_ms, status); }
void USART1_IRQHandler(void) { uart_irq(&s_remotes[0]); }
void UART5_IRQHandler(void) { uart_irq(&s_remotes[1]); }
void LPDMA1_CH1_IRQHandler(void) { dma_irq(&s_remotes[0]); }
void LPDMA2_CH0_IRQHandler(void) { dma_irq(&s_remotes[1]); }
