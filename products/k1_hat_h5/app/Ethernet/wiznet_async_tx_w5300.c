#include "wiznet_async_tx_w5300.h"

#include "stm32h5xx.h"

#include "w5300.h"

static uint32_t adapter_now_cycles(void *context)
{
  (void)context;
  return DWT->CYCCNT;
}

static wiznet_async_tx_socket_status_t adapter_socket_status(
    void *context, wiznet_async_tx_protocol_t protocol)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  uint8_t status = getSn_SR(adapter->socket_number);
  if (protocol == WIZNET_ASYNC_TX_UDP) {
    if (status == SOCK_UDP) {
      return WIZNET_ASYNC_TX_SOCKET_READY;
    }
    /* W5300 temporarily reports SOCK_ARP while resolving a UDP peer after
     * SEND. That state is active backpressure, not a closed socket. Treat all
     * non-CLOSED transitional states as BUSY so ownership of the committed
     * datagram remains with the async transaction until SENDOK/TIMEOUT. */
    return status == SOCK_CLOSED ? WIZNET_ASYNC_TX_SOCKET_CLOSED
                                 : WIZNET_ASYNC_TX_SOCKET_BUSY;
  }
  if (status == SOCK_ESTABLISHED || status == SOCK_CLOSE_WAIT) {
    return WIZNET_ASYNC_TX_SOCKET_READY;
  }
  return status == SOCK_CLOSED ? WIZNET_ASYNC_TX_SOCKET_CLOSED
                               : WIZNET_ASYNC_TX_SOCKET_BUSY;
}

static uint32_t adapter_tx_free(void *context)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  /* At most two samples per visit. Try again next turn if it changed. */
  const uint32_t address = Sn_TX_FSR(adapter->socket_number);
  const uint32_t first = w5300_read_split_counter(address);
  const uint32_t second = w5300_read_split_counter(address);
  return (first == second) ? first : 0u;
}

static void adapter_set_udp_peer(void *context, const uint8_t address[4],
                                 uint16_t port)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  setSn_DIPR(adapter->socket_number, address);
  setSn_DPORT(adapter->socket_number, port);
}

static void adapter_clear_send_irqs(void *context)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  setSn_IR(adapter->socket_number, Sn_IR_SENDOK | Sn_IR_TIMEOUT);
}

static void adapter_write_payload(void *context, const uint8_t *data,
                                  uint16_t length)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  wiz_send_data(adapter->socket_number, data, length);
}

static void adapter_set_tx_size(void *context, uint16_t length)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  setSn_TX_WRSR(adapter->socket_number, length);
}

static void adapter_issue_send(void *context)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  setSn_CR(adapter->socket_number, Sn_CR_SEND);
}

static bool adapter_command_busy(void *context)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  return getSn_CR(adapter->socket_number) != 0u;
}

static uint8_t adapter_read_send_irqs(void *context)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  uint8_t socket_irqs = getSn_IR(adapter->socket_number);
  uint8_t result = 0u;
  if ((socket_irqs & Sn_IR_SENDOK) != 0u) {
    result |= WIZNET_ASYNC_TX_IRQ_SEND_OK;
  }
  if ((socket_irqs & Sn_IR_TIMEOUT) != 0u) {
    result |= WIZNET_ASYNC_TX_IRQ_TIMEOUT;
  }
  return result;
}

static void adapter_clear_send_irq(void *context, uint8_t flags)
{
  const wiznet_async_tx_w5300_t *adapter = context;
  uint8_t socket_flags = 0u;
  if ((flags & WIZNET_ASYNC_TX_IRQ_SEND_OK) != 0u) {
    socket_flags |= Sn_IR_SENDOK;
  }
  if ((flags & WIZNET_ASYNC_TX_IRQ_TIMEOUT) != 0u) {
    socket_flags |= Sn_IR_TIMEOUT;
  }
  setSn_IR(adapter->socket_number, socket_flags);
}

static const wiznet_async_tx_ops_t s_adapter_ops = {
    .now_cycles = adapter_now_cycles,
    .socket_status = adapter_socket_status,
    .tx_free = adapter_tx_free,
    .set_udp_peer = adapter_set_udp_peer,
    .clear_send_irqs = adapter_clear_send_irqs,
    .write_payload = adapter_write_payload,
    .set_tx_size = adapter_set_tx_size,
    .issue_send = adapter_issue_send,
    .command_busy = adapter_command_busy,
    .read_send_irqs = adapter_read_send_irqs,
    .clear_send_irq = adapter_clear_send_irq,
};

void wiznet_async_tx_w5300_init(wiznet_async_tx_w5300_t *tx,
                                uint8_t socket_number)
{
  if (tx == NULL) {
    return;
  }
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  tx->socket_number = socket_number;
  wiznet_async_tx_init(&tx->core, &s_adapter_ops, tx);
}
