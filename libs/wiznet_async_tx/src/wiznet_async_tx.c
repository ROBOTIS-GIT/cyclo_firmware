#include "wiznet_async_tx.h"

#include <string.h>

static bool ops_valid(const wiznet_async_tx_ops_t *ops)
{
  return ops != NULL && ops->now_cycles != NULL &&
         ops->socket_status != NULL && ops->tx_free != NULL &&
         ops->set_udp_peer != NULL && ops->clear_send_irqs != NULL &&
         ops->write_payload != NULL && ops->set_tx_size != NULL &&
         ops->issue_send != NULL && ops->command_busy != NULL &&
         ops->read_send_irqs != NULL && ops->clear_send_irq != NULL;
}

static bool deadline_expired(const wiznet_async_tx_t *tx)
{
  return (int32_t)(tx->ops->now_cycles(tx->ops_context) -
                   tx->deadline_cycles) >= 0;
}

static wiznet_async_tx_poll_result_t terminal_result(
    wiznet_async_tx_state_t state)
{
  switch (state) {
  case WIZNET_ASYNC_TX_COMPLETE:
    return WIZNET_ASYNC_TX_POLL_COMPLETE;
  case WIZNET_ASYNC_TX_FAILED:
    return WIZNET_ASYNC_TX_POLL_FAILED;
  case WIZNET_ASYNC_TX_AMBIGUOUS:
    return WIZNET_ASYNC_TX_POLL_AMBIGUOUS;
  case WIZNET_ASYNC_TX_IDLE:
    return WIZNET_ASYNC_TX_POLL_IDLE;
  default:
    return WIZNET_ASYNC_TX_POLL_PENDING;
  }
}

void wiznet_async_tx_init(wiznet_async_tx_t *tx,
                          const wiznet_async_tx_ops_t *ops,
                          void *ops_context)
{
  if (tx == NULL) {
    return;
  }
  memset(tx, 0, sizeof(*tx));
  tx->ops = ops_valid(ops) ? ops : NULL;
  tx->ops_context = ops_context;
  tx->state = WIZNET_ASYNC_TX_IDLE;
}

bool wiznet_async_tx_submit(wiznet_async_tx_t *tx,
                            wiznet_async_tx_protocol_t protocol,
                            const uint8_t *data, uint16_t length,
                            const uint8_t peer_address[4], uint16_t peer_port,
                            uint32_t timeout_cycles)
{
  if (tx == NULL || !ops_valid(tx->ops) || data == NULL || length == 0u ||
      tx->state != WIZNET_ASYNC_TX_IDLE || timeout_cycles == 0u ||
      timeout_cycles > INT32_MAX ||
      (protocol != WIZNET_ASYNC_TX_TCP && protocol != WIZNET_ASYNC_TX_UDP) ||
      (protocol == WIZNET_ASYNC_TX_UDP &&
       (peer_address == NULL || peer_port == 0u))) {
    return false;
  }

  tx->data = data;
  tx->length = length;
  tx->protocol = protocol;
  tx->peer_port = peer_port;
  if (peer_address != NULL) {
    memcpy(tx->peer_address, peer_address, sizeof(tx->peer_address));
  } else {
    memset(tx->peer_address, 0, sizeof(tx->peer_address));
  }
  tx->deadline_cycles =
      tx->ops->now_cycles(tx->ops_context) + timeout_cycles;
  tx->backpressure_count = 0u;
  tx->last_send_irqs = 0u;
  tx->state = WIZNET_ASYNC_TX_WAIT_SPACE;
  return true;
}

wiznet_async_tx_poll_result_t wiznet_async_tx_poll(wiznet_async_tx_t *tx)
{
  if (tx == NULL || tx->ops == NULL) {
    return WIZNET_ASYNC_TX_POLL_FAILED;
  }

  if (tx->state == WIZNET_ASYNC_TX_IDLE ||
      tx->state == WIZNET_ASYNC_TX_COMPLETE ||
      tx->state == WIZNET_ASYNC_TX_FAILED ||
      tx->state == WIZNET_ASYNC_TX_AMBIGUOUS) {
    return terminal_result(tx->state);
  }

  switch (tx->state) {
  case WIZNET_ASYNC_TX_WAIT_SPACE: {
    if (deadline_expired(tx)) {
      tx->state = WIZNET_ASYNC_TX_FAILED;
      break;
    }
    wiznet_async_tx_socket_status_t status =
        tx->ops->socket_status(tx->ops_context, tx->protocol);
    if (status == WIZNET_ASYNC_TX_SOCKET_CLOSED) {
      tx->state = WIZNET_ASYNC_TX_FAILED;
    } else if (status == WIZNET_ASYNC_TX_SOCKET_BUSY ||
               tx->ops->tx_free(tx->ops_context) < tx->length) {
      tx->backpressure_count++;
      if (deadline_expired(tx)) {
        tx->state = WIZNET_ASYNC_TX_FAILED;
      }
    } else {
      tx->state = WIZNET_ASYNC_TX_WRITE_FIFO;
    }
    break;
  }
  case WIZNET_ASYNC_TX_WRITE_FIFO:
    if (deadline_expired(tx)) {
      tx->state = WIZNET_ASYNC_TX_FAILED;
      break;
    }
    /* WAIT_SPACE and WRITE_FIFO intentionally happen in different polls. The
     * socket can close or lose TX space between those calls, so validate the
     * pre-commit boundary again before advancing the hardware FIFO. */
    {
      wiznet_async_tx_socket_status_t status =
          tx->ops->socket_status(tx->ops_context, tx->protocol);
      if (status == WIZNET_ASYNC_TX_SOCKET_CLOSED) {
        tx->state = WIZNET_ASYNC_TX_FAILED;
        break;
      }
      if (status == WIZNET_ASYNC_TX_SOCKET_BUSY ||
          tx->ops->tx_free(tx->ops_context) < tx->length) {
        tx->backpressure_count++;
        tx->state = WIZNET_ASYNC_TX_WAIT_SPACE;
        break;
      }
    }
    tx->ops->clear_send_irqs(tx->ops_context);
    if (tx->protocol == WIZNET_ASYNC_TX_UDP) {
      tx->ops->set_udp_peer(tx->ops_context, tx->peer_address, tx->peer_port);
    }
    tx->ops->write_payload(tx->ops_context, tx->data, tx->length);
    tx->ops->set_tx_size(tx->ops_context, tx->length);
    /* TX_WRSR and SEND form the hardware commit boundary. Result completion
     * remains deferred to later polls. */
    tx->ops->issue_send(tx->ops_context);
    tx->state = WIZNET_ASYNC_TX_WAIT_COMMAND;
    break;
  case WIZNET_ASYNC_TX_ISSUE_SEND:
    tx->ops->issue_send(tx->ops_context);
    tx->state = WIZNET_ASYNC_TX_WAIT_COMMAND;
    break;
  case WIZNET_ASYNC_TX_WAIT_COMMAND:
    if (!tx->ops->command_busy(tx->ops_context)) {
      tx->state = WIZNET_ASYNC_TX_WAIT_RESULT;
    } else if (deadline_expired(tx)) {
      tx->state = WIZNET_ASYNC_TX_AMBIGUOUS;
    }
    break;
  case WIZNET_ASYNC_TX_WAIT_RESULT: {
    uint8_t flags = tx->ops->read_send_irqs(tx->ops_context);
    tx->last_send_irqs = flags;
    /* W5300's ioLibrary gives SENDOK precedence when both latched status
     * bits are observed in one read. The transaction clears both bits before
     * issuing SEND, so SENDOK is positive evidence that this payload reached
     * its terminal success state; a simultaneously sampled TIMEOUT must not
     * turn that known completion into an ambiguous delivery. */
    if ((flags & WIZNET_ASYNC_TX_IRQ_SEND_OK) != 0u) {
      tx->ops->clear_send_irq(tx->ops_context, flags);
      tx->state = WIZNET_ASYNC_TX_COMPLETE;
    } else if ((flags & WIZNET_ASYNC_TX_IRQ_TIMEOUT) != 0u) {
      tx->ops->clear_send_irq(tx->ops_context, flags);
      tx->state = WIZNET_ASYNC_TX_AMBIGUOUS;
    } else if (tx->ops->socket_status(tx->ops_context, tx->protocol) ==
               WIZNET_ASYNC_TX_SOCKET_CLOSED ||
               deadline_expired(tx)) {
      tx->state = WIZNET_ASYNC_TX_AMBIGUOUS;
    }
    break;
  }
  default:
    tx->state = WIZNET_ASYNC_TX_FAILED;
    break;
  }

  return terminal_result(tx->state);
}

wiznet_async_tx_poll_result_t wiznet_async_tx_poll_progress(
    wiznet_async_tx_t *tx, uint8_t max_transitions)
{
  if (tx == NULL || tx->ops == NULL) {
    return WIZNET_ASYNC_TX_POLL_FAILED;
  }

  wiznet_async_tx_poll_result_t result = terminal_result(tx->state);
  for (uint8_t transition = 0u; transition < max_transitions; transition++) {
    wiznet_async_tx_state_t before = tx->state;
    result = wiznet_async_tx_poll(tx);
    if (result != WIZNET_ASYNC_TX_POLL_PENDING || tx->state == before) {
      break;
    }
  }
  return result;
}

void wiznet_async_tx_reset(wiznet_async_tx_t *tx)
{
  if (tx == NULL) {
    return;
  }
  tx->data = NULL;
  tx->length = 0u;
  tx->peer_port = 0u;
  tx->deadline_cycles = 0u;
  tx->backpressure_count = 0u;
  tx->last_send_irqs = 0u;
  tx->state = WIZNET_ASYNC_TX_IDLE;
}

bool wiznet_async_tx_busy(const wiznet_async_tx_t *tx)
{
  return tx != NULL && tx->state != WIZNET_ASYNC_TX_IDLE &&
         tx->state != WIZNET_ASYNC_TX_COMPLETE &&
         tx->state != WIZNET_ASYNC_TX_FAILED &&
         tx->state != WIZNET_ASYNC_TX_AMBIGUOUS;
}
