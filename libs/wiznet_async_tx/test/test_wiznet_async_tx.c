#include "wiznet_async_tx.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  uint32_t now;
  uint32_t free_bytes;
  uint8_t command_busy;
  uint8_t irqs;
  uint8_t closed;
  uint8_t busy;
  uint8_t payload[64];
  uint16_t payload_length;
  uint8_t peer[4];
  uint16_t peer_port;
  uint32_t issue_count;
} fake_w5300_t;

static uint32_t fake_now(void *context) { return ((fake_w5300_t *)context)->now; }
static wiznet_async_tx_socket_status_t fake_status(
    void *context, wiznet_async_tx_protocol_t protocol)
{
  (void)protocol;
  const fake_w5300_t *fake = context;
  if (fake->closed) {
    return WIZNET_ASYNC_TX_SOCKET_CLOSED;
  }
  return fake->busy ? WIZNET_ASYNC_TX_SOCKET_BUSY
                    : WIZNET_ASYNC_TX_SOCKET_READY;
}
static uint32_t fake_free(void *context)
{
  return ((fake_w5300_t *)context)->free_bytes;
}
static void fake_peer(void *context, const uint8_t address[4], uint16_t port)
{
  fake_w5300_t *fake = context;
  memcpy(fake->peer, address, 4u);
  fake->peer_port = port;
}
static void fake_clear_all(void *context) { ((fake_w5300_t *)context)->irqs = 0u; }
static void fake_write(void *context, const uint8_t *data, uint16_t length)
{
  fake_w5300_t *fake = context;
  memcpy(fake->payload, data, length);
  fake->payload_length = length;
}
static void fake_size(void *context, uint16_t length) { (void)context; (void)length; }
static void fake_issue(void *context)
{
  fake_w5300_t *fake = context;
  fake->issue_count++;
  fake->command_busy = 1u;
}
static bool fake_command(void *context)
{
  return ((fake_w5300_t *)context)->command_busy != 0u;
}
static uint8_t fake_irqs(void *context) { return ((fake_w5300_t *)context)->irqs; }
static void fake_clear(void *context, uint8_t flags)
{
  ((fake_w5300_t *)context)->irqs &= (uint8_t)~flags;
}

static const wiznet_async_tx_ops_t k_ops = {
    .now_cycles = fake_now,
    .socket_status = fake_status,
    .tx_free = fake_free,
    .set_udp_peer = fake_peer,
    .clear_send_irqs = fake_clear_all,
    .write_payload = fake_write,
    .set_tx_size = fake_size,
    .issue_send = fake_issue,
    .command_busy = fake_command,
    .read_send_irqs = fake_irqs,
    .clear_send_irq = fake_clear,
};

static void drive_to_wait_result(wiznet_async_tx_t *tx, fake_w5300_t *fake)
{
  assert(wiznet_async_tx_poll(tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(wiznet_async_tx_poll(tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(wiznet_async_tx_poll(tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  fake->command_busy = 0u;
  assert(wiznet_async_tx_poll(tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx->state == WIZNET_ASYNC_TX_WAIT_RESULT);
}

static void test_backpressure_preserves_payload(void)
{
  fake_w5300_t fake = {.free_bytes = 2u};
  wiznet_async_tx_t tx;
  uint8_t payload[] = {1u, 2u, 3u, 4u};
  uint8_t peer[] = {192u, 168u, 200u, 2u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_UDP, payload,
                                sizeof(payload), peer, 42000u, 100u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(fake.payload_length == 0u);
  assert(tx.backpressure_count == 1u);
  fake.free_bytes = sizeof(payload);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(memcmp(fake.payload, payload, sizeof(payload)) == 0);
}

static void test_send_ok_commits_once(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {0xffu, 0xffu, 0xfdu};
  const uint8_t peer[] = {10u, 0u, 0u, 1u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_UDP, payload,
                                sizeof(payload), peer, 5006u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
  assert(fake.issue_count == 1u);
  assert(memcmp(fake.payload, payload, sizeof(payload)) == 0);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
  assert(fake.issue_count == 1u);
}

static void test_post_send_timeout_is_ambiguous(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {1u, 2u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 10u));
  drive_to_wait_result(&tx, &fake);
  fake.now = 10u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_AMBIGUOUS);
  assert(fake.issue_count == 1u);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_AMBIGUOUS);
  assert(fake.issue_count == 1u);
}

static void test_prewrite_timeout_is_failed(void)
{
  fake_w5300_t fake = {.free_bytes = 0u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {1u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 10u));
  fake.now = 10u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
  assert(fake.issue_count == 0u);
  assert(fake.payload_length == 0u);
}

static void test_deadline_wins_when_space_arrives_late(void)
{
  fake_w5300_t fake = {.free_bytes = 0u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {2u, 3u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 10u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  fake.free_bytes = sizeof(payload);
  fake.now = 10u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
  assert(fake.payload_length == 0u);
  assert(fake.issue_count == 0u);
}

static void test_deadline_before_fifo_write_is_failed(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {3u, 4u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 10u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.state == WIZNET_ASYNC_TX_WRITE_FIFO);
  fake.now = 10u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
  assert(fake.payload_length == 0u);
}

static void test_socket_close_between_space_and_fifo_is_failed(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {4u, 5u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.state == WIZNET_ASYNC_TX_WRITE_FIFO);
  fake.closed = 1u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
  assert(fake.payload_length == 0u);
  assert(fake.issue_count == 0u);
}

static void test_space_loss_before_fifo_retries_without_writing(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {5u, 6u, 7u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  fake.free_bytes = 1u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.state == WIZNET_ASYNC_TX_WAIT_SPACE);
  assert(fake.payload_length == 0u);
  assert(tx.backpressure_count == 1u);
  fake.free_bytes = sizeof(payload);
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
}

static void test_socket_busy_then_ready(void)
{
  fake_w5300_t fake = {.free_bytes = 64u, .busy = 1u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {5u, 6u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.backpressure_count == 1u);
  assert(fake.payload_length == 0u);
  fake.busy = 0u;
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
}

static void test_socket_close_before_fifo_is_failed(void)
{
  fake_w5300_t fake = {.free_bytes = 64u, .closed = 1u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {7u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
  assert(fake.issue_count == 0u);
}

static void test_socket_close_after_send_is_ambiguous(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {8u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.closed = 1u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_AMBIGUOUS);
  assert(fake.issue_count == 1u);
}

static void test_command_timeout_is_ambiguous(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {9u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 10u));
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  fake.now = 10u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_AMBIGUOUS);
}

static void test_timeout_irq_is_ambiguous(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {10u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_TIMEOUT;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_AMBIGUOUS);
  assert(tx.last_send_irqs == WIZNET_ASYNC_TX_IRQ_TIMEOUT);
  assert(fake.irqs == 0u);
}

static void test_send_ok_wins_over_simultaneous_timeout(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {10u, 11u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK | WIZNET_ASYNC_TX_IRQ_TIMEOUT;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
  assert(fake.irqs == 0u);
}

static void test_invalid_configuration_is_rejected(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {1u};
  wiznet_async_tx_ops_t incomplete_ops = k_ops;

  incomplete_ops.issue_send = NULL;
  wiznet_async_tx_init(&tx, &incomplete_ops, &fake);
  assert(!wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                 sizeof(payload), NULL, 0u, 100u));

  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(!wiznet_async_tx_submit(&tx, (wiznet_async_tx_protocol_t)99,
                                 payload, sizeof(payload), NULL, 0u, 100u));
  assert(!wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                 sizeof(payload), NULL, 0u,
                                 (uint32_t)INT32_MAX + 1u));
}

static void test_deadline_wraparound(void)
{
  fake_w5300_t fake = {.now = 0xfffffff0u, .free_bytes = 0u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {11u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 32u));
  fake.now = 15u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_PENDING);
  fake.now = 16u;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_FAILED);
}

static void test_reset_allows_new_transaction(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t first[] = {12u};
  const uint8_t second[] = {13u, 14u};
  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, first,
                                sizeof(first), NULL, 0u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
  wiznet_async_tx_reset(&tx);
  assert(!wiznet_async_tx_busy(&tx));
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, second,
                                sizeof(second), NULL, 0u, 100u));
  drive_to_wait_result(&tx, &fake);
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll(&tx) == WIZNET_ASYNC_TX_POLL_COMPLETE);
  assert(fake.issue_count == 2u);
  assert(memcmp(fake.payload, second, sizeof(second)) == 0);
}

static void test_progress_collapses_immediate_transitions(void)
{
  fake_w5300_t fake = {.free_bytes = 64u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {15u, 16u};
  const uint8_t peer[] = {192u, 168u, 200u, 2u};

  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_UDP, payload,
                                sizeof(payload), peer, 5004u, 100u));
  assert(wiznet_async_tx_poll_progress(&tx, 4u) ==
         WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.state == WIZNET_ASYNC_TX_WAIT_COMMAND);
  assert(fake.issue_count == 1u);
  assert(memcmp(fake.payload, payload, sizeof(payload)) == 0);

  fake.command_busy = 0u;
  fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
  assert(wiznet_async_tx_poll_progress(&tx, 4u) ==
         WIZNET_ASYNC_TX_POLL_COMPLETE);
  assert(fake.issue_count == 1u);
}

static void test_progress_does_not_spin_on_backpressure(void)
{
  fake_w5300_t fake = {.free_bytes = 0u};
  wiznet_async_tx_t tx;
  const uint8_t payload[] = {17u};

  wiznet_async_tx_init(&tx, &k_ops, &fake);
  assert(wiznet_async_tx_submit(&tx, WIZNET_ASYNC_TX_TCP, payload,
                                sizeof(payload), NULL, 0u, 100u));
  assert(wiznet_async_tx_poll_progress(&tx, 8u) ==
         WIZNET_ASYNC_TX_POLL_PENDING);
  assert(tx.state == WIZNET_ASYNC_TX_WAIT_SPACE);
  assert(tx.backpressure_count == 1u);
  assert(fake.issue_count == 0u);
}

int main(void)
{
  test_backpressure_preserves_payload();
  test_send_ok_commits_once();
  test_post_send_timeout_is_ambiguous();
  test_prewrite_timeout_is_failed();
  test_deadline_wins_when_space_arrives_late();
  test_deadline_before_fifo_write_is_failed();
  test_socket_close_between_space_and_fifo_is_failed();
  test_space_loss_before_fifo_retries_without_writing();
  test_socket_busy_then_ready();
  test_socket_close_before_fifo_is_failed();
  test_socket_close_after_send_is_ambiguous();
  test_command_timeout_is_ambiguous();
  test_timeout_irq_is_ambiguous();
  test_send_ok_wins_over_simultaneous_timeout();
  test_invalid_configuration_is_rejected();
  test_deadline_wraparound();
  test_reset_allows_new_transaction();
  test_progress_collapses_immediate_transitions();
  test_progress_does_not_spin_on_backpressure();
  puts("wiznet_async_tx tests passed");
  return 0;
}
