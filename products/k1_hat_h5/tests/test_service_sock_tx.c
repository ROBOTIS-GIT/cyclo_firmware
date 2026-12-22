#include "service_sock_tx.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t now;
    uint32_t tx_free;
    wiznet_async_tx_socket_status_t socket_status;
    uint8_t command_busy;
    uint8_t irqs;
    uint8_t payload[64];
    uint8_t peer_address[4];
    uint16_t peer_port;
    uint16_t payload_length;
    uint32_t write_count;
    uint32_t issue_count;
} fake_w5300_t;

static uint32_t fake_now(void *context)
{
    return ((fake_w5300_t *)context)->now;
}

static wiznet_async_tx_socket_status_t fake_socket_status(
    void *context, wiznet_async_tx_protocol_t protocol)
{
    (void)protocol;
    return ((fake_w5300_t *)context)->socket_status;
}

static uint32_t fake_tx_free(void *context)
{
    return ((fake_w5300_t *)context)->tx_free;
}

static void fake_set_udp_peer(void *context, const uint8_t address[4],
                              uint16_t port)
{
    fake_w5300_t *fake = context;
    memcpy(fake->peer_address, address, sizeof(fake->peer_address));
    fake->peer_port = port;
}

static void fake_clear_send_irqs(void *context)
{
    ((fake_w5300_t *)context)->irqs = 0u;
}

static void fake_write_payload(void *context, const uint8_t *data,
                               uint16_t length)
{
    fake_w5300_t *fake = context;
    assert(length <= sizeof(fake->payload));
    memcpy(fake->payload, data, length);
    fake->payload_length = length;
    fake->write_count++;
}

static void fake_set_tx_size(void *context, uint16_t length)
{
    (void)context;
    (void)length;
}

static void fake_issue_send(void *context)
{
    ((fake_w5300_t *)context)->issue_count++;
}

static bool fake_command_busy(void *context)
{
    return ((fake_w5300_t *)context)->command_busy != 0u;
}

static uint8_t fake_read_send_irqs(void *context)
{
    return ((fake_w5300_t *)context)->irqs;
}

static void fake_clear_send_irq(void *context, uint8_t flags)
{
    ((fake_w5300_t *)context)->irqs &= (uint8_t)~flags;
}

static const wiznet_async_tx_ops_t fake_ops = {
    .now_cycles = fake_now,
    .socket_status = fake_socket_status,
    .tx_free = fake_tx_free,
    .set_udp_peer = fake_set_udp_peer,
    .clear_send_irqs = fake_clear_send_irqs,
    .write_payload = fake_write_payload,
    .set_tx_size = fake_set_tx_size,
    .issue_send = fake_issue_send,
    .command_busy = fake_command_busy,
    .read_send_irqs = fake_read_send_irqs,
    .clear_send_irq = fake_clear_send_irq,
};

typedef struct {
    fake_w5300_t fake;
    wiznet_async_tx_t core;
    service_sock_tx_t owner;
    uint8_t staging[64];
} fixture_t;

static void fixture_init(fixture_t *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    fixture->fake.tx_free = sizeof(fixture->fake.payload);
    fixture->fake.socket_status = WIZNET_ASYNC_TX_SOCKET_READY;
    fixture->fake.command_busy = 1u;
    wiznet_async_tx_init(&fixture->core, &fake_ops, &fixture->fake);
    service_sock_tx_init(&fixture->owner, &fixture->core,
                         fixture->staging, sizeof(fixture->staging));
}

static bool submit(fixture_t *fixture, uint8_t *payload, uint16_t length)
{
    const uint8_t peer[4] = {192u, 168u, 200u, 2u};
    return service_sock_tx_submit_udp(&fixture->owner, payload, length,
                                      peer, 40000u, 100u);
}

static void test_staging_is_immutable_until_sendok(void)
{
    fixture_t fixture;
    uint8_t payload[] = {1u, 2u, 3u, 4u};
    const uint8_t expected[] = {1u, 2u, 3u, 4u};
    fixture_init(&fixture);

    assert(submit(&fixture, payload, sizeof(payload)));
    memset(payload, 0xEE, sizeof(payload));
    assert(service_sock_tx_busy(&fixture.owner));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    assert(fixture.fake.write_count == 1u);
    assert(memcmp(fixture.fake.payload, expected, sizeof(expected)) == 0);

    fixture.fake.command_busy = 0u;
    fixture.fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_COMPLETE);
    assert(!service_sock_tx_busy(&fixture.owner));
    assert(fixture.owner.stats.successful_send_count == 1u);
}

static void test_busy_submit_cannot_replace_owner(void)
{
    fixture_t fixture;
    uint8_t first[] = {0x11u, 0x22u};
    uint8_t second[] = {0xAAu, 0xBBu};
    fixture_init(&fixture);

    assert(submit(&fixture, first, sizeof(first)));
    assert(!submit(&fixture, second, sizeof(second)));
    assert(fixture.owner.stats.rejected_submit_count == 1u);
    assert(fixture.owner.stats.last_error == SERVICE_SOCK_TX_ERROR_BUSY);
    assert(memcmp(fixture.staging, first, sizeof(first)) == 0);
}

static void test_peer_is_owned_until_terminal_result(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x33u};
    uint8_t first_peer[4] = {192u, 168u, 200u, 2u};
    const uint8_t expected_peer[4] = {192u, 168u, 200u, 2u};
    const uint8_t second_peer[4] = {192u, 168u, 200u, 99u};
    fixture_init(&fixture);

    assert(service_sock_tx_submit_udp(&fixture.owner, payload,
                                      sizeof(payload), first_peer, 40000u,
                                      100u));
    first_peer[3] = 77u;
    assert(!service_sock_tx_submit_udp(&fixture.owner, payload,
                                       sizeof(payload), second_peer, 50000u,
                                       100u));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    assert(memcmp(fixture.fake.peer_address, expected_peer,
                  sizeof(expected_peer)) == 0);
    assert(fixture.fake.peer_port == 40000u);
}

static void test_precommit_backpressure_retries_same_copy(void)
{
    fixture_t fixture;
    uint8_t payload[] = {7u, 8u, 9u};
    fixture_init(&fixture);
    fixture.fake.tx_free = 0u;

    assert(submit(&fixture, payload, sizeof(payload)));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    assert(fixture.fake.write_count == 0u);
    assert(fixture.owner.stats.backpressure_count == 1u);

    fixture.fake.tx_free = sizeof(fixture.fake.payload);
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    fixture.fake.command_busy = 0u;
    fixture.fake.irqs = WIZNET_ASYNC_TX_IRQ_SEND_OK;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_COMPLETE);
    assert(fixture.fake.write_count == 1u);
}

static void test_precommit_timeout_is_failed_without_fifo_write(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x42u};
    fixture_init(&fixture);
    fixture.fake.socket_status = WIZNET_ASYNC_TX_SOCKET_BUSY;

    assert(submit(&fixture, payload, sizeof(payload)));
    fixture.fake.now = 101u;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_FAILED);
    assert(fixture.fake.write_count == 0u);
    assert(fixture.fake.issue_count == 0u);
    assert(fixture.owner.stats.failed_send_count == 1u);
}

static void test_post_send_timeout_is_ambiguous_and_never_replayed(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0xFAu, 0xCEu};
    fixture_init(&fixture);

    assert(submit(&fixture, payload, sizeof(payload)));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    assert(fixture.fake.write_count == 1u);
    assert(fixture.fake.issue_count == 1u);

    fixture.fake.command_busy = 0u;
    fixture.fake.now = 101u;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_AMBIGUOUS);
    assert(!service_sock_tx_busy(&fixture.owner));
    assert(fixture.owner.stats.ambiguous_send_count == 1u);
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_IDLE);
    assert(fixture.fake.write_count == 1u);
    assert(fixture.fake.issue_count == 1u);
}

static void test_socket_close_before_commit_is_failed(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x10u, 0x20u};
    fixture_init(&fixture);
    fixture.fake.socket_status = WIZNET_ASYNC_TX_SOCKET_CLOSED;

    assert(submit(&fixture, payload, sizeof(payload)));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_FAILED);
    assert(fixture.fake.write_count == 0u);
    assert(fixture.fake.issue_count == 0u);
}

static void test_socket_close_after_commit_is_ambiguous(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x30u, 0x40u};
    fixture_init(&fixture);

    assert(submit(&fixture, payload, sizeof(payload)));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    fixture.fake.command_busy = 0u;
    fixture.fake.socket_status = WIZNET_ASYNC_TX_SOCKET_CLOSED;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_AMBIGUOUS);
    assert(fixture.fake.write_count == 1u);
    assert(fixture.fake.issue_count == 1u);
}

static void test_send_command_timeout_is_ambiguous(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x50u};
    fixture_init(&fixture);

    assert(submit(&fixture, payload, sizeof(payload)));
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_PENDING);
    fixture.fake.now = 101u;
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_AMBIGUOUS);
    assert(fixture.fake.write_count == 1u);
    assert(fixture.fake.issue_count == 1u);
}

static void test_transport_owner_invariant_recovers_as_failure(void)
{
    fixture_t fixture;
    uint8_t payload[] = {0x60u};
    fixture_init(&fixture);

    assert(submit(&fixture, payload, sizeof(payload)));
    wiznet_async_tx_reset(&fixture.core);
    assert(service_sock_tx_poll(&fixture.owner, 4u) ==
           SERVICE_SOCK_TX_POLL_FAILED);
    assert(!service_sock_tx_busy(&fixture.owner));
    assert(fixture.owner.stats.failed_send_count == 1u);
}

int main(void)
{
    test_staging_is_immutable_until_sendok();
    test_busy_submit_cannot_replace_owner();
    test_peer_is_owned_until_terminal_result();
    test_precommit_backpressure_retries_same_copy();
    test_precommit_timeout_is_failed_without_fifo_write();
    test_post_send_timeout_is_ambiguous_and_never_replayed();
    test_socket_close_before_commit_is_failed();
    test_socket_close_after_commit_is_ambiguous();
    test_send_command_timeout_is_ambiguous();
    test_transport_owner_invariant_recovers_as_failure();
    puts("service_sock_tx failure-injection tests passed");
    return 0;
}
