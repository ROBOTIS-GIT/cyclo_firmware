#include "service_sock_tx.h"

#include <string.h>

static void note_rejected_submit(service_sock_tx_t *tx,
                                 service_sock_tx_error_t error)
{
    if (tx == NULL) {
        return;
    }
    tx->stats.rejected_submit_count++;
    tx->stats.last_error = error;
}

void service_sock_tx_init(service_sock_tx_t *tx,
                          wiznet_async_tx_t *transport,
                          uint8_t *staging,
                          uint16_t staging_capacity)
{
    if (tx == NULL) {
        return;
    }
    memset(tx, 0, sizeof(*tx));
    tx->transport = transport;
    tx->staging = staging;
    tx->staging_capacity = staging_capacity;
}

bool service_sock_tx_submit_udp(service_sock_tx_t *tx,
                                const uint8_t *data,
                                uint16_t length,
                                const uint8_t peer_address[4],
                                uint16_t peer_port,
                                uint32_t timeout_cycles)
{
    if (tx == NULL || tx->transport == NULL || tx->staging == NULL ||
        data == NULL || peer_address == NULL || length == 0u ||
        length > tx->staging_capacity || peer_port == 0u ||
        timeout_cycles == 0u) {
        note_rejected_submit(tx, SERVICE_SOCK_TX_ERROR_INVALID_ARGUMENT);
        return false;
    }
    if (tx->active != 0u) {
        note_rejected_submit(tx, SERVICE_SOCK_TX_ERROR_BUSY);
        return false;
    }

    memcpy(tx->staging, data, length);
    if (!wiznet_async_tx_submit(tx->transport,
                                WIZNET_ASYNC_TX_UDP,
                                tx->staging,
                                length,
                                peer_address,
                                peer_port,
                                timeout_cycles)) {
        note_rejected_submit(tx, SERVICE_SOCK_TX_ERROR_SUBMIT);
        return false;
    }

    tx->staged_length = length;
    tx->reported_backpressure = 0u;
    tx->active = 1u;
    tx->stats.last_error = SERVICE_SOCK_TX_ERROR_NONE;
    return true;
}

service_sock_tx_poll_result_t service_sock_tx_poll(service_sock_tx_t *tx,
                                                    uint8_t max_transitions)
{
    if (tx == NULL || tx->transport == NULL) {
        return SERVICE_SOCK_TX_POLL_FAILED;
    }
    if (tx->active == 0u) {
        return SERVICE_SOCK_TX_POLL_IDLE;
    }

    wiznet_async_tx_poll_result_t result =
        wiznet_async_tx_poll_progress(tx->transport, max_transitions);
    if (tx->transport->backpressure_count > tx->reported_backpressure) {
        tx->stats.backpressure_count +=
            tx->transport->backpressure_count - tx->reported_backpressure;
        tx->reported_backpressure = tx->transport->backpressure_count;
    }

    if (result == WIZNET_ASYNC_TX_POLL_PENDING) {
        return SERVICE_SOCK_TX_POLL_PENDING;
    }

    service_sock_tx_poll_result_t owner_result;
    if (result == WIZNET_ASYNC_TX_POLL_COMPLETE) {
        tx->stats.successful_send_count++;
        tx->stats.last_error = SERVICE_SOCK_TX_ERROR_NONE;
        owner_result = SERVICE_SOCK_TX_POLL_COMPLETE;
    } else if (result == WIZNET_ASYNC_TX_POLL_AMBIGUOUS) {
        tx->stats.ambiguous_send_count++;
        tx->stats.last_error = SERVICE_SOCK_TX_ERROR_AMBIGUOUS;
        owner_result = SERVICE_SOCK_TX_POLL_AMBIGUOUS;
    } else {
        tx->stats.failed_send_count++;
        tx->stats.last_error = SERVICE_SOCK_TX_ERROR_PRECOMMIT;
        owner_result = SERVICE_SOCK_TX_POLL_FAILED;
    }

    tx->active = 0u;
    tx->staged_length = 0u;
    tx->reported_backpressure = 0u;
    wiznet_async_tx_reset(tx->transport);
    return owner_result;
}

bool service_sock_tx_busy(const service_sock_tx_t *tx)
{
    return tx != NULL && tx->active != 0u;
}

void service_sock_tx_reset_stats(service_sock_tx_t *tx)
{
    if (tx == NULL) {
        return;
    }
    memset(&tx->stats, 0, sizeof(tx->stats));
    tx->reported_backpressure =
        (tx->transport != NULL) ? tx->transport->backpressure_count : 0u;
}
