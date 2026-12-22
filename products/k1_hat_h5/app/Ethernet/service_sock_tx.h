#ifndef ETHERNET_SERVICE_SOCK_TX_H_
#define ETHERNET_SERVICE_SOCK_TX_H_

#include "wiznet_async_tx.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SERVICE_SOCK_TX_ERROR_NONE = 0,
    SERVICE_SOCK_TX_ERROR_INVALID_ARGUMENT = 1,
    SERVICE_SOCK_TX_ERROR_BUSY = 2,
    SERVICE_SOCK_TX_ERROR_SUBMIT = 3,
    SERVICE_SOCK_TX_ERROR_PRECOMMIT = 4,
    SERVICE_SOCK_TX_ERROR_AMBIGUOUS = 5,
} service_sock_tx_error_t;

typedef enum {
    SERVICE_SOCK_TX_POLL_IDLE = 0,
    SERVICE_SOCK_TX_POLL_PENDING,
    SERVICE_SOCK_TX_POLL_COMPLETE,
    SERVICE_SOCK_TX_POLL_FAILED,
    SERVICE_SOCK_TX_POLL_AMBIGUOUS,
} service_sock_tx_poll_result_t;

typedef struct {
    uint32_t successful_send_count;
    uint32_t backpressure_count;
    uint32_t failed_send_count;
    uint32_t ambiguous_send_count;
    uint32_t rejected_submit_count;
    service_sock_tx_error_t last_error;
} service_sock_tx_stats_t;

typedef struct {
    wiznet_async_tx_t *transport;
    uint8_t *staging;
    uint16_t staging_capacity;
    uint16_t staged_length;
    uint32_t reported_backpressure;
    uint8_t active;
    service_sock_tx_stats_t stats;
} service_sock_tx_t;

void service_sock_tx_init(service_sock_tx_t *tx,
                          wiznet_async_tx_t *transport,
                          uint8_t *staging,
                          uint16_t staging_capacity);

bool service_sock_tx_submit_udp(service_sock_tx_t *tx,
                                const uint8_t *data,
                                uint16_t length,
                                const uint8_t peer_address[4],
                                uint16_t peer_port,
                                uint32_t timeout_cycles);

service_sock_tx_poll_result_t service_sock_tx_poll(service_sock_tx_t *tx,
                                                    uint8_t max_transitions);

bool service_sock_tx_busy(const service_sock_tx_t *tx);
void service_sock_tx_reset_stats(service_sock_tx_t *tx);

#endif /* ETHERNET_SERVICE_SOCK_TX_H_ */
