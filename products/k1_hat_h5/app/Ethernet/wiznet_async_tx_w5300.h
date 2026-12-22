#ifndef WIZNET_ASYNC_TX_W5300_H_
#define WIZNET_ASYNC_TX_W5300_H_

#include "wiznet_async_tx.h"

#include <stdint.h>

typedef struct {
  wiznet_async_tx_t core;
  uint8_t socket_number;
} wiznet_async_tx_w5300_t;

void wiznet_async_tx_w5300_init(wiznet_async_tx_w5300_t *tx,
                                uint8_t socket_number);

#endif
