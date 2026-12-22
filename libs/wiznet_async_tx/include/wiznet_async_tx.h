#ifndef WIZNET_ASYNC_TX_H_
#define WIZNET_ASYNC_TX_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  WIZNET_ASYNC_TX_TCP = 0,
  WIZNET_ASYNC_TX_UDP = 1,
} wiznet_async_tx_protocol_t;

typedef enum {
  WIZNET_ASYNC_TX_IDLE = 0,
  WIZNET_ASYNC_TX_WAIT_SPACE,
  WIZNET_ASYNC_TX_WRITE_FIFO,
  WIZNET_ASYNC_TX_ISSUE_SEND,
  WIZNET_ASYNC_TX_WAIT_COMMAND,
  WIZNET_ASYNC_TX_WAIT_RESULT,
  WIZNET_ASYNC_TX_COMPLETE,
  WIZNET_ASYNC_TX_FAILED,
  WIZNET_ASYNC_TX_AMBIGUOUS,
} wiznet_async_tx_state_t;

typedef enum {
  WIZNET_ASYNC_TX_POLL_IDLE = 0,
  WIZNET_ASYNC_TX_POLL_PENDING,
  WIZNET_ASYNC_TX_POLL_COMPLETE,
  WIZNET_ASYNC_TX_POLL_FAILED,
  WIZNET_ASYNC_TX_POLL_AMBIGUOUS,
} wiznet_async_tx_poll_result_t;

typedef enum {
  WIZNET_ASYNC_TX_SOCKET_READY = 0,
  WIZNET_ASYNC_TX_SOCKET_BUSY,
  WIZNET_ASYNC_TX_SOCKET_CLOSED,
} wiznet_async_tx_socket_status_t;

enum {
  WIZNET_ASYNC_TX_IRQ_SEND_OK = 1u << 0,
  WIZNET_ASYNC_TX_IRQ_TIMEOUT = 1u << 1,
};

typedef struct {
  uint32_t (*now_cycles)(void *context);
  wiznet_async_tx_socket_status_t (*socket_status)(
      void *context, wiznet_async_tx_protocol_t protocol);
  uint32_t (*tx_free)(void *context);
  void (*set_udp_peer)(void *context, const uint8_t address[4], uint16_t port);
  void (*clear_send_irqs)(void *context);
  void (*write_payload)(void *context, const uint8_t *data, uint16_t length);
  void (*set_tx_size)(void *context, uint16_t length);
  void (*issue_send)(void *context);
  bool (*command_busy)(void *context);
  uint8_t (*read_send_irqs)(void *context);
  void (*clear_send_irq)(void *context, uint8_t flags);
} wiznet_async_tx_ops_t;

typedef struct {
  const wiznet_async_tx_ops_t *ops;
  void *ops_context;
  const uint8_t *data;
  uint16_t length;
  uint8_t peer_address[4];
  uint16_t peer_port;
  uint32_t deadline_cycles;
  uint32_t backpressure_count;
  uint8_t last_send_irqs; /* observed terminal flags retained before clear */
  wiznet_async_tx_protocol_t protocol;
  wiznet_async_tx_state_t state;
} wiznet_async_tx_t;

void wiznet_async_tx_init(wiznet_async_tx_t *tx,
                          const wiznet_async_tx_ops_t *ops,
                          void *ops_context);

bool wiznet_async_tx_submit(wiznet_async_tx_t *tx,
                            wiznet_async_tx_protocol_t protocol,
                            const uint8_t *data, uint16_t length,
                            const uint8_t peer_address[4], uint16_t peer_port,
                            uint32_t timeout_cycles);

wiznet_async_tx_poll_result_t wiznet_async_tx_poll(wiznet_async_tx_t *tx);
wiznet_async_tx_poll_result_t wiznet_async_tx_poll_progress(
    wiznet_async_tx_t *tx, uint8_t max_transitions);
void wiznet_async_tx_reset(wiznet_async_tx_t *tx);
bool wiznet_async_tx_busy(const wiznet_async_tx_t *tx);

#endif
