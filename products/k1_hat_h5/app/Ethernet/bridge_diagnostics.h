#ifndef BRIDGE_DIAGNOSTICS_H_
#define BRIDGE_DIAGNOSTICS_H_
#include <stdint.h>
/* Additive diagnostic ABI; all words on the wire are little endian.
 * Foreground-owned. IRQs do not call these APIs. Never reset by profile reset. */
#define BRIDGE_DIAG_BASE 1024u
#define BRIDGE_DIAG_HEADER_SIZE 32u
#define BRIDGE_DIAG_WORDS 64u
#define BRIDGE_DIAG_SLOT_SIZE 256u
#define BRIDGE_DIAG_COMMAND 1040u
#define BRIDGE_CHANNEL_COUNT 6u
#define BRIDGE_DIAG_SIZE (BRIDGE_DIAG_HEADER_SIZE + 2u * BRIDGE_CHANNEL_COUNT * BRIDGE_DIAG_SLOT_SIZE)
enum { BD_REQUEST, BD_TX_START, BD_DMA_TC, BD_UART_TC, BD_RX,
       BD_NET_SUBMIT, BD_NET_DONE, BD_NET_FAIL, BD_STAGE_COUNT };
enum { BD_TX_ERROR=1, BD_TX_TIMEOUT, BD_RX_ERROR, BD_UART_ERROR,
       BD_RX_GEOMETRY, BD_RX_OVERFLOW, BD_NET_ERROR, BD_NET_ABORT,
       BD_HOST_READ_FAILURE, BD_REQUEST_ERROR };
typedef struct { uint32_t count, bytes, last_ms; } bridge_diag_stage_t;
typedef struct {
    bridge_diag_stage_t stage[BD_STAGE_COUNT];
    uint32_t last_run_ms, tx_length, rx_epoch;
    uint32_t occurrences, reasons, last_fault_ms;
    uint32_t recv_failures, last_recv_failure_ms;
} bridge_diag_progress_t;
typedef struct { uint32_t word[BRIDGE_DIAG_WORDS]; } bridge_diag_snapshot_t;
void bridge_diagnostics_set_boot_id(uint32_t boot_id);
uint8_t bridge_diagnostics_read(uint16_t address, uint8_t *data, uint16_t length);
uint8_t bridge_diagnostics_write(uint16_t address, const uint8_t *data, uint16_t length);
const bridge_diag_snapshot_t *bridge_diagnostics_first(uint8_t channel);
const bridge_diag_progress_t *bridge_diagnostics_progress(uint8_t channel);
#endif
