/* Foreground-only, bounded RAM trace. No packet parsing or transport I/O. */
#ifndef BRIDGE_TIMING_TRACE_H_
#define BRIDGE_TIMING_TRACE_H_
#include <stdint.h>

#define BRIDGE_TRACE_BASE 4608u
#define BRIDGE_TRACE_HEADER_SIZE 80u
#define BRIDGE_TRACE_COMMAND (BRIDGE_TRACE_BASE + BRIDGE_TRACE_HEADER_SIZE)
#define BRIDGE_TRACE_COMMAND_SIZE 16u
#define BRIDGE_TRACE_WINDOW (BRIDGE_TRACE_COMMAND + BRIDGE_TRACE_COMMAND_SIZE)
#define BRIDGE_TRACE_RECORD_SIZE 24u
#define BRIDGE_TRACE_WINDOW_ROWS 10u
#define BRIDGE_TRACE_WINDOW_SIZE (BRIDGE_TRACE_RECORD_SIZE * BRIDGE_TRACE_WINDOW_ROWS)
#define BRIDGE_TRACE_END (BRIDGE_TRACE_WINDOW + BRIDGE_TRACE_WINDOW_SIZE)
#define BRIDGE_TRACE_CAPACITY 2048u
#define BRIDGE_TRACE_MAGIC 0x43525448u /* HTRC, little endian */
#define BRIDGE_TRACE_ABI 1u

enum { BT_IDLE, BT_RECORDING, BT_FROZEN };
enum { BT_ARM=1, BT_FREEZE, BT_SELECT, BT_CLEAR };
enum { BT_MANUAL=1, BT_FULL, BT_DURATION, BT_CONTEXT };
/* 1..8 match existing BD_* progress observations, not physical wire edges. */
enum { BT_REQUEST=1, BT_TX_START, BT_DMA_TC, BT_UART_TC, BT_RX,
       BT_NET_SUBMIT, BT_NET_DONE, BT_NET_FAIL, BT_RX_READY,
       BT_RX_BEGIN, BT_RX_END, BT_RX_RESET, BT_FAULT };

#ifdef __cplusplus
extern "C" {
#endif
extern uint8_t bridge_timing_trace_active;
void bridge_timing_trace_configure(uint32_t clock_hz, uint32_t boot_id);
void bridge_timing_trace_poll(uint32_t cycle, uint32_t ms);
void bridge_timing_trace_stop(uint32_t cycle, uint32_t ms, uint32_t reason);
void bridge_timing_trace_note(uint32_t cycle, uint32_t ms, uint8_t channel,
                              uint8_t event, uint32_t value, uint32_t rx_position);
uint8_t bridge_timing_trace_read(uint16_t address, uint8_t *data, uint16_t length);
uint8_t bridge_timing_trace_write(uint16_t address, const uint8_t *data,
                                 uint16_t length, uint32_t cycle, uint32_t ms);
#ifdef __cplusplus
}
#endif
#endif
