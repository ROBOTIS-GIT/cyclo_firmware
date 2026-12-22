#ifndef W5300_STARTUP_H
#define W5300_STARTUP_H

#include "w5300_fmc_test.h"
#include <stdbool.h>
#include <stdint.h>

#define W5300_STARTUP_CT_BASE 832u
#define W5300_STARTUP_CT_SIZE 32u
#define W5300_STARTUP_SOCKET_COUNT 8u

typedef enum {
    W5300_STARTUP_RESET_ASSERT = 0,
    W5300_STARTUP_RESET_LOW,
    W5300_STARTUP_RESET_SETTLE,
    W5300_STARTUP_CHECK_REGISTERS,
    W5300_STARTUP_SOFT_RESET_WAIT,
    W5300_STARTUP_CHECK_RESET,
    W5300_STARTUP_CONFIGURE,
    W5300_STARTUP_WAIT_OWNER,
    W5300_STARTUP_READY,
    W5300_STARTUP_RETRY_WAIT,
    W5300_STARTUP_EXHAUSTED,
} w5300_startup_state_t;

/* Logical register IDs shared with host failure-injection tests. */
typedef enum {
    W5300_STARTUP_REG_IDR = 0,
    W5300_STARTUP_REG_MR,
    W5300_STARTUP_REG_RTR,
    W5300_STARTUP_REG_MTYPER,
    W5300_STARTUP_REG_TX0,
    W5300_STARTUP_REG_RX0 = W5300_STARTUP_REG_TX0 + 8,
    W5300_STARTUP_REG_MAC0 = W5300_STARTUP_REG_RX0 + 8,
    W5300_STARTUP_REG_IP0 = W5300_STARTUP_REG_MAC0 + 6,
    W5300_STARTUP_REG_MASK0 = W5300_STARTUP_REG_IP0 + 4,
    W5300_STARTUP_REG_GATEWAY0 = W5300_STARTUP_REG_MASK0 + 4,
} w5300_startup_register_t;

typedef enum {
    W5300_STARTUP_ERROR_NONE = 0,
    W5300_STARTUP_ERROR_IDR,
    W5300_STARTUP_ERROR_DBW,
    W5300_STARTUP_ERROR_RTR,
    W5300_STARTUP_ERROR_RESET_IDR,
    W5300_STARTUP_ERROR_RESET_TIMEOUT,
    W5300_STARTUP_ERROR_LAYOUT,
    W5300_STARTUP_ERROR_MEMORY_READBACK,
    W5300_STARTUP_ERROR_NETWORK_READBACK,
    W5300_STARTUP_ERROR_INIT,
    W5300_STARTUP_ERROR_CLOCK_STALLED,
} w5300_startup_error_t;

typedef struct {
    uint8_t code;
    uint16_t reg;
    uint16_t actual;
    uint16_t expected;
} w5300_startup_failure_t;

typedef enum {
    W5300_STARTUP_EVENT_FAILURE,
    W5300_STARTUP_EVENT_EXHAUSTED,
    W5300_STARTUP_EVENT_RECOVERED,
} w5300_startup_event_t;

typedef struct {
    uint16_t (*read)(void *context, uint16_t reg);
    void (*write)(void *context, uint16_t reg, uint16_t value);
    void (*reset)(void *context, bool asserted);
    bool (*can_initialize)(void *context);
    /* Fail before Ethernet activation; never reinitialize live UART/USB
     * backends. Success is terminal. */
    bool (*initialize)(void *context, w5300_startup_failure_t *failure);
    void (*event)(void *context, w5300_startup_event_t event,
                  const w5300_startup_failure_t *failure, uint8_t attempt,
                  uint8_t state, uint32_t now_ms);
    void (*boot_report)(const w5300_fmc_test_report_t *report);
    void *context;
    uint8_t tx_kb[8];
    uint8_t rx_kb[8];
    uint8_t max_attempts;
    uint32_t reset_low_ms;
    uint32_t reset_release_ms;
    uint32_t soft_reset_settle_ms;
    uint32_t soft_reset_timeout_ms;
    uint32_t retry_backoff_ms;
    uint32_t max_wait_polls;
} w5300_startup_config_t;

typedef struct {
    w5300_startup_config_t config;
    w5300_startup_failure_t last_failure;
    uint8_t state;
    uint8_t attempt;
    uint8_t configure_index;
    uint32_t state_started_ms;
    uint32_t wait_polls;
    uint32_t failure_count;
    uint32_t retry_count;
    uint32_t last_failure_ms;
    uint32_t recovered_count;
    uint32_t last_success_ms;
    uint32_t check_started_ms;
    w5300_fmc_test_report_t check;
} w5300_startup_t;

bool w5300_startup_init(w5300_startup_t *startup,
                        const w5300_startup_config_t *config);
/* One bounded state action, never sleeps or polls a hardware register in a loop. */
void w5300_startup_process(w5300_startup_t *startup, uint32_t now_ms);
bool w5300_startup_read(const w5300_startup_t *startup, uint16_t address,
                        uint8_t *data, uint16_t length);

#endif
