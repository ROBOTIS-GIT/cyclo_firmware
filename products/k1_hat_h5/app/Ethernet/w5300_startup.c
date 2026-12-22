#include "w5300_startup.h"

#include <stddef.h>
#include <string.h>

#define EXPECTED_ID 0x5300u
#define MR_DBW_BIT 0x8000u
#define MR_RESET_BIT 0x0080u
#define RTR_PATTERN 0xABCDu
#define MEMORY_SPLIT 0x00FFu

static void transition(w5300_startup_t *s, uint8_t state, uint32_t now)
{
    s->state = state;
    s->state_started_ms = now;
    s->wait_polls = 0u;
}

/* Keep the first-attempt boot record without a second reset or register pass.
 * Later attempts are covered by the network failure and recovery events. */
static void report_check(w5300_startup_t *s, uint32_t now, int32_t result)
{
    if (s->attempt == 1u && s->config.boot_report != NULL) {
        s->check.result = result;
        s->check.elapsed_ms = now - s->check_started_ms;
        s->config.boot_report(&s->check);
    }
}

static void notify(w5300_startup_t *s, w5300_startup_event_t event,
                    uint8_t state, uint32_t now)
{
    if (s->config.event != NULL) {
        s->config.event(s->config.context, event, &s->last_failure,
                        s->attempt, state, now);
    }
}

static void failed(w5300_startup_t *s, uint8_t code, uint16_t reg,
                    uint16_t actual, uint16_t expected, uint32_t now)
{
    const uint8_t state = s->state;
    if (state == W5300_STARTUP_CHECK_REGISTERS ||
        state == W5300_STARTUP_SOFT_RESET_WAIT || state == W5300_STARTUP_CHECK_RESET) {
        s->check.expected = expected;
        s->check.actual = state == W5300_STARTUP_CHECK_REGISTERS &&
                          code == W5300_STARTUP_ERROR_DBW ? actual & MR_DBW_BIT : actual;
        report_check(s, now, -(int32_t)s->check.stage);
    }
    s->last_failure = (w5300_startup_failure_t){code, reg, actual, expected};
    s->last_failure_ms = now;
    s->failure_count++;
    notify(s, W5300_STARTUP_EVENT_FAILURE, state, now);
    if (code == W5300_STARTUP_ERROR_CLOCK_STALLED ||
        s->attempt >= s->config.max_attempts) {
        s->config.reset(s->config.context, false);
        transition(s, W5300_STARTUP_EXHAUSTED, now);
        notify(s, W5300_STARTUP_EVENT_EXHAUSTED, state, now);
    } else {
        transition(s, W5300_STARTUP_RETRY_WAIT, now);
    }
}

static bool elapsed(w5300_startup_t *s, uint32_t now, uint32_t delay)
{
    if ((uint32_t)(now - s->state_started_ms) >= delay) return true;
    if (++s->wait_polls >= s->config.max_wait_polls) {
        failed(s, W5300_STARTUP_ERROR_CLOCK_STALLED, W5300_STARTUP_REG_MR,
                0u, 0u, now);
    }
    return false;
}

bool w5300_startup_init(w5300_startup_t *s,
                        const w5300_startup_config_t *config)
{
    if (s == NULL) return false;
    memset(s, 0, sizeof(*s));
    s->state = W5300_STARTUP_EXHAUSTED;
    if (config == NULL) return false;
    s->config = *config;
    if (config->read == NULL || config->write == NULL || config->reset == NULL ||
        config->can_initialize == NULL || config->initialize == NULL ||
        config->max_attempts == 0u || config->max_wait_polls == 0u ||
        config->soft_reset_timeout_ms < config->soft_reset_settle_ms) return false;
    uint16_t tx = 0u, rx = 0u;
    for (uint8_t i = 0u; i < 8u; ++i) {
        if (config->tx_kb[i] > 64u || config->rx_kb[i] > 64u) return false;
        tx += config->tx_kb[i];
        rx += config->rx_kb[i];
    }
    /* The existing lower-eight-TX / upper-eight-RX physical block split. */
    if (tx != 64u || rx != 64u) return false;
    s->state = W5300_STARTUP_RESET_ASSERT;
    return true;
}

void w5300_startup_process(w5300_startup_t *s, uint32_t now)
{
    if (s == NULL) return;
    void *context = s->config.context;
    uint16_t value;
    switch (s->state) {
    case W5300_STARTUP_RESET_ASSERT:
        s->attempt++;
        s->config.reset(context, true);
        transition(s, W5300_STARTUP_RESET_LOW, now);
        break;
    case W5300_STARTUP_RESET_LOW:
        if (elapsed(s, now, s->config.reset_low_ms)) {
            s->config.reset(context, false);
            transition(s, W5300_STARTUP_RESET_SETTLE, now);
        }
        break;
    case W5300_STARTUP_RESET_SETTLE:
        if (elapsed(s, now, s->config.reset_release_ms))
            transition(s, W5300_STARTUP_CHECK_REGISTERS, now);
        break;
    case W5300_STARTUP_CHECK_REGISTERS:
        s->check_started_ms = now;
        s->check = (w5300_fmc_test_report_t){.stage = 1u};
        value = s->config.read(context, W5300_STARTUP_REG_IDR);
        s->check.initial_idr = value;
        if (value != EXPECTED_ID) {
            failed(s, W5300_STARTUP_ERROR_IDR, W5300_STARTUP_REG_IDR, value, EXPECTED_ID, now);
            break;
        }
        value = s->config.read(context, W5300_STARTUP_REG_MR);
        s->check.stage = 2u;
        s->check.mr = value;
        if ((value & MR_DBW_BIT) == 0u) {
            failed(s, W5300_STARTUP_ERROR_DBW, W5300_STARTUP_REG_MR, value, MR_DBW_BIT, now);
            break;
        }
        {
            s->check.stage = 3u;
            const uint16_t saved = s->config.read(context, W5300_STARTUP_REG_RTR);
            s->config.write(context, W5300_STARTUP_REG_RTR, RTR_PATTERN);
            value = s->config.read(context, W5300_STARTUP_REG_RTR);
            s->config.write(context, W5300_STARTUP_REG_RTR, saved);
        }
        if (value != RTR_PATTERN) {
            failed(s, W5300_STARTUP_ERROR_RTR, W5300_STARTUP_REG_RTR, value, RTR_PATTERN, now);
            break;
        }
        s->check.stage = 4u;
        s->config.write(context, W5300_STARTUP_REG_MR, MR_RESET_BIT);
        transition(s, W5300_STARTUP_SOFT_RESET_WAIT, now);
        break;
    case W5300_STARTUP_SOFT_RESET_WAIT:
        if (!elapsed(s, now, s->config.soft_reset_settle_ms)) break;
        value = s->config.read(context, W5300_STARTUP_REG_MR);
        if ((value & MR_RESET_BIT) == 0u) {
            if ((value & MR_DBW_BIT) == 0u) {
                failed(s, W5300_STARTUP_ERROR_DBW, W5300_STARTUP_REG_MR,
                        value, MR_DBW_BIT, now);
            } else {
                transition(s, W5300_STARTUP_CHECK_RESET, now);
            }
        } else if ((uint32_t)(now - s->state_started_ms) >= s->config.soft_reset_timeout_ms) {
            failed(s, W5300_STARTUP_ERROR_RESET_TIMEOUT, W5300_STARTUP_REG_MR,
                    value, MR_DBW_BIT, now);
        } else if (++s->wait_polls >= s->config.max_wait_polls) {
            failed(s, W5300_STARTUP_ERROR_CLOCK_STALLED, W5300_STARTUP_REG_MR,
                    value, MR_DBW_BIT, now);
        }
        break;
    case W5300_STARTUP_CHECK_RESET:
        value = s->config.read(context, W5300_STARTUP_REG_IDR);
        if (value != EXPECTED_ID) {
            failed(s, W5300_STARTUP_ERROR_RESET_IDR, W5300_STARTUP_REG_IDR, value, EXPECTED_ID, now);
            break;
        }
        s->check.actual = value;
        s->check.expected = EXPECTED_ID;
        report_check(s, now, 0);
        s->configure_index = 0u;
        transition(s, W5300_STARTUP_CONFIGURE, now);
        break;
    case W5300_STARTUP_CONFIGURE:
        {
            uint16_t reg = W5300_STARTUP_REG_MTYPER;
            uint16_t expected = MEMORY_SPLIT;
            const uint8_t i = s->configure_index;
            if (i > 0u && i <= 8u) {
                reg = (uint16_t)(W5300_STARTUP_REG_TX0 + i - 1u);
                expected = s->config.tx_kb[i - 1u];
            } else if (i > 8u) {
                reg = (uint16_t)(W5300_STARTUP_REG_RX0 + i - 9u);
                expected = s->config.rx_kb[i - 9u];
            }
            s->config.write(context, reg, expected);
            value = s->config.read(context, reg);
            if (value != expected) {
                failed(s, W5300_STARTUP_ERROR_MEMORY_READBACK, reg, value, expected, now);
                break;
            }
            if (++s->configure_index == 17u) transition(s, W5300_STARTUP_WAIT_OWNER, now);
        }
        break;
    case W5300_STARTUP_WAIT_OWNER:
        if (!s->config.can_initialize(context)) break;
        {
            w5300_startup_failure_t failure = {W5300_STARTUP_ERROR_INIT, 0u, 0u, 0u};
            if (!s->config.initialize(context, &failure)) {
                if (failure.code == W5300_STARTUP_ERROR_NONE ||
                    failure.code > W5300_STARTUP_ERROR_CLOCK_STALLED)
                    failure.code = W5300_STARTUP_ERROR_INIT;
                failed(s, failure.code, failure.reg, failure.actual, failure.expected, now);
                break;
            }
        }
        s->last_success_ms = now;
        transition(s, W5300_STARTUP_READY, now);
        if (s->failure_count != 0u) {
            s->recovered_count++;
            notify(s, W5300_STARTUP_EVENT_RECOVERED, s->state, now);
        }
        break;
    case W5300_STARTUP_RETRY_WAIT:
        if (elapsed(s, now, s->config.retry_backoff_ms)) {
            s->retry_count++;
            transition(s, W5300_STARTUP_RESET_ASSERT, now);
        }
        break;
    default:
        /* READY/EXHAUSTED are terminal: no runtime chip reset or retry storm. */
        break;
    }
}

static void put32(uint8_t *data, uint32_t value)
{
    for (uint8_t i = 0u; i < 4u; ++i) data[i] = (uint8_t)(value >> (8u * i));
}

bool w5300_startup_read(const w5300_startup_t *s, uint16_t address,
                        uint8_t *data, uint16_t length)
{
    if (s == NULL || data == NULL || length == 0u || address < W5300_STARTUP_CT_BASE ||
        (uint32_t)address + length > W5300_STARTUP_CT_BASE + W5300_STARTUP_CT_SIZE) return false;
    uint8_t snapshot[W5300_STARTUP_CT_SIZE] = {0};
    snapshot[0] = 1u;
    snapshot[1] = s->state;
    snapshot[2] = s->state == W5300_STARTUP_READY ? 1u : 0u;
    snapshot[3] = s->attempt;
    snapshot[4] = s->last_failure.code;
    snapshot[5] = (uint8_t)s->last_failure.reg;
    snapshot[6] = (uint8_t)s->last_failure.actual;
    snapshot[7] = (uint8_t)(s->last_failure.actual >> 8);
    snapshot[8] = (uint8_t)s->last_failure.expected;
    snapshot[9] = (uint8_t)(s->last_failure.expected >> 8);
    snapshot[10] = s->config.max_attempts;
    put32(&snapshot[12], s->failure_count);
    put32(&snapshot[16], s->retry_count);
    put32(&snapshot[20], s->last_failure_ms);
    put32(&snapshot[24], s->recovered_count);
    put32(&snapshot[28], s->last_success_ms);
    memcpy(data, &snapshot[address - W5300_STARTUP_CT_BASE], length);
    return true;
}
