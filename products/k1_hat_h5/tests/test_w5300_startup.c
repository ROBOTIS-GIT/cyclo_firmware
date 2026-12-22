#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "w5300_startup.h"

typedef struct {
    uint16_t regs[20];
    uint8_t fault, fail_until, attempts;
    uint16_t bad_memory_reg;
    bool memory_fault, post_reset_dbw_fault;
    bool post_reset, owner_busy, transport_active, reset_asserted;
    unsigned io_calls, initialize_calls, backend_starts, resets, events[3];
    w5300_startup_failure_t recorded;
    uint8_t recorded_attempt, recorded_state;
} fake_t;

static bool inject(const fake_t *f) { return f->attempts <= f->fail_until; }

static uint16_t read_register(void *context, uint16_t reg)
{
    fake_t *f = context;
    f->io_calls++;
    assert(reg < 20u);
    if (inject(f)) {
        if (f->memory_fault && reg == f->bad_memory_reg) return (uint16_t)(f->regs[reg] ^ 1u);
        if (f->post_reset_dbw_fault && f->post_reset && reg == W5300_STARTUP_REG_MR) return 0u;
        if (reg == W5300_STARTUP_REG_IDR && f->fault == W5300_STARTUP_ERROR_IDR) return 0u;
        if (reg == W5300_STARTUP_REG_MR && f->fault == W5300_STARTUP_ERROR_DBW) return 0u;
        if (reg == W5300_STARTUP_REG_RTR && f->regs[reg] == 0xABCDu &&
            f->fault == W5300_STARTUP_ERROR_RTR) return 0xABCEu;
        if (reg == W5300_STARTUP_REG_IDR && f->post_reset &&
            f->fault == W5300_STARTUP_ERROR_RESET_IDR) return 0xFFFFu;
        if (reg == W5300_STARTUP_REG_MR && f->post_reset &&
            f->fault == W5300_STARTUP_ERROR_RESET_TIMEOUT) return 0x8080u;
        if (reg == W5300_STARTUP_REG_TX0 + 3u &&
            f->fault == W5300_STARTUP_ERROR_MEMORY_READBACK) return 9u;
    }
    return f->regs[reg];
}

static void write_register(void *context, uint16_t reg, uint16_t value)
{
    fake_t *f = context;
    f->io_calls++;
    assert(reg < 20u && !f->transport_active);
    f->regs[reg] = value;
    if (reg == W5300_STARTUP_REG_MR && value == 0x0080u) {
        f->post_reset = true;
        f->regs[reg] = 0x8000u;
    }
}

static void reset(void *context, bool asserted)
{
    fake_t *f = context;
    assert(!f->transport_active);
    f->reset_asserted = asserted;
    if (!asserted) return;
    f->resets++;
    f->attempts++;
    f->post_reset = false;
    memset(f->regs, 0, sizeof(f->regs));
    f->regs[W5300_STARTUP_REG_IDR] = 0x5300u;
    f->regs[W5300_STARTUP_REG_MR] = 0x8000u;
    f->regs[W5300_STARTUP_REG_RTR] = 2000u;
}

static bool can_initialize(void *context)
{
    const fake_t *f = context;
    return !f->owner_busy && !f->transport_active;
}

static bool initialize(void *context, w5300_startup_failure_t *failure)
{
    fake_t *f = context;
    assert(!f->owner_busy && !f->transport_active);
    f->initialize_calls++;
    if (inject(f) && (f->fault == W5300_STARTUP_ERROR_NETWORK_READBACK ||
                       f->fault == W5300_STARTUP_ERROR_INIT)) {
        *failure = (w5300_startup_failure_t){f->fault, W5300_STARTUP_REG_IP0, 1u, 192u};
        return false;
    }
    f->backend_starts++;
    f->transport_active = true;
    return true;
}

static void event(void *context, w5300_startup_event_t type,
                    const w5300_startup_failure_t *failure,
                    uint8_t attempt, uint8_t state, uint32_t now)
{
    fake_t *f = context;
    (void)now;
    assert(type <= W5300_STARTUP_EVENT_RECOVERED);
    f->events[type]++;
    f->recorded = *failure;
    f->recorded_attempt = attempt;
    f->recorded_state = state;
}

static w5300_startup_config_t config(fake_t *f)
{
    const w5300_startup_config_t c = {
        .read = read_register, .write = write_register, .reset = reset,
        .can_initialize = can_initialize, .initialize = initialize, .event = event,
        .context = f, .tx_kb = {8,8,8,8,8,8,8,8}, .rx_kb = {8,8,8,8,8,8,8,8},
        .max_attempts = 3u, .reset_low_ms = 10u, .reset_release_ms = 100u,
        .soft_reset_settle_ms = 2u, .soft_reset_timeout_ms = 100u,
        .retry_backoff_ms = 100u, .max_wait_polls = 10000u,
    };
    return c;
}

static void drive(w5300_startup_t *s, uint32_t start, unsigned ticks)
{
    fake_t *f = s->config.context;
    for (unsigned i = 0u; i < ticks; ++i) {
        unsigned previous = f->io_calls;
        w5300_startup_process(s, start + i);
        assert(f->io_calls - previous <= 7u); /* self-test has seven bounded I/O calls */
    }
}

static uint32_t get32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void test_success_and_terminal_ownership(void)
{
    fake_t f = {0};
    w5300_startup_t s;
    w5300_startup_config_t c = config(&f);
    assert(w5300_startup_init(&s, &c));
    drive(&s, 0u, 300u);
    assert(s.state == W5300_STARTUP_READY && s.attempt == 1u);
    assert(f.backend_starts == 1u && f.events[0] == 0u && f.resets == 1u);
    assert(f.regs[W5300_STARTUP_REG_MTYPER] == 0x00FFu);
    for (unsigned i = 4u; i < 20u; ++i) assert(f.regs[i] == 8u);
    const unsigned io = f.io_calls;
    /* USB/data TX, cable disconnection, and peer traffic are not restart triggers. */
    f.owner_busy = true;
    f.regs[0] = 0u;
    drive(&s, 300u, 10000u);
    assert(f.io_calls == io && f.backend_starts == 1u && f.resets == 1u);
    uint8_t snapshot[32];
    assert(w5300_startup_read(&s, 832u, snapshot, sizeof(snapshot)));
    assert(snapshot[0] == 1u && snapshot[1] == 8u && snapshot[2] == 1u);
    assert(snapshot[3] == 1u && snapshot[10] == 3u && get32(&snapshot[12]) == 0u);
    assert(get32(&snapshot[28]) == s.last_success_ms);
    uint8_t slice[5];
    assert(w5300_startup_read(&s, 835u, slice, sizeof(slice)));
    assert(memcmp(slice, &snapshot[3], sizeof(slice)) == 0);
    assert(!w5300_startup_read(&s, 831u, slice, sizeof(slice)));
    assert(!w5300_startup_read(&s, 863u, slice, sizeof(slice)));
    assert(!w5300_startup_read(&s, 832u, NULL, 1u));
    assert(!w5300_startup_read(&s, 832u, slice, 0u));
    assert(!w5300_startup_read(&s, 65535u, slice, 65535u));
}

static unsigned report_count;
static w5300_fmc_test_report_t report;
static void capture_report(const w5300_fmc_test_report_t *value)
{
    report = *value;
    report_count++;
}

static void test_each_fault_transient_and_permanent(void)
{
    const uint8_t codes[] = {1,2,3,4,5,7,8,9};
    for (unsigned i = 0u; i < sizeof(codes); ++i) {
        for (uint8_t failed_attempts = 1u; failed_attempts <= 3u; ++failed_attempts) {
            fake_t f = {.fault = codes[i], .fail_until = failed_attempts};
            w5300_startup_t s;
            w5300_startup_config_t c = config(&f);
            c.boot_report = capture_report;
            report_count = 0;
            assert(w5300_startup_init(&s, &c));
            drive(&s, 0u, 2000u);
            assert(report_count == 1u);
            assert(report.result == (codes[i] <= 4 ? -(int)codes[i] : codes[i] == 5 ? -4 : 0));
            assert(report.stage == (codes[i] < 4 ? codes[i] : 4));
            assert(report.initial_idr == (codes[i] == 1 ? 0u : 0x5300u));
            if (codes[i] == 3) assert(report.actual == 0xABCEu && report.expected == 0xABCDu);
            bool recovered = failed_attempts < 3u;
            assert(s.state == (recovered ? W5300_STARTUP_READY : W5300_STARTUP_EXHAUSTED));
            assert(s.failure_count == failed_attempts && s.last_failure.code == codes[i]);
            assert(s.attempt == (recovered ? failed_attempts + 1u : 3u));
            assert(s.retry_count == (recovered ? failed_attempts : 2u));
            assert(f.events[0] == failed_attempts && f.events[1] == !recovered);
            assert(f.events[2] == recovered && s.recovered_count == recovered);
            assert(f.backend_starts == recovered && !f.reset_asserted);
            uint8_t snapshot[32];
            assert(w5300_startup_read(&s, 832u, snapshot, sizeof(snapshot)));
            assert(snapshot[2] == recovered && snapshot[4] == codes[i]);
            assert(snapshot[5] == s.last_failure.reg);
            assert((uint16_t)(snapshot[6] | ((uint16_t)snapshot[7] << 8)) == s.last_failure.actual);
            assert((uint16_t)(snapshot[8] | ((uint16_t)snapshot[9] << 8)) == s.last_failure.expected);
            assert(get32(&snapshot[12]) == failed_attempts);
            assert(get32(&snapshot[20]) == s.last_failure_ms);
            if (codes[i] == 3u) {
                assert(s.last_failure.actual == 0xABCEu && s.last_failure.expected == 0xABCDu);
                if (!recovered) assert(f.regs[W5300_STARTUP_REG_RTR] == 2000u);
            }
            const unsigned io = f.io_calls, attempts = f.attempts;
            drive(&s, 2000u, 10000u);
            assert(f.io_calls == io && f.attempts == attempts);
        }
    }
}

static void test_memory_readback_and_post_reset_bus_mode(void)
{
    for (uint16_t reg = W5300_STARTUP_REG_MTYPER; reg < 20u; ++reg) {
        fake_t f = {.memory_fault = true, .bad_memory_reg = reg, .fail_until = 3u};
        w5300_startup_t s;
        w5300_startup_config_t c = config(&f);
        assert(w5300_startup_init(&s, &c));
        drive(&s, 0u, 2000u);
        assert(s.state == W5300_STARTUP_EXHAUSTED && s.failure_count == 3u);
        assert(s.last_failure.code == W5300_STARTUP_ERROR_MEMORY_READBACK);
        assert(s.last_failure.reg == reg);
        assert(s.last_failure.actual == (uint16_t)(s.last_failure.expected ^ 1u));
        assert(!f.transport_active && !f.reset_asserted);
    }
    fake_t f = {.post_reset_dbw_fault = true, .fail_until = 1u};
    w5300_startup_t s;
    w5300_startup_config_t c = config(&f);
    assert(w5300_startup_init(&s, &c));
    drive(&s, 0u, 1000u);
    assert(s.state == W5300_STARTUP_READY && s.attempt == 2u);
    assert(s.last_failure.code == W5300_STARTUP_ERROR_DBW);
    assert(s.last_failure.reg == W5300_STARTUP_REG_MR);
    assert(s.last_failure.actual == 0u && s.last_failure.expected == 0x8000u);
}

static void test_owner_pause(void)
{
    fake_t f = {.owner_busy = true};
    w5300_startup_t s;
    w5300_startup_config_t c = config(&f);
    assert(w5300_startup_init(&s, &c));
    drive(&s, 0u, 300u);
    assert(s.state == W5300_STARTUP_WAIT_OWNER && f.initialize_calls == 0u);
    const unsigned io = f.io_calls;
    drive(&s, 300u, 20000u);
    assert(f.io_calls == io && s.failure_count == 0u && s.retry_count == 0u);
    uint8_t snapshot[32];
    assert(w5300_startup_read(&s, 832u, snapshot, sizeof(snapshot)));
    assert(snapshot[1] == 7u && snapshot[2] == 0u);
    f.owner_busy = false;
    drive(&s, 20300u, 10u);
    assert(s.state == W5300_STARTUP_READY && f.backend_starts == 1u);
}

static void test_time_wrap_and_frozen_clock(void)
{
    fake_t f = {0};
    w5300_startup_t s;
    w5300_startup_config_t c = config(&f);
    assert(w5300_startup_init(&s, &c));
    drive(&s, UINT32_MAX - 50u, 300u);
    assert(s.state == W5300_STARTUP_READY);
    memset(&f, 0, sizeof(f));
    c = config(&f);
    c.max_wait_polls = 10u;
    assert(w5300_startup_init(&s, &c));
    for (unsigned i = 0u; i < 20u; ++i) w5300_startup_process(&s, 100u);
    assert(s.state == W5300_STARTUP_EXHAUSTED);
    assert(s.last_failure.code == W5300_STARTUP_ERROR_CLOCK_STALLED && !f.reset_asserted);
    /* Time freezes after the software-reset minimum settle, not just before it. */
    memset(&f, 0, sizeof(f));
    f.fault = W5300_STARTUP_ERROR_RESET_TIMEOUT;
    f.fail_until = 3u;
    assert(w5300_startup_init(&s, &c));
    w5300_startup_process(&s, 0u);
    w5300_startup_process(&s, 10u);
    w5300_startup_process(&s, 110u);
    w5300_startup_process(&s, 111u);
    for (unsigned i = 0u; i < 20u; ++i) w5300_startup_process(&s, 113u);
    assert(s.state == W5300_STARTUP_EXHAUSTED);
    assert(s.last_failure.code == W5300_STARTUP_ERROR_CLOCK_STALLED);
}

static void test_invalid_configuration(void)
{
    fake_t f = {0};
    w5300_startup_t s;
    w5300_startup_config_t c = config(&f);
    assert(!w5300_startup_init(NULL, &c));
    assert(!w5300_startup_init(&s, NULL));
    w5300_startup_process(&s, 0u);
    c.tx_kb[0] = 9u;
    assert(!w5300_startup_init(&s, &c));
    c = config(&f);
    c.rx_kb[0] = 65u;
    assert(!w5300_startup_init(&s, &c));
    c = config(&f);
    c.max_attempts = 0u;
    assert(!w5300_startup_init(&s, &c));
    c = config(&f);
    c.read = NULL;
    assert(!w5300_startup_init(&s, &c));
    assert(f.io_calls == 0u && f.resets == 0u);
}

int main(void)
{
    test_success_and_terminal_ownership();
    test_each_fault_transient_and_permanent();
    test_memory_readback_and_post_reset_bus_mode();
    test_owner_pause();
    test_time_wrap_and_frozen_clock();
    test_invalid_configuration();
    puts("PASS: W5300 startup stages, 24 transient/permanent faults, ownership, frozen time/wrap, CT snapshots");
    return 0;
}
