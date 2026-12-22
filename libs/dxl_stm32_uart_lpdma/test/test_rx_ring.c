/* Exercise the actual transport cursor, including a block completion
 * between the two non-atomic register reads. No MCU headers required. */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

enum { CAPACITY = 2048, DMA_CSR_TCF = 1u << 8, DMA_CSR_DTEF = 1u << 10,
       DMA_CSR_ULEF = 1u << 11, DMA_CSR_USEF = 1u << 12 };
typedef struct {
    uint32_t remaining;
    uint32_t CSR;
    unsigned reads, clears;
    void (*after_read)(void);
} DMA_Channel_TypeDef;

static uint32_t mask;
static uint32_t __get_PRIMASK(void) { return mask; }
static void __disable_irq(void) { mask = 1u; }
static void __set_PRIMASK(uint32_t value) { mask = value; }

static uint32_t LL_DMA_GetBlkDataLength(DMA_Channel_TypeDef *c)
{
    uint32_t value = c->remaining;
    ++c->reads;
    if (c->after_read) c->after_read();
    return value;
}

static bool LL_DMA_IsActiveFlag_TC(DMA_Channel_TypeDef *c) { return (c->CSR & DMA_CSR_TCF) != 0u; }
static void LL_DMA_ClearFlag_TC(DMA_Channel_TypeDef *c)
{
    assert(LL_DMA_IsActiveFlag_TC(c));
    c->CSR &= ~DMA_CSR_TCF;
    ++c->clears;
}

#include "dxl_lpdma_rx_ring.h"

static DMA_Channel_TypeDef channel;
static dxl_lpdma_rx_ring_t ring;

static void restart(void)
{
    dxl_lpdma_ring_reset(&ring);
    channel = (DMA_Channel_TypeDef){ .remaining = CAPACITY };
    mask = 0u;
}

static uint16_t pending(void)
{
    const uint32_t saved = mask;
    const uint16_t n = dxl_lpdma_ring_pending(&ring, &channel, CAPACITY);
    assert(mask == saved);
    return n;
}

static void block_finished(void)
{
    channel.after_read = 0;
    channel.CSR |= DMA_CSR_TCF;
    channel.remaining = CAPACITY;
}

static void irq(void)
{
    assert(!mask);
    (void)dxl_lpdma_ring_claim_tc(&ring, &channel);
}

static void interrupted(void)
{
    block_finished();
    irq();
}

static void test_exact_lap_and_irq_ownership(void)
{
    for (int order = 0; order < 4; ++order) {
        restart();
        if (order == 0) interrupted();
        if (order == 1) block_finished();
        if (order == 2) channel.after_read = interrupted;
        if (order == 3) channel.after_read = block_finished;
        assert(pending() == 0u && ring.state == CYCLO_DMA_RING_OVERFLOW);
        irq(); /* A stale NVIC entry must not count the flag twice. */
        assert(channel.clears == 1u && ring.completed_blocks == 1u);
        channel.remaining -= 7u;
        assert(pending() == 0u && dxl_lpdma_ring_lost(&ring));
        assert(ring.producer.produced_count == CAPACITY && ring.consumed == 0u);
    }
}

static void test_dma_fault_invalidates_pending_data(void)
{
    for (unsigned fault = DMA_CSR_DTEF; fault <= DMA_CSR_USEF; fault <<= 1) {
        for (unsigned i = 0; i < 3; ++i) {
            restart();
            channel.remaining -= 7u;
            assert(pending() == 7u);
            if (i) block_finished();
            channel.CSR |= fault;
            if (i == 2u) irq();
            assert(!pending() && ring.state == CYCLO_DMA_RING_RECOVER);
            assert((channel.CSR & fault) != 0u && ring.consumed == 0u);
            channel.CSR = 0u;
            assert(!pending() && dxl_lpdma_ring_lost(&ring));
        }
    }
}

static void test_reload_and_retry(void)
{
    restart();
    assert(pending() == 0u && channel.reads == 1u);
    channel.remaining = 1u;
    assert(pending() == CAPACITY - 1u);
    ring.consumed += CAPACITY - 5u;
    channel.remaining = 0u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RETRY);
    mask = 1u;
    block_finished();
    channel.remaining -= 3u;
    assert(pending() == 8u && ring.state == CYCLO_DMA_RING_READY);
    mask = 0u;
    irq();
    assert(pending() == 8u && ring.completed_blocks == 1u);
    ring.consumed += 8u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_READY);

    /* Position wrapped before TC. One retry can resolve the sample. */
    channel.remaining = CAPACITY;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RETRY);
    interrupted();
    assert(pending() == CAPACITY - 3u);
    channel.remaining -= 3u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_OVERFLOW);

    /* TC ahead of reload and a real lap with progress look alike. */
    restart();
    channel.remaining -= 5u;
    assert(pending() == 5u);
    interrupted();
    channel.remaining -= 9u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RETRY);
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RECOVER);
    assert(ring.consumed == 0u && ring.producer.produced_count == 5u);
    restart();
    channel.remaining = CAPACITY + 1u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RETRY);
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_RECOVER);
}

static void test_many_laps_and_counter_rollover(void)
{
    restart();
    for (int i = 0; i < 40; ++i) interrupted();
    channel.remaining -= 37u;
    assert(pending() == 0u && ring.state == CYCLO_DMA_RING_OVERFLOW);
    assert(ring.producer.produced_count == 40u * CAPACITY + 37u);
    restart();
    ring.completed_blocks = UINT32_MAX;
    ring.producer.completed_wraps = UINT32_MAX;
    ring.producer.head = CAPACITY - 1u;
    ring.producer.produced_count = UINT32_MAX;
    ring.consumed = UINT32_MAX - 7u;
    interrupted();
    assert(pending() == 8u && ring.completed_blocks == 0u);
    assert(ring.producer.produced_count == 0u);
}

/* Compare all within-block cursor combinations against the common observer.
 * Include a backward cursor, a full backlog and invalid remaining lengths. */
static void test_same_block_matches_observer(void)
{
    enum { size = 17 };
    for (unsigned head = 0; head < size; ++head) {
        for (unsigned used = 0; used < size; ++used) {
            for (unsigned remaining = 0; remaining <= size + 1u; ++remaining) {
                restart();
                channel.remaining = remaining;
                ring.producer.head = (uint16_t)head;
                ring.producer.produced_count = UINT32_MAX - 8u + head;
                ring.consumed = ring.producer.produced_count - used;
                cyclo_dma_ring_observer_t reference = ring.producer;
                const uint16_t next = remaining <= size ? size - remaining : size;
                uint32_t total, available;
                const cyclo_dma_ring_poll_result_t state =
                    cyclo_dma_ring_poll(&reference, 0, next, size, ring.consumed, &total, &available);
                assert(dxl_lpdma_ring_pending(&ring, &channel, size) == available);
                assert(ring.state == state && ring.producer.head == reference.head);
                assert(ring.producer.produced_count == reference.produced_count);
                assert(ring.producer.uncertain_samples == reference.uncertain_samples);
            }
        }
    }
}

static void test_line_error_cutoff(void)
{
    /* Every tail, amount and marker, including a wrap and a stale mark. */
    enum { size = 17 };
    for (unsigned tail = 0; tail < size; ++tail) {
        for (unsigned used = 0; used < size; ++used) {
            for (unsigned cut = 0; cut < size; ++cut) {
                restart();
                const uint32_t start = UINT32_MAX - 8u;
                ring.consumed = start;
                ring.producer.produced_count = start + used;
                ring.producer.head = (tail + used) % size;
                const uint16_t mark = (tail + cut) % size;
                const unsigned drop = cut <= used ? cut : used;
                assert(dxl_lpdma_ring_skip_gap(&ring, tail, mark, size) == (tail + drop) % size);
                assert(ring.consumed == start + drop);
            }
        }
    }
}

static void test_fragmented_traffic(void)
{
    restart();
    uint32_t seed = 9187u;
    uint32_t produced = 0u;
    uint32_t consumed = 0u;
    for (unsigned i = 0; i < 100000u; ++i) {
        seed = 1664525u * seed + 1013904223u;
        const uint32_t count = (seed >> 16) % (CAPACITY - (produced - consumed));
        const uint32_t old = produced;
        produced += count;
        if (produced / CAPACITY != old / CAPACITY) {
            block_finished();
            if (seed & 1u) irq();
        }
        channel.remaining = CAPACITY - produced % CAPACITY;
        assert(pending() == produced - consumed && ring.state == CYCLO_DMA_RING_READY);
        uint32_t take = seed % (produced - consumed + 1u);
        ring.consumed += take;
        consumed += take;
        assert(pending() == produced - consumed);
    }
}

int main(void)
{
    test_exact_lap_and_irq_ownership();
    test_reload_and_retry();
    test_dma_fault_invalidates_pending_data();
    test_many_laps_and_counter_rollover();
    test_same_block_matches_observer();
    test_line_error_cutoff();
    test_fragmented_traffic();
}
