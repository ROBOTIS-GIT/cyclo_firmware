#ifndef DXL_LPDMA_RX_RING_H_
#define DXL_LPDMA_RX_RING_H_

#include "cyclo_dma_ring.h"

#define DXL_LPDMA_RX_FAULTS (DMA_CSR_DTEF | DMA_CSR_ULEF | DMA_CSR_USEF)

/* Only completed_blocks is shared with the block-complete ISR. The
 * foreground owns observation, consumption and the decision to discard. */
typedef struct {
    volatile uint32_t completed_blocks;
    cyclo_dma_ring_observer_t producer;
    uint32_t consumed;
    cyclo_dma_ring_poll_result_t state;
} dxl_lpdma_rx_ring_t;

static inline void dxl_lpdma_ring_reset(dxl_lpdma_rx_ring_t *ring)
{
    /* Establish the baseline before enabling DMA, not at the first poll. */
    *ring = (dxl_lpdma_rx_ring_t){ .producer.initialized = true };
}

/* Call with the channel IRQ excluded, or from that IRQ. A foreground
 * sample can claim a pending TC before the NVIC enters the handler. */
static inline bool dxl_lpdma_ring_claim_tc(dxl_lpdma_rx_ring_t *ring,
                                           DMA_Channel_TypeDef *channel)
{
    if (!LL_DMA_IsActiveFlag_TC(channel)) return false;
    LL_DMA_ClearFlag_TC(channel);
    ++ring->completed_blocks;
    return true;
}

static inline bool dxl_lpdma_ring_lost(const dxl_lpdma_rx_ring_t *ring)
{
    return ring->state == CYCLO_DMA_RING_OVERFLOW ||
           ring->state == CYCLO_DMA_RING_RECOVER;
}

/* Only valid on a READY cursor, where the unread span is shorter than
 * a block. Skip through the fault, retaining bytes received afterwards.
 * If the cursor no longer brackets the mark, discard the uncertain span. */
static inline uint16_t dxl_lpdma_ring_skip_gap(dxl_lpdma_rx_ring_t *ring,
                                              uint16_t tail, uint16_t mark,
                                              uint16_t capacity)
{
    const uint32_t count = mark >= tail ? (uint32_t)mark - tail :
                                         (uint32_t)capacity - tail + mark;
    if (count > ring->producer.produced_count - ring->consumed) {
        ring->consumed = ring->producer.produced_count;
        return ring->producer.head;
    }
    ring->consumed += count;
    return mark;
}

/* The common case needs one position and one flag read. Inspect the
 * counter AFTER the flag, in case the ISR has already acknowledged TC.
 * On any change of epoch, sample again under a short interrupt mask.
 * Neither the observer arithmetic nor copying a packet needs the mask. */
static inline uint16_t dxl_lpdma_ring_pending(dxl_lpdma_rx_ring_t *ring,
                                              DMA_Channel_TypeDef *channel,
                                              uint16_t capacity)
{
    if (dxl_lpdma_ring_lost(ring)) return 0u;
    uint32_t remaining = LL_DMA_GetBlkDataLength(channel);
    uint32_t wraps = ring->producer.completed_wraps;
    const uint32_t status = channel->CSR;
    if ((status & (DMA_CSR_TCF | DXL_LPDMA_RX_FAULTS)) || ring->completed_blocks != wraps) {
        /* DMA can stop without setting a USART error. Never commit a
         * span from a faulted channel, even if its length looks valid. */
        if (status & DXL_LPDMA_RX_FAULTS) {
            ring->state = CYCLO_DMA_RING_RECOVER;
            return 0u;
        }
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        remaining = LL_DMA_GetBlkDataLength(channel);
        if (dxl_lpdma_ring_claim_tc(ring, channel)) {
            remaining = LL_DMA_GetBlkDataLength(channel);
        }
        wraps = ring->completed_blocks;
        __set_PRIMASK(mask);
    } else if (ring->state == CYCLO_DMA_RING_READY) {
        /* An unchanged block with a monotonically advancing head has
         * an exact delta. Only a wrap, loss or uncertainty needs the
         * general non-atomic observer. */
        const uint32_t head = (uint32_t)capacity - remaining;
        const uint16_t previous = ring->producer.head;
        if (head == previous) return (uint16_t)(ring->producer.produced_count - ring->consumed);
        if (head > previous && head < capacity) {
            const uint32_t produced = ring->producer.produced_count + (head - previous);
            const uint32_t pending = produced - ring->consumed;
            if (pending < capacity) {
                ring->producer.head = (uint16_t)head;
                ring->producer.produced_count = produced;
                return (uint16_t)pending;
            }
        }
    }

    /* Zero remaining denotes a reload boundary, not a confirmed empty ring.
     * An out-of-range head requests a retry from the common observer. */
    const uint16_t head = remaining <= capacity ? (uint16_t)(capacity - remaining) : capacity;
    uint32_t produced, pending;
    ring->state = cyclo_dma_ring_poll(&ring->producer, wraps, head, capacity,
                                      ring->consumed, &produced, &pending);
    return (uint16_t)pending;
}

#endif
