#ifndef CYCLO_DMA_RING_H_
#define CYCLO_DMA_RING_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t produced_count;
  uint32_t completed_wraps;
  uint16_t head;
  bool initialized;
  uint8_t uncertain_samples;
} cyclo_dma_ring_observer_t;

uint32_t cyclo_dma_ring_producer_count(uint32_t completed_wraps,
                                       uint16_t head,
                                       uint16_t ring_size);

uint32_t cyclo_dma_ring_pending(uint32_t producer_count,
                                uint32_t consumer_count);

bool cyclo_dma_ring_overrun(uint32_t producer_count,
                            uint32_t consumer_count,
                            uint16_t ring_size);

/* Observe a DMA ring whose block-complete counter and remaining-length
 * register cannot be sampled atomically. A false return means the sample was
 * ambiguous: a linked-list reload OR a full lap followed by progress can
 * produce the same wrap/head geometry. The retained count is NOT a valid
 * current snapshot and must never authorize a copy or an idle decision. */
bool cyclo_dma_ring_observe(cyclo_dma_ring_observer_t *observer,
                            uint32_t completed_wraps,
                            uint16_t head,
                            uint16_t ring_size,
                            uint32_t *producer_count);

/* Foreground policy for non-atomic DMA samples. RETRY allows one later sample
 * to resolve an ordinary reload; RECOVER requires dropping/rearming the DMA
 * ring, not accepting a repeated tuple as proof of coherence. Both return no
 * readable bytes. OVERFLOW is a definite lap and also returns no bytes.
 * Reset the observer when the hardware producer epoch is reset. TC must be
 * serviced before another full ring lap: one pending flag cannot represent
 * coalesced wraps. Unsigned accounting assumes <2^32 bytes between samples. */
typedef enum {
  CYCLO_DMA_RING_READY,
  CYCLO_DMA_RING_RETRY,
  CYCLO_DMA_RING_RECOVER,
  CYCLO_DMA_RING_OVERFLOW
} cyclo_dma_ring_poll_result_t;

cyclo_dma_ring_poll_result_t cyclo_dma_ring_poll(
    cyclo_dma_ring_observer_t *observer, uint32_t completed_wraps,
    uint16_t head, uint16_t ring_size, uint32_t consumer_count,
    uint32_t *producer_count, uint32_t *pending);

#ifdef __cplusplus
}
#endif

#endif
