#include "cyclo_dma_ring.h"

#include <stddef.h>

uint32_t cyclo_dma_ring_producer_count(uint32_t completed_wraps,
                                       uint16_t head,
                                       uint16_t ring_size)
{
  if ((ring_size == 0u) || (head >= ring_size)) {
    return 0u;
  }

  return (completed_wraps * (uint32_t)ring_size) + (uint32_t)head;
}

uint32_t cyclo_dma_ring_pending(uint32_t producer_count,
                                uint32_t consumer_count)
{
  return producer_count - consumer_count;
}

bool cyclo_dma_ring_overrun(uint32_t producer_count,
                            uint32_t consumer_count,
                            uint16_t ring_size)
{
  /* An invalid zero capacity also makes this comparison true. */
  return cyclo_dma_ring_pending(producer_count, consumer_count) >= ring_size;
}

bool cyclo_dma_ring_observe(cyclo_dma_ring_observer_t *observer,
                            uint32_t completed_wraps,
                            uint16_t head,
                            uint16_t ring_size,
                            uint32_t *producer_count)
{
  if ((observer == NULL) || (producer_count == NULL) ||
      (ring_size == 0u) || (head >= ring_size)) {
    return false;
  }

  if (!observer->initialized) {
    observer->produced_count =
      cyclo_dma_ring_producer_count(completed_wraps, head, ring_size);
    observer->completed_wraps = completed_wraps;
    observer->head = head;
    observer->initialized = true;
    *producer_count = observer->produced_count;
    return true;
  }

  const uint32_t wrap_delta = completed_wraps - observer->completed_wraps;

  /* GPDMA linked-list reload and its TC interrupt are not an atomic
   * observation. Either the head can wrap before the IRQ increments the
   * counter, or the counter can advance while CBR1 still exposes the previous
   * block. The second geometry ALSO represents a real full lap plus
   * progress. Without a hardware coherence guarantee these are ambiguous;
   * callers must suppress reads and recover if a later sample cannot resolve
   * the ambiguity. Retaining this baseline must not hide overflow forever. */
  if (((wrap_delta == 0u) && (head < observer->head)) ||
      ((wrap_delta == 1u) && (head > observer->head))) {
    *producer_count = observer->produced_count;
    return false;
  }

  const uint32_t delta =
    (wrap_delta * (uint32_t)ring_size) + (uint32_t)head -
    (uint32_t)observer->head;
  observer->produced_count += delta;
  observer->completed_wraps = completed_wraps;
  observer->head = head;
  *producer_count = observer->produced_count;
  return true;
}

cyclo_dma_ring_poll_result_t cyclo_dma_ring_poll(
    cyclo_dma_ring_observer_t *observer, uint32_t completed_wraps,
    uint16_t head, uint16_t ring_size, uint32_t consumer_count,
    uint32_t *producer_count, uint32_t *pending)
{
  if (pending == NULL) {
    return CYCLO_DMA_RING_RECOVER;
  }
  *pending = 0u;
  if ((observer == NULL) || (producer_count == NULL)) {
    return CYCLO_DMA_RING_RECOVER;
  }
  /* A stationary DMA producer needs no update. Check the wrap count
   * too since a full lap leaves the head unchanged. */
  if (observer->initialized && (head < ring_size) &&
      (completed_wraps == observer->completed_wraps) && (head == observer->head)) {
    *producer_count = observer->produced_count;
  } else if (!cyclo_dma_ring_observe(observer, completed_wraps, head, ring_size,
                                     producer_count)) {
    if (observer->uncertain_samples != 0u) {
      return CYCLO_DMA_RING_RECOVER;
    }
    observer->uncertain_samples = 1u;
    return CYCLO_DMA_RING_RETRY;
  }
  observer->uncertain_samples = 0u;
  if (cyclo_dma_ring_overrun(*producer_count, consumer_count, ring_size)) {
    return CYCLO_DMA_RING_OVERFLOW;
  }
  *pending = cyclo_dma_ring_pending(*producer_count, consumer_count);
  return CYCLO_DMA_RING_READY;
}
