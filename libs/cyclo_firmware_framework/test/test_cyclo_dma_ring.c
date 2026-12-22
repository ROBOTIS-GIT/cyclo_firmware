#include "cyclo_dma_ring.h"

#include <assert.h>
#include <stdint.h>

static void test_empty_ring(void)
{
  const uint32_t producer = cyclo_dma_ring_producer_count(0u, 0u, 512u);

  assert(producer == 0u);
  assert(cyclo_dma_ring_pending(producer, 0u) == 0u);
  assert(!cyclo_dma_ring_overrun(producer, 0u, 512u));
}

static void test_exact_wrap_is_not_empty(void)
{
  const uint32_t producer = cyclo_dma_ring_producer_count(1u, 0u, 512u);

  assert(producer == 512u);
  assert(cyclo_dma_ring_pending(producer, 0u) == 512u);
  assert(cyclo_dma_ring_overrun(producer, 0u, 512u));
}

static void test_multiple_wraps_report_all_pending_bytes(void)
{
  const uint32_t producer = cyclo_dma_ring_producer_count(3u, 17u, 512u);

  assert(producer == 1553u);
  assert(cyclo_dma_ring_pending(producer, 400u) == 1153u);
  assert(cyclo_dma_ring_overrun(producer, 400u, 512u));
}

static void test_consumer_progress_keeps_valid_window(void)
{
  const uint32_t producer = cyclo_dma_ring_producer_count(2u, 100u, 512u);
  const uint32_t consumer = producer - 511u;

  assert(cyclo_dma_ring_pending(producer, consumer) == 511u);
  assert(!cyclo_dma_ring_overrun(producer, consumer, 512u));
}

static void test_counter_wrap_uses_unsigned_distance(void)
{
  const uint32_t consumer = UINT32_MAX - 15u;
  const uint32_t producer = consumer + 32u;

  assert(cyclo_dma_ring_pending(producer, consumer) == 32u);
  assert(!cyclo_dma_ring_overrun(producer, consumer, 512u));
}

static void test_producer_count_wrap_remains_monotonic_modulo_u32(void)
{
  const uint32_t before =
    cyclo_dma_ring_producer_count((1u << 23u) - 1u, 511u, 512u);
  const uint32_t after =
    cyclo_dma_ring_producer_count(1u << 23u, 0u, 512u);

  assert(before == UINT32_MAX);
  assert(after == 0u);
  assert(cyclo_dma_ring_pending(after, before) == 1u);
  assert(!cyclo_dma_ring_overrun(after, before, 512u));
}

static void test_invalid_geometry_is_rejected(void)
{
  assert(cyclo_dma_ring_producer_count(1u, 0u, 0u) == 0u);
  assert(cyclo_dma_ring_producer_count(1u, 512u, 512u) == 0u);
  assert(cyclo_dma_ring_overrun(0u, 0u, 0u));
}

static void test_observer_tracks_normal_progress(void)
{
  cyclo_dma_ring_observer_t observer = {0};
  uint32_t produced = 0u;

  assert(cyclo_dma_ring_observe(&observer, 0u, 100u, 512u, &produced));
  assert(produced == 100u);
  assert(cyclo_dma_ring_observe(&observer, 0u, 127u, 512u, &produced));
  assert(produced == 127u);
  assert(cyclo_dma_ring_observe(&observer, 1u, 10u, 512u, &produced));
  assert(produced == 522u);
}

static void test_observer_defers_head_before_wrap_counter(void)
{
  cyclo_dma_ring_observer_t observer = {0};
  uint32_t produced = 0u;

  assert(cyclo_dma_ring_observe(&observer, 3u, 500u, 512u, &produced));
  assert(produced == 2036u);
  assert(!cyclo_dma_ring_observe(&observer, 3u, 4u, 512u, &produced));
  assert(produced == 2036u);
  assert(cyclo_dma_ring_observe(&observer, 4u, 9u, 512u, &produced));
  assert(produced == 2057u);
}

static void test_observer_defers_wrap_counter_before_head(void)
{
  cyclo_dma_ring_observer_t observer = {0};
  uint32_t produced = 0u;

  assert(cyclo_dma_ring_observe(&observer, 7u, 500u, 512u, &produced));
  assert(produced == 4084u);
  assert(!cyclo_dma_ring_observe(&observer, 8u, 504u, 512u, &produced));
  assert(produced == 4084u);
  assert(cyclo_dma_ring_observe(&observer, 8u, 6u, 512u, &produced));
  assert(produced == 4102u);
}

static void test_observer_counts_exact_and_multiple_wraps(void)
{
  cyclo_dma_ring_observer_t observer = {0};
  uint32_t produced = 0u;

  assert(cyclo_dma_ring_observe(&observer, 10u, 0u, 512u, &produced));
  assert(cyclo_dma_ring_observe(&observer, 11u, 0u, 512u, &produced));
  assert(produced == 5632u);
  assert(cyclo_dma_ring_observe(&observer, 13u, 20u, 512u, &produced));
  assert(produced == 6676u);
}

static void test_poll_never_reuses_stale_snapshot(void)
{
  const uint16_t sizes[] = {2048u, 4096u};
  for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
    const uint16_t size = sizes[i];
    cyclo_dma_ring_observer_t observer = {.initialized = true};
    uint32_t produced = 0u, pending = 99u;
    assert(cyclo_dma_ring_poll(&observer, 0u, 100u, size, 0u,
                               &produced, &pending) == CYCLO_DMA_RING_READY);
    assert(pending == 100u);
    /* This is a legitimate full lap + progress, indistinguishable from a
     * torn TC/head pair. Firmware must discard, never reuse the old 100. */
    assert(cyclo_dma_ring_poll(&observer, 1u, 200u, size, 0u,
                               &produced, &pending) == CYCLO_DMA_RING_RETRY);
    assert(pending == 0u);
    assert(cyclo_dma_ring_poll(&observer, 1u, 200u, size, 0u,
                               &produced, &pending) == CYCLO_DMA_RING_RECOVER);
    assert(pending == 0u);
    /* The hardware rearm resets the observer and consumer together. */
    observer = (cyclo_dma_ring_observer_t){.initialized = true};
    assert(cyclo_dma_ring_poll(&observer, 0u, 7u, size, 0u,
                               &produced, &pending) == CYCLO_DMA_RING_READY);
    assert(produced == 7u && pending == 7u);
    /* An unambiguous exact lap reports overflow, including a stopped DMA. */
    assert(cyclo_dma_ring_poll(&observer, 1u, 7u, size, 7u,
                               &produced, &pending) == CYCLO_DMA_RING_OVERFLOW);
    assert(pending == 0u);
  }
}

static void test_poll_reload_retry_can_resolve(void)
{
  cyclo_dma_ring_observer_t observer = {0};
  uint32_t produced = 0u, pending = 0u;
  assert(cyclo_dma_ring_poll(&observer, 3u, 500u, 512u, 2000u,
                             &produced, &pending) == CYCLO_DMA_RING_READY);
  assert(cyclo_dma_ring_poll(&observer, 3u, 4u, 512u, 2000u,
                             &produced, &pending) == CYCLO_DMA_RING_RETRY);
  assert(pending == 0u);
  assert(cyclo_dma_ring_poll(&observer, 4u, 9u, 512u, 2000u,
                             &produced, &pending) == CYCLO_DMA_RING_READY);
  assert(pending == 57u && observer.uncertain_samples == 0u);
  assert(cyclo_dma_ring_poll(&observer, 5u, 12u, 512u, 2000u,
                             &produced, &pending) == CYCLO_DMA_RING_RETRY);
  assert(pending == 0u);
  assert(cyclo_dma_ring_poll(&observer, 5u, 2u, 512u, 2500u,
                             &produced, &pending) == CYCLO_DMA_RING_READY);
  assert(pending == 62u);
}

static void test_stationary_head_tracks_consumer_and_wraps(void)
{
  cyclo_dma_ring_observer_t ring = {0};
  uint32_t producer;
  uint32_t pending;
  assert(cyclo_dma_ring_poll(&ring, 0u, 12u, 64u, 0u, &producer, &pending)
         == CYCLO_DMA_RING_READY);
  assert(producer == 12u && pending == 12u);
  assert(cyclo_dma_ring_poll(&ring, 0u, 12u, 64u, 9u, &producer, &pending)
         == CYCLO_DMA_RING_READY);
  assert(producer == 12u && pending == 3u);

  /* An invalid read cannot authorize a copy. A subsequent valid stationary
   * sample must clear the retry flag, including after the backlog drains. */
  assert(cyclo_dma_ring_poll(&ring, 0u, 12u, 12u, 9u, &producer, &pending)
         == CYCLO_DMA_RING_RETRY);
  assert(pending == 0u && ring.uncertain_samples == 1u);
  producer = UINT32_MAX;
  assert(cyclo_dma_ring_poll(&ring, 0u, 12u, 64u, 12u, &producer, &pending)
         == CYCLO_DMA_RING_READY);
  assert(producer == 12u && pending == 0u && ring.uncertain_samples == 0u);
  assert(cyclo_dma_ring_poll(&ring, 1u, 12u, 64u, 12u, &producer, &pending)
         == CYCLO_DMA_RING_OVERFLOW);
  assert(producer == 76u && pending == 0u);
}

int main(void)
{
  test_poll_never_reuses_stale_snapshot();
  test_poll_reload_retry_can_resolve();
  test_stationary_head_tracks_consumer_and_wraps();
  test_empty_ring();
  test_exact_wrap_is_not_empty();
  test_multiple_wraps_report_all_pending_bytes();
  test_consumer_progress_keeps_valid_window();
  test_counter_wrap_uses_unsigned_distance();
  test_producer_count_wrap_remains_monotonic_modulo_u32();
  test_invalid_geometry_is_rejected();
  test_observer_tracks_normal_progress();
  test_observer_defers_head_before_wrap_counter();
  test_observer_defers_wrap_counter_before_head();
  test_observer_counts_exact_and_multiple_wraps();
  return 0;
}
