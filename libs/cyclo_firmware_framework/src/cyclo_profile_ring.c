#include "cyclo_profile_ring.h"

#include <string.h>

bool cyclo_profile_ring_init(cyclo_profile_ring_t *ring,
                             volatile cyclo_profile_entry_t *entries,
                             uint32_t capacity,
                             volatile uint32_t *head,
                             volatile uint32_t *wraps,
                             cyclo_profile_ring_now_cb_t now,
                             void *user)
{
  if (ring == NULL ||
      entries == NULL ||
      capacity == 0u ||
      head == NULL ||
      wraps == NULL ||
      now == NULL) {
    return false;
  }

  memset(ring, 0, sizeof(*ring));
  ring->entries = entries;
  ring->capacity = capacity;
  ring->head = head;
  ring->wraps = wraps;
  ring->now = now;
  ring->user = user;
  cyclo_profile_ring_clear(ring);
  return true;
}

void cyclo_profile_ring_mark(cyclo_profile_ring_t *ring,
                             uint16_t event,
                             uint16_t value,
                             uint32_t aux)
{
  uint32_t head;
  uint32_t index;

  if (ring == NULL ||
      ring->entries == NULL ||
      ring->head == NULL ||
      ring->wraps == NULL ||
      ring->now == NULL ||
      ring->capacity == 0u) {
    return;
  }

  head = *ring->head;
  index = head % ring->capacity;
  ring->entries[index].cycle = ring->now(ring->user);
  ring->entries[index].aux = aux;
  ring->entries[index].event = event;
  ring->entries[index].value = value;
  *ring->head = head + 1u;
  if (((head + 1u) % ring->capacity) == 0u) {
    (*ring->wraps)++;
  }
}

void cyclo_profile_ring_clear(cyclo_profile_ring_t *ring)
{
  if (ring == NULL) {
    return;
  }
  if (ring->head != NULL) {
    *ring->head = 0u;
  }
  if (ring->wraps != NULL) {
    *ring->wraps = 0u;
  }
}
