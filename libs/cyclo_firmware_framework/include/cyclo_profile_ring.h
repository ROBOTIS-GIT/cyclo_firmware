#ifndef CYCLO_PROFILE_RING_H_
#define CYCLO_PROFILE_RING_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t (*cyclo_profile_ring_now_cb_t)(void *user);

typedef struct {
  uint32_t cycle;
  uint32_t aux;
  uint16_t event;
  uint16_t value;
} cyclo_profile_entry_t;

typedef struct {
  volatile cyclo_profile_entry_t *entries;
  uint32_t capacity;
  volatile uint32_t *head;
  volatile uint32_t *wraps;
  cyclo_profile_ring_now_cb_t now;
  void *user;
} cyclo_profile_ring_t;

bool cyclo_profile_ring_init(cyclo_profile_ring_t *ring,
                             volatile cyclo_profile_entry_t *entries,
                             uint32_t capacity,
                             volatile uint32_t *head,
                             volatile uint32_t *wraps,
                             cyclo_profile_ring_now_cb_t now,
                             void *user);
void cyclo_profile_ring_mark(cyclo_profile_ring_t *ring,
                             uint16_t event,
                             uint16_t value,
                             uint32_t aux);
void cyclo_profile_ring_clear(cyclo_profile_ring_t *ring);

#ifdef __cplusplus
}
#endif

#endif
