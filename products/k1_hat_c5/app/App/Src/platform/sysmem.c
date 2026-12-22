#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

extern uint8_t __end__;
extern uint8_t __stack;

static uint8_t *s_heap_end;

void *_sbrk(ptrdiff_t incr)
{
  if (s_heap_end == 0) {
    s_heap_end = &__end__;
  }

  uint8_t *prev = s_heap_end;
  uint8_t *next = s_heap_end + incr;
  register uint8_t *stack_ptr asm("sp");

  if ((next > stack_ptr) || (next > &__stack)) {
    errno = ENOMEM;
    return (void *)-1;
  }

  s_heap_end = next;
  return prev;
}
