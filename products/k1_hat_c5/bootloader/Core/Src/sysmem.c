#include <errno.h>
#include <stdint.h>
#include <sys/types.h>

extern uint8_t _end;
extern uint8_t _estack;

static uint8_t *s_heap_end;

void *_sbrk(ptrdiff_t incr)
{
    if (s_heap_end == 0) {
        s_heap_end = &_end;
    }

    uint8_t *prev = s_heap_end;
    uint8_t *next = s_heap_end + incr;
    register uint8_t *stack_ptr asm("sp");

    if ((next > stack_ptr) || (next > &_estack)) {
        errno = ENOMEM;
        return (void *)-1;
    }

    s_heap_end = next;
    return prev;
}
