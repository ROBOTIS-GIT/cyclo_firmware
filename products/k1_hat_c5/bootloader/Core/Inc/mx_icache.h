#ifndef MX_ICACHE_H_
#define MX_ICACHE_H_

#include "stm32_hal.h"

hal_icache_handle_t *mx_icache_init(void);
void mx_icache_deinit(void);
hal_icache_handle_t *mx_icache_gethandle(void);

#endif
