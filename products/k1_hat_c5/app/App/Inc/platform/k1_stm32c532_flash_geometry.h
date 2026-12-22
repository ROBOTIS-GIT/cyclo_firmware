#ifndef K1_STM32C532_FLASH_GEOMETRY_H
#define K1_STM32C532_FLASH_GEOMETRY_H

#include "stm32c532xx.h"

/*
 * STM32C532CC is a fixed 256 KiB target.  The device-info Flash-size word is
 * not accessible in every product security state, so the Flash HAL must not
 * probe it while executing erase/program operations.
 */
#if FLASH_SIZE_MAX != (256u * 1024u)
#error "Unexpected STM32C532 maximum Flash geometry"
#endif

#undef FLASH_SIZE
#define FLASH_SIZE FLASH_SIZE_MAX

#endif
