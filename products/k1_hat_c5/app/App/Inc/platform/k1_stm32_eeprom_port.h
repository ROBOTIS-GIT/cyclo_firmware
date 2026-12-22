#ifndef K1_STM32_EEPROM_PORT_H
#define K1_STM32_EEPROM_PORT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  K1_FLASH_OWNER_NONE = 0,
  K1_FLASH_OWNER_EEPROM = 1,
  K1_FLASH_OWNER_FAULT_LOG = 2,
} k1_flash_owner_t;

bool k1_stm32_eeprom_port_init(void);
bool k1_stm32_flash_try_acquire(k1_flash_owner_t owner);
void k1_stm32_flash_release(k1_flash_owner_t owner);
void k1_stm32_flash_cache_invalidate(uintptr_t address, uint32_t length,
                                      void *user);

#endif
