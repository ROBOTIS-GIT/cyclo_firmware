#ifndef STM32C5_EEPROM_PORT_H_
#define STM32C5_EEPROM_PORT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t flash_base;
  uint32_t flash_size;
  uint32_t area0_base;
  uint32_t area_size;
  uint32_t flash_page_size;
  uint32_t flash_program_unit;
  uint32_t flash_timeout_ms;
  bool (*try_acquire_flash)(void *user);
  void (*release_flash)(void *user);
  void *flash_owner_user;
  void (*invalidate_cache)(uintptr_t address, uint32_t length, void *user);
  void *invalidate_cache_user;
} stm32c5_eeprom_port_config_t;

typedef struct {
  uint32_t recovered_double_ecc_count;
  uint32_t last_double_ecc_address;
} stm32c5_eeprom_port_diagnostics_t;

bool stm32c5_eeprom_port_init(const stm32c5_eeprom_port_config_t *config);
/* Called only from NMI_Handler. Returns true only for user-flash ECCD inside EEPROM. */
bool stm32c5_eeprom_port_handle_flash_ecc_nmi(void);
void stm32c5_eeprom_port_get_diagnostics(
    stm32c5_eeprom_port_diagnostics_t *diagnostics);

#ifdef __cplusplus
}
#endif

#endif
