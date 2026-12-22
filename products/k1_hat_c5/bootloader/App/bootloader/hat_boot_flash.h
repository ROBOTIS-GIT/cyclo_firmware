#ifndef HAT_BOOT_FLASH_H_
#define HAT_BOOT_FLASH_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef HAT_FLASH_BASE
#define HAT_FLASH_BASE              0x08000000u
#endif
#ifndef HAT_FLASH_SIZE
#define HAT_FLASH_SIZE              (256u * 1024u)
#endif
#ifndef HAT_BOOTLOADER_SIZE
#define HAT_BOOTLOADER_SIZE         (64u * 1024u)
#endif
#ifndef HAT_APP_BASE
#define HAT_APP_BASE                0x08020000u
#endif
#ifndef HAT_APP_MAX_SIZE
#define HAT_APP_MAX_SIZE            (128u * 1024u)
#endif
#define HAT_APP_END                 (HAT_APP_BASE + HAT_APP_MAX_SIZE)
#define HAT_FAULT_LOG_BASE          0x08010000u
#define HAT_FAULT_LOG_SIZE          (24u * 1024u)
#define HAT_FAULT_LOG_END           (HAT_FAULT_LOG_BASE + HAT_FAULT_LOG_SIZE)
#ifndef HAT_EEPROM_AREA0_BASE
#define HAT_EEPROM_AREA0_BASE       0x08018000u
#endif
#ifndef HAT_EEPROM_AREA_SIZE
#define HAT_EEPROM_AREA_SIZE        (16u * 1024u)
#endif
#define HAT_EEPROM_AREA1_BASE       (HAT_EEPROM_AREA0_BASE + HAT_EEPROM_AREA_SIZE)
#define HAT_EEPROM_END              (HAT_EEPROM_AREA1_BASE + HAT_EEPROM_AREA_SIZE)

_Static_assert(HAT_APP_BASE == 0x08020000u && HAT_APP_END == 0x08040000u,
               "C5 application must occupy Flash bank 2 only");
_Static_assert(HAT_FAULT_LOG_BASE >= 0x08010000u &&
                   HAT_FAULT_LOG_END <= 0x08018000u,
               "C5 fault log must remain in Flash bank 1");
_Static_assert(HAT_EEPROM_END == 0x08020000u,
               "C5 EEPROM must end at the Flash bank 1 boundary");
#ifndef HAT_FLASH_PROGRAM_UNIT
#define HAT_FLASH_PROGRAM_UNIT      16u
#endif
#ifndef HAT_FLASH_ERASE_UNIT
#define HAT_FLASH_ERASE_UNIT        0x2000u
#endif
#ifndef HAT_RAM_BASE
#define HAT_RAM_BASE                0x20000000u
#endif
#ifndef HAT_RAM_SIZE
#define HAT_RAM_SIZE                0x0000fff0u
#endif

bool hat_boot_flash_init(void);
bool hat_boot_erase(uint32_t address, uint32_t length, void *user);
bool hat_boot_program(uint32_t address, const void *data, uint32_t length, void *user);
bool hat_boot_read(uint32_t address, void *out, uint32_t length, void *user);
void hat_boot_invalidate_cache(uint32_t address, uint32_t length, void *user);
bool hat_boot_meta_get_u8(uint16_t key, uint8_t *out, void *user);
bool hat_boot_meta_put_u8(uint16_t key, uint8_t value, void *user);
bool hat_boot_meta_get_u32(uint16_t key, uint32_t *out, void *user);
bool hat_boot_meta_put_u32(uint16_t key, uint32_t value, void *user);

#ifdef __cplusplus
}
#endif

#endif
