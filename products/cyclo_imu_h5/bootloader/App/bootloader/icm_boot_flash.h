#ifndef ICM_BOOT_FLASH_H_
#define ICM_BOOT_FLASH_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef ICM_FLASH_BASE
#define ICM_FLASH_BASE              0x08000000u
#endif
#ifndef ICM_FLASH_SIZE
#define ICM_FLASH_SIZE              (1024u * 1024u)
#endif
#ifndef ICM_BOOTLOADER_SIZE
#define ICM_BOOTLOADER_SIZE         (128u * 1024u)
#endif
#ifndef ICM_APP_BASE
#define ICM_APP_BASE                0x08020000u
#endif
#ifndef ICM_APP_MAX_SIZE
#define ICM_APP_MAX_SIZE            (384u * 1024u)
#endif
#define ICM_APP_END                 (ICM_APP_BASE + ICM_APP_MAX_SIZE)
#define ICM_FACTORY_DATA_BASE       0x080d6000u
#define ICM_FACTORY_DATA_SIZE       (16u * 1024u)
#define ICM_CAL_BACKUP_BASE         0x080da000u
#define ICM_CAL_BACKUP_SIZE         (16u * 1024u)
_Static_assert(ICM_APP_END <= ICM_FACTORY_DATA_BASE &&
               ICM_FACTORY_DATA_BASE + ICM_FACTORY_DATA_SIZE == ICM_CAL_BACKUP_BASE &&
               ICM_CAL_BACKUP_BASE + ICM_CAL_BACKUP_SIZE == 0x080de000u,
               "retained partitions must remain outside app and EEPROM");
#ifndef ICM_EEPROM_AREA0_BASE
#define ICM_EEPROM_AREA0_BASE       0x080e0000u
#endif
#ifndef ICM_EEPROM_AREA_SIZE
#define ICM_EEPROM_AREA_SIZE        (64u * 1024u)
#endif
#define ICM_EEPROM_AREA1_BASE       (ICM_EEPROM_AREA0_BASE + ICM_EEPROM_AREA_SIZE)
#define ICM_EEPROM_END              (ICM_EEPROM_AREA1_BASE + ICM_EEPROM_AREA_SIZE)
#ifndef ICM_FLASH_PROGRAM_UNIT
#define ICM_FLASH_PROGRAM_UNIT      16u
#endif
#ifndef ICM_FLASH_ERASE_UNIT
#define ICM_FLASH_ERASE_UNIT        0x2000u
#endif
#ifndef ICM_RAM_BASE
#define ICM_RAM_BASE                0x20000000u
#endif
#ifndef ICM_RAM_SIZE
#define ICM_RAM_SIZE                0x0003fff0u
#endif

bool icm_boot_flash_init(void);
bool icm_boot_erase(uint32_t address, uint32_t length, void *user);
bool icm_boot_program(uint32_t address, const void *data, uint32_t length, void *user);
bool icm_boot_read(uint32_t address, void *out, uint32_t length, void *user);
void icm_boot_invalidate_cache(uint32_t address, uint32_t length, void *user);
bool icm_boot_meta_get_u8(uint16_t key, uint8_t *out, void *user);
bool icm_boot_meta_put_u8(uint16_t key, uint8_t value, void *user);
bool icm_boot_meta_get_u32(uint16_t key, uint32_t *out, void *user);
bool icm_boot_meta_put_u32(uint16_t key, uint32_t value, void *user);

#ifdef __cplusplus
}
#endif

#endif
