#ifndef DYNAMIXEL_HUB_BOOT_FLASH_H_
#define DYNAMIXEL_HUB_BOOT_FLASH_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define K1_HAT_H5_BOOTLOADER_BOARD_ID "k1_hat_h5"
#define DYNAMIXEL_HUB_APP_BASE              0x08020000u
#define DYNAMIXEL_HUB_APP_MAX_SIZE          0x00060000u
#define DYNAMIXEL_HUB_APP_END               (DYNAMIXEL_HUB_APP_BASE + DYNAMIXEL_HUB_APP_MAX_SIZE)
#define DYNAMIXEL_HUB_FAULT_LOG_BASE        0x080da000u
#define DYNAMIXEL_HUB_FACTORY_DATA_BASE     0x080d6000u
#define DYNAMIXEL_HUB_FACTORY_DATA_SIZE     (16u * 1024u)
_Static_assert(DYNAMIXEL_HUB_APP_END <= DYNAMIXEL_HUB_FACTORY_DATA_BASE &&
               DYNAMIXEL_HUB_FACTORY_DATA_BASE + DYNAMIXEL_HUB_FACTORY_DATA_SIZE == DYNAMIXEL_HUB_FAULT_LOG_BASE,
               "factory data must not overlap app, EEPROM or fault log");
#define DYNAMIXEL_HUB_FAULT_LOG_SIZE        (24u * 1024u)
#define DYNAMIXEL_HUB_FAULT_LOG_END         (DYNAMIXEL_HUB_FAULT_LOG_BASE + DYNAMIXEL_HUB_FAULT_LOG_SIZE)
#define DYNAMIXEL_HUB_EEPROM_AREA0_BASE     0x080e0000u
#define DYNAMIXEL_HUB_EEPROM_AREA_SIZE      (64u * 1024u)
#define DYNAMIXEL_HUB_EEPROM_AREA1_BASE     (DYNAMIXEL_HUB_EEPROM_AREA0_BASE + DYNAMIXEL_HUB_EEPROM_AREA_SIZE)
#define DYNAMIXEL_HUB_FLASH_PROGRAM_UNIT    16u
#define DYNAMIXEL_HUB_FLASH_SECTOR_SIZE     0x2000u
#define DYNAMIXEL_HUB_FLASH_ERASE_UNIT      DYNAMIXEL_HUB_FLASH_SECTOR_SIZE
#define DYNAMIXEL_HUB_RAM_BASE              0x20000000u
#define DYNAMIXEL_HUB_RAM_SIZE              (640u * 1024u)

_Static_assert(DYNAMIXEL_HUB_APP_END == 0x08080000u,
               "H5 application must remain entirely in Flash bank 1");
_Static_assert(DYNAMIXEL_HUB_FAULT_LOG_BASE >= 0x08080000u,
               "H5 fault log must remain entirely in Flash bank 2");
_Static_assert(DYNAMIXEL_HUB_FAULT_LOG_END == DYNAMIXEL_HUB_EEPROM_AREA0_BASE,
               "H5 fault-log/EEPROM boundary mismatch");

bool dynamixel_hub_boot_flash_init(void);
bool dynamixel_hub_boot_erase(uint32_t address, uint32_t length, void *user);
bool dynamixel_hub_boot_program(uint32_t address, const void *data, uint32_t length, void *user);
bool dynamixel_hub_boot_read(uint32_t address, void *out, uint32_t length, void *user);
void dynamixel_hub_boot_invalidate_cache(uint32_t address, uint32_t length, void *user);
bool dynamixel_hub_boot_meta_get_u8(uint16_t key, uint8_t *out, void *user);
bool dynamixel_hub_boot_meta_put_u8(uint16_t key, uint8_t value, void *user);
bool dynamixel_hub_boot_meta_get_u32(uint16_t key, uint32_t *out, void *user);
bool dynamixel_hub_boot_meta_put_u32(uint16_t key, uint32_t value, void *user);

#ifdef __cplusplus
}
#endif

#endif
