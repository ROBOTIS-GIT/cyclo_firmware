#ifndef STM32_EEPROM_COMMON_KEYS_H_
#define STM32_EEPROM_COMMON_KEYS_H_

#define STM32_EEP_NS_COMMON                0x0001u
#define STM32_EEP_NS_BOOT                  0x0002u

#define STM32_EEP_KEY_DXL_ID               0x0001u
#define STM32_EEP_KEY_DXL_BAUD_RATE        0x0002u
#define STM32_EEP_KEY_RETURN_DELAY         0x0003u
#define STM32_EEP_KEY_STATUS_RETURN_LEVEL  0x0004u

/*
 * Transactional DYNAMIXEL settings storage.
 *
 * These keys are owned by stm32_eep_dxl_settings_*().  Applications must not
 * write them directly.  The legacy scalar keys above intentionally remain
 * allocated so existing products can migrate without losing configuration.
 */
#define STM32_EEP_KEY_DXL_SETTINGS_SLOT_A    0x0010u
#define STM32_EEP_KEY_DXL_SETTINGS_COMMIT_A  0x0011u
#define STM32_EEP_KEY_DXL_SETTINGS_SLOT_B    0x0012u
#define STM32_EEP_KEY_DXL_SETTINGS_COMMIT_B  0x0013u

#define STM32_EEP_BOOT_APP_VALID           0x0001u
#define STM32_EEP_BOOT_APP_BASE            0x0002u
#define STM32_EEP_BOOT_APP_SIZE            0x0003u
#define STM32_EEP_BOOT_APP_CRC32           0x0004u
#define STM32_EEP_BOOT_APP_VERSION         0x0005u
#define STM32_EEP_BOOT_LAST_UPDATE_RESULT  0x0006u

#endif
