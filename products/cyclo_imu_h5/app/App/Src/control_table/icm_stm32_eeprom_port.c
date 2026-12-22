#include "icm_stm32_eeprom_port.h"
#include "icm_boot_flash.h"
#include "retained_h562.h"
bool ICM_STM32_EEPROM_Port_Init(void) { return icm_boot_flash_init(); }
retained_store_t ICM_Retained_Backup_Store(void) { return retained_h562_cal_store(); }
