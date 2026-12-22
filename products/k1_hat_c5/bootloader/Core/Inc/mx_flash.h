#ifndef MX_FLASH_H_
#define MX_FLASH_H_

#include "mx_def.h"
#include "stm32_hal.h"

hal_flash_handle_t *mx_flash_init(void);
void mx_flash_deinit(void);
hal_flash_handle_t *mx_flash_gethandle(void);
system_status_t FLASH_NMI_IRQHandler(void);

#endif
