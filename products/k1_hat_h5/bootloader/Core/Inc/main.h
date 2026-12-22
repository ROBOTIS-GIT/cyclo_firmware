#ifndef DYNAMIXEL_HUB_BOOT_MAIN_H_
#define DYNAMIXEL_HUB_BOOT_MAIN_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h5xx_hal.h"
#include "stm32h5xx_ll_bus.h"
#include "stm32h5xx_ll_cortex.h"
#include "stm32h5xx_ll_gpio.h"
#include "stm32h5xx_ll_icache.h"
#include "stm32h5xx_ll_pwr.h"
#include "stm32h5xx_ll_rcc.h"
#include "stm32h5xx_ll_system.h"
#include "stm32h5xx_ll_utils.h"

#define USB_DISCON_Pin LL_GPIO_PIN_0
#define USB_DISCON_GPIO_Port GPIOB

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif
