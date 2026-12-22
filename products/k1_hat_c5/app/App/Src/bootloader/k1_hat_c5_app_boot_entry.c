#include "bootloader/k1_hat_c5_app_boot_entry.h"

#include "bootloader_entry.h"
#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_pwr.h"

#define K1_HAT_C5_BOOT_BKP_MAGIC 0x4b31424cu
#define K1_HAT_C5_BOOT_BKP_COMMAND BL_ENTRY_REQUEST_COMMAND_BOOTLOADER

static void k1_hat_c5_boot_bkp_enable(void)
{
  LL_APB3_GRP1_EnableClock(LL_APB3_GRP1_PERIPH_RTCAPB);
  LL_PWR_DisableRTCDomainWriteProtection();
}

static void k1_hat_c5_boot_bkp_write(uint32_t command)
{
  k1_hat_c5_boot_bkp_enable();
  TAMP->BKP1R = command;
  TAMP->BKP3R = ~command;
  TAMP->BKP0R = K1_HAT_C5_BOOT_BKP_MAGIC;
  TAMP->BKP2R = ~K1_HAT_C5_BOOT_BKP_MAGIC;
}

void k1_hat_c5_arm_bootloader_return(void)
{
  k1_hat_c5_boot_bkp_write(K1_HAT_C5_BOOT_BKP_COMMAND);
  bl_entry_request_write(BL_ENTRY_REQUEST_ADDR_C5,
                         BL_ENTRY_REQUEST_COMMAND_BOOTLOADER);
  __DSB();
  __ISB();
}

void k1_hat_c5_request_bootloader_and_reset(void)
{
  k1_hat_c5_arm_bootloader_return();
  NVIC_SystemReset();
}
