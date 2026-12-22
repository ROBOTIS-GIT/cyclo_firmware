#include "app/app.h"
#include "stm32c5_eeprom_port.h"
#include "stm32_hal.h"
#include "services/k1_fault_log_service.h"
#include "stm32c5xx_ll_flash.h"
#include "cyclo_image_identity.h"
#include "dxl/k1_dxl_ct.h"

CYCLO_IMAGE_IDENTITY(K1_HAT_IMAGE_ID, 0x08020000u, 128u * 1024u, K1_FIRMWARE_VERSION, K1_MODEL_NUMBER);

void NMI_Handler(void)
{
  if (k1_fault_log_handle_ecc_nmi()) {
    return;
  }
  if (stm32c5_eeprom_port_handle_flash_ecc_nmi()) {
    return;
  }

  /* Continuing after an unknown NMI or a code-flash ECC fault is unsafe. */
  k1_fault_log_capture_nmi(LL_FLASH_GetECCDAddressOffset(FLASH));
}

__attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile(
      "tst lr, #4\n"
      "ite eq\n"
      "mrseq r0, msp\n"
      "mrsne r0, psp\n"
      "mov r1, lr\n"
      "movs r2, #0\n"
      "msr msplim, r2\n"
      "ldr r2, =__fault_stack_top\n"
      "msr msp, r2\n"
      "ldr r2, =__fault_stack_bottom\n"
      "msr msplim, r2\n"
      "isb\n"
      "b k1_fault_log_capture_hardfault\n");
}

int main(void)
{
  if (HAL_Init() != HAL_OK)
  {
    k1_fault_log_capture_error_handler(1u);
  }

  app_init();

  while (1)
  {
    app_run();
  }
}
