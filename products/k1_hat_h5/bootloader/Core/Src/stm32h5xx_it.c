#include "main.h"
#include "stm32h5xx_it.h"

extern PCD_HandleTypeDef hpcd_USB_DRD_FS;

void NMI_Handler(void)
{
    HAL_RCC_NMI_IRQHandler();
    HAL_FLASHEx_ECCD_IRQHandler();
}

void HardFault_Handler(void)
{
    while (1) {
    }
}

void MemManage_Handler(void)
{
    while (1) {
    }
}

void BusFault_Handler(void)
{
    while (1) {
    }
}

void UsageFault_Handler(void)
{
    while (1) {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void USB_DRD_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_DRD_FS);
}
