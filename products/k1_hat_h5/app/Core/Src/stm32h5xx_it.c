/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h5xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h5xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bridge_engine.h"
#include "net_app.h"
#include "h5_fault_log.h"
#include "retained_h562.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern LL_DMA_LinkNodeTypeDef Node_GPDMA2_Channel4;
extern LL_DMA_LinkNodeTypeDef Node_GPDMA2_Channel0;
extern LL_DMA_LinkNodeTypeDef Node_GPDMA1_Channel2;
extern LL_DMA_LinkNodeTypeDef Node_GPDMA1_Channel4;
extern LL_DMA_LinkNodeTypeDef Node_GPDMA2_Channel2;
extern PCD_HandleTypeDef hpcd_USB_DRD_FS;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  const uint32_t rcc_cifr = RCC->CIFR;
  const uint32_t flash_eccdetr = FLASH->ECCDETR;
  const uint32_t flash_eccdr = FLASH->ECCDR;
  if (retained_h562_ecc_nmi(rcc_cifr, flash_eccdetr)) return;

  if (H5_FaultLog_HandleEccNmi(rcc_cifr, flash_eccdetr)) {
    return;
  }

  HAL_RCC_NMI_IRQHandler();
  HAL_FLASHEx_ECCD_IRQHandler();
  H5_FaultLog_CaptureNmi(rcc_cifr, flash_eccdetr, flash_eccdr);

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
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
      "b H5_FaultLog_CaptureHardFault\n");
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  H5_FaultLog_CaptureErrorHandler(4u);
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  H5_FaultLog_CaptureErrorHandler(5u);
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  H5_FaultLog_CaptureErrorHandler(6u);
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */
  net_app_1ms_tick();
  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32H5xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h5xx.s).                    */
/******************************************************************************/

void FLASH_IRQHandler(void)
{
  HAL_FLASH_IRQHandler();
}

/**
  * @brief This function handles EXTI Line15 interrupt.
  */
void EXTI15_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI15_IRQn 0 */

  /* USER CODE END EXTI15_IRQn 0 */
  if (LL_EXTI_IsActiveFallingFlag_0_31(LL_EXTI_LINE_15) != RESET)
  {
    LL_EXTI_ClearFallingFlag_0_31(LL_EXTI_LINE_15);
    /* USER CODE BEGIN LL_EXTI_LINE_15_FALLING */

    /* USER CODE END LL_EXTI_LINE_15_FALLING */
  }
  /* USER CODE BEGIN EXTI15_IRQn 1 */

  /* USER CODE END EXTI15_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 2 global interrupt.
  */
void GPDMA1_Channel2_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel2_IRQn 0 */
  bridge_engine_rx_dma_irq(0U);
  /* USER CODE END GPDMA1_Channel2_IRQn 0 */
  /* USER CODE BEGIN GPDMA1_Channel2_IRQn 1 */

  /* USER CODE END GPDMA1_Channel2_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 3 global interrupt.
  */
void GPDMA1_Channel3_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel3_IRQn 0 */

  /* USER CODE END GPDMA1_Channel3_IRQn 0 */
  /* USER CODE BEGIN GPDMA1_Channel3_IRQn 1 */

  /* USER CODE END GPDMA1_Channel3_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 4 global interrupt.
  */
void GPDMA1_Channel4_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel4_IRQn 0 */
  bridge_engine_rx_dma_irq(1U);
  /* USER CODE END GPDMA1_Channel4_IRQn 0 */
  /* USER CODE BEGIN GPDMA1_Channel4_IRQn 1 */

  /* USER CODE END GPDMA1_Channel4_IRQn 1 */
}

/**
  * @brief This function handles GPDMA1 Channel 5 global interrupt.
  */
void GPDMA1_Channel5_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA1_Channel5_IRQn 0 */

  /* USER CODE END GPDMA1_Channel5_IRQn 0 */
  /* USER CODE BEGIN GPDMA1_Channel5_IRQn 1 */

  /* USER CODE END GPDMA1_Channel5_IRQn 1 */
}

/**
  * @brief This function handles USB FS global interrupt.
  */
void USB_DRD_FS_IRQHandler(void)
{
  /* USER CODE BEGIN USB_DRD_FS_IRQn 0 */

  /* USER CODE END USB_DRD_FS_IRQn 0 */
  HAL_PCD_IRQHandler(&hpcd_USB_DRD_FS);
  /* USER CODE BEGIN USB_DRD_FS_IRQn 1 */

  /* USER CODE END USB_DRD_FS_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 0 global interrupt.
  */
void GPDMA2_Channel0_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel0_IRQn 0 */
  bridge_engine_rx_dma_irq(3U);
  /* USER CODE END GPDMA2_Channel0_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel0_IRQn 1 */

  /* USER CODE END GPDMA2_Channel0_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 1 global interrupt.
  */
void GPDMA2_Channel1_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel1_IRQn 0 */

  /* USER CODE END GPDMA2_Channel1_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel1_IRQn 1 */

  /* USER CODE END GPDMA2_Channel1_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 2 global interrupt.
  */
void GPDMA2_Channel2_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel2_IRQn 0 */
  bridge_engine_rx_dma_irq(4U);
  /* USER CODE END GPDMA2_Channel2_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel2_IRQn 1 */

  /* USER CODE END GPDMA2_Channel2_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 3 global interrupt.
  */
void GPDMA2_Channel3_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel3_IRQn 0 */

  /* USER CODE END GPDMA2_Channel3_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel3_IRQn 1 */

  /* USER CODE END GPDMA2_Channel3_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 4 global interrupt.
  */
void GPDMA2_Channel4_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel4_IRQn 0 */
  bridge_engine_rx_dma_irq(2U);
  /* USER CODE END GPDMA2_Channel4_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel4_IRQn 1 */

  /* USER CODE END GPDMA2_Channel4_IRQn 1 */
}

/**
  * @brief This function handles GPDMA2 Channel 5 global interrupt.
  */
void GPDMA2_Channel5_IRQHandler(void)
{
  /* USER CODE BEGIN GPDMA2_Channel5_IRQn 0 */

  /* USER CODE END GPDMA2_Channel5_IRQn 0 */
  /* USER CODE BEGIN GPDMA2_Channel5_IRQn 1 */

  /* USER CODE END GPDMA2_Channel5_IRQn 1 */
}

/* USER CODE BEGIN 1 */

void GPDMA1_Channel1_IRQHandler(void)
{
  bridge_engine_rx_dma_irq(5U);
}

/* USER CODE END 1 */
