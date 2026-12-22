/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dcache.c
  * @brief   This file provides code for the configuration
  *          of the DCACHE instances.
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
#include "dcache.h"

#include <stdbool.h>

/* USER CODE BEGIN 0 */

#define DYNAMIXEL_HUB_DCACHE_LINE_SIZE 32u
#define DYNAMIXEL_HUB_DCACHE_WAIT_LIMIT 1000000u

volatile uint32_t g_dynamixel_hub_dcache_timeout_count;

static bool dcache_wait_ready(void)
{
  uint32_t remaining = DYNAMIXEL_HUB_DCACHE_WAIT_LIMIT;

  while (LL_DCACHE_IsActiveFlag_BUSYCMD(DCACHE1)) {
    if (remaining-- == 0u) {
      g_dynamixel_hub_dcache_timeout_count++;
      return false;
    }
  }
  return true;
}

static void dcache_reset_after_timeout(void)
{
  __DSB();
  __ISB();
  NVIC_SystemReset();
  for (;;) {
    __NOP();
  }
}

/* USER CODE END 0 */

/* DCACHE1 init function */
void MX_DCACHE1_Init(void)
{

  /* USER CODE BEGIN DCACHE1_Init 0 */

  /* USER CODE END DCACHE1_Init 0 */

  /* Peripheral clock enable */
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DCACHE1);

  /* USER CODE BEGIN DCACHE1_Init 1 */

  /* USER CODE END DCACHE1_Init 1 */
  LL_DCACHE_SetReadBurstType(DCACHE1, LL_DCACHE_READ_BURST_WRAP);
  LL_DCACHE_Enable(DCACHE1);
  /* USER CODE BEGIN DCACHE1_Init 2 */

  /* USER CODE END DCACHE1_Init 2 */

}

/* USER CODE BEGIN 1 */

void DYNAMIXEL_HUB_DCache_OpRangeOrReset(uint32_t command,
                                         const void *base,
                                         uint32_t length)
{
  uint32_t start;
  uint32_t end;

  if (length == 0u) {
    return;
  }

  /* STM32H562, AN5872: the system bus bypasses DCACHE1 for internal SRAM.
   * Order DMA ownership transfers even when no cache command is needed. */
  const uintptr_t addr = (uintptr_t)base;
  const uintptr_t sram_end = SRAM3_BASE_NS + SRAM3_SIZE;
  if (addr >= SRAM1_BASE_NS && addr < sram_end && length <= sram_end - addr) {
    __DSB();
    return;
  }

  if (LL_DCACHE_IsEnabled(DCACHE1) == 0u) {
    return;
  }

  start = (uint32_t)(uintptr_t)base & ~(DYNAMIXEL_HUB_DCACHE_LINE_SIZE - 1u);
  end = ((uint32_t)(uintptr_t)base + length + DYNAMIXEL_HUB_DCACHE_LINE_SIZE - 1u) &
        ~(DYNAMIXEL_HUB_DCACHE_LINE_SIZE - 1u);
  if ((end <= start) || !dcache_wait_ready()) {
    dcache_reset_after_timeout();
  }

  LL_DCACHE_SetStartAddress(DCACHE1, start);
  LL_DCACHE_SetEndAddress(DCACHE1, end - 1u);
  LL_DCACHE_SetCommand(DCACHE1, command);
  LL_DCACHE_StartCommand(DCACHE1);
  if (!dcache_wait_ready()) {
    dcache_reset_after_timeout();
  }
  __DSB();
}

/* USER CODE END 1 */
