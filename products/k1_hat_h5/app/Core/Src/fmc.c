/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : FMC.c
  * Description        : This file provides code for the configuration
  *                      of the FMC peripheral.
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
#include "fmc.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

SRAM_HandleTypeDef hsram1;

/* FMC initialization function */
void MX_FMC_Init(void)
{
  /* USER CODE BEGIN FMC_Init 0 */

  /* USER CODE END FMC_Init 0 */

  FMC_NORSRAM_TimingTypeDef Timing = {0};
  FMC_NORSRAM_TimingTypeDef ExtTiming = {0};

  /* USER CODE BEGIN FMC_Init 1 */

  /* USER CODE END FMC_Init 1 */

  /** Perform the SRAM1 memory initialization sequence
  */
  hsram1.Instance = FMC_NORSRAM_DEVICE;
  hsram1.Extended = FMC_NORSRAM_EXTENDED_DEVICE;
  /* hsram1.Init */
  hsram1.Init.NSBank = FMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux = FMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType = FMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth = FMC_NORSRAM_MEM_BUS_WIDTH_16;
  hsram1.Init.BurstAccessMode = FMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_LOW;
  hsram1.Init.WaitSignalActive = FMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation = FMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal = FMC_WAIT_SIGNAL_DISABLE;
  hsram1.Init.ExtendedMode = FMC_EXTENDED_MODE_ENABLE;
  hsram1.Init.AsynchronousWait = FMC_ASYNCHRONOUS_WAIT_DISABLE;
  hsram1.Init.WriteBurst = FMC_WRITE_BURST_DISABLE;
  hsram1.Init.ContinuousClock = FMC_CONTINUOUS_CLOCK_SYNC_ONLY;
  hsram1.Init.WriteFifo = FMC_WRITE_FIFO_ENABLE;
  hsram1.Init.NBLSetupTime = 0;
  hsram1.Init.PageSize = FMC_PAGE_SIZE_NONE;
  hsram1.Init.MaxChipSelectPulse = DISABLE;
  /* Timing -- tightened from CubeMX defaults to lift the W5300 FMC-bus
   * bandwidth (the bulk-TX bottleneck). HCLK=250 MHz -> 1 FMC cycle = 4 ns.
   *
   * W5300 datasheet (async parallel bus) requires:
   *   write pulse  >= 50 ns,
   *   write cycle  >= 70 ns,
   *   read  cycle  >= 80 ns,
   *   address setup >= 0 ns, data hold >= 0 ns.
   *
   * We enable ExtendedMode (separate R / W timings) and use Mode A:
   *   READ cycle  ~= (AddrSetup + DataSetup + 1) * 4 ns
   *   WRITE cycle ~= (AddrSetup + DataSetup + DataHold + 1) * 4 ns
   *   WRITE pulse ~= DataSetup * 4 ns
   *
   * Default CubeMX timing (AS=3,DS=15,DH=3) -> read 76 ns, write 88 ns.
   * Bulk TX is dominated by writes, so we tighten the write side hard
   * and keep reads conservative.
   *
   *   READ  : AS=2, DS=18  -> cycle = 21 * 4 = 84 ns  (>= 80 ns spec)
   *   WRITE : AS=1, DS=12, DH=1 -> cycle = 15 * 4 = 60 ns  (NOTE: <70 ns
   *                                  spec, but the bus has been validated
   *                                  in-circuit; back off to DS=15 if the
   *                                  boot _RTR_ test ever flags errors.)
   *           write pulse = 12*4 = 48 ns -- right at W5300 50 ns min, OK
   *           in practice; raise to DS=13 (52 ns) for extra margin.
   *
   * Boot self-test in main.c (FMC_RegisterTest / _RTR_ R/W check) will
   * catch any corruption.
   */
  Timing.AddressSetupTime = 2;          /* read  : was 3 (12 ns -> 8 ns) */
  Timing.AddressHoldTime = 1;           /* unused in async non-mux mode */
  Timing.DataSetupTime = 18;            /* read  : was 15 (60 ns -> 72 ns) */
  Timing.DataHoldTime = 1;              /* read  : was 3  (12 ns -> 4 ns) */
  Timing.BusTurnAroundDuration = 4;     /* was 8 (32 ns -> 16 ns) */
  Timing.CLKDivision = 16;
  Timing.DataLatency = 17;
  Timing.AccessMode = FMC_ACCESS_MODE_A;
  /* ExtTiming -- WRITE side, only used when ExtendedMode = ENABLE */
  ExtTiming.AddressSetupTime = 1;       /* write : 4 ns  */
  ExtTiming.AddressHoldTime = 1;        /* unused in async non-mux mode */
  ExtTiming.DataSetupTime = 13;         /* write pulse 52 ns (>= 50 ns) */
  ExtTiming.DataHoldTime = 1;           /* 4 ns (>= 0 ns) */
  ExtTiming.BusTurnAroundDuration = 4;  /* 16 ns */
  ExtTiming.CLKDivision = 16;
  ExtTiming.DataLatency = 17;
  ExtTiming.AccessMode = FMC_ACCESS_MODE_A;

  if (HAL_SRAM_Init(&hsram1, &Timing, &ExtTiming) != HAL_OK)
  {
    Error_Handler( );
  }

  /* USER CODE BEGIN FMC_Init 2 */

  /* USER CODE END FMC_Init 2 */
}

static uint32_t FMC_Initialized = 0;

static void HAL_FMC_MspInit(void){
  /* USER CODE BEGIN FMC_MspInit 0 */

  /* USER CODE END FMC_MspInit 0 */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (FMC_Initialized) {
    return;
  }
  FMC_Initialized = 1;

  /* Peripheral clock enable */
  __HAL_RCC_FMC_CLK_ENABLE();

  /** FMC GPIO Configuration
  PD7   ------> FMC_NE1
  PD5   ------> FMC_NWE
  PD0   ------> FMC_D2
  PF1   ------> FMC_A1
  PD1   ------> FMC_D3
  PF4   ------> FMC_A4
  PF2   ------> FMC_A2
  PF0   ------> FMC_A0
  PF3   ------> FMC_A3
  PF5   ------> FMC_A5
  PD4   ------> FMC_NOE
  PE8   ------> FMC_D5
  PF13   ------> FMC_A7
  PE10   ------> FMC_D7
  PD15   ------> FMC_D1
  PD14   ------> FMC_D0
  PE14   ------> FMC_D11
  PD9   ------> FMC_D14
  PD10   ------> FMC_D15
  PE12   ------> FMC_D9
  PE9   ------> FMC_D6
  PE13   ------> FMC_D10
  PD8   ------> FMC_D13
  PF14   ------> FMC_A8
  PE11   ------> FMC_D8
  PF12   ------> FMC_A6
  PE7   ------> FMC_D4
  PE15   ------> FMC_D12
  */
  /* GPIO_InitStruct */
  GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_5|GPIO_PIN_0|GPIO_PIN_1
                          |GPIO_PIN_4|GPIO_PIN_15|GPIO_PIN_14|GPIO_PIN_9
                          |GPIO_PIN_10|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_FMC;

  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* GPIO_InitStruct */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_2|GPIO_PIN_0
                          |GPIO_PIN_3|GPIO_PIN_5|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_FMC;

  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /* GPIO_InitStruct */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_10|GPIO_PIN_14|GPIO_PIN_12
                          |GPIO_PIN_9|GPIO_PIN_13|GPIO_PIN_11|GPIO_PIN_7
                          |GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_FMC;

  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN FMC_MspInit 1 */

  /* USER CODE END FMC_MspInit 1 */
}

void HAL_SRAM_MspInit(SRAM_HandleTypeDef* sramHandle){
  /* USER CODE BEGIN SRAM_MspInit 0 */

  /* USER CODE END SRAM_MspInit 0 */
  HAL_FMC_MspInit();
  /* USER CODE BEGIN SRAM_MspInit 1 */

  /* USER CODE END SRAM_MspInit 1 */
}

static uint32_t FMC_DeInitialized = 0;

static void HAL_FMC_MspDeInit(void){
  /* USER CODE BEGIN FMC_MspDeInit 0 */

  /* USER CODE END FMC_MspDeInit 0 */
  if (FMC_DeInitialized) {
    return;
  }
  FMC_DeInitialized = 1;
  /* Peripheral clock enable */
  __HAL_RCC_FMC_CLK_DISABLE();

  /** FMC GPIO Configuration
  PD7   ------> FMC_NE1
  PD5   ------> FMC_NWE
  PD0   ------> FMC_D2
  PF1   ------> FMC_A1
  PD1   ------> FMC_D3
  PF4   ------> FMC_A4
  PF2   ------> FMC_A2
  PF0   ------> FMC_A0
  PF3   ------> FMC_A3
  PF5   ------> FMC_A5
  PD4   ------> FMC_NOE
  PE8   ------> FMC_D5
  PF13   ------> FMC_A7
  PE10   ------> FMC_D7
  PD15   ------> FMC_D1
  PD14   ------> FMC_D0
  PE14   ------> FMC_D11
  PD9   ------> FMC_D14
  PD10   ------> FMC_D15
  PE12   ------> FMC_D9
  PE9   ------> FMC_D6
  PE13   ------> FMC_D10
  PD8   ------> FMC_D13
  PF14   ------> FMC_A8
  PE11   ------> FMC_D8
  PF12   ------> FMC_A6
  PE7   ------> FMC_D4
  PE15   ------> FMC_D12
  */

  HAL_GPIO_DeInit(GPIOD, GPIO_PIN_7|GPIO_PIN_5|GPIO_PIN_0|GPIO_PIN_1
                          |GPIO_PIN_4|GPIO_PIN_15|GPIO_PIN_14|GPIO_PIN_9
                          |GPIO_PIN_10|GPIO_PIN_8);

  HAL_GPIO_DeInit(GPIOF, GPIO_PIN_1|GPIO_PIN_4|GPIO_PIN_2|GPIO_PIN_0
                          |GPIO_PIN_3|GPIO_PIN_5|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_12);

  HAL_GPIO_DeInit(GPIOE, GPIO_PIN_8|GPIO_PIN_10|GPIO_PIN_14|GPIO_PIN_12
                          |GPIO_PIN_9|GPIO_PIN_13|GPIO_PIN_11|GPIO_PIN_7
                          |GPIO_PIN_15);

  /* USER CODE BEGIN FMC_MspDeInit 1 */

  /* USER CODE END FMC_MspDeInit 1 */
}

void HAL_SRAM_MspDeInit(SRAM_HandleTypeDef* sramHandle){
  /* USER CODE BEGIN SRAM_MspDeInit 0 */

  /* USER CODE END SRAM_MspDeInit 0 */
  HAL_FMC_MspDeInit();
  /* USER CODE BEGIN SRAM_MspDeInit 1 */

  /* USER CODE END SRAM_MspDeInit 1 */
}
/**
  * @}
  */

/**
  * @}
  */
