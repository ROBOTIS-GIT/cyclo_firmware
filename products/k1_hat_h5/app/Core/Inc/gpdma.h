/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpdma.h
  * @brief   This file contains all the function prototypes for
  *          the gpdma.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __GPDMA_H__
#define __GPDMA_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_GPDMA1_Init(void);
void MX_GPDMA2_Init(void);

/* USER CODE BEGIN Prototypes */

/* Each channel has one status word and a write-one-to-clear flag register. */
static inline DMA_Channel_TypeDef *hat_dma_channel(const DMA_TypeDef *dma, uint32_t channel)
{
  return (DMA_Channel_TypeDef *)((uintptr_t)dma + LL_DMA_CH_OFFSET_TAB[channel]);
}

#define HAT_DMA_ERROR_STATUS (DMA_CSR_TOF | DMA_CSR_USEF | DMA_CSR_ULEF | DMA_CSR_DTEF)
#define HAT_DMA_CLEAR_ERRORS (DMA_CFCR_TOF | DMA_CFCR_USEF | DMA_CFCR_ULEF | DMA_CFCR_DTEF)


/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __GPDMA_H__ */
