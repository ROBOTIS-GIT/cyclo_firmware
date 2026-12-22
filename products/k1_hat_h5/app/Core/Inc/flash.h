/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    flash.h
  * @brief   This file contains all the function prototypes for
  *          the flash.c file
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
#ifndef __flash_H__
#define __flash_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */
#define FLASH_FLAG_CLEAR()	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS)
/* USER CODE END Private defines */

void MX_FLASH_Init(void);

/* USER CODE BEGIN Prototypes */
typedef union {
        u8 pucByte[16];
        u16 pusWord[8];
        u32 puiDword[4];
        u64 pulQword[2];
} U_FLASH_DATA;

typedef enum {
        FLASH_OWNER_NONE = 0,
        FLASH_OWNER_EEPROM = 1,
        FLASH_OWNER_FAULT_LOG = 2,
} FLASH_Owner;

extern u8 FLASH_TryAcquire(FLASH_Owner owner);
extern void FLASH_Release(FLASH_Owner owner);

extern u8 ucFlash_WriteHWord(u32 addr, U_FLASH_DATA data);
extern u8 ucFlash_Erase(u32 sector);
extern u8 FLASH_EraseSectors(u32 StartSector, u32 SectorCnt);
extern u32 uiFlash_GetBank(u32 addr);
extern u32 uiFlash_GetPage(u32 addr);

__STATIC_FORCEINLINE u8 ucFlash_ReadByte(u32 addr)
{
        return *(u8 *)(addr);
}

__STATIC_FORCEINLINE u16 usFlash_ReadWord(u32 addr)
{
        return *(u16 *)(addr);
}

__STATIC_FORCEINLINE u32 uiFlash_ReadLong(u32 addr)
{
        return *(u32 *)(addr);
}

__STATIC_FORCEINLINE u64 udlFlash_ReadDLong(u32 addr)
{
        return *(u64 *)(addr);
}
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __flash_H__ */
