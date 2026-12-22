/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    flash.c
  * @brief   This file provides code for the configuration
  *          of the flash instances.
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
#include "flash.h"
#include "dcache.h"

/* USER CODE BEGIN 0 */
FLASH_EraseInitTypeDef g_tFlashErease;

/* STM32H562AGIx has 1 MiB of dual-bank Flash. Do not use the CMSIS
 * FLASH_SIZE macro for erase geometry: its factory-size register is not
 * readable from every security/debug context and silently falls back to the
 * family maximum of 2 MiB. That fallback maps the fault journal into the
 * wrong bank and can erase EEPROM records. */
#define H5_FLASH_TOTAL_SIZE_BYTES (1024u * 1024u)
#define H5_FLASH_BANK_SIZE_BYTES  (H5_FLASH_TOTAL_SIZE_BYTES / 2u)
#define H5_FLASH_SECTORS_PER_BANK \
        (H5_FLASH_BANK_SIZE_BYTES / FLASH_SECTOR_SIZE)
#define H5_FLASH_TOTAL_SECTORS \
        (H5_FLASH_TOTAL_SIZE_BYTES / FLASH_SECTOR_SIZE)

_Static_assert(H5_FLASH_TOTAL_SIZE_BYTES == 0x100000u,
        "STM32H562AGIx Flash geometry mismatch");
_Static_assert(H5_FLASH_BANK_SIZE_BYTES == 0x80000u,
        "STM32H562AGIx bank geometry mismatch");
_Static_assert(H5_FLASH_SECTORS_PER_BANK == 64u,
        "STM32H562AGIx sector geometry mismatch");

static void flash_dcache_op_range(uint32_t cmd, const void *base, uint32_t len)
{
        DYNAMIXEL_HUB_DCache_OpRangeOrReset(cmd, base, len);
}

static void flash_clean_program_source(const void *base, uint32_t len)
{
        flash_dcache_op_range(LL_DCACHE_COMMAND_CLEAN_BY_ADDR, base, len);
}

static void flash_invalidate_programmed_range(uint32_t addr, uint32_t len)
{
        flash_dcache_op_range(LL_DCACHE_COMMAND_INVALIDATE_BY_ADDR,
                               (const void *)(uintptr_t)addr,
                               len);
        if (LL_ICACHE_IsEnabled() != 0u) {
                LL_ICACHE_Invalidate();
        }
}
/* USER CODE END 0 */

/* FLASH init function */
void MX_FLASH_Init(void)
{

  /* USER CODE BEGIN FLASH_Init 0 */

  /* USER CODE END FLASH_Init 0 */

  /* USER CODE BEGIN FLASH_Init 1 */

  /* USER CODE END FLASH_Init 1 */
  if (HAL_FLASH_Unlock() != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FLASH_Lock() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FLASH_Init 2 */
  HAL_FLASHEx_EnableEccCorrectionInterrupt();
  /* USER CODE END FLASH_Init 2 */

}

/* USER CODE BEGIN 1 */
static volatile u8 s_flash_owner;

u8 FLASH_TryAcquire(FLASH_Owner owner)
{
        if ((owner == FLASH_OWNER_NONE) || (s_flash_owner != FLASH_OWNER_NONE)) {
                return 0u;
        }
        s_flash_owner = (u8)owner;
        return 1u;
}

void FLASH_Release(FLASH_Owner owner)
{
        if (s_flash_owner == (u8)owner) {
                s_flash_owner = FLASH_OWNER_NONE;
        }
}

u8 ucFlash_WriteHWord(u32 addr, U_FLASH_DATA data)
{
        HAL_StatusTypeDef ret;
        uint32_t icache_was_enabled = LL_ICACHE_IsEnabled();

        if (FLASH_TryAcquire(FLASH_OWNER_EEPROM) == 0u) {
                return 0u;
        }

        flash_clean_program_source(data.pucByte, sizeof(data.pucByte));
        if (icache_was_enabled != 0u) {
                LL_ICACHE_Disable();
        }
        if (HAL_FLASH_Unlock() != HAL_OK) {
                if (icache_was_enabled != 0u) {
                        LL_ICACHE_Enable();
                }
                FLASH_Release(FLASH_OWNER_EEPROM);
                return 0u;
        }
        FLASH_FLAG_CLEAR();
        ret = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, addr, (u32)data.pucByte);
        HAL_FLASH_Lock();
        if (icache_was_enabled != 0u) {
                LL_ICACHE_Enable();
        }
        if (HAL_OK == ret) {
                flash_invalidate_programmed_range(addr, sizeof(data.pucByte));
        }
        FLASH_Release(FLASH_OWNER_EEPROM);

        if(HAL_OK == ret)	return 1;
        else				return 0;
}

u8 ucFlash_Erase(u32 sector)
{
        return FLASH_EraseSectors(sector, 1u);
}

u8 FLASH_EraseSectors(u32 StartSector, u32 SectorCnt)
{
        HAL_StatusTypeDef ret = HAL_OK;
        u32 err;
        u32 current_sector = StartSector;
        u32 remaining = SectorCnt;
        const uint32_t icache_was_enabled = LL_ICACHE_IsEnabled();

        if ((SectorCnt == 0u) ||
            (StartSector >= H5_FLASH_TOTAL_SECTORS) ||
            (SectorCnt > (H5_FLASH_TOTAL_SECTORS - StartSector))) {
                return 0u;
        }
        if (FLASH_TryAcquire(FLASH_OWNER_EEPROM) == 0u) {
                return 0u;
        }

        if (icache_was_enabled != 0u) {
                LL_ICACHE_Disable();
        }

        if (HAL_FLASH_Unlock() != HAL_OK) {
                if (icache_was_enabled != 0u) {
                        LL_ICACHE_Enable();
                }
                FLASH_Release(FLASH_OWNER_EEPROM);
                return 0u;
        }

        while ((remaining != 0u) && (ret == HAL_OK)) {
                const u32 bank_index = current_sector / H5_FLASH_SECTORS_PER_BANK;
                const u32 bank_sector = current_sector % H5_FLASH_SECTORS_PER_BANK;
                const u32 available = H5_FLASH_SECTORS_PER_BANK - bank_sector;
                const u32 chunk = remaining < available ? remaining : available;

                if (bank_index > 1u) {
                        ret = HAL_ERROR;
                        break;
                }
                g_tFlashErease.Banks = bank_index == 0u ? FLASH_BANK_1 : FLASH_BANK_2;
                g_tFlashErease.NbSectors = chunk;
                g_tFlashErease.Sector = bank_sector;
                g_tFlashErease.TypeErase = FLASH_TYPEERASE_SECTORS;
                FLASH_FLAG_CLEAR();
                ret = HAL_FLASHEx_Erase(&g_tFlashErease, &err);
                current_sector += chunk;
                remaining -= chunk;
        }
        (void)HAL_FLASH_Lock();

        if (icache_was_enabled != 0u) {
                LL_ICACHE_Enable();
        }
        if (HAL_OK == ret) {
                flash_invalidate_programmed_range(FLASH_BASE + (StartSector * FLASH_SECTOR_SIZE),
                                                  SectorCnt * FLASH_SECTOR_SIZE);
        }
        FLASH_Release(FLASH_OWNER_EEPROM);

        return HAL_OK == ret ? 1u : 0u;
}
/* USER CODE END 1 */
