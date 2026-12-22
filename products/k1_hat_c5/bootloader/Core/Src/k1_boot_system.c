#include "mx_system.h"

#include "mx_flash.h"
#include "mx_icache.h"
#include "stm32_hal.h"
#include "stm32_ll.h"

#include <stdbool.h>

static hal_flash_handle_t s_flash;
static hal_icache_handle_t s_icache;

#define CLOCK_READY_TIMEOUT_LOOPS 10000000u

static bool wait_for_hse_ready(void)
{
    uint32_t timeout = CLOCK_READY_TIMEOUT_LOOPS;

    while (LL_RCC_HSE_IsReady() != 1U) {
        if (timeout-- == 0u) {
            return false;
        }
    }
    return true;
}

static bool wait_for_psis_ready(void)
{
    uint32_t timeout = CLOCK_READY_TIMEOUT_LOOPS;

    while (LL_RCC_PSIS_IsReady() != 1U) {
        if (timeout-- == 0u) {
            return false;
        }
    }
    return true;
}

static bool wait_for_sysclk_psis(void)
{
    uint32_t timeout = CLOCK_READY_TIMEOUT_LOOPS;

    while (LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PSIS) {
        if (timeout-- == 0u) {
            return false;
        }
    }
    return true;
}

static system_status_t configure_clock_144mhz(void)
{
    LL_RCC_HSE_DisableBypass();
    LL_RCC_HSE_SelectAnalogClock();
    LL_RCC_HSE_Enable();
    if (!wait_for_hse_ready()) {
        return SYSTEM_CLOCK_ERROR;
    }

    LL_RCC_ConfigPSI(LL_RCC_PSIFREQ_144MHZ,
                     LL_RCC_PSIREF_16MHZ,
                     LL_RCC_PSISOURCE_HSE);

    LL_RCC_PSIS_Enable();
    if (!wait_for_psis_ready()) {
        return SYSTEM_CLOCK_ERROR;
    }

    LL_RCC_ConfigBusClock(LL_RCC_HCLK_PRESCALER_1 |
                          LL_RCC_APB1_PRESCALER_1 |
                          LL_RCC_APB2_PRESCALER_1 |
                          LL_RCC_APB3_PRESCALER_1);

    LL_FLASH_SetLatency(FLASH, LL_FLASH_LATENCY_4WS);
    LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PSIS);
    if (!wait_for_sysclk_psis()) {
        return SYSTEM_CLOCK_ERROR;
    }

    LL_FLASH_SetProgrammingDelay(FLASH, LL_FLASH_PROGRAM_DELAY_2);
    LL_SetSystemCoreClock(144000000U);
    /* Flash, service-app and baud recovery timeouts require the HAL tick IRQ. */
    if (HAL_InitTick(HAL_GetTickFreq(), HAL_GetTickPrio()) != HAL_OK) {
        return SYSTEM_CLOCK_ERROR;
    }

    return SYSTEM_OK;
}

system_status_t mx_system_init(void)
{
    if (HAL_Init() != HAL_OK) {
        return SYSTEM_STARTUP_ERROR;
    }

    HAL_CORTEX_NVIC_SetPriorityGrouping(HAL_CORTEX_NVIC_PRIORITY_GROUP_4);

    if (mx_icache_init() == NULL) {
        return SYSTEM_PERIPHERAL_ERROR;
    }
    if (HAL_ICACHE_Start(mx_icache_gethandle(), HAL_ICACHE_IT_NONE) != HAL_OK) {
        return SYSTEM_PERIPHERAL_ERROR;
    }

    if (configure_clock_144mhz() != SYSTEM_OK) {
        return SYSTEM_CLOCK_ERROR;
    }

    if (mx_flash_init() == NULL) {
        return SYSTEM_PERIPHERAL_ERROR;
    }

    return SYSTEM_OK;
}

hal_flash_handle_t *mx_flash_init(void)
{
    if (HAL_FLASH_Init(&s_flash, HAL_FLASH) != HAL_OK) {
        return NULL;
    }
    if (HAL_FLASH_SetProgrammingMode(&s_flash, HAL_FLASH_PROGRAM_BYTE) != HAL_OK) {
        return NULL;
    }
    return &s_flash;
}

void mx_flash_deinit(void)
{
    (void)HAL_FLASH_DeInit(&s_flash);
}

hal_flash_handle_t *mx_flash_gethandle(void)
{
    return &s_flash;
}

hal_icache_handle_t *mx_icache_init(void)
{
    if (HAL_ICACHE_Init(&s_icache, HAL_ICACHE) != HAL_OK) {
        return NULL;
    }
    return &s_icache;
}

void mx_icache_deinit(void)
{
    (void)HAL_ICACHE_DeInit(&s_icache);
}

hal_icache_handle_t *mx_icache_gethandle(void)
{
    return &s_icache;
}

void SysTick_Handler(void)
{
    HAL_IncTick();
    HAL_CORTEX_SYSTICK_IRQHandler();
}

system_status_t FLASH_NMI_IRQHandler(void)
{
    return SYSTEM_PERIPHERAL_ERROR;
}
