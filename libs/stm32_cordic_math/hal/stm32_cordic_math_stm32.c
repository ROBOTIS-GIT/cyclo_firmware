/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C5 direct-register CORDIC port. The high-level core writes a complete
 * CSR and bounds result polling; this file contains no policy or fallback.
 */

#include "stm32_cordic_math_port.h"

#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"

bool stm32_cordic_math_port_init(void)
{
    if (__get_IPSR() != 0u) {
        return false;
    }

    LL_AHB1_EnableBusClock();
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CORDIC);
    if (LL_AHB1_GRP1_IsEnabledClock(
            LL_AHB1_GRP1_PERIPH_CORDIC) == 0u) {
        return false;
    }

    LL_AHB1_GRP1_ForceReset(LL_AHB1_GRP1_PERIPH_CORDIC);
    __DSB();
    LL_AHB1_GRP1_ReleaseReset(LL_AHB1_GRP1_PERIPH_CORDIC);
    __DSB();
    __ISB();

    return LL_AHB1_GRP1_IsEnabledClock(
               LL_AHB1_GRP1_PERIPH_CORDIC) != 0u &&
           (RCC->AHB1RSTR & RCC_AHB1RSTR_CORDICRST) == 0u;
}

bool stm32_cordic_math_port_in_isr(void)
{
    return __get_IPSR() != 0u;
}

void stm32_cordic_math_port_write_csr(uint32_t value)
{
    CORDIC->CSR = value;
}

void stm32_cordic_math_port_write_argument(int32_t value)
{
    CORDIC->WDATA = (uint32_t)value;
}

uint32_t stm32_cordic_math_port_read_csr(void)
{
    return CORDIC->CSR;
}

int32_t stm32_cordic_math_port_read_result(void)
{
    return (int32_t)CORDIC->RDATA;
}
