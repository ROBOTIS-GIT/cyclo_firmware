/* SPDX-License-Identifier: Apache-2.0 */
#include "icm_fatal_stop.h"
#include "main.h"

_Static_assert(sizeof(icm_fatal_snapshot_t) == 48u,
               "fatal snapshot is twelve 32-bit words");

volatile icm_fatal_snapshot_t icm_fatal_snapshot;

void icm_fatal_stop(icm_fatal_reason_t reason)
{
    __disable_irq();
    icm_fatal_snapshot.magic = 0u;
    icm_fatal_snapshot.version = ICM_FATAL_SNAPSHOT_VERSION;
    icm_fatal_snapshot.reason = (uint32_t)reason;
    icm_fatal_snapshot.exception = __get_IPSR();
    icm_fatal_snapshot.cfsr = SCB->CFSR;
    icm_fatal_snapshot.hfsr = SCB->HFSR;
    icm_fatal_snapshot.mmfar = SCB->MMFAR;
    icm_fatal_snapshot.bfar = SCB->BFAR;
    icm_fatal_snapshot.icsr = SCB->ICSR;
    icm_fatal_snapshot.shcsr = SCB->SHCSR;
    icm_fatal_snapshot.msp = __get_MSP();
    icm_fatal_snapshot.psp = __get_PSP();
    __DMB();
    icm_fatal_snapshot.magic = ICM_FATAL_SNAPSHOT_MAGIC;
    __DSB();

    /* Do not touch SPI, Flash, clock gates or reset from an untrusted context.
     * TIM1 keeps running if its source is healthy. The host must reject stale
     * samples and an operator must authorize recovery; no automatic restart.
     * Do not WFI: SLEEPDEEP/peripheral sleep gating could remove CLKIN.
     */
    for (;;) {
        __NOP();
    }
}
